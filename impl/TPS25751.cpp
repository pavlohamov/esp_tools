/*
 * TPS25751.cpp
 *
 *  Created on: 1 Aug 2026
 *      Author: pavloha
 *
 * Register layouts: TPS25751 TRM (SLVUCR8). Bit N of a register lives in
 * payload byte N/8, bit N%8 (payload = what follows the length byte).
 */


#include "TPS25751.hpp"
#include "GpioIsr.hpp"

#include <algorithm>
#include <cstring>
#include <mutex>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_timer.h"

#include "esp_log.h"
static const char *TAG = "TPS25751";

using namespace usbpd::literals;


#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof(*x))
#endif

#define DEFAULT_I2C_TOUT_MS 50
#define SERVICE_POLL_MS 500   // thread mode: poll even without IRQ, catches lost edges
#define IRQ_ACK_LOOPS 8

extern "C" {
	extern const uint8_t _binary_TPS25751_bin_start[];
	extern const uint8_t _binary_TPS25751_bin_end[];
}

namespace {

// ---- registers
enum : uint8_t {
	REG_MODE = 0x03,
	REG_CMD1 = 0x08,
	REG_DATA1 = 0x09,
	REG_INT_EVENT1 = 0x14,
	REG_INT_MASK1 = 0x16,
	REG_INT_CLEAR1 = 0x18,
	REG_STATUS = 0x1A,
	REG_POWER_PATH_STATUS = 0x26,
	REG_GLOBAL_SYSTEM_CONFIG = 0x27,
	REG_PORT_CONFIG = 0x28,
	REG_PORT_CONTROL = 0x29,
	REG_BOOT_FLAGS = 0x2D,
	REG_RX_SOURCE_CAPS = 0x30,
	REG_RX_SINK_CAPS = 0x31,
	REG_TX_SOURCE_CAPS = 0x32,
	REG_TX_SINK_CAPS = 0x33,
	REG_ACTIVE_PDO = 0x34,
	REG_ACTIVE_RDO = 0x35,
	REG_AUTONEG_SINK = 0x37,
	REG_POWER_STATUS = 0x3F,
	REG_PD_STATUS = 0x40,
};

struct regpair {
	const uint8_t addr;
	const uint16_t len;
};

const regpair s_regmap[] = {
	{ REG_MODE, 4 },
	{ 0x06, 8 },  // Customer Use
	{ REG_CMD1, 4 },
	{ REG_DATA1, 64 },
	{ REG_INT_EVENT1, 11 },
	{ REG_INT_MASK1, 11 },
	{ REG_INT_CLEAR1, 11 },
	{ REG_STATUS, 5 },
	{ REG_POWER_PATH_STATUS, 5 },
	{ REG_GLOBAL_SYSTEM_CONFIG, 15 }, // bits 115..0
	{ REG_PORT_CONFIG, 17 },          // bits 135..0
	{ REG_PORT_CONTROL, 4 },
	{ REG_BOOT_FLAGS, 5 },
	{ REG_RX_SOURCE_CAPS, 53 },
	{ REG_RX_SINK_CAPS, 53 },
	{ REG_TX_SOURCE_CAPS, 63 },
	{ REG_TX_SINK_CAPS, 53 },
	{ REG_ACTIVE_PDO, 6 },
	{ REG_ACTIVE_RDO, 16 },
	{ REG_AUTONEG_SINK, 24 },
	{ REG_POWER_STATUS, 2 },
	{ REG_PD_STATUS, 4 },
	{ 0x5C, 49 }, // IO Config
	{ 0x69, 4 },  // Type C State
	{ 0x6A, 13 }, // ADC Results
	{ 0x70, 1 },  // Sleep Control Register
	{ 0x72, 8 },  // GPIO Status
	{ 0x98, 11 }, // Liquid Detection Config
};

const regpair* find_reg(int addr) {
	for (const auto& r: s_regmap)
		if (r.addr == addr)
			return &r;
	return nullptr;
}

// ---- INT_EVENT1 bits
enum : unsigned {
	INT_HARD_RESET = 1,
	INT_PLUG = 3,
	INT_PR_SWAP = 4,
	INT_DR_SWAP = 5,
	INT_OVERCURRENT = 9,
	INT_CONTRACT_CONSUMER = 12,
	INT_CONTRACT_PROVIDER = 13,
	INT_SOURCE_CAPS_RX = 14,
	INT_PP_SWITCH = 23,
	INT_POWER_STATUS = 24,
	INT_STATUS = 26,
	INT_PD_STATUS = 27,
	INT_POWER_EVENT_ERR = 35,  // OVP/ILIM/TSD on VBUS
	INT_UNABLE_TO_SOURCE = 46,
	INT_PATCH_LOADED = 80,
	INT_READY_FOR_PATCH = 81,
	INT_I2CC_NACK = 82,
};
constexpr size_t INT_LEN = 11;

// ---- bit helpers (TI host interface is LSB first)
uint32_t getbits(const uint8_t* b, unsigned hi, unsigned lo) {
	uint32_t v = 0;
	for (unsigned i = hi + 1; i-- > lo;)
		v = (v << 1) | ((b[i >> 3] >> (i & 7)) & 1u);
	return v;
}

void setbits(uint8_t* b, unsigned hi, unsigned lo, uint32_t v) {
	for (unsigned i = lo; i <= hi; ++i, v >>= 1) {
		if (v & 1u)
			b[i >> 3] |= uint8_t(1u << (i & 7));
		else
			b[i >> 3] &= uint8_t(~(1u << (i & 7)));
	}
}

bool bit(const uint8_t* b, unsigned n) { return getbits(b, n, n); }

uint32_t le32(const uint8_t* p) {
	return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}

// Fixed PDOs (USB PD r3)
constexpr uint32_t fixed_source_pdo(usbpd::millivolts v, usbpd::milliamps i, bool drp) {
	return (drp ? 1u << 29 : 0) | ((v.milli() / 50) & 0x3FF) << 10 | ((i.milli() / 10) & 0x3FF);
}
constexpr uint32_t fixed_sink_pdo(usbpd::millivolts v, usbpd::milliamps i, bool first) {
	// first PDO: DRP + higher capability (we want more than vSafe5V)
	return (first ? (1u << 29 | 1u << 28) : 0) | ((v.milli() / 50) & 0x3FF) << 10 | ((i.milli() / 10) & 0x3FF);
}

usbpd::milliamps typec_current(uint32_t code) {
	switch (code) {
		case 1: return 1500_mA;
		case 2: return 3000_mA;
		default: return 500_mA;
	}
}

struct PBMs_Data_Out { // 6 bytes
	uint32_t size;
	uint16_t i2c_addr:7; // 0x30 prefered
	uint16_t :1;
	uint16_t i2c_tout:6; // 0x31 prefered == 100ms
	uint16_t :2;
} __attribute__((packed));

const uint8_t s_clearIrq[INT_LEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

} // namespace


TPS25751::TPS25751(i2c_master_bus_handle_t bus, uint8_t addr, gpio_num_t gpio_irq) noexcept:
		Runnable("tps25751"), bus_(bus), addr_(addr), gpio_irq_(gpio_irq), dev_(nullptr),
		irq_sem_(xSemaphoreCreateBinary()), lock_(), info_lock_(),
		ready_(false), first_report_(false), port_cfg_deferred_(false), cold_start_done_(false), adc_log_us_(0), cur_mon_(false) {

	const i2c_device_config_t i2_conf = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = addr,
		.scl_speed_hz = 400 * 1000,
		.scl_wait_us = 0,
		.flags = {
			.disable_ack_check = 0,
		}
	};
	ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &i2_conf, &dev_));
}

TPS25751::~TPS25751() noexcept {
	if (running()) {
		(void)stop();
		xSemaphoreGive(irq_sem_);
		join();
	}
	ESP_ERROR_CHECK(i2c_master_bus_rm_device(dev_));
	vSemaphoreDelete(irq_sem_);
}


// ===========================================================================
//  thread mode
// ===========================================================================

bool TPS25751::startService(const Config& cfg, Listener listener, int prio, size_t stack) {
	cfg_ = cfg;
	listener_ = std::move(listener);
	return start(prio, stack);
}

void TPS25751::irq_attach() {
	if (gpio_irq_ == GPIO_NUM_NC)
		return;
	gpio_config_t cfg = {};
	cfg.pin_bit_mask = BIT64(gpio_irq_);
	cfg.mode = GPIO_MODE_INPUT;
	cfg.pull_up_en = GPIO_PULLUP_ENABLE;
	cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
	cfg.intr_type = GPIO_INTR_NEGEDGE;
	ESP_ERROR_CHECK(gpio_config(&cfg));
	ESP_ERROR_CHECK(gpio_isr_service_ensure());
	ESP_ERROR_CHECK(gpio_isr_handler_add(gpio_irq_, onGpioCb, this));
	ESP_ERROR_CHECK(gpio_intr_enable(gpio_irq_));
}

void TPS25751::irq_detach() {
	if (gpio_irq_ == GPIO_NUM_NC)
		return;
	gpio_intr_disable(gpio_irq_);
	gpio_isr_handler_remove(gpio_irq_);
}

void TPS25751::onGpioCb(void* arg) noexcept {
	TPS25751 *me = static_cast<TPS25751*>(arg);
	BaseType_t woken = pdFALSE;
	xSemaphoreGiveFromISR(me->irq_sem_, &woken);
	portYIELD_FROM_ISR(woken);
}

void TPS25751::run() noexcept {
	irq_attach();

	while (running()) {
		if (!ready_) {
			const int64_t t0 = esp_timer_get_time();
			if (initialize(cfg_)) {
				vTaskDelay(pdMS_TO_TICKS(150));
				continue;
			}
			ESP_LOGI(TAG, "ready in %lld ms", (esp_timer_get_time() - t0) / 1000);
		} else {
			xSemaphoreTake(irq_sem_, pdMS_TO_TICKS(SERVICE_POLL_MS));
		}
		if (!running())
			break;

		const uint32_t ev = service();
		if (ev && listener_)
			listener_(ev);
	}

	irq_detach();
}


// ===========================================================================
//  init
// ===========================================================================

TPS25751::Mode TPS25751::decodeMode(const uint8_t *data) noexcept {
	if (!memcmp(data, "APP ", 4)) return Mode::APP;
	if (!memcmp(data, "PTCH", 4)) return Mode::PTCH;
	if (!memcmp(data, "BOOT", 4)) return Mode::BOOT;
	return Mode::Unknown;
}

TPS25751::Mode TPS25751::mode() {
	uint8_t buf[5] = {};
	if (readreg(REG_MODE, buf, sizeof(buf)))
		return Mode::Unknown;
	return decodeMode(buf + 1);
}

int TPS25751::load_patch() {
	std::vector<uint8_t> data;

	static const PBMs_Data_Out pbdata = {
		.size = uint32_t(_binary_TPS25751_bin_end - _binary_TPS25751_bin_start),
		.i2c_addr = 0x30,
		.i2c_tout = 0x3F,
	};

	int rv = write_4CC("PBMs", &pbdata, sizeof(pbdata), data);
	if (rv) {
		ESP_LOGE(TAG, "PBMs err %d", rv);
		return rv;
	}
	if (data[5] != pbdata.i2c_addr) {
		ESP_LOGE(TAG, "address 0x%X != 0x%X", data[5], pbdata.i2c_addr);
		return -EIO;
	}
	if (i2c_master_probe(bus_, pbdata.i2c_addr, 50)) {
		ESP_LOGE(TAG, "not probed 0x%x", pbdata.i2c_addr);
		return -ENODEV;
	}

	rv = loadPatch(pbdata.i2c_addr, _binary_TPS25751_bin_start, pbdata.size);
	if (rv) {
		ESP_LOGE(TAG, "load patch %d", rv);
		write_4CC("PBMe");
		return rv;
	}

	rv = write_4CC("PBMc", nullptr, 0, data, 2000);
	if (rv) {
		ESP_LOGE(TAG, "PBMc err %d", rv);
		return rv;
	}

	for (int i = 0; i < 50; ++i) {
		if (mode() == Mode::APP)
			return 0;
		vTaskDelay(pdMS_TO_TICKS(20));
	}
	ESP_LOGE(TAG, "not in APP after patch");
	return -ETIMEDOUT;
}

int TPS25751::initialize(const Config& cfg) {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	cfg_ = cfg;
	ready_ = false;

	Mode m = mode();
	if (m == Mode::Unknown)
		return -EIO;

	// once per ESP boot: start TPS from scratch, so an ESP reset always goes the
	// same way (bootloader -> patch -> our config) whatever state TPS was left in
	if (cfg_.cold_start && !cold_start_done_) {
		cold_start_done_ = true;
		if (m == Mode::APP) {
			const int rv = cold_reset();
			if (rv)
				return rv;   // run() retries; cold start is not repeated
			m = mode();
			if (m == Mode::Unknown)
				return -EIO;
		}
	}

	if (m != Mode::APP) {
		ESP_LOGW(TAG, "mode %d, loading patch", int(m));
		const int rv = load_patch();
		if (rv)
			return rv;
	}

	// dead battery: we run from VBUS through PP_EXT. Anything that makes the
	// port reconnect would cut our own power, so defer port config.
	const bool dead = dead_battery_flag();

	const int rv = apply_config(!dead);
	if (rv) {
		ESP_LOGE(TAG, "config %d", rv);
		return rv;
	}
	port_cfg_deferred_ = dead;

	// already attached as sink (contract made with patch defaults): the first service()
	// reports EvReady, refresh() reads partner caps and fit_autoneg() renegotiates
	if (dead)
		ESP_LOGW(TAG, "dead battery: port config deferred");

	{
		std::lock_guard<MutexFr> g(info_lock_);
		info_ = Info{};
		info_.mode = Mode::APP;
		info_.dead_battery = dead;
	}
	first_report_ = true;
	ready_ = true;
	return 0;
}

bool TPS25751::dead_battery_flag() {
	std::vector<uint8_t> data;
	return !readreg(REG_BOOT_FLAGS, data) && (data[1] & 4);
}

// GAID: cold restart, TPS reboots into its OTP bootloader and needs the patch again.
// In APP mode the port goes through Type-C error recovery (~1 s, VBUS off).
// Skipped in dead battery: VBUS through PP_EXT may be what powers us right now,
// resetting TPS would cut it and we'd reboot forever.
int TPS25751::cold_reset() {
	if (dead_battery_flag()) {
		ESP_LOGW(TAG, "cold start skipped: dead battery, TPS may be our only power");
		return 0;
	}
	ESP_LOGW(TAG, "cold start: GAID");
	// don't wait for CMD1 completion: the controller reboots and NAKs meanwhile
	int rv = writereg(REG_CMD1, (const uint8_t*)"GAID", 4);
	if (rv) {
		ESP_LOGE(TAG, "GAID write %d", rv);
		return rv;
	}
	vTaskDelay(pdMS_TO_TICKS(50));
	for (int i = 0; i < 100; ++i) {  // up to ~2 s
		const Mode m = mode();
		if (m == Mode::PTCH || m == Mode::BOOT)
			return 0;
		vTaskDelay(pdMS_TO_TICKS(20));
	}
	ESP_LOGE(TAG, "cold start: still not in bootloader");
	return -ETIMEDOUT;
}

int TPS25751::apply_config(bool disruptive) {
	// IRQ: everything we report. CMD1 complete is NOT used, 4CC is polled.
	uint8_t mask[INT_LEN] = {};
	for (unsigned b: { INT_HARD_RESET, INT_PLUG, INT_PR_SWAP, INT_DR_SWAP, INT_OVERCURRENT,
			INT_CONTRACT_CONSUMER, INT_CONTRACT_PROVIDER, INT_SOURCE_CAPS_RX, INT_PP_SWITCH,
			INT_POWER_STATUS, INT_STATUS, INT_PD_STATUS, INT_POWER_EVENT_ERR, INT_UNABLE_TO_SOURCE,
			INT_PATCH_LOADED, INT_READY_FOR_PATCH, INT_I2CC_NACK })
		setbits(mask, b, b, 1);
	int rv = writereg(REG_INT_MASK1, mask, sizeof(mask));
	if (rv)
		return rv;

	if ((rv = write_tx_source_caps(cfg_.source_current)))
		return rv;
	if ((rv = write_tx_sink_caps(cfg_.sink)))
		return rv;
	if ((rv = write_autoneg(cfg_.sink)))
		return rv;
	if ((rv = write_port_control(cfg_.source_current)))
		return rv;
	if (disruptive && (rv = apply_port_config()))
		return rv;

	return writereg(REG_INT_CLEAR1, s_clearIrq, sizeof(s_clearIrq));
}

// GLOBAL_SYSTEM_CONFIG / PORT_CONFIG: any change makes the port reconnect,
// so write only when the value differs.
int TPS25751::apply_port_config() {
	std::vector<uint8_t> d;
	int rv = readreg(REG_GLOBAL_SYSTEM_CONFIG, d);
	if (rv)
		return rv;
	{
		uint8_t* p = d.data() + 1;
		const uint8_t len = d[0];
		const uint32_t pp1 = getbits(p, 10, 8);
		const uint32_t pp3 = getbits(p, 18, 16);
		const uint32_t want_pp3 = cfg_.sink_wait_srdy ? 3 : 2; // sink waiting SRDY / sink. never source
		if (pp1 != 1 || pp3 != want_pp3) {
			ESP_LOGW(TAG, "GLOBAL_SYSTEM_CONFIG PP1 %lu->1 PP3 %lu->%lu", pp1, pp3, want_pp3);
			setbits(p, 10, 8, 1);  // PP5V: source
			setbits(p, 18, 16, want_pp3);
			if ((rv = writereg(REG_GLOBAL_SYSTEM_CONFIG, p, len)))
				return rv;
		}
	}

	if ((rv = readreg(REG_PORT_CONFIG, d)))
		return rv;
	{
		uint8_t* p = d.data() + 1;
		const uint8_t len = d[0];
		const uint32_t sm = getbits(p, 1, 0);
		const uint32_t opt = getbits(p, 9, 8);
		const uint32_t want_opt = cfg_.try_src ? 1 : 0;
		if (sm != 2 || opt != want_opt) {
			ESP_LOGW(TAG, "PORT_CONFIG sm %lu->2(DRP) opt %lu->%lu", sm, opt, want_opt);
			setbits(p, 1, 0, 2);
			setbits(p, 9, 8, want_opt);
			if ((rv = writereg(REG_PORT_CONFIG, p, len)))
				return rv;
		}
	}
	return 0;
}

int TPS25751::write_port_control(usbpd::milliamps ma) {
	std::vector<uint8_t> d;
	int rv = readreg(REG_PORT_CONTROL, d);
	if (rv)
		return rv;
	uint8_t* p = d.data() + 1;
	setbits(p, 1, 0, ma >= 3000_mA ? 2 : ma >= 1500_mA ? 1 : 0); // Type-C Rp current
	setbits(p, 4, 4, 1);   // process swap to sink
	setbits(p, 5, 5, 0);   // don't initiate swap to sink
	setbits(p, 6, 6, 1);   // process swap to source (we only give 5 V)
	setbits(p, 7, 7, 0);   // don't initiate swap to source
	setbits(p, 19, 19, 0); // we are not unconstrained power
	setbits(p, 20, 20, cur_mon_); // PP5V current monitor, see setCurrentMonitor()
	return writereg(REG_PORT_CONTROL, p, d[0]);
}

int TPS25751::setCurrentMonitor(bool on) {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	cur_mon_ = on;
	if (!ready_)
		return 0; // applied by initialize()
	std::vector<uint8_t> d;
	int rv = readreg(REG_PORT_CONTROL, d);
	if (rv)
		return rv;
	uint8_t* p = d.data() + 1;
	if (getbits(p, 20, 20) == uint32_t(on))
		return 0;
	setbits(p, 20, 20, on);
	ESP_LOGI(TAG, "current monitor %s", on ? "on" : "off");
	return writereg(REG_PORT_CONTROL, p, d[0]);
}

int TPS25751::write_tx_source_caps(usbpd::milliamps ma) {
	std::vector<uint8_t> d;
	int rv = readreg(REG_TX_SOURCE_CAPS, d);
	if (rv)
		return rv;
	uint8_t* p = d.data() + 1;
	const uint8_t len = d[0];
	memset(p, 0, len);
	setbits(p, 2, 0, 1);   // one PDO
	setbits(p, 9, 8, 0);   // PDO1 from PP5V. Never PP_EXT
	setbits(p, 55, 24, fixed_source_pdo(5_V, ma, true));
	return writereg(REG_TX_SOURCE_CAPS, p, len);
}

int TPS25751::write_tx_sink_caps(const SinkPolicy& pol) {
	std::vector<uint8_t> d;
	int rv = readreg(REG_TX_SINK_CAPS, d);
	if (rv)
		return rv;
	uint8_t* p = d.data() + 1;
	const uint8_t len = d[0];
	memset(p, 0, len);

	static const usbpd::millivolts volts[] = { 5_V, 9_V, 15_V, 20_V };
	unsigned n = 0;
	for (const auto v: volts) {
		if (n && (v < pol.min_voltage || v > pol.max_voltage)) // PDO1 must be vSafe5V
			continue;
		const unsigned lo = 8 + 32 * n;
		setbits(p, lo + 31, lo, fixed_sink_pdo(v, pol.max_current, n == 0));
		++n;
	}
	setbits(p, 2, 0, n);
	return writereg(REG_TX_SINK_CAPS, p, len);
}

int TPS25751::write_autoneg(const SinkPolicy& pol) {
	std::vector<uint8_t> d;
	int rv = readreg(REG_AUTONEG_SINK, d);
	if (rv)
		return rv;
	uint8_t* p = d.data() + 1;
	setbits(p, 0, 0, pol.prefer_low_voltage);
	setbits(p, 1, 1, 1);   // no USB suspend
	setbits(p, 2, 2, 0);   // min power: ours
	setbits(p, 3, 3, 1);   // no capability mismatch: take what it has
	setbits(p, 4, 4, 0);   // min voltage: ours
	setbits(p, 5, 5, 0);   // max voltage: ours
	setbits(p, 6, 6, 0);   // don't auto-disable sink, FSM decides
	setbits(p, 21, 12, pol.max_current.milli() / 10);
	setbits(p, 31, 22, pol.min_power.milli() / 250);
	setbits(p, 41, 32, pol.max_voltage.milli() / 50);
	setbits(p, 51, 42, pol.min_voltage.milli() / 50);
	setbits(p, 64, 64, 0);  // no PPS
	return writereg(REG_AUTONEG_SINK, p, d[0]);
}


// ===========================================================================
//  service
// ===========================================================================

uint32_t TPS25751::service() {
	if (!ready_)
		return 0;

	std::lock_guard<MutexRecursiveFr> guard(lock_);

	const Mode m = mode();
	if (m != Mode::APP) {
		// patch lost (reset, brownout). In thread mode run() re-initializes
		ESP_LOGW(TAG, "left APP mode (%d)", int(m));
		ready_ = false;
		bool was;
		{
			std::lock_guard<MutexFr> g(info_lock_);
			was = info_.plugged;
			info_ = Info{};
			info_.mode = m;
		}
		return uint32_t(EvLost) | (was ? uint32_t(EvDetach) : 0u);
	}

	uint8_t acc[INT_LEN] = {};
	for (int i = 0; i < IRQ_ACK_LOOPS; ++i) {
		uint8_t buf[INT_LEN + 1] = {};
		if (readreg(REG_INT_EVENT1, buf, sizeof(buf)))
			break;
		bool any = false;
		for (size_t k = 0; k < INT_LEN; ++k) {
			acc[k] |= buf[1 + k];
			any |= buf[1 + k] != 0;
		}
		if (!any)
			break;
		writereg(REG_INT_CLEAR1, buf + 1, INT_LEN);
		// IRQ is held low until every event is cleared; edge-triggered ISR
		// would never fire again if we leave something behind
		if (gpio_irq_ != GPIO_NUM_NC && gpio_get_level(gpio_irq_))
			break;
	}

	uint32_t ev = 0;
	if (bit(acc, INT_PLUG))              ev |= EvAttach | EvDetach; // resolved in refresh()
	if (bit(acc, INT_HARD_RESET))        ev |= EvHardReset;
	if (bit(acc, INT_PR_SWAP) || bit(acc, INT_DR_SWAP)) ev |= EvRoleSwap;
	if (bit(acc, INT_CONTRACT_CONSUMER)) ev |= EvContractSink;
	if (bit(acc, INT_CONTRACT_PROVIDER)) ev |= EvContractSource;
	if (bit(acc, INT_SOURCE_CAPS_RX))    ev |= EvSourceCaps;
	if (bit(acc, INT_PP_SWITCH))         ev |= EvPowerPath;
	if (bit(acc, INT_POWER_STATUS) || bit(acc, INT_STATUS) || bit(acc, INT_PD_STATUS))
		ev |= EvStatus;
	if (bit(acc, INT_OVERCURRENT) || bit(acc, INT_POWER_EVENT_ERR) || bit(acc, INT_UNABLE_TO_SOURCE))
		ev |= EvFault;
	if (bit(acc, INT_I2CC_NACK))
		ESP_LOGW(TAG, "I2Cc NACK: patch still talks to a charger?");

	if (first_report_) {
		first_report_ = false;
		ev |= EvReady | EvStatus;
	}

	read_adc();

	if (!ev)
		return 0;
	return refresh(ev);
}

#define ADC_LOG_PERIOD_US (2 * 1000 * 1000)

// ADC_RESULTS (0x6A), TRM table 3-30
void TPS25751::read_adc() {
	uint8_t b[14] = {};
	if (readreg(0x6A, b, sizeof(b)))
		return;
	const uint8_t* p = b + 1;
	Info n;
	{
		std::lock_guard<MutexFr> g(info_lock_);
		info_.adc_vbus_mv   = getbits(p, 31, 24) * 98;
		info_.adc_ldo3v3_mv = getbits(p, 23, 16) * 14;
		info_.adc_i_mean_ma = getbits(p, 47, 40) * 33 / 2;
		info_.adc_dp_mv     = getbits(p, 63, 56) * 14;
		info_.adc_dm_mv     = getbits(p, 71, 64) * 14;
		info_.adc_i_peak_ma = getbits(p, 95, 88) * 33 / 2;
		n = info_;
	}
	const int64_t now = esp_timer_get_time();
	if (now - adc_log_us_ < ADC_LOG_PERIOD_US)
		return;
	adc_log_us_ = now;
	ESP_LOGD(TAG, "adc: VBUS %lu mV I mean %lu peak %lu mA | 3V3 %lu D+ %lu D- %lu mV | %s %s",
			n.adc_vbus_mv, n.adc_i_mean_ma, n.adc_i_peak_ma, n.adc_ldo3v3_mv, n.adc_dp_mv, n.adc_dm_mv,
			n.plugged ? "plugged" : "unplugged", n.plugged ? (n.source ? "src" : "snk") : "");
}

// read state registers into info_, resolve attach/detach
uint32_t TPS25751::refresh(uint32_t ev) {
	Info n;
	{
		std::lock_guard<MutexFr> g(info_lock_);
		n = info_;
	}
	const bool was_plugged = n.plugged;

	uint8_t b[17];
	if (!readreg(REG_STATUS, b, 6)) {
		const uint8_t* p = b + 1;
		n.plugged = bit(p, 0);
		n.source = bit(p, 5);
		n.dfp = bit(p, 6);
		n.vbus_status = getbits(p, 21, 20);
		const uint32_t legacy = getbits(p, 25, 24);
		n.legacy = legacy != 0;
		if (legacy == 3)
			n.dead_battery = true;
	}
	if (!readreg(REG_POWER_STATUS, b, 3))
		n.typec_current = typec_current(getbits(b + 1, 3, 2));

	if (!readreg(REG_ACTIVE_PDO, b, 7)) {
		n.active_pdo = usbpd::pdo(le32(b + 1));
		n.contract = n.active_pdo.raw() != 0;
	}
	n.voltage = n.contract ? n.active_pdo.max_voltage() : usbpd::millivolts{};
	if (n.contract && !readreg(REG_ACTIVE_RDO, b, 17)) {
		const uint8_t* p = b + 1;
		const uint32_t ma10 = n.source ? getbits(p, 96 + 19, 96 + 10) : getbits(p, 19, 10);
		n.current = usbpd::milliamps{ ma10 * 10 };
	} else {
		n.current = usbpd::milliamps{};
	}

	if (!readreg(REG_POWER_PATH_STATUS, b, 6)) {
		const uint8_t* p = b + 1;
		n.source_switch = getbits(p, 8, 6) == 2;   // PP1 (PP5V) enabled
		n.sink_switch = getbits(p, 14, 12) == 3;   // PP3 (PP_EXT) enabled, input
	}

	if (!n.plugged) {
		n.partner_src.clear();
		n.partner_unconstrained = false;
		n.contract = false;
	} else if ((ev & (EvSourceCaps | EvContractSink | EvReady | EvAttach)) && !n.source) {
		usbpd::source_capabilities caps;
		if (read_caps(REG_RX_SOURCE_CAPS, caps)) {
			n.partner_src = caps;
			n.partner_unconstrained = !caps.empty() && caps[0].unconstrained_power();
		}
	}

	// plug event: report the edge we actually see now
	ev &= ~(EvAttach | EvDetach);
	if (n.plugged && !was_plugged) ev |= EvAttach;
	if (!n.plugged && was_plugged) ev |= EvDetach;

	{
		std::lock_guard<MutexFr> g(info_lock_);
		info_ = n;
	}

	if (ev & EvDetach) {
		// next partner starts from the full policy, not from the last fit
		write_autoneg(cfg_.sink);
	} else if (n.plugged && !n.source && !n.partner_src.empty()
			&& (ev & (EvReady | EvAttach | EvSourceCaps))) {
		// not on EvContractSink: every ANeg makes a new contract, even an identical one
		fit_autoneg(n);
	}

	ESP_LOGI(TAG, "ev %03lx [%c] %s %s VB%d %s %lumV %lumA sw:%c%c%s%s",
			ev, n.plugged ? '*' : ' ', n.source ? "src" : "snk", n.dfp ? "DFP" : "UFP",
			n.vbus_status, n.contract ? "PD" : (n.legacy ? "legacy" : "-"),
			n.voltage.milli(), (n.contract ? n.current : n.typec_current).milli(),
			n.sink_switch ? 'I' : '-', n.source_switch ? 'O' : '-',
			n.partner_unconstrained ? " unconstrained" : "",
			n.dead_battery ? " deadbat" : "");

	if (ev & EvContractSink)
		dumpContract();
	return ev;
}

static void log_pdos(const char* what, const usbpd::source_capabilities& caps) {
	ESP_LOGI(TAG, "  %s: %u PDO", what, (unsigned)caps.size());
	for (size_t k = 0; k < caps.size(); ++k) {
		const auto& c = caps[k];
		const auto i = c.current_at(c.max_voltage());
		ESP_LOGI(TAG, "    #%u %08lx %-8s %5lu..%5lu mV %4lu mA%s", (unsigned)(k + 1), c.raw(), usbpd::to_string(c.kind()),
				c.min_voltage().milli(), c.max_voltage().milli(), i.milli(),
				(k == 0 && c.kind() == usbpd::pdo_kind::fixed && c.unconstrained_power()) ? " unconstrained" : "");
	}
}

void TPS25751::dumpContract() {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	ESP_LOGI(TAG, "---- contract dump");

	usbpd::source_capabilities caps;
	if (read_caps(REG_RX_SOURCE_CAPS, caps))
		log_pdos("partner source caps", caps);
	else
		ESP_LOGW(TAG, "  partner source caps: none");
	if (read_caps(REG_TX_SINK_CAPS, caps))
		log_pdos("our sink caps", caps);

	std::vector<uint8_t> d;
	if (!readreg(REG_AUTONEG_SINK, d)) {
		const uint8_t* p = d.data() + 1;
		ESP_LOGI(TAG, "  autoneg: V %lu..%lu mV, Imax %lu mA, Pmin %lu mW, mismatchP %lu mW",
				getbits(p, 51, 42) * 50, getbits(p, 41, 32) * 50, getbits(p, 21, 12) * 10,
				getbits(p, 31, 22) * 250, getbits(p, 61, 52) * 250);
		ESP_LOGI(TAG, "  autoneg: prioLowV %lu noUsbSusp %lu autoP %lu noMismatch %lu autoVmin %lu autoVmax %lu autoDisSink %lu pps %lu",
				getbits(p, 0, 0), getbits(p, 1, 1), getbits(p, 2, 2), getbits(p, 3, 3),
				getbits(p, 4, 4), getbits(p, 5, 5), getbits(p, 6, 6), getbits(p, 64, 64));
	}

	uint8_t b[17] = {};
	if (!readreg(REG_ACTIVE_PDO, b, 7)) {
		const usbpd::pdo pdo(le32(b + 1));
		ESP_LOGI(TAG, "  active PDO %08lx %s %lu mV %lu mA", pdo.raw(), usbpd::to_string(pdo.kind()),
				pdo.max_voltage().milli(), pdo.current_at(pdo.max_voltage()).milli());
	}
	if (!readreg(REG_ACTIVE_RDO, b, 17)) {
		const uint8_t* p = b + 1;
		ESP_LOGI(TAG, "  active RDO %08lx: obj #%lu op %lu mA max %lu mA mismatch %lu giveback %lu",
				le32(p), getbits(p, 31, 28), getbits(p, 19, 10) * 10, getbits(p, 9, 0) * 10,
				getbits(p, 26, 26), getbits(p, 27, 27));
	}
	if (!readreg(REG_POWER_STATUS, b, 3))
		ESP_LOGI(TAG, "  power status: typec current %lu, connection %lu, providing %lu",
				getbits(b + 1, 3, 2), getbits(b + 1, 0, 0), getbits(b + 1, 1, 1));
	if (!readreg(REG_STATUS, b, 6))
		ESP_LOGI(TAG, "  status: legacy %lu vbus %lu, dead battery flag %d", getbits(b + 1, 25, 24),
				getbits(b + 1, 21, 20), info_.dead_battery);
	ESP_LOGI(TAG, "---- end");
}

TPS25751::Info TPS25751::info() const {
	std::lock_guard<MutexFr> g(info_lock_);
	return info_;
}


// ===========================================================================
//  commands
// ===========================================================================

// TPS autoneg requests operating current = Pmin / V, Imax doesn't raise it
// (seen: 5 V 1.5 A source, Imax 1.5 A, Pmin 2.5 W -> RDO 500 mA).
// So pick the PDO ourselves and make the autoneg window exactly fit it:
// Vmax = PDO voltage, Imax = min(policy Imax, PDO current), Pmin = V * Imax.
// Choice: max power within policy; tie -> higher voltage (or lower if prefer_low_voltage).
// Only fixed PDOs: PPS is disabled in autoneg.
int TPS25751::fit_autoneg(const Info& n) {
	const SinkPolicy& pol = cfg_.sink;

	size_t best = 0;
	usbpd::millivolts best_v{};
	usbpd::milliamps best_i{};
	usbpd::milliwatts best_p{};
	for (size_t k = 0; k < n.partner_src.size(); ++k) {
		const auto& pdo = n.partner_src[k];
		if (pdo.kind() != usbpd::pdo_kind::fixed)
			continue;
		const auto v = pdo.max_voltage();
		if (v < pol.min_voltage || v > pol.max_voltage)
			continue;
		const auto i = min(pdo.current_at(v), pol.max_current);
		const auto p = v * i;
		const bool better = !best || p > best_p
				|| (p == best_p && (pol.prefer_low_voltage ? v < best_v : v > best_v));
		if (better) {
			best = k + 1;
			best_v = v;
			best_i = i;
			best_p = p;
		}
	}
	if (!best) {
		ESP_LOGW(TAG, "autoneg fit: no partner PDO within policy");
		return -ENOENT;
	}
	if (n.contract && n.voltage == best_v && n.current == best_i)
		return 0; // already there

	SinkPolicy f = pol;
	f.max_voltage = best_v;
	f.min_voltage = min(pol.min_voltage, best_v);
	f.max_current = best_i;
	f.min_power = best_p;  // TPS derives the requested current from this

	ESP_LOGI(TAG, "autoneg fit: PDO #%u %lu mV %lu mA (now %lu mV %lu mA)", (unsigned)best,
			best_v.milli(), best_i.milli(), n.voltage.milli(), n.current.milli());
	int rv = write_autoneg(f);
	if (!rv)
		rv = write_4CC("ANeg");
	return rv;
}

int TPS25751::setSinkPolicy(const SinkPolicy& p) {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	cfg_.sink = p;
	int rv = write_tx_sink_caps(p);
	if (rv)
		return rv;
	const Info i = info();
	if (i.plugged && !i.source && !i.partner_src.empty())
		return fit_autoneg(i);
	if ((rv = write_autoneg(p)))
		return rv;
	if (!i.plugged || i.source)
		return 0; // applied on next attach
	return write_4CC("ANeg");
}

int TPS25751::requestSink(usbpd::millivolts max_voltage, usbpd::milliamps max_current) {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	SinkPolicy p = cfg_.sink;
	p.max_voltage = max_voltage;
	p.max_current = max_current;
	if (p.min_voltage > max_voltage)
		p.min_voltage = max_voltage;
	return setSinkPolicy(p);
}

int TPS25751::setSourceCurrent(usbpd::milliamps ma) {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	cfg_.source_current = ma;
	int rv = write_tx_source_caps(ma);
	if (!rv)
		rv = write_port_control(ma);
	if (rv)
		return rv;
	const Info i = info();
	if (i.plugged && i.source && i.contract)
		return write_4CC("SSrC");
	return 0;
}

// PP_EXT under SRDY control only when PP3 = "sink waiting for SRDY".
// While that config is deferred (dead battery) or not requested, TPS drives
// PP_EXT itself and SRDY/SRYR would just be rejected: nothing to do.
int TPS25751::enableSink(bool on) {
	if (!cfg_.sink_wait_srdy || port_cfg_deferred_)
		return 0;
	const int rv = write_4CC(on ? "SRDY" : "SRYR");
	if (rv)
		ESP_LOGW(TAG, "%s %d", on ? "SRDY" : "SRYR", rv);
	return rv;
}

int TPS25751::requestSourceCaps() {
	return write_4CC("GSrC");
}

int TPS25751::clearDeadBattery() {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	// TRM: clears the flag, does not disable PP_EXT
	const int rv = write_4CC("DBfg");
	if (rv && rv != -3) { // 3 = rejected: not in dead battery anymore
		ESP_LOGW(TAG, "DBfg %d", rv);
		return rv;
	}
	std::lock_guard<MutexFr> g(info_lock_);
	info_.dead_battery = false;
	return 0;
}

int TPS25751::applyDeferredConfig() {
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	if (!port_cfg_deferred_)
		return 0;
	ESP_LOGW(TAG, "applying deferred port config (port will reconnect)");
	const int rv = apply_port_config();
	if (!rv)
		port_cfg_deferred_ = false;
	return rv;
}


// ===========================================================================
//  readers
// ===========================================================================

bool TPS25751::read_caps(int regadr, usbpd::source_capabilities& out, int extraOffset) {
	std::vector<uint8_t> data;
	int rv = readreg(regadr, data);
	if (rv) {
		ESP_LOGE(TAG, "not read %d", rv);
		return false;
	}
	const auto ptr = data.data();
	const uint8_t len = ptr[0];
	out.clear();
	if (len < 2)
		return false;

	const uint8_t n = ptr[1] & 0x07;
	if ((1u + 1u + extraOffset + 4u * n) > len)
		return false;

	for (uint8_t i = 0; i < n; ++i)
		out.add(usbpd::pdo{ le32(&ptr[2 + extraOffset + 4 * i]) });
	return true;
}

bool TPS25751::read_rx_source_caps(usbpd::source_capabilities& out) {
	return read_caps(REG_RX_SOURCE_CAPS, out);
}

bool TPS25751::read_rx_sink_caps(usbpd::source_capabilities& out) {
	return read_caps(REG_RX_SINK_CAPS, out);
}

bool TPS25751::read_tx_source_caps(usbpd::source_capabilities& out) {
	return read_caps(REG_TX_SOURCE_CAPS, out, 2);
}

bool TPS25751::read_tx_sink_caps(usbpd::source_capabilities& out) {
	return read_caps(REG_TX_SINK_CAPS, out);
}

bool TPS25751::read_active_pdo(usbpd::pdo& pdo) {
	uint8_t b[7];
	if (readreg(REG_ACTIVE_PDO, b, sizeof(b)))
		return false;
	pdo = usbpd::pdo(le32(b + 1));
	return true;
}


// ===========================================================================
//  low level
// ===========================================================================

int TPS25751::writereg(int addr, const uint8_t* data, size_t size) noexcept {
	const regpair *pair = find_reg(addr);
	if (!pair) {
		ESP_LOGE(TAG, "unkown reg 0x%2X", addr);
		return -EINVAL;
	}
	if (size > pair->len) {
		ESP_LOGE(TAG, "reg 0x%2X len %u but %zu given", addr, pair->len, size);
		return -EINVAL;
	}

	ESP_LOGV(TAG, "Write: [%2X] %zu:", addr, size);
	ESP_LOG_BUFFER_HEXDUMP(TAG, data, size, ESP_LOG_VERBOSE);

	uint8_t reg = addr;
	uint8_t count = size;
	i2c_master_transmit_multi_buffer_info_t mul[] = {
		{ .write_buffer = &reg, .buffer_size = 1 },
		{ .write_buffer = &count, .buffer_size = 1 },
		{ .write_buffer = const_cast<uint8_t*>(data), .buffer_size = size },
	};
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	return i2c_master_multi_buffer_transmit(dev_, mul, ARRAY_SIZE(mul), DEFAULT_I2C_TOUT_MS);
}

// data[0] is the length byte reported by the controller
int TPS25751::readreg(int addr, uint8_t* data, size_t size) noexcept {
	uint8_t reg = addr;
	std::lock_guard<MutexRecursiveFr> guard(lock_);
	return i2c_master_transmit_receive(dev_, &reg, 1, data, size, DEFAULT_I2C_TOUT_MS);
}

int TPS25751::writereg(int addr, const std::vector<uint8_t>& data) noexcept {
	return writereg(addr, data.data(), data.size());
}

int TPS25751::readreg(int addr, std::vector<uint8_t>& data) noexcept {
	const regpair *pair = find_reg(addr);
	if (!pair) {
		ESP_LOGE(TAG, "unkown reg 0x%2X", addr);
		return -EINVAL;
	}
	data.assign(pair->len + 1, 0);
	const int rv = readreg(addr, data.data(), data.size());
	if (!rv && data[0] > pair->len)
		data[0] = pair->len; // never trust length beyond our buffer
	return rv;
}

int TPS25751::write_4CC(const char* cc4, const void* tx, size_t tx_len, std::vector<uint8_t>& data, uint32_t tout_ms) noexcept {
	data.assign(64, 0);
	return write_4CC(cc4, tx, tx_len, data.data(), data.size(), tout_ms);
}

// CMD1 is polled: it reads 0 when the task is done, "!CMD" when unknown.
// rx (if given) gets raw DATA1 incl. length byte; otherwise TaskResult is returned as -code.
int TPS25751::write_4CC(const char* cc4, const void* tx, size_t tx_len, void* rx, size_t rx_len, uint32_t tout_ms) noexcept {

	std::lock_guard<MutexRecursiveFr> guard(lock_);

	int rv = 0;
	if (tx && tx_len) {
		rv = writereg(REG_DATA1, (const uint8_t*)tx, tx_len);
		if (rv) {
			ESP_LOGE(TAG, "4CC '%.4s' data write %d", cc4, rv);
			return rv;
		}
	}

	rv = writereg(REG_CMD1, (const uint8_t*)cc4, 4);
	if (rv) {
		ESP_LOGE(TAG, "4CC '%.4s' write %d", cc4, rv);
		return rv;
	}

	const int64_t deadline = esp_timer_get_time() + int64_t(tout_ms) * 1000;
	for (;;) {
		uint8_t cmd[5] = {};
		// controller may NAK while busy (patch, reset): keep polling until deadline
		if (!readreg(REG_CMD1, cmd, sizeof(cmd))) {
			if (!memcmp(cmd + 1, "!CMD", 4)) {
				ESP_LOGE(TAG, "4CC '%.4s' unknown", cc4);
				return -ENOTSUP;
			}
			if (!cmd[1] && !cmd[2] && !cmd[3] && !cmd[4])
				break;
		}
		if (esp_timer_get_time() > deadline) {
			ESP_LOGE(TAG, "4CC '%.4s' timeout", cc4);
			return -ETIMEDOUT;
		}
		vTaskDelay(1);
	}

	uint8_t ack[2] = {};
	const bool raw = rx && rx_len;
	if (!raw) {
		rx = ack;
		rx_len = sizeof(ack);
	}
	if ((rv = readreg(REG_DATA1, (uint8_t*)rx, rx_len))) {
		ESP_LOGE(TAG, "4CC '%.4s' read %d", cc4, rv);
		return rv;
	}
	if (raw)
		return 0;

	const int code = ack[1] & 0x0F; // TaskResult: 0 ok, 1 abort/timeout, 3 rejected, ...
	if (code)
		ESP_LOGW(TAG, "4CC '%.4s' result %d", cc4, code);
	return -code;
}

int TPS25751::loadPatch(int addr, const uint8_t *data, size_t size) {

	const i2c_device_config_t i2_conf = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = uint16_t(addr),
		.scl_speed_hz = 400 * 1000,
		.scl_wait_us = 0,
		.flags = {
			.disable_ack_check = 0,
		}
	};

	i2c_master_dev_handle_t write_dev;
	if (i2c_master_bus_add_device(bus_, &i2_conf, &write_dev)) {
		ESP_LOGE(TAG, "can't add dev");
		return -1;
	}

	size_t written = 0;
	int rv = 0;
	while (written < size) {
		size_t towrite = size - written;
		if (towrite > 4095)
			towrite = 4095;
		rv = i2c_master_transmit(write_dev, data + written, towrite, 100);
		if (rv) {
			ESP_LOGE(TAG, "%zu/%zu err %d", written, size, rv);
			break;
		}
		written += towrite;
		vTaskDelay(pdMS_TO_TICKS(1));
	}

	ESP_ERROR_CHECK(i2c_master_bus_rm_device(write_dev));
	return rv;
}
