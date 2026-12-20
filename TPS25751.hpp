/*
 * TPS25751.hpp
 *
 *  Created on: 1 Aug 2026
 *      Author: pavloha
 *
 * TPS25751 USB-PD controller driver.
 *
 * Two ways to use it:
 *
 *  1) Standalone (passive). Caller owns the thread and the IRQ line:
 *         TPS25751 pd(bus, 0x21);
 *         pd.initialize(cfg);
 *         ... on IRQ / periodically:  uint32_t ev = pd.service();
 *
 *  2) Self-service thread. The driver owns the IRQ GPIO, loads the patch,
 *     applies config, acks interrupts and reports semantic events:
 *         TPS25751 pd(bus, 0x21, GPIO_NUM_10);
 *         pd.startService(cfg, [](uint32_t ev) { ... });   // listener runs in TPS thread
 *
 * In both modes the rest of the API ("what's up?", "give me 15 V 3 A")
 * is thread-safe and can be called from any task.
 *
 * Register layouts: TPS25751 TRM, SLVUCR8.
 */

#pragma once


#include "MutexFreeRtos.hpp"
#include "Runnable.hpp"

#include "usb_pd.hpp"

#include "driver/i2c_master.h"
#include "driver/gpio.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <vector>


typedef struct QueueDefinition* QueueHandle_t;
typedef QueueHandle_t SemaphoreHandle_t;

class TPS25751 : public Runnable {
public:
	enum class Mode : uint8_t {
		PTCH,
		BOOT,
		APP,
		Unknown,
	};

	// Semantic events. Returned by service() and passed to the listener (bit mask).
	enum Event : uint32_t {
		EvReady          = 1u << 0,  // controller (re)initialized: patch + config applied. Re-read info()
		EvAttach         = 1u << 1,  // plug inserted
		EvDetach         = 1u << 2,  // plug removed
		EvSourceCaps     = 1u << 3,  // partner Source_Capabilities received (we are sink)
		EvContractSink   = 1u << 4,  // new explicit contract, we consume
		EvContractSource = 1u << 5,  // new explicit contract, we provide
		EvRoleSwap       = 1u << 6,  // PR/DR swap completed
		EvHardReset      = 1u << 7,
		EvPowerPath      = 1u << 8,  // power path switch changed
		EvStatus         = 1u << 9,  // status / power status / PD status updated
		EvFault          = 1u << 10, // overcurrent, VBUS power event, unable to source
		EvLost           = 1u << 11, // controller left APP mode (reset / brownout). Thread mode re-inits by itself
	};

	struct Info {
		Mode mode = Mode::Unknown;
		bool plugged = false;
		bool source = false;          // power role: true - we provide power
		bool dfp = false;             // data role
		bool dead_battery = false;    // booted from VBUS (dead battery flag)
		bool legacy = false;          // partner has no PD (Type-C current only)
		uint8_t vbus_status = 0;      // STATUS.VbusStatus: 0 vSafe0V, 1 vSafe5V, 2 expected, 3 other
		usbpd::milliamps typec_current{}; // advertised Type-C current (no PD)
		bool contract = false;        // explicit PD contract
		usbpd::pdo active_pdo;        // contract PDO
		usbpd::millivolts voltage{};  // contract voltage
		usbpd::milliamps current{};   // contract operating current
		bool sink_switch = false;     // PP_EXT closed as sink
		bool source_switch = false;   // PP5V closed as source
		bool partner_unconstrained = false; // partner source says "external power" (wall charger)
		usbpd::source_capabilities partner_src; // received source caps (empty if none)

		// ADC_RESULTS (0x6A), refreshed on every service() call. TRM: debug use only,
		// may not update in unconnected sleep. 8-bit fields
		uint32_t adc_vbus_mv = 0;    // connector side VBUS, 98 mV/LSB
		uint32_t adc_i_mean_ma = 0;  // mean current through power path (PP5V with current monitor), 16.5 mA/LSB, cleared on attach
		uint32_t adc_i_peak_ma = 0;  // peak current, same
		uint32_t adc_ldo3v3_mv = 0;  // 14 mV/LSB
		uint32_t adc_dp_mv = 0;      // GPIO4 = USB D+, 14 mV/LSB
		uint32_t adc_dm_mv = 0;      // GPIO5 = USB D-, 14 mV/LSB
	};

	struct SinkPolicy {
		usbpd::millivolts min_voltage{5000};
		usbpd::millivolts max_voltage{20000};
		usbpd::milliamps max_current{3000};
		usbpd::milliwatts min_power{2500};
		bool prefer_low_voltage = false;  // false: highest voltage that fits
	};

	struct Config {
		SinkPolicy sink;
		usbpd::milliamps source_current{1500};  // vSafe5V from PP5V, also Type-C Rp advertisement
		bool try_src = true;                     // DRP + Try.SRC: phones end up as sink
		bool sink_wait_srdy = true;              // PP_EXT closes only on enableSink(true)
		bool cold_start = true;                  // first initialize(): GAID + patch, same flow on every ESP boot
	};

	using Listener = std::function<void(uint32_t events)>;

	TPS25751(i2c_master_bus_handle_t bus, uint8_t addr, gpio_num_t gpio_irq = GPIO_NUM_NC) noexcept;
	virtual ~TPS25751() noexcept;

	// ---- standalone API --------------------------------------------------
	// Load patch if needed, apply config, set IRQ mask. 0 on success.
	int initialize(const Config& cfg);
	// Ack all pending interrupts, refresh info, return Event mask. Call on IRQ (or poll).
	uint32_t service();

	// ---- self-service thread ---------------------------------------------
	// Thread owns the IRQ gpio. Listener is called from the TPS thread,
	// keep it short (post to a queue).
	[[nodiscard]] bool startService(const Config& cfg, Listener listener, int prio = 5, size_t stack = 4096);

	// ---- "what's up?" ----------------------------------------------------
	Info info() const;  // cached snapshot, cheap
	Mode mode();

	// ---- "give me 15 V 3 A" ----------------------------------------------
	int requestSink(usbpd::millivolts max_voltage, usbpd::milliamps max_current);
	int setSinkPolicy(const SinkPolicy& p);
	int setSourceCurrent(usbpd::milliamps ma);
	int enableSink(bool on);       // SRDY / SRYR (needs sink_wait_srdy)
	// PP5V current monitor (PORT_CONTROL bit 20) -> adc_i_mean_ma / adc_i_peak_ma.
	// Measures PP5V only (our 5 V out); keeps TPS out of sleep while on. Off by default
	int setCurrentMonitor(bool on);
	int requestSourceCaps();       // GSrC, result arrives as EvSourceCaps
	int clearDeadBattery();        // DBfg only: PP_EXT stays on, no reconnect
	int applyDeferredConfig();     // GLOBAL/PORT_CONFIG held back in dead battery. Port WILL reconnect
	bool configDeferred() const { return port_cfg_deferred_; }

	// raw readers
	bool read_rx_source_caps(usbpd::source_capabilities& out);
	bool read_rx_sink_caps(usbpd::source_capabilities& out);
	bool read_tx_source_caps(usbpd::source_capabilities& out);
	bool read_tx_sink_caps(usbpd::source_capabilities& out);
	bool read_active_pdo(usbpd::pdo& pdo);
	bool is_plugged() { return info().plugged; }

	// log partner source caps, our sink caps, autoneg policy and the active PDO/RDO.
	// Called automatically on a new sink contract
	void dumpContract();

protected:
	virtual void run() noexcept;

private:
	const i2c_master_bus_handle_t bus_;
	const uint8_t addr_;
	const gpio_num_t gpio_irq_;
	i2c_master_dev_handle_t dev_;
	SemaphoreHandle_t irq_sem_;
	mutable MutexRecursiveFr lock_;   // device access
	mutable MutexFr info_lock_;       // info_ snapshot
	Info info_;
	Config cfg_;
	Listener listener_;
	std::atomic<bool> ready_;
	bool first_report_;
	bool port_cfg_deferred_;
	bool cold_start_done_;
	int64_t adc_log_us_;
	bool cur_mon_;

	void read_adc();

	bool dead_battery_flag();
	int cold_reset();

	static void onGpioCb(void* arg) noexcept;
	void irq_attach();
	void irq_detach();

	int load_patch();
	int apply_config(bool disruptive);
	int apply_port_config();
	int write_autoneg(const SinkPolicy& p);
	int fit_autoneg(const Info& n);  // narrow autoneg to the partner PDO we want, then ANeg
	int write_tx_sink_caps(const SinkPolicy& p);
	int write_tx_source_caps(usbpd::milliamps ma);
	int write_port_control(usbpd::milliamps ma);
	uint32_t refresh(uint32_t ev);

	bool read_caps(int regadr, usbpd::source_capabilities& out, int extraOffset = 0);

	int readreg(int addr, uint8_t* data, size_t size) noexcept;
	int writereg(int addr, const uint8_t* data, size_t size) noexcept;

	int readreg(int addr, std::vector<uint8_t>& data) noexcept;
	int writereg(int addr, const std::vector<uint8_t>& data) noexcept;

	int write_4CC(const char* cc4, const void* tx = nullptr, size_t tx_len = 0,
			void* rx = nullptr, size_t rx_len = 0, uint32_t tout_ms = 1000) noexcept;
	int write_4CC(const char* cc4, const void* tx, size_t tx_len, std::vector<uint8_t>& data, uint32_t tout_ms = 1000) noexcept;

	static Mode decodeMode(const uint8_t *data) noexcept;

	int loadPatch(int addr, const uint8_t *data, size_t size);
};
