/*
 * UIrgb.cpp
 */

#include "soc/soc_caps.h"

#if SOC_LCD_RGB_SUPPORTED

#include "UIrgb.hpp"

#include "freertos/task.h"
#include "esp_attr.h"

#include "esp_log.h"
static const char *TAG = "UIrgb";

#define SWAP_TOUT_MS 100 // a few frames

RgbUI::RgbUI(const Config &cfg) noexcept :
		BaseUI(cfg.timing.h_res, cfg.timing.v_res), cfg_(cfg), swapped_(xSemaphoreCreateBinaryStatic(&swapped_mem_)) {
}

RgbUI::~RgbUI() noexcept {
	// stops the interrupt which uses the semaphore, BaseUI dtor runs too late for that
	if (panel_) {
		esp_lcd_panel_del(panel_);
		panel_ = nullptr;
	}
}

int RgbUI::new_panel() noexcept {
	esp_lcd_rgb_panel_config_t c = {};
	c.clk_src = LCD_CLK_SRC_DEFAULT;
	c.timings = cfg_.timing;
	c.data_width = 16;
	c.in_color_format = LCD_COLOR_FMT_RGB565;
	c.num_fbs = 2;
	c.bounce_buffer_size_px = size_t(hres_) * cfg_.bounce_lines;
	c.hsync_gpio_num = gpio_num_t(cfg_.gpio_hsync);
	c.vsync_gpio_num = gpio_num_t(cfg_.gpio_vsync);
	c.de_gpio_num = gpio_num_t(cfg_.gpio_de);
	c.pclk_gpio_num = gpio_num_t(cfg_.gpio_pclk);
	c.disp_gpio_num = GPIO_NUM_NC;
	for (int i = 0; i < 16; ++i)
		c.data_gpio_nums[i] = gpio_num_t(cfg_.gpio_data[i]);
	c.flags.fb_in_psram = 1;

	int rv = esp_lcd_new_rgb_panel(&c, &panel_);
	if (rv)
		return rv;
	esp_lcd_rgb_panel_event_callbacks_t cbs = {};
	cbs.on_frame_buf_complete = on_swapped;
	return esp_lcd_rgb_panel_register_event_callbacks(panel_, &cbs, this);
}

int RgbUI::create_panel() noexcept {
	// an interrupt stays on the core where it was allocated
	struct Job {
		RgbUI *ui;
		TaskHandle_t caller;
		int rv;
	} job = { this, xTaskGetCurrentTaskHandle(), ESP_ERR_NO_MEM };
	const auto fn = [](void *arg) {
		Job *j = static_cast<Job*>(arg);
		j->rv = j->ui->new_panel();
		xTaskNotifyGive(j->caller);
		vTaskDelete(nullptr);
	};
	if (xTaskCreatePinnedToCore(fn, "rgb_init", 4096, &job, uxTaskPriorityGet(nullptr), nullptr, cfg_.core) != pdPASS)
		return ESP_ERR_NO_MEM;
	ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	if (job.rv) {
		ESP_LOGE(TAG, "rgb panel %d", job.rv);
		return job.rv;
	}

	void *fb0 = nullptr, *fb1 = nullptr; // owned by the panel
	const int rv = esp_lcd_rgb_panel_get_frame_buffer(panel_, 2, &fb0, &fb1);
	if (rv)
		return rv;
	// the first one is on the screen, so LVGL has to start with the other
	lock();
	lv_display_set_buffers(display_, fb1, fb0, uint32_t(hres_) * vres_ * sizeof(uint16_t), LV_DISPLAY_RENDER_MODE_DIRECT);
	unlock();
	return 0;
}

int RgbUI::initialzie_lvgl() noexcept {
	display_ = lv_display_create(hres_, vres_);
	if (!display_)
		return ESP_ERR_NO_MEM;
	lv_display_set_user_data(display_, this);
	lv_display_set_color_format(display_, LV_COLOR_FORMAT_RGB565);
	lv_display_set_flush_cb(display_, on_flush_cb);
	return 0; // buffers: see create_panel()
}

// the last frame buffer passed to draw_bitmap() is on the screen now, the other one is free
IRAM_ATTR bool RgbUI::on_swapped(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *user_ctx) noexcept {
	BaseType_t woken = pdFALSE;
	xSemaphoreGiveFromISR(static_cast<RgbUI*>(user_ctx)->swapped_, &woken);
	return woken;
}

void RgbUI::on_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) noexcept {
	RgbUI *ui = static_cast<RgbUI*>(lv_display_get_user_data(disp));

	if (lv_display_flush_is_last(disp)) {
		// px_map is one of the frame buffers: nothing is copied, it is shown from the next frame
		const int rv = esp_lcd_panel_draw_bitmap(ui->panel_, 0, 0, ui->hres_, ui->vres_, px_map);
		if (rv) {
			ui->need_init_ = true;
		} else {
			// it is given every frame, forget those before the swap
			xSemaphoreTake(ui->swapped_, 0);
			if (!xSemaphoreTake(ui->swapped_, pdMS_TO_TICKS(SWAP_TOUT_MS)))
				ESP_LOGW(TAG, "no frames");
		}
	}
	lv_display_flush_ready(disp);
}

#endif
