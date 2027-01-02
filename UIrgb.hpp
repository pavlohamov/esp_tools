/*
 * UIrgb.hpp
 *
 *  Parallel RGB panel UI on top of BaseUI / LVGL.
 *
 *  The panel has no memory: two frame buffers are in PSRAM, LVGL draws straight into the
 *  hidden one and they are swapped between frames, so there is no tearing. The LCD
 *  peripheral is fed through small bounce buffers in the internal RAM.
 *
 *  Needs CONFIG_SPIRAM_XIP_FROM_PSRAM, otherwise the picture jumps on every flash write.
 */

#pragma once

#include "UI.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_lcd_panel_rgb.h"

class RgbUI: public BaseUI {
public:
	struct Config {
		esp_lcd_rgb_timing_t timing = {};
		int gpio_hsync = -1;
		int gpio_vsync = -1;
		int gpio_de = -1;
		int gpio_pclk = -1;
		int gpio_data[16] = {};        // RGB565 from the lowest bit: B3..B7, G2..G7, R3..R7
		uint16_t bounce_lines = 10;    // height of each of 2 bounce buffers, vres / bounce_lines must be whole and even
		int core = 1;                  // for the interrupt: it copies all the pixels, keep it away from the radio
	};

	explicit RgbUI(const Config &cfg) noexcept;
	virtual ~RgbUI() noexcept;

protected:
	virtual int create_io() noexcept override { return 0; }
	virtual int create_panel() noexcept override;
	virtual int configure_panel() noexcept override { return 0; }
	virtual int initialzie_lvgl() noexcept override;
	virtual void draw() noexcept override {}

	const Config cfg_;

private:
	StaticSemaphore_t swapped_mem_;
	SemaphoreHandle_t swapped_;

	int new_panel() noexcept;
	static bool on_swapped(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *user_ctx) noexcept;
	static void on_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) noexcept;
};
