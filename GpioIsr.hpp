/*
 * GpioIsr.hpp
 *
 * Single place that installs the GPIO ISR service.
 * gpio_install_isr_service() logs an error when called twice, and
 * gpio_isr_handler_add() logs one when the service isn't there yet.
 * Everybody calls gpio_isr_service_ensure() instead; the IDF call happens once
 * (thread-safe static init).
 */

#pragma once

#include "driver/gpio.h"

inline esp_err_t gpio_isr_service_ensure() noexcept {
	static const esp_err_t rv = gpio_install_isr_service(0);
	return rv == ESP_ERR_INVALID_STATE ? ESP_OK : rv; // installed by someone outside this helper
}
