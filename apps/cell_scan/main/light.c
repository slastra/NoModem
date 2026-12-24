/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The RGB LED, timed by the CPU's cycle counter: 24 bits, 30 us with interrupts off, and only between captures.
 * IDF's RMT driver would do it without that, but it takes internal RAM that the scan buffers need. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "hal/gpio_ll.h"
#include "sdkconfig.h"

#include "light.h"

#if CONFIG_CELL_SCAN_LIGHT_GPIO >= 0
static bool ready;

void light_init(void)
{
	ready = gpio_reset_pin(CONFIG_CELL_SCAN_LIGHT_GPIO) == ESP_OK &&
		gpio_set_direction(CONFIG_CELL_SCAN_LIGHT_GPIO, GPIO_MODE_OUTPUT) == ESP_OK &&
		gpio_set_level(CONFIG_CELL_SCAN_LIGHT_GPIO, 0) == ESP_OK;
	esp_rom_delay_us(300); /* the LED takes a long low as its reset */
	light_lost();
}

/* In IRAM: a flash cache miss would stretch a bit. */
static void IRAM_ATTR send(uint32_t grb, uint32_t us)
{
	static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
	const uint32_t shorter = us * 3 / 10, longer = us * 9 / 10, bit = us * 12 / 10;
	portENTER_CRITICAL(&lock);
	for (int i = 23; i >= 0; i--) {
		const uint32_t high = grb >> i & 1 ? longer : shorter, t = esp_cpu_get_cycle_count();
		gpio_ll_set_level(&GPIO, CONFIG_CELL_SCAN_LIGHT_GPIO, 1);
		while (esp_cpu_get_cycle_count() - t < high) {
		}
		gpio_ll_set_level(&GPIO, CONFIG_CELL_SCAN_LIGHT_GPIO, 0);
		while (esp_cpu_get_cycle_count() - t < bit) {
		}
	}
	portEXIT_CRITICAL(&lock);
}

static void put(int r, int g, int b)
{
	if (ready) send((uint32_t)g << 16 | (uint32_t)r << 8 | (uint32_t)b, esp_rom_get_cpu_ticks_per_us());
}
#else
void light_init(void) {}
static void put(int r, int g, int b) { (void)r, (void)g, (void)b; }
#endif

void light_scanning(int cells)
{
	static const uint8_t pulse[8] = {2, 4, 8, 14, 20, 14, 8, 4};
	static unsigned step;
	const int v = pulse[step++ % 8];
	put(0, cells ? v / 2 : 0, v);
}

void light_found(void) { put(40, 40, 40); }

void light_done(int cells) { cells ? put(0, 12, 0) : put(14, 5, 0); }

void light_snr(float snr_db)
{
	const float x = fmaxf(0.0f, fminf(1.0f, (snr_db + 2.0f) / 12.0f)); /* -2 dB: red; 10 dB: green */
	put((int)(30.0f * fminf(1.0f, 2.0f - 2.0f * x)), (int)(30.0f * fminf(1.0f, 2.0f * x)), 0);
}

void light_lost(void) { put(0, 0, 0); }
