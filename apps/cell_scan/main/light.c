/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The RGB LED through one RMT channel: 24 symbols fit its memory, so sending needs no refill interrupt. It is only
 * written between captures. The clock is the crystal: the radio may change the others. */
#include <math.h>

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "sdkconfig.h"

#include "light.h"

#if CONFIG_CELL_SCAN_LIGHT_GPIO >= 0
static rmt_channel_handle_t channel;
static rmt_encoder_handle_t encoder;

void light_init(void)
{
	const rmt_tx_channel_config_t tx = {.gpio_num = CONFIG_CELL_SCAN_LIGHT_GPIO, .clk_src = RMT_CLK_SRC_XTAL,
					    .resolution_hz = 10000000, .mem_block_symbols = 48, .trans_queue_depth = 1};
	const rmt_bytes_encoder_config_t bits = {
		.bit0 = {.level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9},
		.bit1 = {.level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3},
		.flags.msb_first = 1,
	};
	if (rmt_new_tx_channel(&tx, &channel) != ESP_OK) channel = NULL;
	else if (rmt_new_bytes_encoder(&bits, &encoder) != ESP_OK || rmt_enable(channel) != ESP_OK) channel = NULL;
	light_lost();
}

static void put(int r, int g, int b)
{
	static uint8_t grb[3]; /* read while it is sent */
	const rmt_transmit_config_t once = {.loop_count = 0};
	if (!channel) return;
	grb[0] = (uint8_t)g, grb[1] = (uint8_t)r, grb[2] = (uint8_t)b;
	if (rmt_transmit(channel, encoder, grb, sizeof(grb), &once) == ESP_OK) (void)rmt_tx_wait_all_done(channel, 5);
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
