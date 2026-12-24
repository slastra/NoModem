/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The MIB of a weak cell: one frame at a time as before (flat), with the pairs weighted by their channel, and from the
 * sum over 8 tries. The tower's PBCH, a two-path channel, noise, the real decoder; and noise alone. Run by mib_sum.sh. */
#include "rx_host.h"
#include "esp_sdr/esp_sdr_rx.h"

extern bool g_mib_flat;
#define START 312

static void take(void) { rx_w0 = START * 25.0 / 24.0; capture(RX_WORDS); rx_w0 = 2760.0; esp_sdr_dl_set_cfo(0.0f); }

int main(int argc, char **argv)
{
	const int trials = argc > 1 ? atoi(argv[1]) : 40, only = argc > 2 ? atoi(argv[2]) : 99;
	static uint8_t nib[ENB_SF_OUT];
	static float gf[2 * ENB_FFT];
	static int16_t clean[2 * ENB_SF_OUT];
	struct enb_pbch_live lv;
	struct esp_sdr_mib m;
	int16_t lut[16];
	float base;
	int wrong = 0;
	if (rx_init() != 0) return 2;
	struct enb_beacon c = enb_beacon_ctx(&cell, 0, NULL, gf);
	c.sfn = -1;
	enb_build_window_cb(&cell, 0, 0, ENB_SF_OUT, enb_beacon_provider, &c, 0.0f, &base, NULL);
	store(0, enb_beacon_provider, &c, 7.0f / base, nib);
	const float gain = 0.5f * (float)cell.peak / base;
	const struct enb_mib mib = {.nprb = 50, .phich_ext = ENB_PHICH_EXT, .phich_res = ENB_PHICH_RES, .ports = 2};
	store_lut(gain * base, lut);
	if (enb_pbch_live_init(&lv, NULL, &mib, ENB_PCI, gain) != 0) return 3;
	unsigned rnd = argc > 3 ? (unsigned)atoi(argv[3]) : 5;
	printf("  SNR | one frame, flat  weighted | 8 frames, flat  weighted | the sum (quality) wrong\n");
	for (int s = -6; s >= -21; s -= 3) {
		if (only != 99 && s != only) continue;
		int one[2] = {0}, any[2] = {0}, sum = 0, bad = 0;
		float qmin = 1, qone = 1;
		for (int t = 0; t < trials; t++) {
			bool hit[2] = {false, false};
			int frame = 0, sfn = 0;
			const int first = (int)((rnd = rnd * 1103515245U + 12345U) >> 8) % 1024;
			esp_sdr_mib_sum_reset();
			for (int k = 0; k < 8; k++) {
				frame += k ? 2 + (int)((rnd = rnd * 1103515245U + 12345U) >> 16) % 2 : 0;
				sfn = (first + frame) % 1024;
				enb_pbch_live_set_sfn(&lv, sfn);
				enb_pbch_live_mix_i16(&lv, 0, ENB_SF_OUT, nib, lut, 511, clean);
				/* A second path 0.5 to 1.3 us later (40 MS/s), nearly as strong, sign by the frame. */
				const int late = 20 + (int)((rnd = rnd * 1103515245U + 12345U) >> 16) % 33;
				const float g2 = ((rnd >> 20) & 1) ? 0.8f : -0.8f;
				for (int i = 0; i < 2 * ENB_SF_OUT; i++)
					iq[i] = (int16_t)(0.7f * (clean[i] + (i >= 2 * late ? g2 * clean[i - 2 * late] : 0)));
				seed = (rnd = rnd * 1103515245U + 12345U) | 1U;
				snr_db = s;
				take();
				for (int w = 0; w < 2; w++) {
					g_mib_flat = w == 0;
					if (w) esp_sdr_mib_sum_next(frame);
					const bool ok = esp_sdr_mib_decode(words, RX_WORDS, START, &m) == 1;
					const bool good = ok && m.sfn == sfn && m.nprb == 50 && m.ports == 2;
					wrong += ok && !good;
					one[w] += good;
					if (good && w) qone = fminf(qone, m.quality);
					hit[w] |= good;
				}
			}
			for (int w = 0; w < 2; w++) any[w] += hit[w];
			float quality = 0;
			const int ok = esp_sdr_mib_sum_decode(&m, &quality);
			/* The sum only holds failed tries: with none failed there is nothing to do; its last frame may be earlier. */
			const bool good = ok && m.nprb == 50 && m.ports == 2 && (hit[1] || m.sfn == sfn);
			sum += good || hit[1];
			bad += ok && !good;
			if (good) qmin = fminf(qmin, quality);
		}
		printf("%+4d  | %14d%% %8d%% | %13d%% %8d%% | %6d%%  (least %.2f)  %d of %d | one frame least %.2f\n", s, 100 * one[0] / (8 * trials), 100 * one[1] / (8 * trials),
		       100 * any[0] / trials, 100 * any[1] / trials, 100 * sum / trials, qmin, bad, trials, qone);
	}
	if (only == 99 || only == 1) {
		int fake1 = 0, fake = 0;
		float top = 0, luck = 0;
		for (int t = 0; t < 5 * trials; t++) {
			esp_sdr_mib_sum_reset();
			for (int k = 0; k < 8; k++) {
				for (int i = 0; i < 2 * ENB_SF_OUT; i++) iq[i] = (int16_t)((int)((rnd = rnd * 1103515245U + 12345U) >> 16) % 201 - 100);
				seed = rnd | 1U;
				snr_db = 0;
				take();
				g_mib_flat = false;
				esp_sdr_mib_sum_next(2 * k);
				/* Several starts in one capture: more chances for the CRC to match by luck. */
				for (int at = START; at < START + 4000; at += 40)
					if (esp_sdr_mib_decode(words, RX_WORDS, at, &m) == 1) fake1++, luck = fmaxf(luck, m.quality);
			}
			float quality = 0;
			if (esp_sdr_mib_sum_decode(&m, &quality) == 1) fake++, top = fmaxf(top, quality);
		}
		printf("noise: of %d cells, %d MIBs from single frames (100 starts each; highest quality %.2f), %d from the sum (highest quality %.2f)\n", 5 * trials, fake1, luck, fake, top);
	}
	printf("single-frame MIBs that were wrong: %d\n", wrong);
	return 0;
}
