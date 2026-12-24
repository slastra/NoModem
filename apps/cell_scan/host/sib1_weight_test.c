/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* SIB1 of a weak 10 MHz cell over a two-path channel: soft bits all alike (as before) or weighted by the channel,
 * from one copy and added up over 6. Run by mib_sum.sh. */
#include "rx_host.h"

extern bool g_mib_flat;
#define START 312

int main(int argc, char **argv)
{
	const int trials = argc > 1 ? atoi(argv[1]) : 40, snr = argc > 2 ? atoi(argv[2]) : 0;
	static int16_t clean[2 * ENB_SF_OUT];
	uint8_t msg[128], want[128];
	unsigned rnd = 77;
	if (rx_init() != 0 || build_sf(5, 1, 0, NULL) != 0) return 2;
	memcpy(clean, iq, sizeof(clean));
	rx_w0 = START * 25.0 / 24.0;
	capture(RX_WORDS);
	const int len = esp_sdr_si_from_capture(words, RX_WORDS, START, 5, want, sizeof(want));
	if (len <= 0) return 3;
	int one[2] = {0}, sum[2] = {0}, wrong = 0;
	for (int t = 0; t < trials; t++)
		for (int w = 0; w < 2; w++) {
			unsigned r = rnd + (unsigned)t * 7919U;	/* the same channels and noise for both */
			bool done = false;
			g_mib_flat = w == 0;
			for (int pass = 0; pass < 2; pass++) {	/* alone, then added up */
				esp_sdr_si_combine(pass == 1);
				for (int k = 0; k < 6; k++) {
					if (pass == 1 && done) break;
					const int late = 20 + (int)((r = r * 1103515245U + 12345U) >> 16) % 33;
					const float g2 = ((r >> 20) & 1) ? 0.8f : -0.8f, fade = 0.25f + (float)((r >> 8) & 255U) / 340.0f;
					for (int i = 0; i < 2 * ENB_SF_OUT; i++)
						iq[i] = (int16_t)(0.7f * (clean[i] + (i >= 2 * late ? g2 * clean[i - 2 * late] : 0)));
					seed = (r = r * 1103515245U + 12345U) | 1U;
					snr_db = snr + 20.0 * log10(fade);
					capture(RX_WORDS);
					const int n = esp_sdr_si_from_capture(words, RX_WORDS, START, 5, msg, sizeof(msg));
					const bool ok = n == len && memcmp(msg, want, (size_t)len) == 0;
					wrong += n > 0 && !ok;
					if (pass == 0) one[w] += ok;
					else done |= ok;
				}
			}
			sum[w] += done;
		}
	printf("SIB1 %+3d dB | one copy: alike %3d%%, weighted %3d%% | 6 added up: alike %3d%%, weighted %3d%% | wrong %d\n", snr,
	       100 * one[0] / (6 * trials), 100 * one[1] / (6 * trials), 100 * sum[0] / trials, 100 * sum[1] / trials, wrong);
	return wrong != 0;
}
