/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell search on the PC: weak cells through the scan's one-burst rule and through the sum over bursts, and noise.
 *   cc -O2 -ffast-math -Wall -Wextra -I../main -o /tmp/search_test search_test.c ../main/pss.c ../main/sss.c ../main/synth.c -lm
 *   /tmp/search_test [trials] */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cell_search.h"

/* Fixed-point radix-2 1024-pt FFT matching lte_phy's fft1024_fwd_sc16 (esp-dsp sc16: Q15 twiddles, /2 per stage). */
void fft1024_fwd_sc16(int16_t *d)
{
	static int16_t tw[1024]; /* cos, -sin of 2 pi k / 1024, Q15 */
	if (!tw[0]) {
		for (int k = 0; k < 512; k++) {
			const double a = -2.0 * M_PI * (double)k / 1024.0;
			tw[2 * k] = (int16_t)llround(32767.0 * cos(a));
			tw[2 * k + 1] = (int16_t)llround(32767.0 * sin(a));
		}
	}
	for (int i = 1, j = 0; i < 1024; i++) {
		int b = 512;
		for (; j & b; b >>= 1) j ^= b;
		j ^= b;
		if (i < j) {
			const int16_t tr = d[2 * i], ti = d[2 * i + 1];
			d[2 * i] = d[2 * j], d[2 * i + 1] = d[2 * j + 1];
			d[2 * j] = tr, d[2 * j + 1] = ti;
		}
	}
	for (int len = 2; len <= 1024; len <<= 1) {
		const int half = len >> 1, stride = 1024 / len;
		for (int i = 0; i < 1024; i += len) {
			for (int k = 0; k < half; k++) {
				const int a = 2 * (i + k), b = 2 * (i + k + half);
				const int32_t wr = tw[2 * k * stride], wi = tw[2 * k * stride + 1];
				const int32_t br = d[b], bi = d[b + 1];
				const int32_t tr = (br * wr - bi * wi) >> 15;
				const int32_t ti = (br * wi + bi * wr) >> 15;
				const int32_t ur = d[a], ui = d[a + 1];
				d[a] = (int16_t)((ur + tr) >> 1);
				d[a + 1] = (int16_t)((ui + ti) >> 1);
				d[b] = (int16_t)((ur - tr) >> 1);
				d[b + 1] = (int16_t)((ui - ti) >> 1);
			}
		}
	}
}

enum { words = 16368, follow = 5600, sums = 16 };
static uint32_t w[words], seed = 11;
static float x0[2048], x1[2048];

static float rayleigh(void) { const float a = cs_gauss(&seed), b = cs_gauss(&seed); return sqrtf((a * a + b * b) / 2); }

int main(int argc, char **argv)
{
	static float p[CS_PSS_FLOATS], wk[CS_PSS_FLOATS];
	const int trials = argc > 1 ? atoi(argv[1]) : 40;
	static const int at_n[] = {4, 8, 16};
	pss_init(p, wk);
	printf("fading  SNR |  PSS>.30  now sure  now weak | sum of 4, 8, 16: right / best metric, second (means)\n");
	for (int fade = 0; fade < 2; fade++) {
		for (int snr = 3; snr >= -9; snr -= 3) {
			int pss = 0, sure = 0, weak = 0, right[3] = {0};
			float m[3] = {0}, s2[3] = {0};
			for (int t = 0; t < trials; t++) {
				const int pci = (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 504, sf = t % 2 ? 5 : 0;
				const float cfo = 600.0f * cs_gauss(&seed), noise = 150.0f / sqrtf(2.0f);
				const float amp = 150.0f * powf(10.0f, (float)snr / 20.0f);
				struct pss_hit h;
				struct cs_ident id;
				cs_synth_words(w, words, 6000, pci, sf, cfo, amp * (fade ? rayleigh() : 1), noise, &seed);
				const int n0 = cs_decimate(w, words, 0, x0), n1 = cs_decimate(w, words, 8, x1);
				pss_search(x0, n0, 3, &h);
				if (h.cand[pci % 3][0].metric >= CS_PSS_MIN) {
					pss++;
					const int r = cs_identify(x0, n0, x1, n1, h.cand[pci % 3], &id);
					if (r && id.pci == pci) r == 2 ? sure++ : weak++;
				}
				struct sss_sum sum = {0};
				for (int b = 0, k = 0; b < sums; b++) {
					cs_synth_words(w, follow, 2400, pci, (b & 1) ? 5 - sf : sf, cfo, amp * (fade ? rayleigh() : 1), noise, &seed);
					const int n = cs_decimate(w, follow, 0, x0);
					struct pss_cand c = {.nid2 = pci % 3, .pos = 150, .cfo_hz = 0};
					pss_refine(x0, n, &c);
					c.pos = 150;
					sss_sum_add(&sum, x0, n, &c, b);
					if (b + 1 == at_n[k]) {
						struct sss_hit q;
						sss_sum_best(&sum, &q);
						right[k] += 3 * q.nid1 + pci % 3 == pci && q.sf == sf;
						m[k] += q.metric, s2[k] += q.second;
						k++;
					}
				}
			}
			printf("%-6s %+4d | %6d%% %8d%% %8d%% |", fade ? "yes" : "no", snr, 100 * pss / trials, 100 * sure / trials, 100 * weak / trials);
			for (int k = 0; k < 3; k++) printf("  %3d%% %.3f %.3f", 100 * right[k] / trials, m[k] / trials, s2[k] / trials);
			printf("\n");
		}
	}
	printf("offset, rms error in Hz: one PSS, one PSS + SSS, 6 of them added up\n");
	for (int snr = 3; snr >= -9; snr -= 3) {
		double e[3] = {0};
		const int cases = trials < 40 ? 40 : trials;
		for (int t = 0; t < cases; t++) {
			const int pci = (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 504;
			const float cfo = 900.0f * cs_gauss(&seed), noise = 150.0f / sqrtf(2.0f);
			float one[2] = {0}, all[2] = {0};
			for (int b = 0; b < 6; b++) {
				cs_synth_words(w, follow, 2400 + (int)(seed >> 28), pci, (b & 1) ? 5 : 0, cfo, 150.0f * powf(10.0f, (float)snr / 20.0f), noise, &seed);
				const int n = cs_decimate(w, follow, 0, x0);
				struct pss_cand c = {.nid2 = pci % 3, .pos = 150};
				pss_refine(x0, n, &c);
				if (b == 0) {
					sss_offset_add(x0, n, &c, pci / 3, 0, one);
					e[0] += (c.cfo_hz - cfo) * (c.cfo_hz - cfo);
					e[1] += pow(sss_offset_hz(one) - cfo, 2);
				}
				sss_offset_add(x0, n, &c, pci / 3, (b & 1) ? 5 : 0, all);
			}
			e[2] += pow(sss_offset_hz(all) - cfo, 2);
		}
		printf("SNR %+d: %.0f  %.0f  %.0f\n", snr, sqrt(e[0] / cases), sqrt(e[1] / cases), sqrt(e[2] / cases));
	}
	/* Noise: how far apart are best and second? */
	float worst[3] = {0}, top[3] = {0};
	for (int t = 0; t < trials * 4; t++) {
		struct sss_sum sum = {0};
		for (int b = 0, k = 0; b < sums; b++) {
			cs_synth_words(w, follow, 0, 0, 0, 0, 0, 80.0f, &seed);
			const int n = cs_decimate(w, follow, 0, x0);
			struct pss_cand c = {.nid2 = t % 3, .pos = 150};
			sss_sum_add(&sum, x0, n, &c, b);
			if (b + 1 == at_n[k]) {
				struct sss_hit q;
				sss_sum_best(&sum, &q);
				worst[k] = fmaxf(worst[k], q.metric / q.second), top[k] = fmaxf(top[k], q.metric);
				k++;
			}
		}
	}
	for (int k = 0; k < 3; k++) printf("noise, %2d bursts: highest metric %.3f, highest best/second %.2f of %d\n", at_n[k], top[k], worst[k], trials * 4);
	return 0;
}
