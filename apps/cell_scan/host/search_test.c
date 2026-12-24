/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell search on the PC: weak cells through the scan's one-burst rule and through the sum over bursts, and noise.
 *   cc -O2 -ffast-math -Wall -Wextra -I../main -o /tmp/search_test search_test.c ../main/pss.c ../main/sss.c ../main/synth.c -lm
 *   /tmp/search_test [trials] */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cell_search.h"

void fft1024_fwd(float *d)
{
	float complex *x = (float complex *)d;
	for (int i = 1, j = 0; i < 1024; i++) {
		int b = 512;
		for (; j & b; b >>= 1) j ^= b;
		j ^= b;
		if (i < j) { const float complex t = x[i]; x[i] = x[j]; x[j] = t; }
	}
	for (int len = 2; len <= 1024; len <<= 1) {
		const float complex w = cexpf(-2.0f * (float)M_PI * I / (float)len);
		for (int i = 0; i < 1024; i += len) {
			float complex t = 1;
			for (int k = 0; k < len / 2; k++, t *= w) {
				const float complex u = x[i + k], v = x[i + k + len / 2] * t;
				x[i + k] = u + v, x[i + k + len / 2] = u - v;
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
