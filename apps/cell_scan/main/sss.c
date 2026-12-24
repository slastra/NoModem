/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* SSS detection (36.211 6.11.2): the 62 tones of the symbol before the PSS (by layout), against the PSS's tones as
 * the channel; every group and frame half. Plain C. */
#include <math.h>
#include <string.h>

#include "cell_search.h"

static const float two_pi = 6.28318530718f;
/* The SSS's useful start before the PSS's, in samples at CS_FS: FDD normal, FDD extended, TDD normal, TDD extended. */
static const float sss_lead[4] = {71.354f, 83.333f, 214.583f, 250.0f};

/* The m-sequences s~, c~, z~ (x(0..4) = 0 0 0 0 1), as +-1. */
static void msequences(int8_t s[31], int8_t c[31], int8_t z[31])
{
	uint8_t xs[31] = {0, 0, 0, 0, 1}, xc[31] = {0, 0, 0, 0, 1}, xz[31] = {0, 0, 0, 0, 1};
	for (int i = 0; i < 26; i++) {
		xs[i + 5] = (xs[i + 2] + xs[i]) & 1;
		xc[i + 5] = (xc[i + 3] + xc[i]) & 1;
		xz[i + 5] = (xz[i + 4] + xz[i + 2] + xz[i + 1] + xz[i]) & 1;
	}
	for (int i = 0; i < 31; i++) s[i] = 1 - 2 * xs[i], c[i] = 1 - 2 * xc[i], z[i] = 1 - 2 * xz[i];
}

void cs_sss_values(int nid1, int nid2, int sf, int8_t d[62])
{
	int8_t s[31], c[31], z[31];
	msequences(s, c, z);
	const int q1 = nid1 / 30, q = (nid1 + q1 * (q1 + 1) / 2) / 30, m = nid1 + q * (q + 1) / 2;
	const int m0 = m % 31, m1 = (m0 + m / 31 + 1) % 31;
	for (int n = 0; n < 31; n++) {
		const int s0 = s[(n + m0) % 31], s1 = s[(n + m1) % 31];
		const int c0 = c[(n + nid2) % 31], c1 = c[(n + nid2 + 3) % 31];
		const int z0 = z[(n + m0 % 8) % 31], z1 = z[(n + m1 % 8) % 31];
		d[2 * n] = (int8_t)((sf ? s1 : s0) * c0);
		d[2 * n + 1] = (int8_t)(sf ? s0 * c1 * z1 : s1 * c1 * z0);
	}
}

/* The 62 tones of the symbol whose useful part starts at t (samples, fractional), offset removed. */
static bool tones(const float *x, int n, float t, float cfo, float y[62][2])
{
	const int i0 = (int)lroundf(t);
	if (i0 < 0 || i0 + CS_PSS_LEN > n) return false;
	for (int k = 0; k < 62; k++) {
		const float w = -two_pi * (cs_tone_hz(k) + cfo) / CS_FS, a = w * ((float)i0 - t);
		const float tc = cosf(w), ts = sinf(w);
		float c = cosf(a), s = sinf(a), re = 0, im = 0;
		for (int m = 0; m < CS_PSS_LEN; m++) { /* the phase turned step by step: 67 steps lose nothing */
			const float xr = x[2 * (i0 + m)], xi = x[2 * (i0 + m) + 1], c1 = c * tc - s * ts;
			re += xr * c - xi * s;
			im += xr * s + xi * c;
			s = s * tc + c * ts;
			c = c1;
		}
		y[k][0] = re;
		y[k][1] = im;
	}
	return true;
}

/* H = Y conj(d) of the PSS's tones. */
static bool channel(const float *x, int n, const struct pss_cand *pss, float h[62][2])
{
	if (!tones(x, n, (float)pss->pos, pss->cfo_hz, h)) return false;
	for (int k = 0; k < 62; k++) {
		float dr, di;
		cs_pss_value(pss->nid2, k, &dr, &di);
		const float hr = h[k][0] * dr + h[k][1] * di, hi = h[k][1] * dr - h[k][0] * di;
		h[k][0] = hr;
		h[k][1] = hi;
	}
	return true;
}

/* |sum over the tones of d Z|^2 of all groups and halves, Z = Y conj(H); returns 62 x the energy of Z. The even tones
 * only see the first sequence's shift, the odd ones the second's and the first's modulo 8: 31 + 31 x 8 sums serve all
 * 336 hypotheses. */
static float correlate(const float *x, int n, const struct pss_cand *pss, const float h[62][2], int layout,
		       float v[168][2])
{
	static int8_t s[31], c[31], z[31];
	float y[62][2], ev[31][2] = {{0}}, od[31][8][2] = {{{0}}}, energy = 0;
	if (!s[0]) msequences(s, c, z);
	if (!tones(x, n, (float)pss->pos - sss_lead[layout], pss->cfo_hz, y)) return 0;
	for (int k = 0; k < 62; k++) {
		const float zr = y[k][0] * h[k][0] + y[k][1] * h[k][1], zi = y[k][1] * h[k][0] - y[k][0] * h[k][1];
		energy += zr * zr + zi * zi;
		y[k][0] = zr;
		y[k][1] = zi;
	}
	for (int i = 0; i < 31; i++) {
		const float *e = y[2 * i], *o = y[2 * i + 1];
		const int c0 = c[(i + pss->nid2) % 31], c1 = c[(i + pss->nid2 + 3) % 31];
		for (int m = 0; m < 31; m++) {
			const int sm = s[(i + m) % 31];
			ev[m][0] += (float)(sm * c0) * e[0];
			ev[m][1] += (float)(sm * c0) * e[1];
			for (int q = 0; q < 8; q++) {
				const float g = (float)(sm * c1 * z[(i + q) % 31]);
				od[m][q][0] += g * o[0];
				od[m][q][1] += g * o[1];
			}
		}
	}
	for (int nid1 = 0; nid1 < 168; nid1++) {
		const int q1 = nid1 / 30, q = (nid1 + q1 * (q1 + 1) / 2) / 30, m = nid1 + q * (q + 1) / 2;
		const int m0 = m % 31, m1 = (m0 + m / 31 + 1) % 31;
		const float ar = ev[m0][0] + od[m1][m0 % 8][0], ai = ev[m0][1] + od[m1][m0 % 8][1];
		const float br = ev[m1][0] + od[m0][m1 % 8][0], bi = ev[m1][1] + od[m0][m1 % 8][1];
		v[nid1][0] = ar * ar + ai * ai;
		v[nid1][1] = br * br + bi * bi;
	}
	return 62.0f * energy;
}

void sss_detect(const float *x, int n, const struct pss_cand *pss, struct sss_hit *hit)
{
	float h[62][2], v[168][2];
	memset(hit, 0, sizeof(*hit));
	if (!channel(x, n, pss, h)) return;
	for (int layout = 0; layout < 4; layout++) {
		const float energy = correlate(x, n, pss, h, layout, v);
		if (energy <= 0) continue;
		for (int i = 0; i < 336; i++) {
			const float m = v[i / 2][i % 2] / energy;
			if (m > hit->metric) {
				hit->second = hit->metric;
				hit->metric = m;
				hit->nid1 = i / 2;
				hit->sf = 5 * (i % 2);
				hit->layout = (enum cs_layout)layout;
			} else if (m > hit->second) {
				hit->second = m;
			}
		}
	}
}

void sss_offset_add(const float *x, int n, const struct pss_cand *pss, int nid1, int sf, float sum[2])
{
	float h[62][2], y[62][2], re = 0, im = 0, energy = 0;
	int8_t d[62];
	if (!channel(x, n, pss, h) || !tones(x, n, (float)pss->pos - sss_lead[CS_FDD_NORMAL], pss->cfo_hz, y)) return;
	cs_sss_values(nid1, pss->nid2, sf ? 1 : 0, d);
	for (int k = 0; k < 62; k++) { /* H conj(Y d): the turn from the SSS to the PSS */
		const float zr = h[k][0] * y[k][0] + h[k][1] * y[k][1], zi = h[k][1] * y[k][0] - h[k][0] * y[k][1];
		re += d[k] * zr;
		im += d[k] * zi;
		energy += zr * zr + zi * zi;
	}
	if (energy <= 0) return;
	sum[0] += re / sqrtf(energy);
	sum[1] += im / sqrtf(energy);
}

float sss_offset_hz(const float sum[2]) { return atan2f(sum[1], sum[0]) / (two_pi * sss_lead[CS_FDD_NORMAL] / CS_FS); }

void sss_sum_add(struct sss_sum *sum, const float *x, int n, const struct pss_cand *pss, int halves)
{
	float h[62][2], v[168][2];
	if (!channel(x, n, pss, h)) return;
	const float energy = correlate(x, n, pss, h, CS_FDD_NORMAL, v);
	if (energy <= 0) return;
	for (int i = 0; i < 336; i++) sum->v[i / 2][i % 2] += v[i / 2][(i + halves) % 2] / energy;
	sum->n++;
}

void sss_sum_best(const struct sss_sum *sum, struct sss_hit *hit)
{
	memset(hit, 0, sizeof(*hit));
	for (int i = 0; i < 336 && sum->n > 0; i++) {
		const float m = sum->v[i / 2][i % 2] / (float)sum->n;
		if (m > hit->metric) {
			hit->second = hit->metric;
			hit->metric = m;
			hit->nid1 = i / 2;
			hit->sf = 5 * (i % 2);
		} else if (m > hit->second) {
			hit->second = m;
		}
	}
}

int cs_identify(const float *x0, int n0, const float *x1, int n1, const struct pss_cand *cands,
		struct cs_ident *out)
{
	memset(out, 0, sizeof(*out));
	for (int c = 0; c < CS_PSS_CANDS && cands[c].metric > 0; c++) {
		struct pss_cand a = cands[c], b = cands[c];
		pss_refine(x0, n0, &a);
		pss_refine(x1, n1, &b);
		const bool half = b.metric > a.metric;
		struct sss_hit s;
		sss_detect(half ? x1 : x0, half ? n1 : n0, half ? &b : &a, &s);
		if (s.metric > out->sss.metric) {
			out->pss = half ? b : a;
			out->sss = s;
			out->half = half;
		}
	}
	out->pci = 3 * out->sss.nid1 + out->pss.nid2;
	const float m = out->sss.metric, second = out->sss.second;
	return m >= CS_SSS_MIN && m >= 1.8f * second ? 2 : m >= CS_SSS_WEAK && m >= 2.0f * second ? 1 : 0;
}
