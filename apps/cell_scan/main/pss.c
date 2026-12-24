/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PSS search (36.211 6.11.1.1) at 1 MS/s: the three roots against a decimated burst at every lag over +-53.7 kHz,
 * as sc16 FFT correlations (the offsets: the reference spectrum moved by 5 bins, 4.88 kHz) split across both cores
 * when the PHY worker is idle; then a direct float refinement at the winner (block phases: the offset to tens of Hz).
 * Plain C: the same file runs in the PC test. */
#include <math.h>
#include <string.h>

#include "cell_search.h"

#ifdef ESP_PLATFORM
#include "lte_phy_internal.h"
#else
void fft1024_fwd_sc16(int16_t *data); /* lte_phy (esp-dsp radix 2 sc16): forward DFT / 1024, in place, natural order */
#endif

enum { nfft = 1024, nshift = CS_SHIFTS_WIDE, nblk = 4 };
static const float two_pi = 6.28318530718f;
static const int roots[3] = {25, 29, 34};

static int16_t *g_p16;	/* [3][nfft][2]: the references' Q15 spectra (12 KB inside mem_p) */
static float g_pscale[3]; /* scale factor applied to each root's forward DFT into g_p16 */
static void *g_w;	/* mem_w (24 KB): int16 work0, work1, xc16 (12 KB), then float inv_e, lagmax0, lagmax1 (12 KB) */
#ifndef CS_REF_LEN	/* NR_PSS_LEN where pss_refs(true) is used */
#define CS_REF_LEN CS_PSS_LEN
#endif
static float g_ref[3][CS_REF_LEN][2];	/* unit energy, decimator response included */
static int g_len;	/* samples of a reference, at g_fs */
static float g_fs;
static int g_dir;	/* +1 when fft1024_fwd_sc16 puts e^{+j 2 pi 5 n / N} at bin 5 */

/* In-place radix-2 float DFT for the 3 one-time reference spectra (no float twiddle table in RAM). */
static void fft1024_ref(float *d, int dir)
{
	for (int i = 1, j = 0; i < nfft; i++) {
		int b = nfft >> 1;
		for (; j & b; b >>= 1) j ^= b;
		j ^= b;
		if (i < j) {
			const float tr = d[2 * i], ti = d[2 * i + 1];
			d[2 * i] = d[2 * j], d[2 * i + 1] = d[2 * j + 1];
			d[2 * j] = tr, d[2 * j + 1] = ti;
		}
	}
	for (int len = 2; len <= nfft; len <<= 1) {
		const float ang = -(float)dir * two_pi / (float)len;
		const float wr = cosf(ang), wi = sinf(ang);
		const int half = len >> 1;
		for (int i = 0; i < nfft; i += len) {
			float cr = 1.0f, ci = 0.0f;
			for (int k = 0; k < half; k++) {
				const int a = 2 * (i + k), b = 2 * (i + k + half);
				const float vr = d[b] * cr - d[b + 1] * ci;
				const float vi = d[b] * ci + d[b + 1] * cr;
				const float ur = d[a], ui = d[a + 1];
				d[a] = ur + vr, d[a + 1] = ui + vi;
				d[b] = ur - vr, d[b + 1] = ui - vi;
				const float nr = cr * wr - ci * wi;
				ci = cr * wi + ci * wr;
				cr = nr;
			}
		}
	}
}

void nr_mseq(int8_t x[127], int tap, unsigned init)
{
	for (int i = 0; i < 127; i++, init = init >> 1 | ((init >> tap ^ init) & 1U) << 6) x[i] = init & 1U ? -1 : 1;
}

int nr_pss_value(int nid2, int n)
{
	static int8_t x[127];
	if (!x[0]) nr_mseq(x, 4, 0x76);
	return x[(n + 43 * nid2) % 127];
}

float cs_tone_hz(int n) { return (n < 31 ? n - 31 : n - 30) * 15000.0f; }

void cs_pss_value(int nid2, int n, float *re, float *im)
{
	const int u = roots[nid2], e = n < 31 ? n * (n + 1) : (n + 1) * (n + 2);
	const float a = -(float)M_PI * (float)((u * e) % 126) / 63.0f;
	*re = cosf(a);
	*im = sinf(a);
}

float cs_cic_by(float f, int d)
{
	const float x = (float)M_PI * f / CS_RAW_HZ;
	const float h = fabsf(x) < 1e-9f ? 1.0f : sinf(x * d) / (d * sinf(x));
	return h * h;
}

void pss_init(float *mem_p, float *mem_w)
{
	g_p16 = (int16_t *)mem_p;
	g_w = mem_w;
	pss_refs(false);
}

void pss_refs(bool nr)
{
	g_len = nr ? NR_PSS_LEN : CS_PSS_LEN;
	g_fs = nr ? NR_FS : CS_FS;
	/* Which way a positive offset moves the sc16 FFT's spectrum. */
	int16_t *probe = (int16_t *)g_w;
	for (int i = 0; i < nfft; i++) {
		probe[2 * i] = (int16_t)lrintf(16384.0f * cosf(two_pi * 5.0f * (float)i / nfft));
		probe[2 * i + 1] = (int16_t)lrintf(16384.0f * sinf(two_pi * 5.0f * (float)i / nfft));
	}
	fft1024_fwd_sc16(probe);
	const int32_t epos = (int32_t)probe[10] * probe[10] + (int32_t)probe[11] * probe[11];
	const int32_t eneg = (int32_t)probe[2 * (nfft - 5)] * probe[2 * (nfft - 5)] +
			     (int32_t)probe[2 * (nfft - 5) + 1] * probe[2 * (nfft - 5) + 1];
	g_dir = epos > eneg ? 1 : -1;

	/* Reference spectra in Q15, scaled to |P[k]| <= 28000 so (xc16 * p16) >> 15 never overflows int16. */
	float *tmp = (float *)g_w + 3 * nfft; /* top 12 KB of mem_w, float-only */
	for (int r = 0; r < 3; r++) {
		float energy = 0;
		for (int m = 0; m < g_len; m++) {
			float re = 0, im = 0;
			for (int n = 0; n < (nr ? 127 : 62); n++) {
				float dr = 0, di = 0;
				if (nr) dr = nr_pss_value(r, n);
				else cs_pss_value(r, n, &dr, &di);
				const float f = nr ? (float)(n - 64) * 15000.0f : cs_tone_hz(n);
				const float h = cs_cic_by(f, nr ? NR_DEC : CS_DEC), a = two_pi * f * (float)m / g_fs;
				re += h * (dr * cosf(a) - di * sinf(a));
				im += h * (dr * sinf(a) + di * cosf(a));
			}
			g_ref[r][m][0] = re;
			g_ref[r][m][1] = im;
			energy += re * re + im * im;
		}
		const float g = 1.0f / sqrtf(energy);
		memset(tmp, 0, sizeof(float) * 2 * nfft);
		for (int m = 0; m < g_len; m++) {
			g_ref[r][m][0] *= g;
			g_ref[r][m][1] *= g;
			tmp[2 * m] = g_ref[r][m][0];
			tmp[2 * m + 1] = g_ref[r][m][1];
		}
		fft1024_ref(tmp, g_dir);
		float max2 = 0;
		for (int k = 0; k < nfft; k++) {
			const float m2 = tmp[2 * k] * tmp[2 * k] + tmp[2 * k + 1] * tmp[2 * k + 1];
			if (m2 > max2) max2 = m2;
		}
		const float sc = max2 > 0.0f ? 28000.0f / sqrtf(max2) : 1.0f;
		g_pscale[r] = sc;
		int16_t *p = g_p16 + 2 * nfft * r;
		for (int k = 0; k < 2 * nfft; k++) p[k] = (int16_t)lrintf(tmp[k] * sc);
	}
}

int cs_decimate_by(const uint32_t *words, int n, int d, int phase, float *out)
{
	const int taps = 2 * d - 1;
	int32_t si = 0, sq = 0;
	for (int k = 0; k < n; k++) {
		si += (int32_t)(words[k] << 12) >> 22;
		sq += (int32_t)(words[k] << 22) >> 22;
	}
	const float mi = (float)si / (float)n, mq = (float)sq / (float)n, scale = 1.0f / (float)(d * d);
	int count = 0;
	for (int base = phase; base + taps <= n; base += d, count++) {
		int32_t ai = 0, aq = 0;
		for (int t = 0; t < taps; t++) {
			const int w = t < d ? t + 1 : taps - t;
			ai += w * ((int32_t)(words[base + t] << 12) >> 22);
			aq += w * ((int32_t)(words[base + t] << 22) >> 22);
		}
		out[2 * count] = (float)ai * scale - mi;
		out[2 * count + 1] = (float)aq * scale - mq;
	}
	return count;
}

struct pss_slice {
	const int16_t *xc;
	const float *inv_e;
	int16_t *work;
	float *lagmax;
	float (*best)[2 * nshift + 1];
	int (*at)[2 * nshift + 1];
	int lags, center, step, shifts, from, to;
};

static void pss_run_slice(void *arg)
{
	struct pss_slice *sl = arg;
	const int16_t *xc = sl->xc;
	const float *inv_e = sl->inv_e;
	int16_t *work = sl->work;
	float *lagmax = sl->lagmax;
	const int lags = sl->lags, n_s = 2 * sl->shifts + 1;

	memset(lagmax, 0, sizeof(float) * (size_t)lags);
	for (int idx = sl->from; idx < sl->to; idx++) {
		const int r = idx / n_s, s = (idx % n_s) - sl->shifts;
		const int16_t *p = g_p16 + 2 * nfft * r;
		const float inv_p2 = 1.0f / (g_pscale[r] * g_pscale[r]);
		/* |IFFT(X conj(Q))| = |FFT(conj(X) Q)|, Q = P moved by the offset. */
		const int shift = g_dir * (sl->center + s * sl->step);
		const int off = (-shift) & (nfft - 1);
		const int first = nfft - off;
		const int16_t *q = p + 2 * off;
		for (int k = 0; k < first; k++) {
			const int32_t xr = xc[2 * k], xi = xc[2 * k + 1];
			const int32_t pr = q[2 * k], pi = q[2 * k + 1];
			work[2 * k] = (int16_t)((xr * pr - xi * pi + 16384) >> 15);
			work[2 * k + 1] = (int16_t)((xr * pi + xi * pr + 16384) >> 15);
		}
		for (int k = 0; k < off; k++) {
			const int j = first + k;
			const int32_t xr = xc[2 * j], xi = xc[2 * j + 1];
			const int32_t pr = p[2 * k], pi = p[2 * k + 1];
			work[2 * j] = (int16_t)((xr * pr - xi * pi + 16384) >> 15);
			work[2 * j + 1] = (int16_t)((xr * pi + xi * pr + 16384) >> 15);
		}
		fft1024_fwd_sc16(work);
		float b = 0;
		int bl = 0;
		for (int l = 0; l < lags; l++) {
			const float vr = (float)work[2 * l], vi = (float)work[2 * l + 1];
			const float v = (vr * vr + vi * vi) * inv_p2 * inv_e[l];
			if (v > lagmax[l]) lagmax[l] = v;
			if (v > b) b = v, bl = l;
		}
		sl->best[r][s + nshift] = b;
		sl->at[r][s + nshift] = bl;
	}
}

void pss_search_at(const float *x, int n, int center, int step, int shifts, struct pss_hit *hit)
{
	memset(hit, 0, sizeof(*hit));
	if (n > nfft) n = nfft;
	if (shifts > nshift) shifts = nshift;
	const int lags = n - g_len + 1;
	if (lags <= 0 || !g_p16) return;
	int16_t *work0 = (int16_t *)g_w;
	int16_t *work1 = work0 + 2 * nfft;
	int16_t *xc16 = work1 + 2 * nfft;
	float *inv_e = (float *)g_w + 3 * nfft;
	float *lagmax0 = inv_e + nfft;
	float *lagmax1 = lagmax0 + nfft;
	(void)work1;
	(void)lagmax1;

	/* Block-scale x into int16 (peak 28000), sc16 FFT, then conjugate and rescale to |XC[k]| <= 28000. */
	float max_x = 0;
	for (int k = 0; k < 2 * n; k++) {
		const float a = fabsf(x[k]);
		if (a > max_x) max_x = a;
	}
	if (max_x <= 1e-12f) return;
	const float sx = 28000.0f / max_x;
	memset(xc16, 0, sizeof(int16_t) * 2 * nfft);
	for (int k = 0; k < 2 * n; k++) xc16[k] = (int16_t)lrintf(x[k] * sx);
	fft1024_fwd_sc16(xc16);
	int32_t max_xc2 = 0;
	for (int k = 0; k < nfft; k++) {
		const int32_t r = xc16[2 * k], im = xc16[2 * k + 1];
		const int32_t m2 = r * r + im * im;
		if (m2 > max_xc2) max_xc2 = m2;
	}
	if (max_xc2 == 0) return;
	const float sxc = 28000.0f / sqrtf((float)max_xc2);
	for (int k = 0; k < nfft; k++) {
		xc16[2 * k] = (int16_t)lrintf((float)xc16[2 * k] * sxc);
		xc16[2 * k + 1] = (int16_t)lrintf(-(float)xc16[2 * k + 1] * sxc);
	}
	/* inv_xc^2 / window energy per lag (scale-invariant across signal levels). */
	const float inv_xc = (1024.0f * 32768.0f) / (sx * sxc);
	float energy = 0, quiet = 1e-9f;	/* below it the running sum is rounding only (silence after a strong part) */
	for (int k = 0; k < 2 * n; k++) quiet += 1e-5f * x[k] * x[k];
	for (int m = 0; m < g_len - 1; m++) energy += x[2 * m] * x[2 * m] + x[2 * m + 1] * x[2 * m + 1];
	for (int l = 0; l < lags; l++) {
		const float *e = x + 2 * (l + g_len - 1);
		energy += e[0] * e[0] + e[1] * e[1];
		inv_e[l] = energy > quiet ? (inv_xc / energy) * inv_xc : 0.0f;
		energy -= x[2 * l] * x[2 * l] + x[2 * l + 1] * x[2 * l + 1];
	}
	float best[3][2 * nshift + 1] = {{0}};
	int at[3][2 * nshift + 1] = {{0}};
	const int total = 3 * (2 * shifts + 1), mid = total / 2;
	struct pss_slice s0 = {.xc = xc16, .inv_e = inv_e, .work = work0, .lagmax = lagmax0, .best = best, .at = at,
			       .lags = lags, .center = center, .step = step, .shifts = shifts, .from = mid, .to = total};
#ifdef ESP_PLATFORM
	struct pss_slice s1 = s0;
	s1.work = work1;
	s1.lagmax = lagmax1;
	s1.from = 0;
	s1.to = mid;
	(void)sdr_phy_worker_try_join();
	const bool parallel = mid > 0 && sdr_phy_worker_submit_if_idle(pss_run_slice, &s1);
	if (!parallel) s0.from = 0;
#else
	s0.from = 0;
#endif
	pss_run_slice(&s0);
#ifdef ESP_PLATFORM
	if (parallel) {
		sdr_phy_worker_join();
		for (int l = 0; l < lags; l++)
			if (lagmax1[l] > lagmax0[l]) lagmax0[l] = lagmax1[l];
	}
#endif
	double floor_sum = 0;
	for (int l = 0; l < lags; l++) floor_sum += lagmax0[l];
	hit->floor = (float)(floor_sum / lags);
	int br = 0, bs = 0;
	for (int r = 0; r < 3; r++)
		for (int s = 0; s < 2 * nshift + 1; s++)
			if (best[r][s] > best[br][bs]) br = r, bs = s;
	const float hz_bin = g_fs / (float)nfft;
	/* Per root the strongest local maxima over the offsets (the true one and its Zadoff-Chu aliases), best first. */
	for (int r = 0; r < 3; r++) {
		for (int s = 0; s < 2 * nshift + 1; s++) {
			const float v = best[r][s];
			if ((s > 0 && best[r][s - 1] > v) || (s < 2 * nshift && best[r][s + 1] >= v)) continue;
			int i = CS_PSS_CANDS;
			while (i > 0 && hit->cand[r][i - 1].metric < v) i--;
			if (i == CS_PSS_CANDS) continue;
			memmove(&hit->cand[r][i + 1], &hit->cand[r][i], sizeof(struct pss_cand) * (CS_PSS_CANDS - 1 - i));
			hit->cand[r][i] = (struct pss_cand){.metric = v, .cfo_hz = (float)(center + (s - nshift) * step) * hz_bin, .nid2 = r,
							   .pos = at[r][s]};
		}
	}
	hit->best = br;
}

/* The 4 block sums of x[lag..] against reference r turned by cfo. */
static float block_sums(const float *x, int nid2, float cfo, float s[nblk][2])
{
	float energy = 0;
	for (int b = 0; b < nblk; b++) {
		float re = 0, im = 0;
		for (int m = b * g_len / nblk; m < (b + 1) * g_len / nblk; m++) {
			const float a = two_pi * cfo * (float)m / g_fs, c = cosf(a), sn = sinf(a);
			const float pr = g_ref[nid2][m][0] * c - g_ref[nid2][m][1] * sn;
			const float pi = g_ref[nid2][m][0] * sn + g_ref[nid2][m][1] * c;
			const float xr = x[2 * m], xi = x[2 * m + 1];
			re += xr * pr + xi * pi; /* x conj(p) */
			im += xi * pr - xr * pi;
			energy += xr * xr + xi * xi;
		}
		s[b][0] = re;
		s[b][1] = im;
	}
	return energy;
}

static float block_metric(float s[nblk][2], float energy)
{
	float re = 0, im = 0;
	for (int b = 0; b < nblk; b++) re += s[b][0], im += s[b][1];
	return energy > 1e-9f ? (re * re + im * im) / energy : 0.0f;
}

void pss_refine(const float *x, int n, struct pss_cand *c)
{
	const float dt = (float)(g_len / nblk) / g_fs;
	int best = -1;
	float bm = 0, s[nblk][2];
	for (int l = c->pos - 2; l <= c->pos + 2; l++) {
		if (l < 0 || l + g_len > n) continue;
		const float m = block_metric(s, block_sums(x + 2 * l, c->nid2, c->cfo_hz, s));
		if (m > bm) bm = m, best = l;
	}
	if (best < 0) {
		c->metric = 0;
		return;
	}
	for (int it = 0; it < 2; it++) {
		(void)block_sums(x + 2 * best, c->nid2, c->cfo_hz, s);
		float re = 0, im = 0;
		for (int b = 0; b + 1 < nblk; b++) {
			re += s[b + 1][0] * s[b][0] + s[b + 1][1] * s[b][1];
			im += s[b + 1][1] * s[b][0] - s[b + 1][0] * s[b][1];
		}
		c->cfo_hz += atan2f(im, re) / (two_pi * dt);
		c->metric = block_metric(s, block_sums(x + 2 * best, c->nid2, c->cfo_hz, s));
	}
	c->pos = best;
}

float cs_pss_peak(const float *x, int n, int nid2, float cfo_hz)
{
	float s[nblk][2], best = 0;
	for (int l = 0; l + g_len <= n; l++) best = fmaxf(best, block_metric(s, block_sums(x + 2 * l, nid2, cfo_hz, s)));
	return best;
}

/* A small generator of our own (rand_r differs between C libraries): the same bursts on the PC and the chip. */
static float uniform(uint32_t *seed)
{
	*seed = *seed * 1664525U + 1013904223U;
	return ((float)(*seed >> 8) + 0.5f) / 16777216.0f;
}

float cs_gauss(uint32_t *seed)
{
	const float u1 = uniform(seed), u2 = uniform(seed);
	return sqrtf(-2.0f * logf(u1)) * cosf(two_pi * u2);
}
