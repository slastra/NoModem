/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The scan: per 100 kHz raster point PSS rounds (cell_search.h), SSS for the cell id, then per new FDD cell the MIB
 * (width, ports, SFN) and for 10, 15 and 20 MHz cells SIB1 (PLMNs, TAC, cell identity, band). Receive only. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_timer.h"

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "lte_phy_internal.h"
#include "light.h"
#include "scan.h"
#include "candidates.h"
#include "lte20.h"
#include "sdr_os.h"

#define P sdr_console_printf

extern int32_t esp_sdr_fofs_khz; /* esp_sdr_priv.h: kHz on top of the whole-MHz tune */

enum { burst_n = ESP_SDR_SAMPLES_MAX, bursts = 6, raw_per_cs = CS_DEC, cyc_per_raw = 15 };
static const uint32_t cyc_ms = 240000U;
static const double cyc_per_dl = 240.0 / 15.36;	/* cycles per 15.36 MS/s sample (the decoder's grid) */
static const uint32_t pss_in_sf = 104000U;	/* the PSS's useful part 433.3 us into its subframe (FDD, normal CP) */
float *scan_work[2];
static float *g_x0, *g_x1;			/* a burst at 1 MS/s, both phases */
static const float raster_half_hz = 50000.0f;

/* FDD downlink bands the S3 tunes (1840-2780 MHz): band, first and last MHz x 10. */
static const struct { uint8_t band; uint16_t lo, hi; } bands[] = {
	{3, 18050, 18800}, {2, 19300, 19900}, {25, 19300, 19950}, {70, 19950, 20200}, {1, 21100, 21700},
	{4, 21100, 21550}, {66, 21100, 22000}, {23, 21800, 22000}, {30, 23500, 23600}, {7, 26200, 26900},
};

int scan_band(int32_t khz)
{
	for (size_t i = 0; i < sizeof(bands) / sizeof(bands[0]); i++)
		if (khz >= bands[i].lo * 100 && khz <= bands[i].hi * 100) return bands[i].band;
	return 0;
}

int scan_init(float *mem)
{
	/* The S3 FFT kernel's 64-bit loads drop the low address bits: its buffers must be 8-byte aligned (malloc: 4). */
	float *p = mem ? mem : aligned_alloc(16, sizeof(float) * CS_PSS_FLOATS);
	float *w = mem ? mem + CS_PSS_FLOATS : aligned_alloc(16, sizeof(float) * CS_PSS_FLOATS);
	g_x0 = mem ? mem + 2 * CS_PSS_FLOATS : malloc(sizeof(float) * 4 * 1024);
	if (!p || !w || !g_x0) return -ENOMEM;
	scan_work[0] = w;
	scan_work[1] = g_x0;
	g_x1 = g_x0 + 2 * 1024;
	pss_init(p, w);
	return sdr_phy_worker_start_on(0); /* the SIB1 decoder hands FFTs to the other core */
}

int scan_diag;

int scan_tune(int32_t khz)
{
	const int32_t mhz = (khz + 500) / 1000;
	esp_sdr_fofs_khz = khz - mhz * 1000;
	const int rc = esp_sdr_set_freq((uint32_t)mhz);
	sdr_sleep_ms(2);
	return rc;
}

int scan_capture(enum esp_sdr_rate rate, uint64_t at, uint32_t period_ms, int32_t ppb, struct esp_sdr_rx_burst *b,
		 uint64_t *t0)
{
	const uint32_t period = (uint32_t)((int64_t)(period_ms * cyc_ms) * (1000000000 + ppb) / 1000000000);
	while (at < sdr_cycles64() + 2U * cyc_ms) at += period;
	const int64_t lead_us = (int64_t)(at - sdr_cycles64()) / 240 - 1000;
	if (lead_us > 0) sdr_sleep_us((uint32_t)lead_us);
	return esp_sdr_rx_capture_at(rate, burst_n, b, at, 3000, t0);
}

static float hz_of(int32_t khz) { return (float)khz * 1000.0f; }

/* Offset (cell - LO, Hz) into the crystal value that nulls it. */
static int32_t ppb_for(int32_t ppb, float cfo_hz, int32_t khz)
{
	return ppb - (int32_t)lroundf(cfo_hz * 1e9f / hz_of(khz));
}

/* The cells of one burst (each root over CS_PSS_MIN, identified by its SSS) into found (by PCI, the best kept). */
/* PSS peaks of a round whose SSS left the cell open: looked at again by follow(). */
struct maybe {
	struct pss_cand pss;
	uint64_t t_pss;
};
enum { maybes = 3 };
bool scan_follow = true;
int scan_looks = 3;
static int g_looks = 1;	/* of the point tuned to */

static void maybe_keep(struct maybe *list, const struct pss_cand *c, uint64_t t_pss)
{
	int low = 0;
	for (int i = 0; i < maybes; i++) {
		/* The same root at the same moment of the half frame: one peak. */
		int64_t d = (int64_t)(t_pss - list[i].t_pss) % (int64_t)(5U * cyc_ms);
		if (d < 0) d += (int64_t)(5U * cyc_ms);
		const bool same = list[i].pss.metric > 0 && list[i].pss.nid2 == c->nid2 &&
				  (d < 2400 || d > (int64_t)(5U * cyc_ms) - 2400);
		if (same) {
			if (c->metric > list[i].pss.metric) list[i] = (struct maybe){*c, t_pss};
			return;
		}
		if (list[i].pss.metric < list[low].pss.metric) low = i;
	}
	if (c->metric > list[low].pss.metric) list[low] = (struct maybe){*c, t_pss};
}

static int burst_cells(const struct esp_sdr_rx_burst *b, uint64_t t0, int shifts, struct cell *found, int n,
		       int max, struct maybe *open)
{
	struct pss_hit h;
	const int n0 = cs_decimate(b->words, (int)b->count, 0, g_x0);
	int n1 = 0;
	pss_search(g_x0, n0, shifts, &h);
	if (scan_diag) { /* power as the probe's (dBFS, DC removed), the best candidate of each root */
		float s = 0;
		for (int k = 0; k < n0; k++) s += g_x0[2 * k] * g_x0[2 * k] + g_x0[2 * k + 1] * g_x0[2 * k + 1];
		int64_t si = 0, sq = 0, ss = 0;
		for (size_t k = 0; k < b->count; k++) {
			const int i = esp_sdr_rx_i(b->words[k]), q = esp_sdr_rx_q(b->words[k]);
			si += i, sq += q, ss += i * i + q * q;
		}
		const float nn = (float)b->count, mi = (float)si / nn, mq = (float)sq / nn;
		P("diag burst: power %.1f dBFS (1 MHz part %.1f) floor %.3f", 10.0f * log10f(((float)ss / nn - mi * mi - mq * mq) / 262144.0f + 1e-12f),
		  10.0f * log10f(s / (float)n0 / 262144.0f + 1e-12f), h.floor);
		for (int r = 0; r < 3; r++) P(" | nid2 %d %.3f %+.0f Hz", r, h.cand[r][0].metric, h.cand[r][0].cfo_hz);
		P("\n");
	}
	for (int r = 0; r < 3; r++) {
		if (h.cand[r][0].metric < CS_PSS_MIN) {
			struct pss_cand c = h.cand[r][0];
			if (scan_follow && c.metric >= CS_PSS_FOLLOW) {
				pss_refine(g_x0, n0, &c);
				if (fabsf(c.cfo_hz) <= raster_half_hz)
					maybe_keep(open, &c, t0 + (uint64_t)(raw_per_cs * c.pos + raw_per_cs - 1) * cyc_per_raw);
			}
			continue;
		}
		if (!n1) n1 = cs_decimate(b->words, (int)b->count, CS_DEC / 2, g_x1);
		struct cs_ident id;
		/* Beyond +-50 kHz the cell belongs to the next raster point (100 kHz away), where it is nearer 0. */
		const int sure = cs_identify(g_x0, n0, g_x1, n1, h.cand[r], &id);
		if (scan_diag)
			P("diag   nid2 %d: pss %.3f %+.0f Hz -> sss %.3f (second %.3f) PCI %d sf %d layout %d half %d: %s\n", r,
			  id.pss.metric, id.pss.cfo_hz, id.sss.metric, id.sss.second, id.pci, id.sss.sf, id.sss.layout,
			  id.half, !sure ? "rejected" : fabsf(id.pss.cfo_hz) > raster_half_hz ? "other raster point" :
			  sure == 2 ? "cell" : "weak (needs a MIB)");
		if (scan_follow && fabsf(id.pss.cfo_hz) <= raster_half_hz)
			maybe_keep(open, &id.pss, t0 + (uint64_t)((id.half ? CS_DEC / 2 : 0) + raw_per_cs * id.pss.pos + raw_per_cs - 1) * cyc_per_raw);
		if (!sure || fabsf(id.pss.cfo_hz) > raster_half_hz) continue;
		const float *x = id.half ? g_x1 : g_x0;
		float e = 0;
		for (int m = 0; m < CS_PSS_LEN; m++) e += x[2 * (id.pss.pos + m)] * x[2 * (id.pss.pos + m)] +
							 x[2 * (id.pss.pos + m) + 1] * x[2 * (id.pss.pos + m) + 1];
		const float pss_power = id.pss.metric * e / CS_PSS_LEN, m = fminf(id.pss.metric, 0.999f);
		const int raw = (id.half ? CS_DEC / 2 : 0) + raw_per_cs * id.pss.pos + raw_per_cs - 1;
		struct cell c = {.pci = id.pci, .sf = id.sss.sf, .layout = id.sss.layout, .sss = id.sss.metric,
				 .signal_db = 10.0f * log10f(pss_power / 262144.0f + 1e-12f),
				 .snr_db = 10.0f * log10f(m / (1.0f - m)), .cfo_hz = id.pss.cfo_hz,
				 .t_pss = t0 + (uint64_t)raw * cyc_per_raw, .weak = sure == 1};
		n = scan_keep(found, n, max, &c);
	}
	return n;
}

/* One round: 6 bursts (1.02 ms) 0.85 ms apart, modulo the PSS's 5 ms: every PSS lands with its SSS (138 us
 * together) whole in one burst. */
static int follow(const struct maybe *q, struct cell *found, int n, int max);

static int pss_round(int shifts, struct cell *found, int max)
{
	const uint64_t t_ref = sdr_cycles64();
	int n = 0, fails = 0;
	struct maybe open[maybes] = {0};
	for (int k = 0; k < bursts * g_looks; k++) {
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		const int rc = scan_capture(ESP_SDR_RATE_16MSPS, t_ref + (uint64_t)(k % bursts) * 17U * cyc_ms / 20U, 5, 0, &b, &t0);
		if (rc != 0) {
			if (scan_diag) P("diag capture failed %d\n", rc);
			if (++fails > 3) return -EIO;
			k--; /* this phase again, 5 ms later */
			continue;
		}
		n = burst_cells(&b, t0, shifts, found, n, max, open);
	}
	for (int i = 0; i < maybes; i++)
		if (open[i].pss.metric > 0) n = follow(&open[i], found, n, max);
	return n;
}

/* A PSS seen at *t_pss, in the next half frames: a 350 us burst at 1 MS/s into g_x0, the PSS 150 us in and the SSS 71 us
 * before it. *t_pss moves on to it, *halves counts the half frames; *at: where it falls (pos). The samples, 0: none. */
static int next_half(uint64_t *t_pss, int64_t *halves, struct pss_cand *at)
{
	enum { count = 5600, lead = 2400 };
	const uint64_t half = (uint64_t)((int64_t)(5U * cyc_ms) * (1000000000 + (int64_t)esp_sdr_get_freq_corr_ppb()) / 1000000000);
	const uint64_t now = sdr_cycles64() + cyc_ms + lead * cyc_per_raw;
	const uint64_t ahead = now > *t_pss ? (now - *t_pss + half - 1) / half : 0;
	struct esp_sdr_rx_burst b;
	uint64_t t0;
	*t_pss += ahead * half;
	*halves += (int64_t)ahead;
	const uint64_t start = *t_pss - lead * cyc_per_raw;
	const int64_t wait_us = (int64_t)(start - sdr_cycles64()) / 240 - 1000;
	if (wait_us > 0) sdr_sleep_us((uint32_t)wait_us);
	if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, count, &b, start, 3000, &t0) != 0) return 0;
	const int n = cs_decimate(b.words, (int)b.count, 0, g_x0);
	at->pos = (int)lroundf(((float)(int64_t)(*t_pss - t0) / cyc_per_raw - (raw_per_cs - 1)) / raw_per_cs);
	return n;
}

/* One PSS peak again in the next CS_SUM_N half frames: the SSS added up names the cell when no single burst does, or two
 * cells that share the PSS (sectors of a tower, in step). They still need their MIBs (weak). */
static int follow(const struct maybe *q, struct cell *found, int n, int max)
{
	struct sss_sum sum = {0};
	struct pss_cand at = q->pss;
	uint64_t t_pss = q->t_pss, first = 0;
	float metric = 0, power = 0;
	int64_t halves = 0;
	for (int k = 0; k < CS_SUM_N + 2 && sum.n < CS_SUM_N; k++) {
		struct pss_cand c = at;
		const int m = next_half(&t_pss, &halves, &c);
		if (m == 0) continue;
		pss_refine(g_x0, m, &c);
		if (c.metric <= 0) continue;
		if (first == 0) first = t_pss, halves = 0;
		metric += c.metric;
		if (c.metric > at.metric) at.cfo_hz = c.cfo_hz, at.metric = c.metric;
		float e = 0;
		for (int i = 0; i < 2 * CS_PSS_LEN; i++) e += g_x0[2 * c.pos + i] * g_x0[2 * c.pos + i];
		power += c.metric * e / CS_PSS_LEN;
		sss_sum_add(&sum, g_x0, m, &c, (int)(halves & 1));
	}
	if (sum.n < 4) return n;
	struct sss_hit s[2];
	sss_sum_best(&sum, &s[0]);
	sum.v[s[0].nid1][s[0].sf / 5] = 0;
	sss_sum_best(&sum, &s[1]);
	const float mean = fminf(metric / (float)sum.n, 0.999f), third = s[1].second;
	const bool pair = s[1].metric >= CS_SUM_MIN && s[1].metric >= CS_SUM_PAIR * third;
	for (int i = 0; i < 2; i++) {
		const int pci = 3 * s[i].nid1 + q->pss.nid2;
		const bool ok = pair || (i == 0 && s[0].metric >= CS_SUM_MIN && s[0].metric >= CS_SUM_RATIO * s[0].second);
		if (scan_diag && (ok || i == 0))
			P("diag   nid2 %d followed (pss %.3f, %+.0f Hz): %d bursts, pss %.3f sss %.3f (next %.3f, %.3f) PCI %d: %s\n",
			  q->pss.nid2, q->pss.metric, q->pss.cfo_hz, sum.n, mean, s[i].metric, s[0].second, third, pci,
			  ok ? "cell" : "nothing");
		if (!ok) continue;
		struct cell c = {.pci = pci, .sf = s[i].sf, .layout = CS_FDD_NORMAL, .sss = s[i].metric,
				 .signal_db = 10.0f * log10f(power / (float)sum.n / 262144.0f + 1e-12f),
				 .snr_db = 10.0f * log10f(mean / (1.0f - mean)), .cfo_hz = at.cfo_hz, .t_pss = first, .weak = true};
		n = scan_keep(found, n, max, &c);
	}
	return n;
}

/* A known cell's offset and time from 6 half frames: a burst's PSS alone is 300-600 Hz off, and at 1 kHz the MIB's last
 * symbols have turned 80 degrees against their pilots. */
static void measure(struct cell *c)
{
	const struct pss_cand base = {.metric = 1, .cfo_hz = c->cfo_hz, .nid2 = c->pci % 3};
	uint64_t t_pss = c->t_pss;
	int64_t halves = 0;
	float turn[2] = {0, 0}, late = 0, weight = 0;
	for (int k = 0; k < 6; k++) {
		struct pss_cand at = base;
		const int m = next_half(&t_pss, &halves, &at);
		const int pos = at.pos;
		if (m == 0) continue;
		pss_refine(g_x0, m, &at);
		if (at.metric <= 0) continue;
		late += at.metric * (float)(at.pos - pos);
		weight += at.metric;
		sss_offset_add(g_x0, m, &at, c->pci / 3, (c->sf ? 1 : 0) ^ (int)(halves & 1) ? 5 : 0, turn);
	}
	if (weight <= 0) return;
	/* The turn tells the offset modulo 14 kHz: the one nearest the PSS's. */
	const float period = CS_FS / 71.354f, near = sss_offset_hz(turn);
	const float hz = near + period * roundf((c->cfo_hz - near) / period);
	if (scan_diag) P("diag   PCI %d measured: %+.0f Hz (one burst: %+.0f), %+.1f us\n", c->pci, hz, c->cfo_hz, late / weight);
	/* Two sectors on one PSS turn it by their carriers' phase: no more than the PSS's own error is believed. */
	if (fabsf(hz - c->cfo_hz) < 2000.0f) c->cfo_hz = hz;
	c->t_pss = (uint64_t)((int64_t)c->t_pss + llroundf(late / weight * raw_per_cs * cyc_per_raw));
}

/* Receive trigger bias, as phy10: 7.5 us trigger latency + 1.25 us into the CP. */
enum { rx_bias_cycles = 2100 };

/* A capture holding the subframe that starts at cycle `expected` (from 20 us before, as phy10's capture_si); *start:
 * its start on the decoder's grid, by the cyclic prefixes, *timed (may be NULL) by `expected` alone: the prefixes follow
 * the strongest cell on the frequency, not always ours. *observed (may be NULL) is the capture's cycle stamp. */
static int capture_sf(uint64_t expected, struct esp_sdr_rx_burst *b, int *start, int *timed, uint64_t *observed_out)
{
	const uint64_t at = expected - 20U * 240U;
	const int64_t wait_us = ((int64_t)at - (int64_t)sdr_cycles64()) / 240;
	if (wait_us > 1800) sdr_sleep_us((uint32_t)(wait_us - 1200));
	if (sdr_cycles64() >= at) return -ETIME;
	uint64_t observed;
	const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, burst_n, b, at, 5000, &observed);
	if (rc == 0) {
		const int nominal = (int)lround(((double)((int64_t)expected - (int64_t)observed) - (double)rx_bias_cycles) /
						cyc_per_dl);
		/* PSS timing on a weak cell can sit ~210 samples off: wider than the default +-224. */
		*start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, nominal, 400, false, NULL);
		if (timed) *timed = nominal;
		if (observed_out) *observed_out = observed;
	}
	return rc;
}

/* Cycle of the subframe start that landed at sample `start` of a capture stamped `observed`. */
static uint64_t cycle_of_start(uint64_t observed, int start)
{
	return observed + (uint64_t)rx_bias_cycles + (uint64_t)llround((double)start * cyc_per_dl);
}

/* The next start of subframe `phase` of a `period` ms pattern from frame_start, at least 2 ms ahead. */
static uint64_t next_sf(uint64_t frame_start, unsigned period, unsigned phase)
{
	const uint64_t earliest = sdr_cycles64() + 2U * cyc_ms;
	uint64_t k = earliest > frame_start ? (earliest - frame_start + cyc_ms - 1) / cyc_ms : 0;
	k += (period + phase - k % period) % period;
	/* This board's cycles in k ms: 59 ppm over 160 ms is 9 us, 150 samples. */
	return frame_start + (uint64_t)((int64_t)(k * cyc_ms) * (1000000000 + (int64_t)esp_sdr_get_freq_corr_ppb()) / 1000000000);
}

/* Subframe 0 of the cell: the MIB, and the offset left (*cfo) when the CRS sync is sure of it (*precise: 50 PRB of
 * CRS, coherence >= 0.8 as phy10's read_mib; else the PSS's estimate stands). Subframe 0 from the CRS sync is tried
 * at that start even below 0.8: a 4-port cell often lands near 0.5-0.7, and the PSS time can sit ~210 samples off.
 * 1, 0 (none), or -errno. */
static int read_mib(struct cell *c, uint64_t *frame_start, struct esp_sdr_rx_burst *b, float *cfo, bool *precise)
{
	uint64_t first = 0;
	struct { struct esp_sdr_mib mib; int frame; } doubt[8];
	int doubts = 0;
	esp_sdr_mib_sum_reset();
	for (int attempt = 0; attempt < 8; attempt++) {
		int start, timed, fst, sf, start_cp;
		float coh;
		uint64_t observed = 0;
		const uint64_t at = next_sf(*frame_start, 10, 0);
		if (capture_sf(at, b, &start, &timed, &observed) != 0) continue;
		start_cp = start;
		esp_sdr_dl_set_cfo(0.0f);
		const bool synced = esp_sdr_dl_sync(b->words, (int)b->count, &fst, &sf, &coh, NULL) == 0;
		const bool crs_sf0 = synced && sf == 0 && coh >= 0.4f && fst >= 0 && fst + 160 < (int)b->count;
		*precise = crs_sf0 && coh >= 0.8f;
		if (crs_sf0) start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, fst, 400, false, NULL);
		else esp_sdr_dl_set_cfo(0.0f);
		struct esp_sdr_mib mib;
		const bool far = abs(timed - start_cp) > 40;
		if (!crs_sf0 && far) start = timed; /* a weak cell's prefixes: noise, or a stronger cell's */
		if (first == 0) first = at;
		const int frame = (int)((at - first + 5U * cyc_ms) / (10U * cyc_ms));
		if (scan_combine) esp_sdr_mib_sum_next(frame);
		int mrc = esp_sdr_mib_decode(b->words, (int)b->count, start, &mib);
		const float cfo_try = esp_sdr_dl_get_cfo();
		const bool used_crs = crs_sf0 && mrc == 1;
		for (int k = 0; k < 2 && mrc != 1; k++) {
			const int other = k ? timed : start_cp;
			if (other == start || (k && !far)) continue;
			esp_sdr_dl_set_cfo(0.0f);
			mrc = esp_sdr_mib_decode(b->words, (int)b->count, other, &mib);
			if (mrc == 1) {
				start = other;
				*precise = false; /* the CRS start lost */
			}
		}
		if (mrc != 1 && scan_combine && (attempt == 3 || attempt == 7)) { /* the tries added up: this frame's SFN */
			float quality = 0;
			mrc = esp_sdr_mib_sum_decode(frame, &mib, &quality);
			if (mrc == 1) *precise = false;
			if (scan_diag) P("diag   MIB from %d tries added up: %d (quality %.2f)\n", attempt + 1, mrc, quality);
		}
		if (mrc == 1 && mib.quality < 0.8f) {
			/* A 16-bit CRC over this many attempts also matches noise (quality up to 0.76, a weak cell's from 0.72:
			 * host/mib_sum_test.c). Then a second one must agree, its SFN as many frames on. */
			bool agree = false;
			for (int i = 0; i < doubts; i++)
				agree |= doubt[i].mib.nprb == mib.nprb && doubt[i].mib.ports == mib.ports &&
					 (doubt[i].mib.sfn + frame - doubt[i].frame - mib.sfn) % 1024 == 0;
			if (!agree) {
				if (scan_diag) P("diag   MIB in doubt: %d PRB, SFN %d, quality %.2f\n", mib.nprb, mib.sfn, mib.quality);
				doubt[doubts].mib = mib;
				doubt[doubts++].frame = frame;
				mrc = 0;
			}
		}
		if (scan_diag)
			P("diag   MIB try %d: sync %s (sf %d coherence %.2f, start %d vs %d, timed %d), cfo %+.0f Hz, decode %d\n", attempt,
			  used_crs || (crs_sf0 && mrc != 1) ? (*precise ? "precise" : "crs") : "not used", sf, coh, fst, start,
			  timed, cfo_try, mrc);
		if (mrc != 1) continue;
		*frame_start = cycle_of_start(observed, start); /* SIB1 follows the MIB sample, also without CRS */
		*cfo = esp_sdr_dl_get_cfo();
		c->nprb = mib.nprb;
		c->ports = mib.ports;
		c->sfn = mib.sfn;
#if CONFIG_LTE_PHY_ANY_CELL
		esp_sdr_dl_set_ports(mib.ports);
		if (mib.nprb == 50 && mib.ports != 1 && esp_sdr_cell_regs_build(c->pci, mib.phich_res, mib.phich_ext) != 0)
			return -EINVAL;
		/* The 5/15/20 MHz decoder only with PSRAM: without it, its ~40 KB would come from internal RAM. */
		if ((mib.nprb == 25 || mib.nprb == 75 || mib.nprb == 100) && mib.ports != 1 &&
		    (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) == 0 ||
		     lte20_cell_set(c->pci, mib.ports, mib.phich_res, mib.phich_ext, mib.nprb) != 0))
			c->sib1_no_mem = true;
#endif
		return 1;
	}
	return 0;
}

#if CONFIG_LTE_PHY_ANY_CELL /* else (apps/mhz20) up to the MIB: the 10 MHz SIB1 decoder is built for one cell */
/* SIB1: subframe 5 of even frames. */
enum { sib1_tries = 12 };
bool scan_combine = true;

static void read_sib1(struct cell *c, uint64_t frame_start, struct esp_sdr_rx_burst *b)
{
	const unsigned phase = (unsigned)(c->sfn % 2) * 10U + 5U;
	esp_sdr_si_combine(scan_combine);
	for (int attempt = 0; attempt < sib1_tries && !c->sib1; attempt++) {
		int start, timed;
		if (capture_sf(next_sf(frame_start, 20, phase), b, &start, &timed, NULL) != 0) continue;
		const int start_cp = start;
		int fst = -1, sf = -1;
		float coh = 0;
		const float cfo_was = esp_sdr_dl_get_cfo();
		esp_sdr_dl_set_cfo(0.0f);
		const bool crs_sf5 = esp_sdr_dl_sync(b->words, (int)b->count, &fst, &sf, &coh, NULL) == 0 &&
				     sf == 5 && coh >= 0.4f && fst >= 0 && fst + 160 < (int)b->count;
		if (crs_sf5) start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, fst, 400, false, NULL);
		else esp_sdr_dl_set_cfo(cfo_was);
		uint8_t payload[128];
		int len = esp_sdr_si_from_capture(b->words, (int)b->count, start, 5, payload, sizeof(payload));
		if (len <= 0 && crs_sf5 && start != start_cp) {
			esp_sdr_dl_set_cfo(cfo_was);
			len = esp_sdr_si_from_capture(b->words, (int)b->count, start_cp, 5, payload, sizeof(payload));
		}
		if (len <= 0 && abs(timed - start_cp) > 40) {
			esp_sdr_dl_set_cfo(cfo_was);
			len = esp_sdr_si_from_capture(b->words, (int)b->count, timed, 5, payload, sizeof(payload));
		}
		const int parsed = len > 0 ? sib1_cell(payload, len, &c->si) : -1;
		if (scan_diag) {
			int cfi = 0;
			float pcfich = 0;
			(void)esp_sdr_pcfich(b->words, (int)b->count, start, 5, &cfi, &pcfich);
			P("diag   SIB1 10 MHz try %d: %d (start %d, CFI %d, PCFICH %.2f, sf %d coh %.2f)\n",
			  attempt, len, start, cfi, pcfich, sf, coh);
		}
		c->sib1 = parsed == 0;
	}
	esp_sdr_si_combine(false); /* other messages must not be added to it */
}

/* SIB1 of a 5, 15 or 20 MHz cell: lte20's 40 MS/s subframe capture, timed from the MIB's frame (its first capture
 * finds the pipeline offset and the offset left), then its control region and PDSCH. */
static void read_sib1_20(struct cell *c, uint64_t frame_start, float cfo)
{
	const struct lte20_cell from_mib = {
		.ref_cycle = frame_start, .sfn0 = (uint16_t)c->sfn, .cfo_hz = cfo, .synced = true,
		.rate_q16 = (int32_t)(((int64_t)esp_sdr_get_freq_corr_ppb() * (int64_t)LTE20_SF_CYCLES * 65536) / 1000000000),
	};
	struct lte20_cell cell = from_mib;
	int missed = 0;
	lte20_si_combine(scan_combine);
	for (int attempt = 0; attempt < sib1_tries && !c->sib1; attempt++) {
		const uint32_t sf = lte20_rx_next(&cell, 20, (unsigned)(c->sfn % 2) * 10U + 5U, 2000);
		struct lte20_control control = {0};
		uint8_t payload[256];
		const int len = lte20_rx_block(&cell, sf, 0xffff, payload, sizeof(payload), &control);
		if (scan_diag)
			P("diag   SIB1 %g MHz try %d: %d (CFI %d, PCFICH %.2f, SNR %.1f dB) format %d tbs %d prb %d rv %d level %d\n",
			  c->nprb / 5.0, attempt, len, control.cfi, control.pcfich_quality, control.snr_db,
			  control.dl_found ? control.dl.format : 0, control.dl.tbs, control.dl.nprb, control.dl.rv,
			  control.dl.aggregation);
		c->sib1 = len > 0 && sib1_cell(payload, len, &c->si) == 0;
		/* The first capture's lock sets the engine's offset for good: a false one fails every try. */
		missed = control.dl_found ? 0 : missed + 1;
		if (missed == 3) {
			cell = from_mib;
			missed = 0;
		}
		if (len == -ENOMEM) {
			c->sib1_no_mem = true;
			break;
		}
	}
	lte20_si_combine(false);
}

/* Diagnostic: decode the MIB in several consecutive frames and print the SFN sequence (does the tower's SFN
 * advance? a live-PBCH tower counts; a pinned one repeats 0). frame_start is subframe 0 of some frame. */
static void read_sfn_diag(struct cell *c, uint64_t frame_start, struct esp_sdr_rx_burst *b)
{
	P("diag   SFN seq:");
	for (int i = 0; i < 12; i++) {
		int start;
		if (capture_sf(next_sf(frame_start + (uint64_t)i * 10U * cyc_ms, 10, 0), b, &start, NULL, NULL) != 0) { P(" x"); continue; }
		esp_sdr_dl_set_cfo(0.0f);
		struct esp_sdr_mib mib;
		if (esp_sdr_mib_decode(b->words, (int)b->count, start, &mib) == 1) P(" %d", mib.sfn);
		else P(" -");
	}
	P("\n");
	(void)c;
}

/* Diagnostic: the NoModem tower's SIB2 (subframe 0 of every frame; a real cell's SI window differs). */
static void read_sib2_diag(struct cell *c, uint64_t frame_start, struct esp_sdr_rx_burst *b)
{
	for (int attempt = 0; attempt < 4; attempt++) {
		int start;
		if (capture_sf(next_sf(frame_start, 10, 0), b, &start, NULL, NULL) != 0) continue;
		uint8_t payload[128];
		const int len = esp_sdr_si_from_capture(b->words, (int)b->count, start, 0, payload, sizeof(payload));
		struct esp_sdr_sib2_rach r;
		const int prc = len > 0 ? esp_sdr_sib2_parse(payload, (size_t)len, &r) : -1;
		P("diag   SIB2 try %d (sf 0): si %d, parse %d", attempt, len, prc);
		if (prc == 0)
			P(": prach_index %u root %u zcz %u prach_rb %u n1pucch %u", r.prach_index, r.root, r.zcz, r.prach_rb,
			  r.n1pucch);
		P("\n");
		if (prc == 0) break;
	}
	(void)c;
}
#endif

/* The capture at 16 MS/s folds everything k * 16 MHz from the LO onto it: a strong cell 16, 32 or 48 MHz away shows
 * here with its own PCI (the front end's filter is wider). At 40 MS/s that cell folds to -16, -8 or +8 MHz instead:
 * a short 40 MS/s capture on the cell's PSS keeps the real cell and drops the image. */
static bool real_cell(const struct cell *c)
{
	for (int k = 0; k < 2; k++) {
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		/* The PSS 150 us into the 409 us capture. */
		const int rc = scan_capture(ESP_SDR_RATE_40MSPS, c->t_pss - 150U * cyc_ms / 1000U, 5, 0, &b, &t0);
		const float m = rc ? 0.0f : cs_pss_peak(g_x0, cs_decimate_by(b.words, (int)b.count, 40, 0, g_x0),
							c->pci % 3, c->cfo_hz);
		if (scan_diag) P("diag   PCI %d at 40 MS/s: capture %d, pss %.3f\n", c->pci, rc, m);
		if (m >= 0.25f) return true;
		static bool warned;
		if (rc && !warned) warned = true, P("scan: no 40 MS/s capture (%d): images 16-48 MHz away are not removed\n", rc);
		if (rc) return true;
	}
	return false;
}

/* A new cell found at the tuned point: null its offset (crystal), MIB, then SIB1 (10, 15 or 20 MHz, 2 or 4 ports). */
static void details(struct cell *c)
{
	if (c->layout != CS_FDD_NORMAL) return;
	measure(c);
	const int32_t ppb_was = esp_sdr_get_freq_corr_ppb(), ppb = ppb_for(ppb_was, c->cfo_hz, c->khz);
	if (esp_sdr_set_freq_corr_ppb(ppb) != 0) goto out;
	sdr_sleep_ms(2);
	esp_sdr_dl_set_pci(c->pci);
	/* t_pss is by the capture's stamp; its first sample came rx_bias_cycles later, which capture_sf() counts on. */
	uint64_t frame_start = c->t_pss + rx_bias_cycles - pss_in_sf - (uint64_t)c->sf * cyc_ms;
	struct esp_sdr_rx_burst b;
	float cfo = 0;
	bool precise = false;
	const int rc = read_mib(c, &frame_start, &b, &cfo, &precise);
	if (scan_mib_result(c, rc, precise)) {
		c->ppb = ppb_for(ppb, cfo, c->khz);
		c->cfo_hz = (float)(ppb_was - c->ppb) * hz_of(c->khz) * 1e-9f; /* the precise offset at the scan's value */
		if (c->xtal_ok && esp_sdr_set_freq_corr_ppb(c->ppb) == 0) sdr_sleep_ms(2);
#if CONFIG_LTE_PHY_ANY_CELL
		if (c->nprb == 50 && c->ports != 1) {
			esp_sdr_dl_set_cfo(c->xtal_ok ? 0.0f : cfo);
			read_sib1(c, frame_start, &b);
			if (scan_diag && c->sib1) read_sib2_diag(c, frame_start, &b);
		} else if ((c->nprb == 25 || c->nprb == 75 || c->nprb == 100) && c->ports != 1 && !c->sib1_no_mem)
			read_sib1_20(c, frame_start, c->xtal_ok ? 0.0f : cfo);
		(void)esp_sdr_rx_set_lpf(SCAN_RX_LPF); /* lte20 leaves its own */
		if (scan_diag) read_sfn_diag(c, frame_start, &b);
#endif
	}
out:
	(void)esp_sdr_set_freq_corr_ppb(ppb_was);
}

static int by_khz(const void *a, const void *b)
{
	const struct cell *x = a, *y = b;
	return x->khz != y->khz ? (x->khz > y->khz) - (x->khz < y->khz) : x->pci - y->pci;
}

/* Before each raster point: stop on a full table or on any key, and say so (the range header is already out). */
static bool scan_stop(int32_t khz, int n, int max)
{
	if (n >= max)
		P("scan: the cell table is full (%d cells): stopped at %ld.%ld MHz\n", max, (long)(khz / 1000),
		  (long)(khz % 1000 / 100));
	else if (sdr_console_getc() >= 0)
		P("scan: stopped at %ld.%ld MHz (key pressed)\n", (long)(khz / 1000), (long)(khz % 1000 / 100));
	else
		return false;
	return true;
}

/* Cells heard but not read in full: a few more looks, as signals this weak come and go within a second. */
static void again(struct cell *out, int n, int shifts)
{
	for (int look = 0; look < 6; look++) {
		for (int i = 0; i < n; i++) {
			struct cell *c = &out[i], found[6];
			/* What the board or this decoder cannot read stays as it is. */
			if (c->sib1 || c->sib1_no_mem || c->layout != CS_FDD_NORMAL || c->ports == 1 || (c->nprb > 0 && c->nprb < 25)) continue;
			if (sdr_console_getc() >= 0) return;
			if (scan_tune(c->khz) != 0) continue;
			const int k = pss_round(shifts, found, 6);
			for (int j = 0; j < k; j++) {
				if (found[j].pci != c->pci) continue;
				found[j].khz = c->khz;
				found[j].band = c->band;
				details(&found[j]);
				if (found[j].sib1 || (found[j].nprb && !c->nprb)) {
					*c = found[j];
					P("scan: %ld.%ld MHz PCI %d read on another look\n", (long)(c->khz / 1000), (long)(c->khz % 1000 / 100), c->pci);
				}
				break;
			}
		}
	}
}

int scan_run(const int32_t (*ranges)[2], int nranges, int step, int shifts, struct cell *out, int max)
{
	const int64_t t = esp_timer_get_time();
	int n = 0, points = 0, unreachable = 0, uncaptured = 0;
	bool stopped = false;
	while (sdr_console_getc() >= 0) { /* what is left of the command line */
	}
	for (int r = 0; r < nranges && !stopped; r++) {
		P("scan: %ld.%ld - %ld.%ld MHz\n", (long)(ranges[r][0] / 1000), (long)(ranges[r][0] % 1000 / 100),
		  (long)(ranges[r][1] / 1000), (long)(ranges[r][1] % 1000 / 100));
		for (int32_t khz = ranges[r][0]; khz <= ranges[r][1]; khz += step, points++) {
			if ((stopped = scan_stop(khz, n, max))) break;
			light_scanning(n);
			if (scan_tune(khz) != 0) {
				unreachable++;
				continue;
			}
			struct cell found[6];
			/* Blocks of 5 MHz put nearly every US carrier on a multiple of 2.5 MHz: more looks there. */
			g_looks = khz % 2500 == 0 ? scan_looks : 1;
			const int k = pss_round(shifts, found, 6);
			g_looks = 1;
			if (k < 0) uncaptured++; /* the radio gave no burst: this point was not searched */
			for (int i = 0; i < k && n < max; i++) {
				/* A cell far off the LO shows at two raster points: the one nearer its offset 0 stays. */
				int j = 0;
				while (j < n && !(out[j].pci == found[i].pci && labs(out[j].khz - khz) <= 300)) j++;
				if (j < n && fabsf(out[j].cfo_hz) <= fabsf(found[i].cfo_hz)) continue;
				found[i].khz = khz;
				found[i].band = scan_band(khz);
				if (!real_cell(&found[i])) continue; /* an image of a cell 16, 32 or 48 MHz away */
				details(&found[i]);
				if (found[i].weak && !found[i].nprb) continue; /* not confirmed by a MIB */
				const bool again = j < n;
				out[j] = found[i];
				light_found();
				P("scan: cell at %ld.%ld MHz PCI %d%s\n", (long)(khz / 1000), (long)(khz % 1000 / 100),
				  found[i].pci, found[i].nprb ? "" : " (no MIB)");
				if (found[i].xtal_ok && labs(found[i].ppb) <= SCAN_XTAL_MAX_PPB && shifts > 3) { /* the crystal is known now: a narrower search */
					(void)esp_sdr_set_freq_corr_ppb(found[i].ppb);
					shifts = 3;
					P("scan: crystal %ld ppb from this cell; offset search now +-15 kHz\n", (long)found[i].ppb);
				}
				n += !again;
			}
			if (points % 100 == 99) P("scan: %ld.%ld MHz, %d cells\n", (long)(khz / 1000), (long)(khz % 1000 / 100), n);
		}
	}
	if (!stopped) again(out, n, shifts);
	light_done(n);
	qsort(out, (size_t)n, sizeof(*out), by_khz);
	P("scan: %d points (%d not tunable), %d cells, %.0f s\n", points, unreachable, n,
	  (double)(esp_timer_get_time() - t) / 1e6);
	if (uncaptured) P("scan: %d points not searched: the radio returned no capture there\n", uncaptured);
	return n;
}

int scan_xtal_measure(const struct cell *cells, int n, int32_t *ppb, int *which)
{
	int best = -1;
	for (int i = 0; i < n; i++)
		if (cells[i].xtal_ok && (best < 0 || cells[i].signal_db > cells[best].signal_db)) best = i;
	if (best < 0) return -1;
	*which = best;
	struct cell c = cells[best];
	if (scan_tune(c.khz) != 0) return -1;
	int32_t v[4];
	int got = 0;
	for (int k = 0; k < 6 && got < 4; k++) {
		struct cell f[6];
		const int m = pss_round(3, f, 6);
		for (int i = 0; i < m; i++) {
			if (f[i].pci != c.pci) continue;
			f[i].khz = c.khz;
			details(&f[i]);
			if (f[i].xtal_ok) v[got++] = f[i].ppb;
		}
	}
	if (got == 0) return -1;
	for (int i = 1; i < got; i++) /* the median */
		for (int j = i; j > 0 && v[j] < v[j - 1]; j--) {
			const int32_t s = v[j];
			v[j] = v[j - 1];
			v[j - 1] = s;
		}
	*ppb = v[got / 2];
	return 0;
}

void scan_lock(int32_t khz, int pci, int shifts)
{
	if (scan_tune(khz) != 0) {
		P("lock: %ld kHz is out of the radio's range\n", (long)khz);
		return;
	}
	P("lock: %ld.%ld MHz, a line about every second; any key stops\n", (long)(khz / 1000), (long)(khz % 1000 / 100));
	while (sdr_console_getc() >= 0) {
	}
	for (int s = 0; s < 600 && sdr_console_getc() < 0; s++) {
		const int64_t t = esp_timer_get_time();
		struct cell f[6];
		const int n = pss_round(shifts, f, 6);
		int b = -1;
		for (int i = 0; i < n; i++)
			if ((pci < 0 || f[i].pci == pci) && (b < 0 || f[i].signal_db > f[b].signal_db)) b = i;
		if (b < 0) {
			light_lost();
			P("lock: no cell%s\n", pci < 0 ? "" : " with this PCI");
		} else if (!real_cell(&f[b])) {
			light_lost();
			P("lock: PCI %3d here is an image of a cell 16, 32 or 48 MHz away\n", f[b].pci);
		} else {
			char bar[21];
			const int k = (int)fmaxf(0.0f, fminf(20.0f, f[b].snr_db));
			memset(bar, '#', (size_t)k);
			memset(bar + k, '.', (size_t)(20 - k));
			bar[20] = 0;
			light_snr(f[b].snr_db);
			P("lock: PCI %3d signal %6.1f dB (relative) SNR %5.1f dB [%s] offset %+6.0f Hz\n", f[b].pci,
			  f[b].signal_db, f[b].snr_db, bar, f[b].cfo_hz);
		}
		const int64_t left = 1000000 - (esp_timer_get_time() - t);
		if (left > 0) sdr_sleep_us((uint32_t)left);
	}
	light_lost();
	P("lock: stopped\n");
}

/* SIB1's band, or the frequency's (no SIB1, or SIB1's 64: a band above 64). */
static int band_of(const struct cell *c) { return c->sib1 && c->si.band < 64 ? c->si.band : c->band; }

static void plmns(const struct cell *c, char *s, size_t size)
{
	size_t at = 0;
	s[0] = 0;
	for (int i = 0; i < c->si.nplmn && at + 12 < size; i++)
		at += (size_t)snprintf(s + at, size - at, "%s%03d/%0*d", i ? " " : "", c->si.plmn[i].mcc,
				       c->si.plmn[i].mnc_digits, c->si.plmn[i].mnc);
}

void scan_print(const struct cell *c, int n)
{
	const struct cell *const base = c;
	P("\n   MHz   band  PCI  type  width   ports  signal (dB, relative)  SNR (dB)  details\n");
	for (int i = 0; i < n; i++, c++) {
		char details[96] = "";
		if (c->layout >= CS_TDD_NORMAL) snprintf(details, sizeof(details), "TDD: not supported");
		else if (c->layout == CS_FDD_EXT) snprintf(details, sizeof(details), "extended CP: not supported");
		else if (!c->nprb) snprintf(details, sizeof(details), "no MIB (weak?)");
		else if (c->sib1) {
			char p[64];
			plmns(c, p, sizeof(p));
			snprintf(details, sizeof(details), "PLMN %s TAC %u cell %u%s", p, c->si.tac, c->si.cell_id,
				 c->si.barred ? " barred" : "");
		} else if (c->nprb != 25 && c->nprb != 50 && c->nprb != 75 && c->nprb != 100) {
			snprintf(details, sizeof(details), "details: 5, 10, 15 and 20 MHz cells only for now");
		} else if (c->sib1_no_mem) {
			snprintf(details, sizeof(details), "details: 5/15/20 MHz cells need a board with PSRAM");
		} else if (c->ports == 1) {
			snprintf(details, sizeof(details), "details: 2- and 4-port cells only for now");
		} else {
			snprintf(details, sizeof(details), "no SIB1 (weak?)");
		}
		char width[24] = "-";
		if (c->nprb) snprintf(width, sizeof(width), "%g MHz", c->nprb == 6 ? 1.4 : c->nprb / 5.0);
		P("%6ld.%ld %4d  %3d  %-4s  %-7s %5s  %21.1f  %8.1f  %s\n", (long)(c->khz / 1000),
		  (long)(c->khz % 1000 / 100), band_of(c), c->pci, c->layout >= CS_TDD_NORMAL ? "TDD" : "FDD",
		  width, c->nprb ? (char[2]){(char)('0' + c->ports), 0} : "-", c->signal_db, c->snr_db, details);
	}
	P("\n");
	for (int i = 0; i < n; i++) { /* one JSON line per cell */
		const struct cell *x = base + i;
		char p[96] = "";
		size_t at = 0;
		for (int j = 0; x->sib1 && j < x->si.nplmn; j++)
			at += (size_t)snprintf(p + at, sizeof(p) - at, "%s\"%03d-%0*d\"", j ? "," : "", x->si.plmn[j].mcc,
					       x->si.plmn[j].mnc_digits, x->si.plmn[j].mnc);
		P("JSON {\"mhz\":%ld.%ld,\"band\":%d,\"pci\":%d,\"duplex\":\"%s\",\"cp\":\"%s\",\"signal_db\":%.1f,"
		  "\"snr_db\":%.1f", (long)(x->khz / 1000), (long)(x->khz % 1000 / 100), band_of(x),
		  x->pci, x->layout >= CS_TDD_NORMAL ? "TDD" : "FDD", x->layout % 2 ? "extended" : "normal",
		  x->signal_db, x->snr_db);
		if (x->nprb) P(",\"prb\":%d,\"ports\":%d,\"offset_hz\":%.0f,\"xtal_ppb\":%ld", x->nprb, x->ports, x->cfo_hz,
			       (long)x->ppb);
		if (x->sib1) P(",\"plmn\":[%s],\"tac\":%u,\"cell_id\":%u,\"barred\":%s", p, x->si.tac, x->si.cell_id,
			       x->si.barred ? "true" : "false");
		P("}\n");
	}
}

void scan_selftest(void)
{
	uint32_t *w = esp_sdr_rx_burst_words(); /* the capture bank: no 64 KB from the heap */
	static const float cfos[5] = {-45000, -12300, 0, 17400, 45000}, snrs[2] = {10, -3};
	uint32_t seed = 7;
	int bad = 0, cases = 0;
	int64_t search_us = 0, ident_us = 0;
	for (int s = 0; s < 2; s++) {
		for (int i = 0; i < 15; i++, cases++) {
			const int pci = (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 504, sf = i % 2 ? 5 : 0;
			const int at = 2000 + (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 13000;
			const float cfo = cfos[i % 5], noise = 150.0f / sqrtf(2.0f) * powf(10.0f, -snrs[s] / 20.0f);
			cs_synth_words(w, burst_n, at, pci, sf, cfo, 150.0f, noise, &seed);
			const int64_t t0 = esp_timer_get_time();
			struct pss_hit h;
			const int n0 = cs_decimate(w, burst_n, 0, g_x0);
			pss_search(g_x0, n0, CS_SHIFTS_WIDE, &h);
			const int64_t t1 = esp_timer_get_time();
			const int n1 = cs_decimate(w, burst_n, CS_DEC / 2, g_x1);
			struct cs_ident id;
			const int ok = cs_identify(g_x0, n0, g_x1, n1, h.cand[h.best], &id);
			search_us += t1 - t0;
			ident_us += esp_timer_get_time() - t1;
			const bool good = ok && id.pci == pci && id.sss.sf == sf && fabsf(id.pss.cfo_hz - cfo) < 1500.0f;
			bad += !good;
			if (!good)
				P("selftest: SNR %+.0f dB PCI %d sf %d offset %+.0f -> PCI %d sf %d offset %+.0f pss %.2f sss %.2f BAD\n",
				  snrs[s], pci, sf, cfo, id.pci, id.sss.sf, id.pss.cfo_hz, id.pss.metric, id.sss.metric);
		}
	}
	int phantoms = 0;
	for (int i = 0; i < 10; i++) {
		cs_synth_words(w, burst_n, 0, 0, 0, 0, 0, 80.0f, &seed);
		struct pss_hit h;
		struct cs_ident id;
		const int n0 = cs_decimate(w, burst_n, 0, g_x0), n1 = cs_decimate(w, burst_n, CS_DEC / 2, g_x1);
		pss_search(g_x0, n0, CS_SHIFTS_WIDE, &h);
		phantoms += cs_identify(g_x0, n0, g_x1, n1, h.cand[h.best], &id) != 0;
	}
	P("selftest: %d cells, %d wrong; noise only: %d phantoms of 10; per burst: search %lld ms, identify %lld ms\n",
	  cases, bad, phantoms, (long long)(search_us / cases / 1000), (long long)(ident_us / cases / 1000));
}
