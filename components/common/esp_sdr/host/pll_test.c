/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Host test of the LO plan (../src/esp_sdr_pll.h) against the vendor's PLL word:
 *   cc -O2 -Wall -Wextra -Werror -o /tmp/pll_test pll_test.c -lm && /tmp/pll_test
 * vendor_word() follows libphy's rfpll_set_freq (esp-idf v6.1.1, esp32s3/libphy.a, phy_rfpll.o) instruction by
 * instruction; the vectors below were worked out by hand from that listing. Checked over the whole tuning range,
 * on both sides of the 2210 MHz divider change: the word, what is left at the RF, and that no other request in
 * whole kHz comes nearer.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../src/esp_sdr_pll.h"

/* The range the driver takes (rx_tuning.h). Under 960 MHz at the PLL the vendor's integer byte wraps: the word is
 * still compared there, a frequency is not. */
#define RANGE_MIN 100U
#define RANGE_MAX 6000U
#define PLL_MIN_KHZ 1000000U

/* rfpll_set_freq(a2 = mhz, a3 = crystal (0: 40 MHz), a4 = khz, a5 = the three bytes for 0x63:3/4/5). */
static void vendor_word(uint16_t mhz, int16_t khz, uint8_t out[3])
{
	int32_t a2 = mhz, a4 = khz, a8, a9, a10;

	a10 = (int32_t)((uint32_t)a2 << 5);         /* slli  a10, a2, 5 */
	a10 = a10 - a2;                             /* sub   a10, a10, a2 */
	a2 = (int32_t)((uint32_t)a10 << 2) + a2;    /* addx4 a2, a10, a2      125 mhz */
	a4 = (int32_t)((uint32_t)a2 << 3) + a4;     /* addx8 a4, a2, a4       the request, kHz */
	a4 = (int32_t)((uint32_t)a4 << 2);          /* slli  a4, a4, 2 */
	a9 = 40;                                    /* movi  a2, 40 ... mov a9, a2 (crystal 0) */
	a8 = 3000;                                  /* l32r  a8, 0xbb8 */
	a2 = a9 * a8;                               /* mull  a2, a9, a8       120000 */
	a9 = (int32_t)((uint32_t)a2 << 5);          /* slli  a9, a2, 5 */
	a9 = a4 - a9;                               /* sub   a9, a4, a9 */
	a8 = a9 / a2;                               /* quos  a8, a9, a2 */
	out[0] = (uint8_t)a8;                       /* s8i   a8, a5, 0 */
	a8 = (uint8_t)a8;                           /* extui a8, a8, 0, 8 */
	a8 = (int32_t)((uint32_t)a8 * (uint32_t)a2);/* mull  a8, a8, a2 */
	a9 = (int32_t)((uint32_t)a9 - (uint32_t)a8);/* sub   a9, a9, a8 */
	a8 = (int32_t)((uint32_t)a9 << 8);          /* slli  a8, a9, 8 */
	a4 = a8 / a2;                               /* quos  a4, a8, a2 */
	out[1] = (uint8_t)a4;                       /* s8i   a4, a5, 1 */
	a4 = (uint8_t)a4;                           /* extui a4, a4, 0, 8 */
	a4 = (int32_t)((uint32_t)a4 * (uint32_t)a2);/* mull  a4, a4, a2 */
	a8 = (int32_t)((uint32_t)a8 - (uint32_t)a4);/* sub   a8, a8, a4 */
	a8 = (int32_t)((uint32_t)a8 << 8);          /* slli  a8, a8, 8 */
	a8 = a8 / a2;                               /* quos  a8, a8, a2 */
	out[2] = (uint8_t)a8;                       /* s8i   a8, a5, 2 */
}

/* The PLL of the vendor's bytes on a crystal ppb off, Hz: 30 MHz (32 + b0 + b1 / 256 + b2 / 65536). */
static long double vendor_hz(const uint8_t b[3], int32_t ppb)
{
	return 30e6L * (32.0L + b[0] + b[1] / 256.0L + b[2] / 65536.0L) * (1.0L + ppb * 1e-9L);
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { printf("FAIL " __VA_ARGS__); printf("\n"); } } } while (0)

/* One tune: the plan's request through the vendor's code, as esp_sdr_tune() passes it. Returns the PLL's error. */
static double tune(uint32_t mhz, int32_t fofs_khz, int32_t ppb, int32_t *rf_hz)
{
	const bool divided = mhz < LO_DIVIDER_BELOW_MHZ;
	uint32_t pll_khz;
	int32_t khz;
	uint8_t b[3], o[3];
	const int32_t res = esp_sdr_pll_plan(mhz, fofs_khz, ppb, &pll_khz, &khz);
	const int off = (int)(pll_khz % 1000U) + khz;
	const long double want = (long double)pll_khz * 1000 + (long double)fofs_khz * (divided ? 1200 : 1000);

	CHECK(pll_khz == mhz * (divided ? 1200U : 1000U), "%u MHz: PLL base %u", mhz, pll_khz);
	CHECK(off >= -32768 && off <= 32767 && pll_khz / 1000U <= 65535U, "%u MHz %d ppb: request out of the call's range", mhz, ppb);
	vendor_word((uint16_t)(pll_khz / 1000U), (int16_t)off, b);
	const uint32_t w = esp_sdr_pll_word(pll_khz + (uint32_t)khz);
	CHECK(w == ((uint32_t)b[0] << 16 | (uint32_t)b[1] << 8 | b[2]), "%u MHz %d ppb: word %06x, vendor %02x%02x%02x", mhz, ppb,
	      w, b[0], b[1], b[2]);
	const long double err = vendor_hz(b, ppb) - want;
	if (pll_khz < PLL_MIN_KHZ) return 0;
	CHECK(fabsl(err * (divided ? 5.0L / 6.0L : 1.0L) - res) < 2.0L, "%u MHz %d ppb: residual %d, vendor %.1Lf at the PLL", mhz,
	      ppb, res, err);
	CHECK(fabsl(err) < 730.0L, "%u MHz %d ppb: %.0Lf Hz left at the PLL", mhz, ppb, err);
	for (int d = -8; d <= 8; d++) {   /* no request in whole kHz comes nearer */
		vendor_word((uint16_t)(pll_khz / 1000U), (int16_t)(off + d), o);
		CHECK(fabsl(vendor_hz(o, ppb) - want) > fabsl(err) - 2.0L, "%u MHz %d ppb: request %+d kHz is nearer", mhz, ppb, d);
	}
	if (ppb == 0 && fofs_khz == 0) CHECK(khz == 0, "%u MHz: %+d kHz asked for on a perfect crystal", mhz, khz);
	if (rf_hz) *rf_hz = res;
	return (double)err;
}

int main(void)
{
	/* By hand from the listing: request (MHz, kHz) -> bytes. 2568.029 is 2140 MHz behind the divider. */
	static const struct { uint16_t mhz; int16_t khz; uint8_t b[3]; } v[] = {
		{2568, 29, {53, 153, 216}}, {2568, 30, {53, 153, 219}}, {2340, 26, {46, 0, 56}}, {2340, 27, {46, 0, 58}},
		{2538, 29, {52, 153, 216}}, {2310, 27, {45, 0, 58}},    {2400, 0, {48, 0, 0}},   {2412, 0, {48, 102, 102}},
	};
	static const int32_t ppbs[] = {-100000, -50000, -25000, -15000, -5000, -1, 0, 1, 5000, 15000, 50000, 100000};
	static const int32_t fofs[] = {0, 100, -300, 7};
	uint8_t b[3];
	int n = 0;

	for (size_t i = 0; i < sizeof(v) / sizeof(v[0]); i++) {
		vendor_word(v[i].mhz, v[i].khz, b);
		CHECK(!memcmp(b, v[i].b, 3), "vector %u.%03d MHz: %u %u %u", v[i].mhz, v[i].khz, b[0], b[1], b[2]);
		CHECK(esp_sdr_pll_word(v[i].mhz * 1000U + (uint32_t)v[i].khz) == ((uint32_t)v[i].b[0] << 16 | v[i].b[1] << 8 | v[i].b[2]),
		      "vector %u.%03d MHz: word", v[i].mhz, v[i].khz);
	}
	CHECK(esp_sdr_pll_word_hz(0x300000) == 2400000000LL && esp_sdr_pll_word_hz(0x300001) == 2400000458LL, "word 48 0 0 / 1 in Hz");
	double worst = 0, sum = 0;
	for (uint32_t mhz = RANGE_MIN; mhz <= RANGE_MAX; mhz++)
		for (size_t p = 0; p < sizeof(ppbs) / sizeof(ppbs[0]); p++)
			for (size_t f = 0; f < sizeof(fofs) / sizeof(fofs[0]); f++) {
				const double e = fabs(tune(mhz, fofs[f], ppbs[p], NULL));
				if (e > worst) worst = e;
				sum += e;
				n++;
			}
	/* The divider change: 2209 MHz is 2650.8 MHz at the PLL and 5/6 of its error, 2210 MHz the PLL itself. */
	uint32_t p9, p10;
	int32_t k, r9, r10;
	(void)esp_sdr_pll_plan(2209, 0, 0, &p9, &k);
	(void)esp_sdr_pll_plan(2210, 0, 0, &p10, &k);
	const double e9 = tune(2209, 0, -12000, &r9), e10 = tune(2210, 0, -12000, &r10);
	CHECK(p9 == 2650800U && p10 == 2210000U && fabs(e9 * 5.0 / 6.0 - r9) < 2.0 && fabs(e10 - r10) < 2.0,
	      "divider change: PLL %u and %u kHz, left %d (%.0f at the PLL) and %d (%.0f)", p9, p10, r9, e9, r10, e10);

	printf("%s: %d tunes, %u..%u MHz, left at the PLL: mean %.0f Hz, worst %.0f Hz\n", fails ? "FAIL" : "PASS", n, RANGE_MIN,
	       RANGE_MAX, sum / n, worst);
	return fails != 0;
}
