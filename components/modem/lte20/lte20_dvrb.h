/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef LTE20_DVRB_H_
#define LTE20_DVRB_H_

#include <stdbool.h>

/* Distributed virtual resource blocks (36.211 6.2.3.2) and DCI format 1C (36.212 5.3.3.1.4) at 25, 75 and 100 PRB,
 * as plain arithmetic: host/dvrb_test.c checks it. Below 50 PRB there is only gap 1 and no gap bit in 1C. */

static inline int dvrb_gap(int nprb, bool second)
{
	if (nprb < 50) return 12; /* 20..26 PRB (36.211 table 6.2.3.2-1) */
	return second ? 16 : nprb > 79 ? 48 : 32;
}

/* Virtual blocks one interleaver holds, and all there are. */
static inline int dvrb_unit(int nprb, bool second)
{
	const bool g2 = second && nprb >= 50;
	const int gap = dvrb_gap(nprb, g2), rest = nprb - gap;

	return g2 ? 2 * gap : 2 * (gap < rest ? gap : rest);
}

static inline int dvrb_count(int nprb, bool second)
{
	const bool g2 = second && nprb >= 50;
	const int unit = dvrb_unit(nprb, g2);

	return g2 ? nprb / unit * unit : unit;
}

/* The physical block of virtual block v in slot 0 or 1 of the subframe. */
static inline int dvrb_prb(int nprb, bool second, int v, int slot)
{
	const bool g2 = second && nprb >= 50;
	const int P = nprb < 27 ? 2 : nprb < 64 ? 3 : 4; /* RBG size (36.213 table 7.1.6.1-1) */
	const int n = dvrb_unit(nprb, g2), base = v / n * n, u = v % n;
	const int rows = (n + 4 * P - 1) / (4 * P) * P, null = 4 * rows - n;
	const int p1 = 2 * rows * (u % 2) + u / 2, p2 = rows * (u % 4) + u / 4;
	int at;

	if (null != 0 && u >= n - null) at = u % 2 ? p1 - rows : p1 - rows + null / 2;
	else if (null != 0 && u % 4 >= 2) at = p2 - null / 2;
	else at = p2;
	if (slot) at = (at + n / 2) % n;
	return base + (at < n / 2 ? at : at + dvrb_gap(nprb, g2) - n / 2);
}

/* Format 1C: optional gap flag (>= 50 PRB), allocation in steps of N_step_RB (2 below 50 PRB, else 4), 5 bits of TBS. */
static inline int dci1c_step(int nprb) { return nprb < 50 ? 2 : 4; }

static inline int dci1c_riv_bits(int nprb)
{
	const int n = dvrb_count(nprb, false) / dci1c_step(nprb);
	int bits = 0;

	while ((1 << bits) < n * (n + 1) / 2) bits++;
	return bits;
}

static inline int dci1c_bits_for(int nprb) { return (nprb >= 50 ? 1 : 0) + dci1c_riv_bits(nprb) + 5; }

static inline bool dci1c_blocks(int nprb, bool second, int riv, int *start, int *len)
{
	const int step = dci1c_step(nprb), n = dvrb_count(nprb, second && nprb >= 50) / step;

	if (riv < 0 || riv >= n * (n + 1) / 2) return false;
	int l = riv / n + 1, s = riv % n;

	if (l + s > n) l = n + 2 - l, s = n - 1 - s;
	if (l < 1 || s < 0 || l + s > n) return false;
	*start = step * s;
	*len = step * l;
	return true;
}

#endif
