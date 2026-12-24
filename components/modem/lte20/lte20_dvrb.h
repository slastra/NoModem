/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef LTE20_DVRB_H_
#define LTE20_DVRB_H_

#include <stdbool.h>

/* Distributed virtual resource blocks (36.211 6.2.3.2) and DCI format 1C (36.212 5.3.3.1.4) at 75 and 100 PRB, as
 * plain arithmetic: host/dvrb_test.c checks it. */

static inline int dvrb_gap(int nprb, bool second) { return second ? 16 : nprb > 79 ? 48 : 32; }

/* Virtual blocks one interleaver holds, and all there are. */
static inline int dvrb_unit(int nprb, bool second)
{
	const int gap = dvrb_gap(nprb, second), rest = nprb - gap;

	return second ? 2 * gap : 2 * (gap < rest ? gap : rest);
}

static inline int dvrb_count(int nprb, bool second)
{
	const int unit = dvrb_unit(nprb, second);

	return second ? nprb / unit * unit : unit;
}

/* The physical block of virtual block v in slot 0 or 1 of the subframe. */
static inline int dvrb_prb(int nprb, bool second, int v, int slot)
{
	enum { P = 4 }; /* the RBG size from 64 PRB up */
	const int n = dvrb_unit(nprb, second), base = v / n * n, u = v % n;
	const int rows = (n + 4 * P - 1) / (4 * P) * P, null = 4 * rows - n;
	const int p1 = 2 * rows * (u % 2) + u / 2, p2 = rows * (u % 4) + u / 4;
	int at;

	if (null != 0 && u >= n - null) at = u % 2 ? p1 - rows : p1 - rows + null / 2;
	else if (null != 0 && u % 4 >= 2) at = p2 - null / 2;
	else at = p2;
	if (slot) at = (at + n / 2) % n;
	return base + (at < n / 2 ? at : at + dvrb_gap(nprb, second) - n / 2);
}

/* Format 1C: gap flag, allocation in steps of 4 blocks, 5 bits of block size. */
static inline int dci1c_riv_bits(int nprb)
{
	const int n = dvrb_count(nprb, false) / 4;
	int bits = 0;

	while ((1 << bits) < n * (n + 1) / 2) bits++;
	return bits;
}

static inline bool dci1c_blocks(int nprb, bool second, int riv, int *start, int *len)
{
	const int n = dvrb_count(nprb, second) / 4;
	int l = riv / n + 1, s = riv % n;

	if (l + s > n) l = n + 2 - l, s = n - 1 - s;
	if (l < 1 || s < 0 || l + s > n) return false;
	*start = 4 * s;
	*len = 4 * l;
	return true;
}

#endif
