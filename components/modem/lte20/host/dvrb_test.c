/* SPDX-License-Identifier: AGPL-3.0-or-later
 * cc -O2 -Wall -Wextra -Werror -o /tmp/dvrb_test dvrb_test.c && /tmp/dvrb_test */
#include <stdio.h>
#include <string.h>

#include "../lte20_dvrb.h"
#include "../lte20_grid.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
	static const int widths[] = {25, 75, 100};
	static const int want_1c[] = {12, 14, 15};
	static const int want_count[] = {24, 64, 96};

	for (int w = 0; w < 3; w++) {
		const int n = widths[w], ngaps = n >= 50 ? 2 : 1, step = dci1c_step(n);

		CHECK(dci1c_bits_for(n) == want_1c[w], "%d PRB: 1C has %d bits, want %d", n, dci1c_bits_for(n), want_1c[w]);
		CHECK(dvrb_count(n, false) == want_count[w], "%d PRB: count %d, want %d", n, dvrb_count(n, false), want_count[w]);
		for (int g = 0; g < ngaps; g++) {
			const int count = dvrb_count(n, g), unit = dvrb_unit(n, g), steps = count / step;
			const int max_riv = steps * (steps + 1) / 2;

			for (int slot = 0; slot < 2; slot++) { /* every virtual block has a physical one of its own */
				char used[128] = {0};

				for (int v = 0; v < count; v++) {
					const int p = dvrb_prb(n, g, v, slot);

					CHECK(p >= 0 && p < n && !used[p], "%d PRB gap %d slot %d: block %d on %d", n, g + 1, slot, v, p);
					if (p >= 0 && p < n) used[p] = 1;
				}
			}
			for (int v = 0; v < count; v++) {
				const int d = dvrb_prb(n, g, v, 1) - dvrb_prb(n, g, v, 0);

				CHECK(d == dvrb_gap(n, g) || d == -dvrb_gap(n, g), "%d PRB gap %d: block %d hops %d (unit %d)", n, g + 1, v, d, unit);
			}
			for (int s = 0; s < steps; s++) { /* the allocation code there and back */
				for (int l = 1; l + s <= steps; l++) {
					const int riv = l - 1 <= steps / 2 ? steps * (l - 1) + s : steps * (steps - l + 1) + (steps - 1 - s);
					int start = -1, len = -1;

					CHECK(dci1c_blocks(n, g, riv, &start, &len) && start == step * s && len == step * l,
					      "%d PRB gap %d riv %d: %d+%d, want %d+%d", n, g + 1, riv, start, len, step * s, step * l);
				}
			}
			/* Out-of-range RIVs must be rejected (no aliasing onto valid pairs). */
			int start = -1, len = -1;
			CHECK(!dci1c_blocks(n, g, -1, &start, &len), "%d PRB gap %d: riv -1 accepted", n, g + 1);
			CHECK(!dci1c_blocks(n, g, max_riv, &start, &len), "%d PRB gap %d: riv %d accepted", n, g + 1, max_riv);
			CHECK(!dci1c_blocks(n, g, (1 << dci1c_riv_bits(n)) - 1, &start, &len),
			      "%d PRB gap %d: all-ones riv accepted", n, g + 1);
		}
		/* Centre 72 subcarriers (PSS/SSS/PBCH) masked on odd and even widths. */
		int masked = 0;
		for (int p = 0; p < n; p++) {
			const unsigned m = lte20_pdsch_re_mask(12 * n, p, true, false, 0);
			masked += 12 - __builtin_popcount(m);
		}
		CHECK(masked == 72, "%d PRB: centre masked %d REs, want 72", n, masked);
	}
	/* 25 PRB explicit 36.211 6.2.3.2 spot check: P=2, N_VRB=24, R=6, N_null=0, N_gap=12; PRB 24 unused. */
	static const int want25_s0[24] = {0, 6, 12, 18, 1, 7, 13, 19, 2, 8, 14, 20,
					  3, 9, 15, 21, 4, 10, 16, 22, 5, 11, 17, 23};
	for (int v = 0; v < 24; v++) {
		CHECK(dvrb_prb(25, false, v, 0) == want25_s0[v], "25 PRB v=%d slot 0: got %d, want %d",
		      v, dvrb_prb(25, false, v, 0), want25_s0[v]);
		CHECK(dvrb_prb(25, false, v, 1) == (want25_s0[v] + 12) % 24, "25 PRB v=%d slot 1: got %d, want %d",
		      v, dvrb_prb(25, false, v, 1), (want25_s0[v] + 12) % 24);
		/* Passing second=true below 50 PRB must still use gap 1. */
		CHECK(dvrb_prb(25, true, v, 0) == want25_s0[v], "25 PRB second=true diverged at v=%d", v);
	}
	printf("%s\n", fails ? "FAIL" : "PASS");
	return fails != 0;
}
