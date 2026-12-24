/* SPDX-License-Identifier: AGPL-3.0-or-later
 * cc -O2 -Wall -Wextra -Werror -o /tmp/dvrb_test dvrb_test.c && /tmp/dvrb_test */
#include <stdio.h>
#include <string.h>

#include "../lte20_dvrb.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
	static const int widths[] = {75, 100};

	for (int w = 0; w < 2; w++) {
		const int n = widths[w];

		CHECK(1 + dci1c_riv_bits(n) + 5 == (n == 100 ? 15 : 14), "%d PRB: 1C has %d bits", n, 6 + dci1c_riv_bits(n));
		for (int g = 0; g < 2; g++) {
			const int count = dvrb_count(n, g), unit = dvrb_unit(n, g), steps = count / 4;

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

					CHECK(dci1c_blocks(n, g, riv, &start, &len) && start == 4 * s && len == 4 * l,
					      "%d PRB gap %d riv %d: %d+%d, want %d+%d", n, g + 1, riv, start, len, 4 * s, 4 * l);
				}
			}
		}
	}
	printf("%s\n", fails ? "FAIL" : "PASS");
	return fails != 0;
}
