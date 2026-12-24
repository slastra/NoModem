/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: receive only. Lists the LTE cells the board hears (scan.c) and measures the board's crystal against
 * them; console commands on the "scan" task (core 1). */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_idf_version.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>

#include "board_xtal.h"
#include "lte_phy_internal.h"   /* pusch_arena_init() */

#include "lab_shell.h"
#include "lte_phy_internal.h"
#include "light.h"
#include "scan.h"
#include "sdr_os.h"

#define SCAN_CORE 1
#define P sdr_console_printf

static const char build_stamp[] = LTE_BUILD_STAMP;
static struct cell g_cells[SCAN_CELLS_MAX];
static int g_n = -1;		/* cells of the last scan, -1: none yet */
static bool g_stored;		/* the crystal value came from NVS */
static int g_start_rc = -1;	/* scan_task's start: 0 once the radio and the scan buffers are up */

/* Every FDD band the radio reaches (1840-2780 MHz), as kHz ranges. */
static const int32_t all_ranges[][2] = {
	{1840000, 1880000}, {1930000, 2020000}, {2110000, 2200000}, {2350000, 2360000}, {2620000, 2690000},
};

static int32_t mhz_to_khz(const char *s) { return (int32_t)lroundf(strtof(s, NULL) * 10.0f) * 100; }

/* After a scan: the crystal measured again on the strongest cell; stored when new or off by more than the tolerance
 * (cells drift a little). Flash is written here, with the radio idle. */
static void calibrate(void)
{
	enum { tolerance_ppb = 1000 };
	int32_t ppb, stored;
	int which;
	if (scan_xtal_measure(g_cells, g_n, &ppb, &which) != 0) return;
	const bool have = board_xtal_load(&stored) == 0;
	if (labs(ppb - (have ? stored : 0)) > SCAN_XTAL_MAX_PPB) {
		P("crystal: %ld ppb is more than %d ppm from the value before: not used (check the board, or scan with `ppb` set near it)\n",
		  (long)ppb, SCAN_XTAL_MAX_PPB / 1000);
		return;
	}
	const bool store = !have || labs(stored - ppb) > tolerance_ppb;
	P("crystal: %ld ppb (cell at %ld.%ld MHz, PCI %d)", (long)ppb, (long)(g_cells[which].khz / 1000),
	  (long)(g_cells[which].khz % 1000 / 100), g_cells[which].pci);
	if (!store) {
		P(", stored %ld ppb is within %d ppb: kept\n", (long)stored, tolerance_ppb);
		ppb = stored;
	} else {
		g_stored = board_xtal_store(ppb) == 0;
		P("%s\n", g_stored ? ", stored" : ", NOT stored (NVS error)");
	}
	(void)esp_sdr_set_freq_corr_ppb(ppb);
}

/* scan | scan <band> | scan <from MHz> <to MHz> */
static void cmd_scan(char **w, int n)
{
	int32_t r[1][2];
	const int32_t (*ranges)[2] = all_ranges;
	int count = sizeof(all_ranges) / sizeof(all_ranges[0]);
	if (n == 3) {
		r[0][0] = mhz_to_khz(w[1]);
		r[0][1] = mhz_to_khz(w[2]);
		ranges = (const int32_t (*)[2])r, count = 1;
	} else if (n == 2) {
		const int band = atoi(w[1]);
		r[0][0] = r[0][1] = 0;
		for (int32_t k = 1840000; k <= 2780000; k += 100)
			if (scan_band(k) == band) {
				if (!r[0][0]) r[0][0] = k;
				r[0][1] = k;
			}
		if (!r[0][0]) {
			P("scan: band %d is not an FDD band this radio reaches\n", band);
			return;
		}
		ranges = (const int32_t (*)[2])r, count = 1;
	}
	g_n = scan_run(ranges, count, 100, g_stored ? 3 : CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
	scan_print(g_cells, g_n);
	calibrate();
}

/* xtal: show stored crystal; xtal set <ppb>: store and apply; xtal clear: forget it. */
static void cmd_xtal(char **w, int n)
{
	int32_t ppb;
	if (n == 3 && !strcmp(w[1], "set")) {
		char *end;
		const long v = strtol(w[2], &end, 10);
		if (*end != '\0' || labs(v) > ESP_SDR_FREQ_CORR_MAX_PPB) {
			P("xtal set: give the correction in ppb, within +-%d\n", ESP_SDR_FREQ_CORR_MAX_PPB);
			return;
		}
		ppb = (int32_t)v;
		const int stored = board_xtal_store(ppb);
		if (stored == 0) g_stored = true;
		P("xtal set: %ld ppb %s\n", (long)ppb, stored == 0 ? "stored and in use" : "in use, store failed");
		(void)esp_sdr_set_freq_corr_ppb(ppb);
	} else if (n == 2 && !strcmp(w[1], "clear")) {
		g_stored = false;
		(void)esp_sdr_set_freq_corr_ppb(0); /* a wrong value typed by hand must not spoil the next scan */
		P("xtal: %s\n", board_xtal_clear() == 0 ? "cleared; the next scan measures it again" : "clear failed");
	} else if (n == 3 && !strcmp(w[1], "set")) {
		char *end;
		const long v = strtol(w[2], &end, 10);
		if (end == w[2] || *end || v < -ESP_SDR_FREQ_CORR_MAX_PPB || v > ESP_SDR_FREQ_CORR_MAX_PPB) {
			P("xtal: give a whole number within +-%d ppb\n", ESP_SDR_FREQ_CORR_MAX_PPB);
		} else if (board_xtal_store((int32_t)v) != 0) {
			P("xtal: NOT stored (NVS error)\n");
		} else {
			g_stored = true;
			(void)esp_sdr_set_freq_corr_ppb((int32_t)v);
			P("xtal: %ld ppb (stored)\n", v);
		}
	} else if (n == 1) {
		if (board_xtal_load(&ppb) == 0)
			P("xtal: %ld ppb (stored)\n", (long)ppb);
		else
			P("xtal: nothing stored yet; a scan that finds a cell measures it\n");
	} else {
		P("usage: xtal [set <ppb> | clear]\n");
	}
}

/* nr | nr <band> | nr <MHz> */
static void cmd_nr(char **w, int n)
{
	const float v = n == 2 ? strtof(w[1], NULL) : 0.0f;
	nr_scan(v < 1000.0f ? (int)v : 0, v < 1000.0f ? 0 : (int32_t)lroundf(v * 1000.0f), g_stored);
}

/* The commands that need the radio or the scan buffers (scan_init). */
static bool needs_radio(const char *c)
{
	return !strcmp(c, "scan") || !strcmp(c, "nr") || !strcmp(c, "lock") || !strcmp(c, "selftest") ||
	       !strcmp(c, "diag") || !strcmp(c, "gain") || !strcmp(c, "lpf");
}

static bool run(char **w, int n)
{
	if (g_start_rc != 0 && needs_radio(w[0])) { /* a failed start leaves the buffers NULL: say so, don't crash */
		P("%s: not available, the start failed (%d); see the lines printed after reset\n", w[0], g_start_rc);
		return true;
	}
	if (!strcmp(w[0], "scan") && n <= 3) cmd_scan(w, n);
	else if (!strcmp(w[0], "lock") && (n == 2 || n == 3))
		scan_lock(mhz_to_khz(w[1]), n == 3 ? atoi(w[2]) : -1, g_stored ? 3 : CS_SHIFTS_WIDE);
	else if (!strcmp(w[0], "nr") && n <= 2) cmd_nr(w, n);
	else if (!strcmp(w[0], "xtal")) cmd_xtal(w, n);
	else if (!strcmp(w[0], "selftest")) scan_selftest();
	else if (!strcmp(w[0], "diag") && n == 2) { /* one raster point, every step printed; the crystal is not stored */
		const int32_t k = mhz_to_khz(w[1]), r[1][2] = {{k, k}};
		scan_diag = 1;
		P("diag: ppb %ld\n", (long)esp_sdr_get_freq_corr_ppb());
		g_n = scan_run(r, 1, 100, CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
		scan_diag = 0;
		scan_print(g_cells, g_n);
	}
	else if (!strcmp(w[0], "gain") && n == 2) P("gain %s: %d\n", w[1], esp_sdr_rx_set_gain(atoi(w[1])));
	else if (!strcmp(w[0], "lpf") && n == 2) P("lpf %s: %d\n", w[1], esp_sdr_rx_set_lpf(atoi(w[1])));
	else if (!strcmp(w[0], "looks") && n == 2) {
		scan_looks = atoi(w[1]) < 1 ? 1 : atoi(w[1]) > 6 ? 6 : atoi(w[1]);
		P("looks: %d\n", scan_looks);
	}
	else if (!strcmp(w[0], "follow") && n == 2) {
		scan_follow = atoi(w[1]) != 0;
		P("follow: %d\n", scan_follow);
	}
	else if (!strcmp(w[0], "combine") && n == 2) {
		scan_combine = atoi(w[1]) != 0;
		P("combine: %d\n", scan_combine);
	}
	else if (!strcmp(w[0], "ppb") && n == 2) P("ppb %s: %d\n", w[1], esp_sdr_set_freq_corr_ppb(atoi(w[1])));
	else if (!strcmp(w[0], "heap"))
		P("heap int_free=%u int_min=%u int_largest=%u psram_free=%u stack_unused=%u\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (unsigned)uxTaskGetStackHighWaterMark(NULL));
	else return false;
	return true;
}

static int no_sim(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_none(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }

static void scan_task(void *arg)
{
	(void)arg;
	P("cell_scan %s idf %s reset=%d (receive only)\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	/* Reserve the 27 KB PUSCH/MIB arena now, on the fresh heap: the S3's internal DRAM fragments after
	 * esp_sdr_init() and the arena's lazy init (first MIB decode) would then fail to find a contiguous block. */
	if (pusch_arena_init() != 0) P("cell_scan: MIB arena reserve failed\n");
	int32_t ppb = 0;
	g_stored = board_xtal_load(&ppb) == 0;
	/* The decoders' 27 KB work arena first, while the internal heap is still in one piece. */
	int rc = pusch_arena_init();
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(SCAN_RX_LPF);
	if (rc == 0) rc = esp_sdr_rx_set_gain(SCAN_RX_GAIN);
	if (rc == 0) rc = scan_init(NULL);
	light_init();
	g_start_rc = rc;
	if (rc != 0) P("cell_scan: start failed (%d)\n", rc);
	else P("cell_scan: ready; crystal %ld ppb (%s). Commands: scan [band | from to], nr [band | MHz], lock <MHz> [PCI], "
	       "xtal [set <ppb> | clear], selftest, diag <MHz>\n", (long)ppb, g_stored ? "stored" : "not measured yet");
	static const struct lab_shell shell = {build_stamp, no_sim, sim_none, sim_clear, run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(scan_task, "scan", 16384, NULL, 5, NULL, SCAN_CORE) != pdPASS)
		P("cell_scan: no memory for the task\n");
}
