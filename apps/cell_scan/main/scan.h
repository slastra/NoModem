/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: the scan (scan.c) and SIB1's fields (sib1.c). */
#ifndef SCAN_H_
#define SCAN_H_

#include <stdbool.h>
#include <stdint.h>

#include <esp_sdr/esp_sdr_rx.h>

#include "cell_search.h"

struct sib1_info {
	int nplmn, band;
	struct {
		int mcc, mnc, mnc_digits;
	} plmn[6];
	unsigned tac, cell_id;
	bool barred, tdd;
};
int sib1_cell(const uint8_t *b, int size, struct sib1_info *out);

struct cell {
	int32_t khz;		/* the raster point */
	int pci, sf, band;
	enum cs_layout layout;
	float signal_db, snr_db, cfo_hz, sss;
	uint64_t t_pss;		/* cycle count at the PSS's useful part (subframe sf) */
	int nprb, ports, sfn;	/* nprb 0: no MIB */
	int32_t ppb;		/* the crystal value this cell gives (with a MIB) */
	bool xtal_ok;		/* ppb from the CRS sync (precise), not only the PSS */
	bool weak;		/* a weak SSS: kept only with a MIB */
	bool sib1;
	bool sib1_no_mem; /* 15/20 MHz: no memory for the decoder (no PSRAM) */
	struct sib1_info si;
};

#define SCAN_CELLS_MAX 32
#define SCAN_XTAL_MAX_PPB 25000 /* boards are about 10 ppm off; beyond 25 the raster point may be the wrong
				 * one: then every cell shows 100 kHz off, and the error seems to change with
				 * the frequency. Set the real value with `xtal set`; from there this is the most
				 * a scan may move it. */
/* Scan [lo, hi] kHz ranges in steps of step kHz (100: the whole raster); the cells (by frequency) into out, their count. The PSS search
 * spans +-shifts x 4.9 kHz (CS_SHIFTS_WIDE: an unknown crystal) and narrows once a MIB gives the crystal. */
int scan_run(const int32_t (*ranges)[2], int nranges, int step, int shifts, struct cell *out, int max);
/* Signal meter: a line per PSS round (about a second) for cell pci (-1: the strongest) at khz until a key comes. */
void scan_lock(int32_t khz, int pci, int shifts);
/* Synthetic cells through the search on the chip: wrong ones, time per burst. */
void scan_selftest(void);
/* Non-zero: the scan prints each burst (power, PSS per root), each SSS verdict and each MIB try (`diag`). */
extern int scan_diag;
/* Memory and the PHY worker. mem: SCAN_FLOATS of the caller's, aligned to 8 bytes, or NULL (the heap). 0 or -errno. */
#define SCAN_FLOATS (2 * CS_PSS_FLOATS + 4 * 1024)
int scan_init(float *mem);
/* pss_init()'s w (CS_PSS_FLOATS) and 4 * 1024 floats: free between scans. */
extern float *scan_work[2];
int scan_tune(int32_t khz);
/* A burst at the first at + k * period_ms at least 2 ms ahead, on a clock that runs ppb high; *t0: its start (cycles).
 * 0 or -errno. */
int scan_capture(enum esp_sdr_rate rate, uint64_t at, uint32_t period_ms, int32_t ppb, struct esp_sdr_rx_burst *b, uint64_t *t0);
/* The 5G NR cells of a band (0: every band in reach) or at khz (0: the band): SSB, PCI, MIB; printed. */
void nr_scan(int band, int32_t khz, bool xtal_known);
/* The band of a downlink frequency (the common one when bands overlap), 0 if none. */
int scan_band(int32_t khz);

/* Add up the soft bits of the SIB1 copies that fail (four redundancy versions in 80 ms, the same block again after). */
extern bool scan_combine;
/* Look again, over several half frames, at PSS peaks whose cell one burst does not tell. */
extern bool scan_follow;
/* Independent PSS looks at the raster points where carriers usually are. */
extern int scan_looks;

/* Receive gain index and analog low-pass code. The 16 MS/s captures fold in what is 16, 32 and 48 MHz away, noise
 * too, so the filter is narrow: with gain 40 and the widest filter (0), one weak cell measured 5 dB lower SNR. */
enum { SCAN_RX_GAIN = 52, SCAN_RX_LPF = 48 };

/* The crystal: the strongest cell's offset measured again (4 subframes); 0 and *ppb, or -1 (no cell with a MIB). */
int scan_xtal_measure(const struct cell *cells, int n, int32_t *ppb, int *which);
void scan_print(const struct cell *c, int n);
#endif
