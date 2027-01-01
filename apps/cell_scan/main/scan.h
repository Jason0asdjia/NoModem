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
	int tdd_config, tdd_ssp; /* TDD: UL/DL configuration 0..6 and special subframe pattern 0..8; else -1 */
	int schedule_at; /* the bit of SIB1 where its schedulingInfoList starts */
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
	uint8_t prio[4]; /* `prio on`: 1 + the cell reselection priority of SIB3, 5, 6 and 7; 0: not read, or none in it */
};

#define SCAN_CELLS_MAX 32
#define SCAN_XTAL_MAX_PPB 25000 /* boards are about 10 ppm off; beyond 25 the raster point may be the wrong one */
/* Scan [lo, hi] kHz ranges in steps of step kHz (100: the whole raster); the cells (by frequency) into out, their count. The PSS search
 * spans +-shifts x 4.9 kHz (CS_SHIFTS_WIDE: an unknown crystal) and narrows once a MIB gives the crystal. */
int scan_run(const int32_t (*ranges)[2], int nranges, int step, int shifts, struct cell *out, int max);
/* Signal meter: a line per PSS round (about a second) for cell pci (-1: the strongest) at khz until a key comes. */
void scan_lock(int32_t khz, int pci, int shifts);
/* Synthetic cells through the search on the chip: wrong ones, time per burst. */
void scan_selftest(void);
/* Non-zero: the scan prints each burst (power, PSS per root), each SSS verdict and each MIB try (`diag`). */
extern int scan_diag;
/* The frames of the cell just read: frame c->sfn starts at cycle frame_start. */
struct scan_clock {
	uint64_t frame_start;
	struct esp_sdr_rx_burst *b;
	struct lte20_cell *wide;	/* a 15 or 20 MHz cell, else NULL */
};
/* The system information message in subframe ms from frame_start on (at least 3 ms ahead): its bytes, or 0 or less. */
int scan_si(const struct scan_clock *clock, uint32_t ms, uint8_t *out, size_t size);
/* si_prio_read (si_prio.c) reads the priorities into c->prio, 10 s at most; true: a key was pressed. scan_prio is called
 * after each SIB1 of a scan: NULL, or si_prio_read after `prio on`. */
typedef bool scan_prio_fn(struct cell *c, const uint8_t *sib1, int size, const struct scan_clock *clock);
extern scan_prio_fn *scan_prio, si_prio_read;
/* Memory and the PHY worker. mem: SCAN_FLOATS of the caller's, aligned to 8 bytes, or NULL (the heap). 0 or -errno. */
#define SCAN_FLOATS (CS_PSS_FLOATS + 4 * 1024 + CS_PSS_REFS)
int scan_init(float *mem);
/* pss_init()'s w (CS_PSS_FLOATS) and 4 * 1024 floats: free between scans. */
extern float *scan_work[2];
int scan_tune(int32_t khz);
/* A burst at the first at + k * period_ms at least 2 ms ahead, on a clock that runs ppb high; *t0: its start (cycles).
 * 0 or -errno. */
int scan_capture(enum esp_sdr_rate rate, uint64_t at, uint32_t period_ms, int32_t ppb, struct esp_sdr_rx_burst *b, uint64_t *t0);
/* The 5G NR cells of a band (0: every band in reach) or at khz (0: the band): SSB, PCI, MIB; printed. */
void nr_scan(int band, int32_t khz, bool xtal_known);
/* What the last one found. */
struct nr_found {
	int32_t khz;		/* the SSB's centre */
	int band, u;		/* u: its subcarriers / 15 kHz */
	struct nr_cell c;
	uint64_t t_pss;		/* cycle count at c.at */
	int32_t ppb;		/* the cell's milliseconds are this much longer than the board's */
	float hz;		/* the cell's frequency less what the radio was asked for */
};
const struct nr_found *nr_scan_found(int *n);

/* The crystal: the strongest cell's offset measured again (4 subframes); 0 and *ppb, or -1 (no cell with a MIB). */
int scan_xtal_measure(const struct cell *cells, int n, int32_t *ppb, int *which);
void scan_print(const struct cell *c, int n);
#endif
