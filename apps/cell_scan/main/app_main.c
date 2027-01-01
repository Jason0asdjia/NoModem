/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: receive only. Lists the LTE cells the board hears (scan.c) and measures the board's crystal against
 * them; console commands on the "scan" task (core 1). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_rom_crc.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>

#include "board_xtal.h"
#include "lte_phy_internal.h"   /* pusch_arena_init() */

#include "lab_shell.h"
#include "lte_phy_internal.h"
#include "bands.h"
#include "nr_air.h"
#include "scan.h"
#include "sdr_os.h"

#define SCAN_CORE 1
#define P sdr_console_printf

static const char build_stamp[] = LTE_BUILD_STAMP;
static struct cell g_cells[SCAN_CELLS_MAX];
static int g_n = -1;		/* cells of the last scan, -1: none yet */
static bool g_stored;		/* the crystal value came from NVS */
static bool g_nr_sib1;		/* PSRAM found: shared NR SIB1 path ready */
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
	int32_t ppb;
	int which;
	if (scan_xtal_measure(g_cells, g_n, &ppb, &which) != 0) return;
	if (labs(ppb) > SCAN_XTAL_MAX_PPB) {
		P("crystal: %ld ppb is beyond +-%d ppm: not used (check the board, or scan with `ppb` set near it)\n",
		  (long)ppb, SCAN_XTAL_MAX_PPB / 1000);
		return;
	}
	g_stored = board_xtal_store(ppb) == 0;	/* a point of its curve over the temperature */
	P("crystal: %ld ppb (cell at %ld.%ld MHz, PCI %d)%s\n", (long)ppb, (long)(g_cells[which].khz / 1000),
	  (long)(g_cells[which].khz % 1000 / 100), g_cells[which].pci, g_stored ? ", stored" : ", NOT stored (NVS error)");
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
		char *end;
		const long band = strtol(w[1], &end, 10);
		if (end == w[1] || *end || band < 1) {
			P("scan: '%s' is not a band number (scan [band | from to], e.g. scan 1 or scan 2110 2170)\n", w[1]);
			return;
		}
		if (!scan_band_range(band, r[0])) {
			P("scan: band %ld is out of this radio's reach or not in the list; a range works too, e.g. scan 2496 2690\n",
			  band);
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
		if (*end != '\0' || v < -ESP_SDR_FREQ_CORR_MAX_PPB || v > ESP_SDR_FREQ_CORR_MAX_PPB) {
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
	} else if (n == 1) {
		if (board_xtal_load(&ppb) == 0)
			P("xtal: %ld ppb (stored)\n", (long)ppb);
		else
			P("xtal: nothing stored yet; a scan that finds a cell measures it\n");
	} else {
		P("usage: xtal [set <ppb> | clear]\n");
	}
}

static void read_nr_sib1(void)
{
	int count;
	const struct nr_found *cells = nr_scan_found(&count);
	for (int i = 0; i < count; i++) {
		const struct nr_found *f = &cells[i];
		if (!f->c.mib) continue;
		if (f->u != 1 || f->c.scs != 15) {
			P("SIB1: PCI %d: shared receiver requires 15 kHz SCS\n", f->c.pci);
			continue;
		}
		struct nr_air link = {.camp = {
			.ssb_khz = f->khz, .pci = f->c.pci, .ssb = f->c.ssb,
			.kssb = f->c.kssb, .coreset0 = f->c.coreset0, .ss0 = f->c.ss0,
			.first_pilot = f->c.dmrs,
		}};
		uint8_t block[NR_AIR_SIB1_BYTES];
		const int rc = nr_air_start(&link, f->t_pss, f->c.sfn, f->c.half, f->hz,
					    esp_sdr_get_freq_corr_ppb());
		_Static_assert(CS_PSS_FLOATS * sizeof(float) >= NR_SOFT, "scan_work[0] holds NR soft bits");
		const int bytes = rc ? rc : nr_air_read_sib1(&link, 200, (int8_t *)scan_work[0], block, sizeof(block));
		esp_sdr_fastlock_enable(0); /* The scanner tunes between whole MHz. */
		if (bytes <= 0) {
			P("SIB1: PCI %d: not read (%d; CORESET0 %d, SS0 %d)\n",
			  f->c.pci, bytes, f->c.coreset0, f->c.ss0);
			continue;
		}
		if (!nr_sib1_message(block, (size_t)bytes)) {
			P("SIB1: PCI %d: CRC-valid system information was not SIB1\n", f->c.pci);
			continue;
		}
		const unsigned long checksum = esp_rom_crc32_le(0, block, (uint32_t)bytes);
		struct nr_sib1 sib;
		const bool supported = nr_sib1_parse(block, (size_t)bytes, &sib) == 0;
		char plmn[24] = "";
		if (sib.networks > 0 && sib.mcc >= 0 && sib.mnc_digits >= 2 && sib.mnc_digits <= 3)
			snprintf(plmn, sizeof(plmn), ", PLMN %03d/%0*d", sib.mcc, sib.mnc_digits, sib.mnc);
		if (supported)
			P("SIB1: PCI %d: %d CRC-valid bytes, checksum %08lx%s, %d PLMN(s)\n",
			  f->c.pci, bytes, checksum, plmn, sib.networks);
		else
			P("SIB1: PCI %d: %d CRC-valid bytes, checksum %08lx%s, unsupported fields\n",
			  f->c.pci, bytes, checksum, plmn);
	}
}

/* nr | nr <band> | nr <MHz> [sib1] */
static void cmd_nr(char **w, int n)
{
	char *end;
	const float v = n > 1 ? strtof(w[1], &end) : 0.0f;
	if ((n > 1 && (end == w[1] || *end || !isfinite(v) || v < 0.0f || v > 3000.0f)) ||
	    (n == 3 && (v < 1000.0f || strcmp(w[2], "sib1")))) {
		P("usage: nr [band | MHz [sib1]]\n");
		return;
	}
	if (n == 3 && !g_nr_sib1) {
		P("SIB1: needs a board with PSRAM\n");
		return;
	}
	nr_scan(v < 1000.0f ? (int)v : 0, v < 1000.0f ? 0 : (int32_t)lroundf(v * 1000.0f), g_stored);
	if (n == 3) read_nr_sib1();
}

/* The commands that need the radio or the scan buffers (scan_init). */
static bool needs_radio(const char *c)
{
	return !strcmp(c, "scan") || !strcmp(c, "nr") || !strcmp(c, "lock") || !strcmp(c, "selftest") ||
	       !strcmp(c, "diag") || !strcmp(c, "gain");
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
	else if (!strcmp(w[0], "nr") && n <= 3) cmd_nr(w, n);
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
	else if (!strcmp(w[0], "prio") && n <= 2) { /* SIB3/5/6/7 priorities after SIB1, off by default */
		if (n == 2) scan_prio = !strcmp(w[1], "on") ? si_prio_read : NULL;
		P("prio %s\n", scan_prio ? "on (up to 10 s more for each cell)" : "off");
	}
	else if (!strcmp(w[0], "gain") && n == 2) P("gain %s: %d\n", w[1], esp_sdr_rx_set_gain(atoi(w[1])));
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
	board_xtal_watch(ppb, NULL);	/* a measured value is stored for the crystal's temperature */
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	/* About 21 MHz wide: a 20 MHz cell passes. At 0 (69 MHz) carriers 16 and 32 MHz away fold onto the PBCH. */
	if (rc == 0) rc = esp_sdr_rx_set_lpf(32);
	if (rc == 0) rc = esp_sdr_rx_set_gain(40);
	if (rc == 0) {
		float *work = NULL;
		if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0) {
			/* Keep the scan workspace in PSRAM so the shared NR receiver and PHY worker fit. */
			work = heap_caps_aligned_alloc(16, SCAN_FLOATS * sizeof(*work),
						       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
			if (work) {
				nr_front_init();
				g_nr_sib1 = true;
			}
		}
		rc = scan_init(work);
	}
	g_start_rc = rc;
	if (rc != 0) P("cell_scan: start failed (%d)\n", rc);
	else P("cell_scan: ready; crystal %ld ppb (%s). Commands: scan [band | from to], nr [band | MHz [sib1]], lock <MHz> [PCI], "
	       "xtal [set <ppb> | clear], selftest, diag <MHz>, prio [on | off]\n", (long)ppb, g_stored ? "stored" : "not measured yet");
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
