/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <limits.h>
#include <math.h>
#include <stdlib.h>

#include "lte_ue_priv.h"

/* The last SIB2 read, keyed on SIB1's value tag (36.331 5.2.1.3). */
static struct {
	bool valid;
	unsigned tag;
	struct esp_sdr_sib2_rach rach;
} sib2_cache;

/* *off: how far the clock was off, in samples (NULL: nobody asks). */
static int capture_si(struct esp_sdr_rx_burst *burst, uint64_t expected, int *start, int *off)
{
	uint64_t at = expected - 20 * cycles_per_us;
	int64_t wait_us = ((int64_t)at - (int64_t)sdr_cycles64()) / cycles_per_us;
	if (wait_us > 1800) sdr_sleep_us(wait_us - 1200);
	if (sdr_cycles64() >= at) return -ETIME;
	uint64_t observed;
	int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, burst, at, 5000, &observed);
	if (ret == 0) {
		int nominal = lround(((int64_t)expected - (int64_t)observed) / LTE_DL_CYCLES_PER_SAMPLE);
		*start = esp_sdr_dl_refine_cp(burst->words, burst->count, nominal);
		if (off) *off = *start - nominal;
	}
	return ret;
}

/* Offset from the anchor to the next opportunity with at least 2 ms lead. */
static unsigned next_subframe(uint64_t anchor, unsigned interval, unsigned phase)
{
	uint64_t earliest = sdr_cycles64() + 2 * cycles_per_subframe;
	unsigned first = earliest > anchor ? (earliest - anchor + cycles_per_subframe - 1) / cycles_per_subframe : 0;
	return first + (interval + phase - first % interval) % interval;
}

/* The cell's subframe on our cycle counter: the crystal's stored error, and what the CFO shows of it beyond that. */
static void set_clock(float cfo)
{
	cycles_per_subframe = 1000 * cycles_per_us + (int)lroundf(((float)esp_sdr_get_freq_corr_ppb() - cfo * 1000.0f / cell_dl_mhz) *
								  (cycles_per_us * 1e-6f));
}

/* A weak cell gives 0.55 to 0.8, noise less than 0.3; the MIB has its own CRC. */
static const float sync_min = 0.5f;

/* The receive gain by the level of a subframe with a signal: 40 counts rms leave room for a full cell's peaks. An index is about
 * 1 dB from 35 to 76. True: changed, the subframe is to be taken again. */
static bool set_gain(uint8_t *gain)
{
	const int wanted = CLAMP(*gain + (int)lroundf(20.0f * log10f(40.0f / esp_sdr_dl_level())), 35, 70);
	if (abs(wanted - *gain) < 4) return false;
	return esp_sdr_rx_set_gain(*gain = (uint8_t)wanted) == 0;
}

static int find_mib(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	uint64_t observed;
	uint64_t anchor = 0;
	for (unsigned attempt = 0; attempt < 10; attempt++) {	/* the S3 tower's CRS is in 3 subframes of 10 */
		int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, burst, 0, 0, &observed);
		if (ret != 0) return ret;
		int start, sf;
		float coherence;
		if (esp_sdr_dl_get_pci() < 0 && esp_sdr_dl_find_pci(burst->words, (int)burst->count) != 0) continue;
		if (esp_sdr_dl_sync(burst->words, burst->count, &start, &sf, &coherence, NULL) == 0 &&
		    coherence >= sync_min && fabsf(esp_sdr_dl_get_cfo()) <= (float)S3_LTE_SYNC_CFO_MAX_HZ) {
			set_clock(esp_sdr_dl_get_cfo());
			anchor = observed + (int64_t)lround(start * LTE_DL_CYCLES_PER_SAMPLE) - sf * cycles_per_subframe;
			break;
		}
	}
	if (!anchor) return -ENOMSG;
	for (unsigned attempt = 0; attempt < 8; attempt++) {
		uint64_t expected = anchor + next_subframe(anchor, 10, 0) * (uint64_t)cycles_per_subframe;
		int start;
		if (capture_si(burst, expected, &start, NULL) != 0) continue;
		/* The CFO from this whole subframe: the first sync's is up to hundreds of Hz off when its capture was cut. */
		int again, sf;
		float coherence;
		if (esp_sdr_dl_sync(burst->words, burst->count, &again, &sf, &coherence, NULL) != 0 || sf != 0 ||
		    coherence < sync_min) continue;
		set_clock(esp_sdr_dl_get_cfo());
		if (attempt < 3 && set_gain(&lte_ue_get()->rx_gain)) continue;
		info->cfo = esp_sdr_dl_get_cfo();	/* before a SIB1 fallback's own sync overwrites it */
		struct esp_sdr_mib mib;
		if (esp_sdr_mib_decode(burst->words, burst->count, start, &mib) != 1) continue;
		if (mib.nprb != 50) return lte_wrong_width(mib.nprb);
		if (mib.ports != 2 || mib.phich_ext) return -ENOTSUP;
		if (esp_sdr_cell_regs_build(esp_sdr_dl_get_pci(), mib.phich_res, mib.phich_ext) != 0) return -ENOMEM;
		info->frame_start = expected;
		info->sfn = mib.sfn;
		return 0;
	}
	return -ENOMSG;
}

/* The cell's number is looked for (about half a second a capture) only while none is known; one whose MIB
 * fails three times is forgotten: another cell may be there now. */
static int read_mib(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	static uint8_t misses;
	const int ret = find_mib(info, burst);
	misses = ret == -ENOMSG ? misses + 1U : 0;
	if (misses >= 3U) {
		misses = 0;
		esp_sdr_dl_set_pci(-1);
	}
	return ret;
}

static int read_sib1(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	unsigned phase = (info->sfn % 2) * 10 + 5;
	for (unsigned attempt = 0; attempt < 8; attempt++) {
		uint64_t expected = info->frame_start + next_subframe(info->frame_start, 20, phase) *
			(uint64_t)cycles_per_subframe;
		int start;
		if (capture_si(burst, expected, &start, NULL) != 0) continue;
		uint8_t payload[64];
		int len = esp_sdr_si_from_capture(burst->words, burst->count, start, 5, payload, sizeof(payload));
		if (len <= 0 && esp_sdr_sib1_from_capture(burst->words, burst->count, payload) == 1) len = 32;
		if (len > 0 && esp_sdr_sib1_parse(payload, len, &info->sib1) == 0) {
			return info->sib1.tdd || info->sib1.barred ? -ENOTSUP : 0;
		}
	}
	return -ENOMSG;
}

static int read_sib2(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	unsigned period = info->sib1.si_period_frames * 10;
	unsigned phase = (period - info->sfn * 10 % period) % period;
	unsigned window = info->sib1.si_window_ms;
	enum { recorded_offset = 2, preferred_attempts = 3 };
	/* SIB2's window starts at subframe 0: retry the observed offset in consecutive SI periods, then the rest of the
	 * window. */
	for (unsigned i = 0; i < window + preferred_attempts - 1; i++) {
		unsigned delta = i < preferred_attempts ? 0 : i - preferred_attempts + 1;
		unsigned offset = (recorded_offset + delta) % window;
		if (offset % 20 == 5) continue; /* An even-frame SF5 carries SIB1. */
		unsigned frame_offset = next_subframe(info->frame_start, period, (phase + offset) % period);
		uint64_t expected = info->frame_start + frame_offset * (uint64_t)cycles_per_subframe;
		int start;
		if (capture_si(burst, expected, &start, NULL) != 0) continue;
		uint8_t payload[96];
		int len = esp_sdr_si_from_capture(burst->words, burst->count, start, offset % 10, payload, sizeof(payload));
		if (len <= 0) continue;
		int ret = esp_sdr_sib2_parse(payload, len, &info->rach);
		if (ret == 0 || ret == -ENOTSUP) return ret;
	}
	return -ENOMSG;
}

/* At rest: the cell's clock, from its MIB, then from every page's subframe. */
static struct {
	bool on;
	uint8_t silent;	/* pages' subframes in a row whose cell was not there, or tries for a MIB */
	struct s3_lte_system_info info;
} rest;

bool phy10_rest(struct lte_ue *ue, unsigned id, const uint8_t tmsi[5])
{
	enum { near_sf = 40, silent_max = 16, search_every = 50 };
	struct esp_sdr_rx_burst burst;
	int start, off = 0;
	if (!rest.on) {
		if (rest.silent++ % search_every || !sib2_cache.valid || esp_sdr_set_freq(cell_dl_mhz) == -EINVAL) return false;
		rest.on = read_mib(&rest.info, &burst) == 0;
		rest.silent = rest.on ? 0 : rest.silent;
		return false;
	}
	const unsigned n = next_subframe(rest.info.frame_start, 1, 0);
	const unsigned wait = esp_sdr_paging_wait(&sib2_cache.rach, id, (rest.info.sfn + n / 10U) % 1024U, n % 10U), at = n + wait;
	if (wait > near_sf) return false;
	if (capture_si(&burst, rest.info.frame_start + at * (uint64_t)cycles_per_subframe, &start, &off) != 0) return false;
	/* At rest the board cools down and its crystal moves, a kHz in a minute: followed here, or the pages cannot be read. */
	const float was = esp_sdr_dl_get_cfo();
	float coherence;
	const bool there = esp_sdr_dl_track_cfo(burst.words, (int)burst.count, start, (int)(at % 10U), &coherence) == 0 && coherence >= sync_min;
	if (there) set_clock(esp_sdr_dl_get_cfo());
	else esp_sdr_dl_set_cfo(was);
	rest.silent = there ? 0 : rest.silent + 1U;
	if (rest.silent >= silent_max) rest.on = false;
	if (there) rest.info.frame_start += (uint64_t)(at / 10U * 10U) * cycles_per_subframe + (int64_t)lround(off * LTE_DL_CYCLES_PER_SAMPLE), rest.info.sfn = (rest.info.sfn + at / 10U) % 1024U;
	uint8_t page[96];
	const int size = esp_sdr_common_from_capture(burst.words, (int)burst.count, start, (int)(at % 10U), 0xfffe, page, sizeof(page));
	if (size > 0) lte_print(ue, "lte: a page of %d bytes", size);
	return size > 0 && esp_sdr_paged(page, (size_t)size, tmsi);
}

int s3_lte_read_system_info(struct lte_ue *ue, struct s3_lte_system_info *info)
{
	struct esp_sdr_rx_burst burst;
	rest.on = false, rest.silent = 0;
	int ret = read_mib(info, &burst);
	if (ret != 0) {
		lte_print(ue, "LTE MIB acquisition result=%d", ret);
		lte_note(ue, LTE_NOTE_SI_MIB);
		return ret;
	}
	ret = read_sib1(info, &burst);
	if (ret != 0) {
		lte_print(ue, "LTE SIB1 acquisition result=%d", ret);
		lte_note(ue, LTE_NOTE_SI_SIB1);
		return ret;
	}
	if (sib2_cache.valid && sib2_cache.tag == info->sib1.si_value_tag) {
		info->rach = sib2_cache.rach;
	} else {
		ret = read_sib2(info, &burst);
		if (ret != 0) {
			lte_print(ue, "LTE SIB2 acquisition result=%d", ret);
			lte_note(ue, LTE_NOTE_SI_SIB2);
			return ret;
		}
		sib2_cache.valid = true;
		sib2_cache.tag = info->sib1.si_value_tag;
		sib2_cache.rach = info->rach;
	}
	/* The PRACH is timed from the MIB's frame: a fresh one after a long search for SIB2. */
	return sdr_cycles64() - info->frame_start > 1000ULL * cycles_per_subframe ? read_mib(info, &burst) : 0;
}
