/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The radio under dect_link.h: one frequency, turns without a retune. Measured: 39 us from the last sample sent until it hears, 36 from hearing to sending. */
#include "dect_link.h"
#include "esp_sdr_priv.h"

enum { us = 240, lead = 150 /* us: the turn begins so much before the first sample, if there is time */, least = 60 /* with less it is not tried */ };
int32_t dect_air_spare_us = lead;

uint64_t dect_air_now(void) { return sdr_cycles64(); }
uint32_t *dect_air_bank(int bank) { size_t words; return esp_sdr_dac_buf(bank, &words); }
void dect_air_wait(uint64_t until)
{
	const int64_t left = (int64_t)(until - sdr_cycles64());
	if (left > 0) sdr_sleep_us((uint32_t)(left / us));
}

int dect_air_start(int32_t khz, int32_t ppb, int gain, int step, float *residual_hz)
{
	int rc = esp_sdr_init();
	esp_sdr_fofs_khz = khz % 1000;
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_set_freq((uint32_t)khz / 1000);
	if (rc == 0) rc = esp_sdr_rx_set_gain(gain);
	if (rc == 0) rc = esp_sdr_tx_set_gain(step);
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_tx_set_lpf(0, 0);
	esp_sdr_turn_retune = false, esp_sdr_turn_settle_us = 0;
	sdr_sleep_ms(20);	/* the PHY may say that its first calibration took too long: once more */
	if (rc == 0) rc = esp_sdr_set_freq((uint32_t)khz / 1000);
	*residual_hz = (float)esp_sdr_get_lo_residual_hz();
	return rc;
}

int dect_air_tune(int32_t ppb, float *residual_hz)
{
	const int rc = esp_sdr_set_freq_corr_ppb(ppb);
	*residual_hz = (float)esp_sdr_get_lo_residual_hz();
	return rc;
}

int dect_air_hear(uint64_t at, int count, const uint32_t **words, uint64_t *first)
{
	struct esp_sdr_rx_burst b;
	if (at < sdr_cycles64()) return -ETIME;
	dect_air_wait(at - 200 * us);
	const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, (size_t)count, &b, at, 1000, first);
	*words = esp_sdr_rx_burst_words();
	return rc;
}

_Static_assert(DECT_AIR_NONE == SENTINEL, "what the driver looks for at the banks' ends");
void dect_air_clear(void)
{
	for (int k = 1; k < 3; k++)
		for (uint32_t *w = dect_air_bank(k), *const end = w + 16384; w < end;) *w++ = DECT_AIR_NONE;
}
int dect_air_long(uint64_t at, struct esp_sdr_rx_span *all)
{
	if (at < sdr_cycles64()) return -ETIME;
	dect_air_wait(at - 600 * us);	/* it fills a bank first: 0.3 ms */
	return esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX, at, 1000, NULL, NULL, all);
}

#ifdef CONFIG_DECT_ALLOW_TX
_Static_assert(DECT_AIR_HOLE == ESP_SDR_SEAM_CYCLES / 6, "the hole between two banks");
static enum esp_sdr_tx_slot then(void *user, uint32_t k, uint32_t deadline) { return (void)deadline, k == 0 && *(int *)user ? ESP_SDR_TX_SLOT_PLAY : ESP_SDR_TX_SLOT_STOP; }
int dect_air_send(int bank, int words, int tail, uint64_t at)
{
	size_t counts[3] = {(size_t)words, (size_t)words, (size_t)words};
	if (tail) counts[(bank + 1) % 3] = (size_t)tail;
	struct esp_sdr_tx_stream_stats st = {0};
	if (at < sdr_cycles64() + least * us) return -ETIME;
	dect_air_wait(at - lead * us);
	int rc = esp_sdr_dac_begin(ESP_SDR_RATE_40MSPS);
	if (rc) return rc;
	const int32_t spare = (int32_t)((uint32_t)at - sdr_cycles32()) / us - ESP_SDR_TX_STREAM_LEAD_US;
	if (spare < dect_air_spare_us) dect_air_spare_us = spare;
	esp_sdr_tx_stream_first = (uint32_t)bank;
	rc = esp_sdr_tx_fire_stream(counts, (uint32_t)at, then, &tail, &st);
	esp_sdr_dac_end();
	return rc ? rc : st.played == 1U + !!tail ? 0 : -ETIME;
}
#else
int dect_air_send(int bank, int words, int tail, uint64_t at) { return (void)bank, (void)words, (void)tail, (void)at, -EPERM; }
#endif
