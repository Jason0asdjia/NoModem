/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See umts_tx.h: the burst through the driver's transmit stream. The phone's only file with transmit calls: built only with UMTS_PHONE_ALLOW_TX. */
#include "umts_tx.h"

#include <errno.h>

#include <esp_sdr/esp_sdr_tx.h>

#include "sdr_os.h"

static struct {
	const struct umts_burst *b;
	uint32_t *bank[3];
	bool on[3], open;
	int64_t run, last;              /* when the run's first burst was made; when the last one was */
} f = {.last = -2 * TX_PAUSE_US};

/* Called by the driver once bank k plays: makes bank k + 2 and says whether bank k + 1 is sent (a bank with nothing in it is not). */
static WCDMA_HOT enum esp_sdr_tx_slot next_bank(void *user, uint32_t k, uint32_t deadline)
{
	(void)user, (void)deadline;
	if (k + 1U >= TX_BANKS) return ESP_SDR_TX_SLOT_STOP;
	f.on[(k + 2U) % 3U] = k + 2U < TX_BANKS && umts_burst_bank(f.b, k + 2U, f.bank[(k + 2U) % 3U]);
	return f.on[(k + 1U) % 3U] ? ESP_SDR_TX_SLOT_PLAY : ESP_SDR_TX_SLOT_SKIP;
}

int umts_fire_open(int step, const struct umts_burst *b)
{
	const int64_t now = esp_timer_get_time();
	size_t words;
	int rc = step < 0 || step > TX_STEP_MAX ? -EINVAL : 0;

	if (now - f.last > TX_PAUSE_US) f.run = now;            /* a new run */
	if (rc == 0 && (now - f.last < TX_APART_US || now - f.run > TX_RUN_US)) rc = -EPERM;
	if (rc == 0) rc = esp_sdr_tx_set_gain(step);
	if (rc == 0) rc = esp_sdr_tx_set_lpf(0, 0);             /* the widest, as every app of the code base sets it */
	if (rc == 0) rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, WCDMA_UL_MHZ);
	if (rc) return rc;
	f.open = true, f.last = now, f.b = b;
	for (int i = 0; i < 3; i++) {
		f.bank[i] = esp_sdr_tx_loop_buf(i, &words);
		if (!f.bank[i] || words < TX_PLAYED + 10) return -EFAULT;
	}
	esp_sdr_tx_cpu_own();
	for (unsigned k = 0; k < 2; k++) f.on[k] = umts_burst_bank(b, k, f.bank[k]);
	return 0;
}

int umts_fire(uint32_t target_cycle)
{
	const size_t counts[3] = {TX_PLAYED, TX_PLAYED, TX_PLAYED};
	struct esp_sdr_tx_stream_stats s = {0};
	const int rc = f.open ? esp_sdr_tx_fire_stream(counts, target_cycle, next_bank, NULL, &s) : -EAGAIN;

	return rc ? rc : s.late ? -EIO : 0;
}

void umts_fire_close(void)
{
	if (f.open) esp_sdr_tx_loop_end_on(WCDMA_DL_MHZ);
	f.open = false;
}
