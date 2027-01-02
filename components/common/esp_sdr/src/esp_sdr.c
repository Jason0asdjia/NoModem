/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here.
 *
 * Radio core (from esp-sdr receiver.c/chip.h): bring-up, the shared LO and the dump bank.
 */

#include <errno.h>
#include <string.h>

#include <esp_phy_init.h>
#include <esp_private/periph_ctrl.h>

/* Upstream helpers, used unmodified. */
#include "rx_lo.h"
#include "rx_tuning.h"

#include "esp_sdr_pll.h"
#include "esp_sdr_priv.h"

/* The three dump banks never go to the heap; radio_guard.ld keeps the static image below them. */
#include "heap_memory_layout.h"

SOC_RESERVE_MEMORY_REGION(0x3FCB0000, 0x3FCE0000, sdr_banks);

SDR_MUTEX_DEFINE(esp_sdr_lock);
bool esp_sdr_ready;
uint32_t esp_sdr_freq_mhz = CAL_CHANNEL_MHZ;
int32_t esp_sdr_fofs_khz;
int32_t esp_sdr_corr_ppb;
uint32_t esp_sdr_turn_settle_us = SDR_RETUNE_SETTLE_US;
/* Channel bandwidth flag for the vendor tuning call, 0 = 20 MHz. */
bool esp_sdr_turn_retune = true;

static bool is_channel(uint32_t mhz)
{
	return (mhz >= 2412U && mhz <= 2472U && (mhz - 2412U) % 5U == 0U) || mhz == 2484U;
}

bool esp_sdr_lo_divided(void)
{
	return esp_sdr_freq_mhz < LO_DIVIDER_BELOW_MHZ;
}

/* RF PLL status after calibration (I2C block 0x62): bits 3:2 = 0 inside the VCO window, 1 below, 2 above (the
 * PLL may still lock ~12 MHz outside). */
#define RFPLL_BLOCK       0x62U
#define RFPLL_STATUS_REG  12U
#define RFPLL_STATUS_VCO  0x0cU

static bool pll_in_window(void)
{
	unsigned int status;

	regi2c_enter_critical();
	status = rx_lo_read(RFPLL_BLOCK, RX_LO_HOST, RFPLL_STATUS_REG);
	regi2c_exit_critical();
	return (status & RFPLL_STATUS_VCO) == 0U;
}

/* Fast-lock: cache per frequency the RFPLL cap code (0x62:1, 0x62:2 bit 4) and SDM word (0x63:3/4/5) after a tune,
 * and restore them in ~us instead of the ~1.15 ms VCO cap search. The SDM word moves with the correction. Opt-in. */
#define FL_NSLOT 4
struct esp_sdr_fastlock {
	uint8_t  on;
	uint8_t  n;
	uint16_t settle_us;
	uint16_t mhz[FL_NSLOT];
	uint8_t  valid[FL_NSLOT];
	uint8_t  r62[FL_NSLOT][16];
	uint32_t sdm[FL_NSLOT], word[FL_NSLOT];	/* 0x63:3/4/5, and the plan's word for it */
};
static struct esp_sdr_fastlock g_fl;

void esp_sdr_fastlock_reset(void) { memset(&g_fl, 0, sizeof(g_fl)); g_fl.settle_us = 300U; }
void esp_sdr_fastlock_enable(int on) { g_fl.on = on ? 1 : 0; if (g_fl.settle_us == 0) g_fl.settle_us = 300U; }
int  esp_sdr_fastlock_is_on(void) { return g_fl.on; }
void esp_sdr_fastlock_set_settle(uint32_t us) { g_fl.settle_us = (uint16_t)(us > 3000U ? 3000U : us); }
/* Retune settle: short with fast-lock, else the conservative default. */
uint32_t esp_sdr_retune_settle_us(void)
{
	return g_fl.on ? (uint32_t)g_fl.settle_us : SDR_RETUNE_SETTLE_US;
}

static int fl_slot(uint32_t mhz)
{
	for (int i = 0; i < g_fl.n; i++) if (g_fl.mhz[i] == (uint16_t)mhz) return i;
	return -1;
}

/* Save the just-tuned RFPLL registers for mhz; word: the plan's. */
static void esp_sdr_pll_prof_save(uint32_t mhz, uint32_t word)
{
	int s = fl_slot(mhz);
	if (s < 0) {
		if (g_fl.n >= FL_NSLOT) return;
		s = g_fl.n++; g_fl.mhz[s] = (uint16_t)mhz;
	}
	regi2c_enter_critical();
	for (int r = 0; r < 16; r++) g_fl.r62[s][r] = (uint8_t)rx_lo_read(0x62U, RX_LO_HOST, r);
	g_fl.sdm[s] = 0, g_fl.word[s] = word;
	for (int r = 3; r < 6; r++) g_fl.sdm[s] = g_fl.sdm[s] << 8 | (uint8_t)rx_lo_read(0x63U, RX_LO_HOST, r);
	regi2c_exit_critical();
	g_fl.valid[s] = 1;
}

/* Write the cached cap + SDM back. 0 if applied, -1 if no profile. */
static int esp_sdr_pll_fast_restore(uint32_t mhz, uint32_t word)
{
	int s = fl_slot(mhz);
	if (s < 0 || !g_fl.valid[s]) return -1;
	const uint32_t sdm = g_fl.sdm[s] + word - g_fl.word[s];
	regi2c_enter_critical();
	rx_lo_write(0x62U, RX_LO_HOST, 1U, g_fl.r62[s][1]);
	rx_lo_write(0x62U, RX_LO_HOST, 2U, g_fl.r62[s][2]);
	/* SDM word with its latch sequence (0x63:0 = 0x07 then 0x17) */
	rx_lo_write(0x63U, RX_LO_HOST, 0U, 0x07U);
	for (unsigned r = 0; r < 3; r++) rx_lo_write(0x63U, RX_LO_HOST, 3U + r, (uint8_t)(sdm >> (16U - 8U * r)));
	rx_lo_write(0x63U, RX_LO_HOST, 0U, 0x17U);
	regi2c_exit_critical();
	return 0;
}

/* Where the last tuning left the LO (Hz at the RF); read without the lock. */
static int32_t lo_residual_hz;

int32_t esp_sdr_get_lo_residual_hz(void)
{
	return lo_residual_hz;
}

int32_t esp_sdr_lo_residual_at_hz(uint32_t mhz)
{
	uint32_t pll_khz, word;
	int32_t khz;

	if (g_fl.on && (fl_slot(mhz) >= 0 || g_fl.n < FL_NSLOT)) return esp_sdr_pll_fine(mhz, 0, esp_sdr_corr_ppb, &word);
	return esp_sdr_pll_plan(mhz, 0, esp_sdr_corr_ppb, &pll_khz, &khz);
}

void esp_sdr_tune(void)
{
	uint32_t pll_khz, fine;
	int32_t khz;
	const int32_t whole_khz_hz = esp_sdr_pll_plan(esp_sdr_freq_mhz, esp_sdr_fofs_khz, esp_sdr_corr_ppb, &pll_khz, &khz);
	const int32_t fine_hz = esp_sdr_pll_fine(esp_sdr_freq_mhz, esp_sdr_fofs_khz, esp_sdr_corr_ppb, &fine);
	rx_lo_plan_t plan = {pll_khz / 1000U, (int)(pll_khz % 1000U) + khz, esp_sdr_lo_divided()};
	const uint32_t word = esp_sdr_pll_word(pll_khz + (uint32_t)khz);
	bool channel = khz == 0 && esp_sdr_fofs_khz == 0 && is_channel(esp_sdr_freq_mhz);

	regi2c_enter_critical();
	rx_lo_select(false);
	regi2c_exit_critical();
	if (g_fl.on && esp_sdr_pll_fast_restore(esp_sdr_freq_mhz, fine) == 0) {
		lo_residual_hz = fine_hz;
	} else {
		lo_residual_hz = whole_khz_hz;
		set_chanfreq(channel ? esp_sdr_freq_mhz : CAL_CHANNEL_MHZ, 0);
		if (!channel) set_rf_freq_offset(0, plan.mhz, plan.offset_khz);
		if (g_fl.on) {
			esp_sdr_pll_prof_save(esp_sdr_freq_mhz, word);   /* cache for next time; and from the vendor's whole kHz to the nearest word */
			if (esp_sdr_pll_fast_restore(esp_sdr_freq_mhz, fine) == 0) lo_residual_hz = fine_hz;
		}
	}
}

int esp_sdr_bank_usage(uint32_t *usage)
{
	uintptr_t base = (uintptr_t)__esp_sdr_bank_start;
	uintptr_t bank = (base - DUMP_BANK0_ADDR) / DUMP_BANK_SIZE;

	if (base < DUMP_BANK0_ADDR || (base - DUMP_BANK0_ADDR) % DUMP_BANK_SIZE != 0U ||
	    bank >= DUMP_BANKS) {
		return -ENOMEM;
	}
	*usage = BIT(bank) << DUMP_USAGE_S;
	return 0;
}

/* The Wi-Fi driver's power-up (wifi_init.c, esp_adapter.c) without the driver. */
static int radio_up(void)
{
	/* The PHY's PLL tracking timer needs it; the radio drivers start it at boot. */
	esp_err_t err = esp_timer_init();

	if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return -EIO;
	esp_wifi_bt_power_domain_on();
	/* Built with CONFIG_ESP_WIFI_ENABLED, which stays on without the driver. */
	wifi_module_enable();
	esp_phy_enable(PHY_MODEM_WIFI);
	phy_wifi_enable_set(1);
	return 0;
}

int esp_sdr_init(void)
{
	uint32_t usage;
	int ret = 0;

	if (esp_sdr_bank_usage(&usage) != 0) {
		SDR_LOGE("capture bank %p is not a dump bank", (void *)__esp_sdr_bank_start);
		return -ENOMEM;
	}

	sdr_mutex_lock(&esp_sdr_lock);
	if (esp_sdr_ready) goto out;
	ret = radio_up();
	if (ret != 0) goto out;
	esp_sdr_rx_prepare();
	esp_sdr_ready = true;
	SDR_LOGI("receiver ready, bank %p", (void *)__esp_sdr_bank_start);
out:
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

int esp_sdr_retune(void)
{
	if (!esp_sdr_ready) return -EAGAIN;
	esp_sdr_rx_prepare();
	return 0;
}

/* After a tune by prepare(). A chip that has warmed up since leaves the VCO window of a fast-lock setting: it is searched anew at once,
 * 1.2 ms more this time. 0 or -ERANGE: outside even so. */
static int pll_check(void (*prepare)(void))
{
	const int s = g_fl.on ? fl_slot(esp_sdr_freq_mhz) : -1;
	if (!pll_in_window() && s >= 0) {
		g_fl.valid[s] = 0;
		prepare();
	}
	return pll_in_window() ? 0 : -ERANGE;
}

int esp_sdr_set_freq(uint32_t mhz)
{
	int ret;

	if (!rx_frequency_valid(mhz)) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	esp_sdr_freq_mhz = mhz;
	ret = esp_sdr_retune();
	if (ret == 0) ret = pll_check(esp_sdr_rx_prepare);
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

uint32_t esp_sdr_get_freq(void)
{
	return esp_sdr_freq_mhz;
}

int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate rate, uint32_t mhz)
{
	if (!rx_frequency_valid(mhz)) return -EINVAL;

	sdr_mutex_lock(&esp_sdr_lock);
	uint32_t previous_mhz = esp_sdr_freq_mhz;
	bool previous_retune = esp_sdr_turn_retune;

	esp_sdr_freq_mhz = mhz;
	esp_sdr_turn_retune = true;
	int ret = esp_sdr_dac_begin(rate);
	if (ret != 0) {
		esp_sdr_freq_mhz = previous_mhz;
	} else if ((ret = pll_check(esp_sdr_tx_prepare)) != 0) {
		esp_sdr_freq_mhz = previous_mhz;
		esp_sdr_dac_end();
	}
	esp_sdr_turn_retune = previous_retune;
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

int esp_sdr_tx_loop_end_on(uint32_t mhz)
{
	bool valid = rx_frequency_valid(mhz);
	sdr_mutex_lock(&esp_sdr_lock);
	bool previous_retune = esp_sdr_turn_retune;
	if (valid) {
		esp_sdr_freq_mhz = mhz;
		esp_sdr_turn_retune = true;
	}
	esp_sdr_tx_loop_end();
	esp_sdr_turn_retune = previous_retune;
	int ret = valid ? pll_check(esp_sdr_rx_prepare) : -EINVAL;
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

int esp_sdr_set_freq_corr_ppb(int32_t ppb)
{
	int ret;

	if (ppb < -ESP_SDR_FREQ_CORR_MAX_PPB || ppb > ESP_SDR_FREQ_CORR_MAX_PPB) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	esp_sdr_corr_ppb = ppb;
	ret = esp_sdr_ready ? esp_sdr_retune() : 0;
	if (ret == 0 && esp_sdr_ready) ret = pll_check(esp_sdr_rx_prepare);
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

void esp_sdr_follow_ppb(int32_t ppb) { esp_sdr_corr_ppb = ppb; }

int32_t esp_sdr_get_freq_corr_ppb(void)
{
	return esp_sdr_corr_ppb;
}

