/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The turns between sending and listening on a chip that warms up (../src/esp_sdr.c on a made-up synthesizer): no turn may fail, the search
 * for a setting is rare, and the carrier follows the crystal's correction, by one step of the synthesizer at a time: a phone follows that, not two at once. Built and run by the CI (ci.yml). */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../src/esp_sdr_priv.h"
#include "../src/esp_sdr_pll.h"
#include "sdr_os.h"

static double warmer;		/* the VCO's best capacitor code moves with it */
static unsigned reg[256][32], searches, dac;
static bool broken;		/* no code fits */
static uint32_t word_now(void) { return reg[0x63][3] << 16 | reg[0x63][4] << 8 | reg[0x63][5]; }
/* 193 at 2437 MHz, 297 at 2300 as measured; the lock's window is about 10 codes wide. */
static double best(void) { return 193 + (2437 - (double)esp_sdr_pll_word_hz(word_now()) * 1e-6) * 0.76 + warmer; }
unsigned rom_chip_i2c_readReg(unsigned block, unsigned host, unsigned r)
{
	(void)host;
	if (block != 0x62 || r != 12) return reg[block][r];
	const double off = (reg[0x62][1] | (reg[0x62][2] & 0x10) << 4) - best();
	return broken || fabs(off) > 5 ? off < 0 ? 4 : 8 : 0;
}
void rom_chip_i2c_writeReg(unsigned block, unsigned host, unsigned r, unsigned v) { (void)host; reg[block][r] = v; }
void set_rf_freq_offset(unsigned xtal, unsigned at, int khz)
{
	(void)xtal;
	const uint32_t word = esp_sdr_pll_word((uint32_t)((int)(1000 * at) + khz));
	reg[0x63][3] = word >> 16, reg[0x63][4] = word >> 8 & 255, reg[0x63][5] = word & 255;
	const unsigned code = (unsigned)lround(best());
	reg[0x62][1] = code & 255, reg[0x62][2] = 8 | (code >> 4 & 0x10);
	searches++;
}
void set_chanfreq(unsigned mhz, unsigned bw) { (void)bw; set_rf_freq_offset(0, mhz, 0); searches--; }
void regi2c_enter_critical(void) { }
void regi2c_exit_critical(void) { }
void esp_sdr_rx_prepare(void) { esp_sdr_tune(); }
void esp_sdr_tx_prepare(void) { esp_sdr_tune(); }
int esp_sdr_dac_begin(enum esp_sdr_rate rate) { (void)rate; dac++; esp_sdr_tx_prepare(); return 0; }
void esp_sdr_dac_end(void) { dac--; esp_sdr_rx_prepare(); }
void esp_sdr_tx_loop_end(void) { esp_sdr_dac_end(); }
esp_err_t esp_timer_init(void) { return ESP_OK; }
void esp_wifi_bt_power_domain_on(void) { }
void wifi_module_enable(void) { }
void esp_phy_enable(int modem) { (void)modem; }
void phy_wifi_enable_set(int on) { (void)on; }
int sdr_console_printf(const char *fmt, ...) { (void)fmt; return 0; }

static double off_hz(uint32_t mhz, int32_t ppb)	/* the carrier on a crystal ppb off, beside its place and the rest the driver names */
{
	return (double)esp_sdr_pll_word_hz(word_now()) / (mhz < 2210 ? 1.2 : 1) * (1 + 1e-9 * ppb) - 1e6 * mhz - esp_sdr_get_lo_residual_hz();
}

/* A cell at work: the crystal warms up and cools down along the curve of board_xtal.c (ppb over its lowest point, at 78 C), its correction follows as there,
 * four times a second, 25 to 50 ppb at a time; a turn each 10 ms. What a phone sees from one turn to the next: the largest change of the carrier. */
static double curve(double t) { const double off = t - 78; return off > -13 ? 5 * off * off : 845 + 130 * (-13 - off); }
static double largest_step(uint32_t down, uint32_t up, double lowest_ppb, double from_c, double to_c, double c_per_s)
{
	double last = NAN, most = 0, t = from_c;
	int32_t corr = (int32_t)lround(lowest_ppb + curve(t));
	warmer = 0, broken = false;
	esp_sdr_fastlock_reset(), esp_sdr_fastlock_enable(1);
	(void)esp_sdr_set_freq_corr_ppb(corr);
	dac = 1;
	for (int k = 0, way = 1; way > -2; k++) {
		t += way * c_per_s / 100, warmer = (t - from_c) * 1.5;
		if (way == 1 && t >= to_c) way = -1;
		else if (way == -1 && t <= from_c) way = -2;
		const double ppb = lowest_ppb + curve(t), d = ppb - corr;
		if (k % 25 == 0 && fabs(d) >= 25) corr += (int32_t)fmax(-50, fmin(50, d)), esp_sdr_follow_ppb(corr);
		(void)esp_sdr_tx_loop_end_on(up), (void)esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, down);
		const double hz = (double)esp_sdr_pll_word_hz(word_now()) / (down < 2210 ? 1.2 : 1) * (1 + 1e-9 * ppb);
		if (!isnan(last)) most = fmax(most, fabs(hz - last));
		last = hz;
	}
	return most;
}

int main(void)
{
	static const uint32_t pairs[][2] = {{2140, 1950}, {1842, 1890}, {2437, 2300}};	/* down, up */
	unsigned bad = 0;
	esp_sdr_ready = true;
	for (size_t p = 0; p < sizeof(pairs) / sizeof(pairs[0]); p++) {
		const uint32_t down = pairs[p][0], up = pairs[p][1];
		unsigned failed = 0;
		double worst = 0;
		warmer = 0, broken = false;
		esp_sdr_fastlock_reset(), esp_sdr_fastlock_enable(1);
		bad += esp_sdr_set_freq_corr_ppb(-9400) != 0;
		searches = 0, dac = 1;	/* sending */
		for (int k = 0; k < 40000; k++) {
			const int32_t ppb = -9400 - k / 10;	/* 4 ppm, and 40 codes, up and down again */
			warmer = k < 20000 ? k * 2e-3 : (40000 - k) * 2e-3;
			esp_sdr_follow_ppb(ppb);
			failed += esp_sdr_tx_loop_end_on(up) != 0;
			worst = fmax(worst, fabs(off_hz(up, ppb)));
			failed += esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, down) != 0;
			worst = fmax(worst, fabs(off_hz(down, ppb)));
		}
		const bool ok = !failed && dac == 1 && worst < 2 && searches < 60;
		printf("%u / %u MHz: 80000 turns, %u failed, %u searches, carrier at most %.1f Hz beside its place %s\n", (unsigned)down, (unsigned)up, failed, searches, worst, ok ? "ok" : "FAIL");
		bad += !ok;
	}
	static const double boards[] = {-22100, -9700, -11900, 3000};	/* ppb at the curve's lowest point: lab boards, and one on the other side */
	for (size_t p = 0; p < sizeof(pairs) / sizeof(pairs[0]); p++) {
		const double step = 30e6 / 65536 / (pairs[p][0] < 2210 ? 1.2 : 1);
		double most = 0;
		for (size_t b = 0; b < sizeof(boards) / sizeof(boards[0]); b++) for (double speed = 0.05; speed < 1; speed *= 2.5) most = fmax(most, largest_step(pairs[p][0], pairs[p][1], boards[b], 37, 103, speed));
		const bool ok = most < step + 10;
		printf("%u MHz, 37 to 103 C and back, 4 boards: the carrier moves by at most %.0f Hz from a turn to the next (a step is %.0f) %s\n", (unsigned)pairs[p][0], most, step, ok ? "ok" : "FAIL");
		bad += !ok;
	}
	broken = true;	/* no setting fits: said, the sender off */
	dac = 0;
	bad += esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, 2140) != -ERANGE || dac != 0 || esp_sdr_set_freq(1950) != -ERANGE;
	printf("%s\n", bad ? "FAIL" : "ok");
	return bad != 0;
}
