/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The correction over the temperature (../board_xtal.c) on two boards' measured warm-ups: run.sh. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "board_xtal.h"
#include "driver/temperature_sensor.h"
#include "hal/temperature_sensor_ll.h"
#include "hal/temperature_sensor_periph.h"
#include "esp_timer.h"
#include "nvs.h"

/* Seconds, the chip's degrees, the crystal's error (ppb) against a known tone: the idle board, its radio on from 30 s, both cores busy from 470 s, all off from
 * 900 s but for the looks. */
struct look { float s, c, ppb; };
static const struct look warm[] = {{0, 44.4f, NAN}, {31, 49.1f, -17432}, {40, 54.6f, -18411}, {50, 58.4f, -19153}, {60, 61.5f, -19710}, {80, 66.4f, -20468}, {100, 69.4f, -20923}, {130, 73.2f, -21278},
	{170, 75.4f, -21446}, {220, 78.4f, -21481}, {280, 79.4f, -21446}, {360, 80.4f, -21392}, {470, 81.4f, -21342}, {480, 86.4f, -21286}, {490, 88.4f, -21157}, {510, 92.4f, -20817},
	{540, 96.0f, -20274}, {580, 98.4f, -19626}, {630, 100.7f, -19002}, {690, 101.7f, -18506}, {800, 103.4f, -17995}, {890, 104.2f, -17777}, {910, 84.2f, -20164}, {920, 79.5f, -20673},
	{940, 71.7f, -20958}, {960, 66.4f, -20814}, {990, 61.8f, -20338}, {1020, 58.4f, -19847}, {1060, 55.4f, -19319}, {1130, 52.5f, -18719}, {1240, 50.6f, -18270}, {1460, 49.4f, -18008}};
static const struct look cool[] = {{0, 33.6f, NAN}, {31, 37.6f, -9561}, {40, 38.6f, -9627}, {50, 39.0f, -9708}, {60, 39.6f, -9784}, {80, 40.6f, -9918}, {100, 41.9f, -10036}, {130, 42.6f, -10180},
	{170, 43.6f, -10320}, {220, 44.6f, -10445}, {280, 45.6f, -10541}, {360, 45.6f, -10620}, {470, 46.6f, -10679}, {480, 48.6f, -10768}, {490, 49.6f, -10831}, {510, 50.6f, -10932},
	{540, 50.6f, -11039}, {580, 51.6f, -11136}, {630, 52.6f, -11215}, {690, 53.6f, -11272}, {800, 53.6f, -11332}, {890, 54.6f, -11358}, {910, 48.6f, -11197}, {920, 47.5f, -11105},
	{940, 45.6f, -10926}, {960, 44.2f, -10762}, {990, 42.7f, -10560}, {1020, 41.6f, -10405}, {1060, 40.6f, -10253}, {1130, 38.7f, -10069}, {1240, 38.5f, -9900}, {1460, 37.4f, -9742}};
enum { looks = sizeof(warm) / sizeof(warm[0]), before = 12 /* 470 s: before the load */, hottest = 20 };

static float chip;
static struct { char name[16]; int32_t v; bool set; } nvs[24];
static void (*quarter)(void *);
static void tick(void) { for (int i = 0; i < 4; i++) quarter(NULL); }
static int32_t sent, jump;

esp_err_t temperature_sensor_install(const temperature_sensor_config_t *c, temperature_sensor_handle_t *h) { (void)c; *h = (void *)1; return ESP_OK; }
esp_err_t temperature_sensor_enable(temperature_sensor_handle_t h) { (void)h; return ESP_OK; }
/* The radio's library changes the range as it likes. */
const temperature_sensor_attribute_t temperature_sensor_attributes[] = {{-2, 5, 50, 125, 3}, {-1, 7, 20, 100, 2}, {0, 15, -10, 80, 1}, {1, 11, -30, 50, 2}, {2, 10, -40, 20, 3}};
static int range(void) { return chip > 95 ? 0 : chip > 75 ? 1 : 2; }
uint32_t temperature_sensor_ll_get_offset(void) { return isnan(chip) ? 0 : (uint32_t)temperature_sensor_attributes[range()].reg_val; }
uint32_t temperature_sensor_ll_get_raw_value(void) { return isnan(chip) ? 255 : (uint32_t)lround((chip + 20.52 + 27.88 * temperature_sensor_attributes[range()].offset) / 0.4386); }
int temperature_sensor_ll_load_calib_param(void) { return 0; }
esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *h) { quarter = a->callback, *h = (void *)1; return ESP_OK; }
esp_err_t esp_timer_start_periodic(esp_timer_handle_t h, uint64_t us) { (void)h, (void)us; return ESP_OK; }
esp_err_t esp_timer_stop(esp_timer_handle_t h) { (void)h; return ESP_OK; }
static int slot(const char *name)
{
	int i = 0;
	while (nvs[i].name[0] && strcmp(nvs[i].name, name)) i++;
	return strcpy(nvs[i].name, name), i;
}
esp_err_t nvs_get_i32(nvs_handle_t h, const char *name, int32_t *v) { const int i = slot(name); (void)h; return nvs[i].set ? *v = nvs[i].v, ESP_OK : ESP_FAIL; }
esp_err_t nvs_set_i32(nvs_handle_t h, const char *name, int32_t v) { const int i = slot(name); (void)h; nvs[i].v = v, nvs[i].set = true; return ESP_OK; }
esp_err_t nvs_erase_key(nvs_handle_t h, const char *name) { (void)h; nvs[slot(name)].set = false; return ESP_OK; }

static void set(int32_t ppb)
{
	if (labs((long)(ppb - sent)) > jump) jump = (int32_t)labs((long)(ppb - sent));
	sent = ppb;
}
static float at(const struct look *l, float s, bool ppb)
{
	int i = 1;
	while (i < looks - 1 && l[i].s < s) i++;
	const float a = ppb ? l[i - 1].ppb : l[i - 1].c, b = ppb ? l[i].ppb : l[i].c, k = fminf(1, (s - l[i - 1].s) / (l[i].s - l[i - 1].s));
	return i == 1 ? !ppb && s < 30 ? a : b : a + k * (b - a);
}
/* A cell from the idle board on. The worst error (ppb) from its first look to its last; *first: at the first. */
static float run(const struct look *l, int32_t ppb, float *first)
{
	float worst = 0;
	chip = l[0].c;
	for (int s = 0; s < 120; s++) tick();	/* idle: the crystal is as warm as the chip */
	if (!ppb && board_xtal_load(&ppb)) return NAN;
	board_xtal_watch(sent = ppb, set);
	jump = 0;
	for (int s = 30; s <= 1460; s++) {
		chip = at(l, (float)s, false), tick();
		if (s < 31) continue;
		const float e = (float)sent - at(l, (float)s, true);
		if (s == 31) *first = e;
		worst = fmaxf(worst, fabsf(e));
	}
	return worst;
}
static void measured(const struct look *l, int i)	/* at look i, the crystal as warm as it was then */
{
	board_xtal_watch(0, NULL);
	chip = l[0].c;
	for (int s = 0; s < 120; s++) tick();
	for (int s = 30; s <= (int)l[i].s; s++) chip = at(l, (float)s, false), tick();
	(void)board_xtal_store((int32_t)l[i].ppb);
}

int main(void)
{
	static const struct { const char *name; const struct look *l; int at[4]; float most; } all[] = {
		{"warm board, one point: warm", warm, {before}, 1000}, {"warm board, cold", warm, {1}, 1000}, {"warm board, hottest", warm, {hottest}, 1000},
		{"warm board, cold and warm", warm, {1, before}, 1000}, {"warm board, four", warm, {1, 4, before, hottest}, 700},
		{"cool board, one point: warm", cool, {before}, 1000}, {"cool board, cold", cool, {1}, 1000}, {"cool board, both", cool, {1, before}, 500},
	};
	int bad = 0;
	float first = 0;
	int32_t v = 0;
	chip = 40;
	bad += board_xtal_load(&v) != -1;
	nvs[slot("xtal_ppb")].v = -11108, nvs[slot("xtal_ppb")].set = true;	/* an older image's: no temperature */
	bad += board_xtal_load(&v) != 0 || v != -11108;
	board_xtal_watch(0, NULL);
	const float old = run(warm, -17400, &first);
	printf("%-28s starts %5.0f ppb off, at most %5.0f\n", "warm board, typed by hand", (double)first, (double)old), bad += !(old < 1000);
	for (size_t i = 0; i < sizeof(all) / sizeof(all[0]); i++) {
		bad += board_xtal_clear() != 0 || board_xtal_load(&v) != -1;
		for (int k = 0; k < 4 && all[i].at[k]; k++) measured(all[i].l, all[i].at[k]);
		const float worst = run(all[i].l, 0, &first);
		const bool ok = worst <= all[i].most && jump <= 50;
		printf("%-28s starts %5.0f ppb off, at most %5.0f, steps of at most %d %s\n", all[i].name, (double)first, (double)worst, (int)jump, ok ? "ok" : "FAIL");
		bad += !ok;
	}
	(void)board_xtal_store(-30000), chip = NAN;	/* no sensor: what is known stays */
	tick();
	bad += board_xtal_load(&v) != 0 || abs(v + 30000) > 20;	/* tenths of a degree */
	printf("%s\n", bad ? "FAIL" : "ok");
	return bad != 0;
}
