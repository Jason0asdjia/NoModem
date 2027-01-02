/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "board_xtal.h"
#include "driver/temperature_sensor.h"
#include "esp_timer.h"
#include "hal/temperature_sensor_ll.h"
#include "hal/temperature_sensor_periph.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char space[] = "board", key[] = "xtal_ppb";

/* NVS up; may_erase: a full or old-format NVS is wiped first (only when storing). */
static bool ready(bool may_erase)
{
	esp_err_t err = nvs_flash_init();
	if (may_erase && (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
		if (nvs_flash_erase() != ESP_OK) return false;
		err = nvs_flash_init();
	}
	return err == ESP_OK;
}

int board_value_load(const char *name, int32_t *v)
{
	nvs_handle_t h;
	if (!ready(false) || nvs_open(space, NVS_READONLY, &h) != ESP_OK) return -1;
	const esp_err_t err = nvs_get_i32(h, name, v);
	nvs_close(h);
	return err == ESP_OK ? 0 : -1;
}

static int change(const char *name, const int32_t *v)
{
	nvs_handle_t h;
	if (!ready(true) || nvs_open(space, NVS_READWRITE, &h) != ESP_OK) return -1;
	esp_err_t err = v ? nvs_set_i32(h, name, *v) : nvs_erase_key(h, name);
	if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
	if (err == ESP_OK) err = nvs_commit(h);
	nvs_close(h);
	return err == ESP_OK ? 0 : -1;
}

int board_value_store(const char *name, int32_t v) { return change(name, &v); }

/* The crystal's error over the chip's temperature: a point per 8 C (key "xtal_t<n>", ppb * 2048 + tenths of a degree), 0: none. */
enum { points = 16, per_point = 8 };
static int32_t curve[points];

/* By the range that is set: the radio's library sets one of its own when it starts. NAN: no sensor, or nonsense. */
static float chip_c(void)
{
	static temperature_sensor_handle_t sensor;
	const temperature_sensor_config_t range = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
	if (!sensor && (temperature_sensor_install(&range, &sensor) != ESP_OK || temperature_sensor_enable(sensor) != ESP_OK)) return NAN;
	const int range_now = (int)temperature_sensor_ll_get_offset(), raw = (int)temperature_sensor_ll_get_raw_value();
	for (int i = 0; i < TEMPERATURE_SENSOR_ATTR_RANGE_NUM; i++) {
		if (temperature_sensor_attributes[i].reg_val != range_now) continue;
		const float t = (float)(TEMPERATURE_SENSOR_LL_ADC_FACTOR * raw - TEMPERATURE_SENSOR_LL_DAC_FACTOR * temperature_sensor_attributes[i].offset - TEMPERATURE_SENSOR_LL_OFFSET_FACTOR) -
				0.1f * (float)temperature_sensor_ll_load_calib_param();
		return t > -40 && t < 130 ? t : NAN;
	}
	return NAN;
}

static const char *point(int i)
{
	static char name[12];
	return snprintf(name, sizeof(name), "xtal_t%d", i & 15), name;
}

static bool curve_read(void)	/* false: no point yet */
{
	static bool read;
	bool any = false;
	for (int i = 0; i < points; i++) {
		if (!read) (void)board_value_load(point(i), &curve[i]);
		any |= curve[i] != 0;
	}
	return read = true, any;
}

/* The usual curve, ppb over its lowest point: two boards from 37 to 103 C and back stay within 1 ppm of it, moved to any one of their points. */
static float usual(float t)
{
	const float off = t - 78;
	return off > -13 ? 5 * off * off : 845 + 130 * (-13 - off);
}

/* The usual curve, moved to the points: between two of them from the one to the other. */
static float curve_at(float t)
{
	float t0 = 0, p0 = 0;
	bool below = false;
	for (int i = 0; i < points; i++) {
		if (!curve[i]) continue;
		const float t1 = 0.1f * (float)(curve[i] & 2047), p1 = (float)(curve[i] >> 11) - usual(t1);
		if (t1 > t && below) { p0 += (p1 - p0) * (t - t0) / (t1 - t0); break; }
		t0 = t1, p0 = p1, below = true;
		if (t1 > t) break;
	}
	return p0 + usual(t);
}

static float crystal = NAN, start_c;	/* C; it comes 15 s behind the chip */
static int32_t start_ppb, now_ppb;
static void (*steer)(int32_t ppb);

static float crystal_c(void) { return isnan(crystal) ? chip_c() : crystal; }

static void quarter(void *arg)	/* of a second */
{
	enum { behind = 4 * 15, least = 25, most = 50 };	/* ppb: a synthesizer's step, 0.2 ppm, is then never two at once (with fast-lock: esp_sdr_pll_fine()) */
	const float t = chip_c();
	(void)arg;
	if (isnan(t)) return;
	crystal += (t - crystal) / behind;
	const float d = (float)(start_ppb - now_ppb) + curve_at(crystal) - curve_at(start_c);
	if (!steer || fabsf(d) < least) return;
	now_ppb += (int32_t)fmaxf(-most, fminf(most, d));
	steer(now_ppb);
}

void board_xtal_watch(int32_t ppb, void (*set)(int32_t ppb))
{
	static esp_timer_handle_t timer;
	const esp_timer_create_args_t args = {.callback = quarter, .name = "xtal"};
	if (timer) (void)esp_timer_stop(timer);
	(void)curve_read();
	start_c = crystal = crystal_c(), start_ppb = now_ppb = ppb, steer = set;
	if (!isnan(crystal) && (timer || esp_timer_create(&args, &timer) == ESP_OK)) (void)esp_timer_start_periodic(timer, 250000);
}

int board_xtal_load(int32_t *ppb)
{
	const float t = crystal_c();
	if (!curve_read() || isnan(t)) return board_value_load(key, ppb);
	return *ppb = (int32_t)lroundf(curve_at(t)), 0;
}

int board_xtal_store(int32_t ppb)
{
	const float t = crystal_c();
	if (t >= 0 && t < points * per_point) {
		const int i = (int)t / per_point;
		(void)curve_read();
		curve[i] = ppb * 2048 + (int32_t)lroundf(10 * t);
		if (change(point(i), &curve[i])) return -1;
	}
	return change(key, &ppb);
}

int board_xtal_clear(void)
{
	int rc = change(key, NULL);
	for (int i = 0; i < points; i++) curve[i] = 0, rc |= change(point(i), NULL);
	return rc;
}
