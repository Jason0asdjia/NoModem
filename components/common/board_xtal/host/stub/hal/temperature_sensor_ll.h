#pragma once
#include <stdint.h>
#define TEMPERATURE_SENSOR_LL_ADC_FACTOR 0.4386
#define TEMPERATURE_SENSOR_LL_DAC_FACTOR 27.88
#define TEMPERATURE_SENSOR_LL_OFFSET_FACTOR 20.52
uint32_t temperature_sensor_ll_get_offset(void);
uint32_t temperature_sensor_ll_get_raw_value(void);
int temperature_sensor_ll_load_calib_param(void);
