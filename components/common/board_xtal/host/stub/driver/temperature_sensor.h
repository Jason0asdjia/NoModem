#pragma once
#include "nvs.h"
typedef void *temperature_sensor_handle_t;
typedef struct { int from, to; } temperature_sensor_config_t;
#define TEMPERATURE_SENSOR_CONFIG_DEFAULT(a, b) {a, b}
esp_err_t temperature_sensor_install(const temperature_sensor_config_t *c, temperature_sensor_handle_t *h);
esp_err_t temperature_sensor_enable(temperature_sensor_handle_t h);
