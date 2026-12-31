/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What ../board_xtal.c takes from ESP-IDF, for the host test. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
typedef int esp_err_t;
typedef int nvs_handle_t;
enum { ESP_OK, ESP_FAIL = -1, ESP_ERR_NVS_NOT_FOUND = 1, ESP_ERR_NVS_NO_FREE_PAGES, ESP_ERR_NVS_NEW_VERSION_FOUND, NVS_READONLY = 0, NVS_READWRITE };
static inline esp_err_t nvs_flash_init(void) { return ESP_OK; }
static inline esp_err_t nvs_flash_erase(void) { return ESP_OK; }
static inline esp_err_t nvs_open(const char *space, int mode, nvs_handle_t *h) { (void)space, (void)mode; *h = 1; return ESP_OK; }
static inline esp_err_t nvs_commit(nvs_handle_t h) { (void)h; return ESP_OK; }
static inline void nvs_close(nvs_handle_t h) { (void)h; }
esp_err_t nvs_get_i32(nvs_handle_t h, const char *name, int32_t *v);
esp_err_t nvs_set_i32(nvs_handle_t h, const char *name, int32_t v);
esp_err_t nvs_erase_key(nvs_handle_t h, const char *name);
