/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What ../../src/esp_sdr.c takes from ESP-IDF, for turn_test.c. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
typedef int esp_err_t;
enum { ESP_OK, ESP_ERR_INVALID_STATE = 0x103, PHY_MODEM_WIFI = 1 };
#define SENSITIVE_INTERNAL_SRAM_USAGE_3_REG 0
#define SENSITIVE_INTERNAL_SRAM_MAC_DUMP_USAGE_M 0xf
#define SENSITIVE_INTERNAL_SRAM_MAC_DUMP_USAGE_S 0
#define SOC_RESERVE_MEMORY_REGION(from, to, name) extern int name
#ifndef BIT
#define BIT(n) (1U << (n))
#endif
esp_err_t esp_timer_init(void);
void esp_wifi_bt_power_domain_on(void);
void wifi_module_enable(void);
void esp_phy_enable(int modem);
void phy_wifi_enable_set(int on);
