/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A board on the PC: stand-ins for the radio driver, FreeRTOS and the chip, so that the apps of the 3G cell and phone run as they are, each a process
 * of its own, joined by a made-up cable (board.c). air.sh makes a header of each name the apps include out of this one. 32 bit: gcc -m32. */
#ifndef BOARD_H_
#define BOARD_H_
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

/* The cable. Time on it goes in samples of 40 MS/s. Two waves, 2140 MHz and 1950 MHz, each with one board that sends. */
enum { WAVE_DOWN, WAVE_UP };
void wave_to(int wave, uint64_t to);                                            /* nothing is sent up to there */
uint64_t wave_begins(int wave);                                                 /* waits for the first word of it */
void wave_put(int wave, uint64_t at, const uint32_t *words, uint32_t n);        /* DAC words from there on; what lies before and is not yet sent: nothing */

uint32_t sdr_cycles32(void);
uint64_t sdr_cycles64(void);
int64_t esp_timer_get_time(void);
static inline int64_t sdr_uptime_ms(void) { return esp_timer_get_time() / 1000; }
static inline uint32_t sdr_us_to_cycles(uint32_t us) { return 240U * us; }
static inline uint32_t sdr_cycles_per_sec(void) { return 240000000U; }
void sdr_sleep_us(uint32_t us);
#define sdr_busy_wait_us sdr_sleep_us
static inline void sdr_os_init(void) { }
int sdr_console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int sdr_console_write(const char *s, size_t n);
int sdr_console_getc(void);
enum { SDR_TASK_PRIO_BASE = 22, SDR_TASK_PRIO_RADIO = -1 };

typedef void *TaskHandle_t;
typedef struct queue *QueueHandle_t;
enum { pdPASS = 1, pdTRUE = 1, portMAX_DELAY = -1 };
#define pdMS_TO_TICKS(ms) (ms)
int xTaskCreatePinnedToCore(void (*task)(void *), const char *name, unsigned stack, void *arg, int priority, TaskHandle_t *handle, int core);
void vTaskDelay(uint32_t ticks);
void vTaskDelete(TaskHandle_t task);
QueueHandle_t xQueueCreate(unsigned length, unsigned size);
int xQueueSend(QueueHandle_t q, const void *item, int wait), xQueueReceive(QueueHandle_t q, void *item, int wait);
unsigned uxQueueSpacesAvailable(QueueHandle_t q), uxQueueMessagesWaiting(QueueHandle_t q);
static inline unsigned uxTaskGetStackHighWaterMark(TaskHandle_t t) { (void)t; return 0; }

enum { MALLOC_CAP_INTERNAL = 1, MALLOC_CAP_DMA = 2, MALLOC_CAP_SPIRAM = 4 };
static inline void *heap_caps_aligned_alloc(size_t align, size_t n, int caps) { (void)caps; return aligned_alloc(align, (n + 64 + align - 1) / align * align); }
static inline void *heap_caps_malloc(size_t n, int caps) { return heap_caps_aligned_alloc(16, n, caps); }
static inline void *heap_caps_calloc(size_t n, size_t size, int caps) { (void)caps; return calloc(n, size); }
static inline unsigned heap_caps_get_free_size(int caps) { return (unsigned)caps * 0; }
#define heap_caps_get_minimum_free_size heap_caps_get_free_size
#define heap_caps_get_largest_free_block heap_caps_get_free_size

typedef struct { int mhz; } rtc_cpu_freq_config_t;
static inline bool rtc_clk_cpu_freq_mhz_to_config(uint32_t mhz, rtc_cpu_freq_config_t *c) { c->mhz = (int)mhz; return true; }
static inline void rtc_clk_cpu_freq_set_config(const rtc_cpu_freq_config_t *c) { (void)c; }
enum { ESP_RST_SW = 3, PHY_MODEM_WIFI = 0, ESP_OK = 0 };
static inline int esp_reset_reason(void) { return ESP_RST_SW; }
static inline void esp_phy_disable(int modem) { (void)modem; }
void esp_restart(void);
void esp_fill_random(void *to, size_t n);
typedef void *temperature_sensor_handle_t;
typedef int temperature_sensor_config_t;
#define TEMPERATURE_SENSOR_CONFIG_DEFAULT(low, high) 0
static inline int temperature_sensor_install(const int *c, void **s) { (void)c, (void)s; return ESP_OK; }
static inline int temperature_sensor_enable(void *s) { (void)s; return ESP_OK; }
int temperature_sensor_get_celsius(void *s, float *deg);

#define IRAM_ATTR
#define DRAM_ATTR
void app_main(void);
#endif
