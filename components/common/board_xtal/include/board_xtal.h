/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The board's crystal correction (parts per billion) in NVS (namespace "board"), with the chip's temperature it was measured at (a point
 * per 8 C; key "xtal_ppb": the last one, which alone counts without a point), and other values of the board by their key. Flash writes stall the CPU: store and clear only while the radio is idle. */
#ifndef BOARD_XTAL_H_
#define BOARD_XTAL_H_
#include <stdint.h>

/* 0 and *v, or -1 (nothing stored; *v unchanged). */
int board_value_load(const char *key, int32_t *v);
int board_value_store(const char *key, int32_t v);	/* 0 or -1 */

int board_xtal_load(int32_t *ppb);	/* the one for the temperature now */
int board_xtal_store(int32_t ppb);	/* measured now. 0 or -1 */
/* From now on follows the temperature four times a second, for the two above and, unless NULL, for set(): called from the timer's task when the
 * correction, ppb at first, has moved by 0.025 ppm, never by more than 0.05 at once. */
void board_xtal_watch(int32_t ppb, void (*set)(int32_t ppb));
int board_xtal_clear(void);		/* 0 or -1 */
#endif
