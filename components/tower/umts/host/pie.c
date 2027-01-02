/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell's two vector functions on the PC: the text that gen_dl20.py writes (PIE_S), in the interpreter of components/tower/enb/pie/host. */
#include <stdio.h>
#include <stdlib.h>

#include "pie_emu.h"
#include "umts_cell.h"

static void call(const char *name, struct wcdma_job *j)
{
	if (pie_emu_load(PIE_S)) perror(PIE_S), exit(2);
	pie_emu_call(name, (uint32_t)(uintptr_t)j);
}
void wcdma20_run_plain(struct wcdma_job *j) { call("wcdma20_run_plain", j); }
void wcdma20_run_sch(struct wcdma_job *j) { call("wcdma20_run_sch", j); }
__attribute__((weak)) void umts_cell_said(const char *what, const uint8_t *b, unsigned size) { (void)what, (void)b, (void)size; }
