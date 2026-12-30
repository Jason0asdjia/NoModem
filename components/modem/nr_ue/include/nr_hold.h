/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 5G phone as the radio behind lte_netif: nr_hold.c defines the calls of lte_ue.h (CONFIG_LTE_RADIO_5G); lte_ue_tower's dl_khz is the SSB's
 * centre here. What an app may want beside them, on core 1 with the radio started (lte_ue_start()) and no link: */
#ifndef NR_HOLD_H_
#define NR_HOLD_H_
#include <stdint.h>

/* The 5G cells of a band (0: every band in reach), or at khz; printed. */
void nr_search(int band, int32_t khz);
/* Finds the cell with its SSB at khz (pci -1: the strongest) and reads its SIB1; printed. 0; -ENODEV: no such cell; else SIB1 was not read, or
 * says that the cell is not for this phone (-ENOTSUP). Nothing is sent. */
int nr_find(int32_t khz, int pci);
#endif
