/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 3G phone as the radio behind lte_netif: umts_phone.c defines the calls of lte_ue.h (CONFIG_LTE_RADIO_3G). It takes the cell it hears best at
 * 2140 MHz; lte_ue_tower is not looked at. Beside them: */
#ifndef UMTS_PHONE_H_
#define UMTS_PHONE_H_
/* Finds the cell and reads it for so many seconds; printed; nothing is sent. On core 1, with the radio started (lte_ue_start()) and no link. */
void umts_phone_listen(unsigned seconds);
#endif
