/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The portable side of a DECT NR+ link as the radio behind lte_netif: dect_phone.c defines the calls of lte_ue.h (CONFIG_LTE_RADIO_DECT). There is no SIM,
 * and addresses are IPv6. lte_ue_tower.dl_khz is the channel, .pci the receiver's gain. */
#ifndef DECT_PHONE_H_
#define DECT_PHONE_H_
#include "dect_link.h"

/* The keys of the network, 64 hex characters: integrity's, then the cipher's (part 4, 5.9.1; how they get to the devices it leaves open). In RAM only, a
 * link has a copy of its own until it ends. From
 * the next start on nobody without them is heard. 0, or -1: malformed. NULL: forgets them. dect_link_keys(): NULL: there are none. */
int dect_link_set_keys(const char *hex, size_t length);
const uint8_t *dect_link_keys(void);
/* The link while lte_netif runs, for the console's report; NULL: none has run. */
const struct dect_link *dect_phone_link(void);
/* Memory for a link, once: false: none, or the keys are used up. A device number and a short one by chance, kept while the board runs; the transmitter's step in the standard's code. */
bool dect_link_ready(struct dect_link *l, int32_t khz, int32_t ppb, int step);
#endif
