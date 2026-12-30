/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* umts_phone: the 3G phone (components/modem/umts_ue) behind lte_netif, with a console: phone_shell.h's commands and
 *   listen <seconds>       receive only: finds the cell and reads it
 *   signin [step]          online, and it stays so by itself until `off`; transmit step 0 (weakest) to 3 (2)
 * It has a made-up card at the start, keys of TS 35.208 test set 1: the cell is told the same. */
#include <stdlib.h>
#include <string.h>

#include "phone_shell.h"
#include "sdr_os.h"
#include "umts_phone.h"

static void listen(void *seconds) { umts_phone_listen((unsigned)(uintptr_t)seconds); }

static bool run(char **w, int n)
{
	if (!strcmp(w[0], "listen") && n == 2) phone_shell_radio(listen, (void *)(uintptr_t)atoi(w[1]));
	else if (!strcmp(w[0], "signin")) {
		struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
		if (n > 1) config.tx_gain = (int8_t)atoi(w[1]);
		config.texts = true;
		phone_shell_signin(&config);
	} else return false;
	return true;
}

void app_main(void)
{
	static const struct lte_ue_sim card = {.imsi = "999700000000001", .k = {0x46, 0x5b, 0x5c, 0xe8, 0xb1, 0x99, 0xb4, 0x9f, 0xaa, 0x5f, 0x0a, 0x2e, 0xe2, 0x38, 0xa6, 0xbc},
		.opc = {0xcd, 0x63, 0xcb, 0x71, 0x95, 0x4a, 0x9f, 0x4e, 0x48, 0xa5, 0x99, 0x4e, 0x37, 0xa0, 0x2b, 0xaf}};
	(void)lte_netif_set_sim(&card);
	phone_shell_start("umts_phone", run);
}
