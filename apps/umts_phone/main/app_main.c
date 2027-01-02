/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* umts_phone: the 3G phone (components/modem/umts_ue) behind lte_netif, with a console: phone_shell.h's commands and
 *   listen <seconds>       receive only: finds the cell and reads it
 *   signin [step]          online, and it stays so by itself until `off`; transmit step 0 (weakest) to 3 (2)
 * It has a made-up card at the start, keys of TS 35.208 test set 3: the cell is told the same. */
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
	static const struct lte_ue_sim card = {.imsi = "999700000000001", .k = {0xfe, 0xc8, 0x6b, 0xa6, 0xeb, 0x70, 0x7e, 0xd0, 0x89, 0x05, 0x75, 0x7b, 0x1b, 0xb4, 0x4b, 0x8f},
		.opc = {0x10, 0x06, 0x02, 0x0f, 0x0a, 0x47, 0x8b, 0xf6, 0xb6, 0x99, 0xf1, 0x5c, 0x06, 0x2e, 0x42, 0xb3}};
	(void)lte_netif_set_sim(&card);
	phone_shell_start("umts_phone", run);
}
