/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_phone: the 5G phone, work in progress: lte_netif with the 5G radio, with a console: phone_shell.h's commands and
 *   nr [band | MHz], sib1 <SSB MHz> [PCI]   receive only: searches for cells, reads one
 *   signin [SSB MHz] [step] [PCI]           online, and it stays so by itself until `off`; no MHz, or 0: the phone finds the cell itself
 * docs/getting-started.md. */
#include <stdlib.h>
#include <string.h>

#include "nr_hold.h"
#include "phone_shell.h"

static int32_t khz_of(const char *mhz) { return (int32_t)(strtof(mhz, NULL) * 100.0f + 0.5f) * 10; }

static void look(void *arg)
{
	char **const w = arg;		/* its end is NULL */
	if (!strcmp(w[0], "sib1")) (void)nr_find(khz_of(w[1]), w[2] ? atoi(w[2]) : -1);
	else if (!w[1]) nr_search(0, 0);
	else atoi(w[1]) < 100 ? nr_search(atoi(w[1]), 0) : nr_search(0, khz_of(w[1]));
}

static bool run(char **w, int n)
{
	if ((!strcmp(w[0], "nr") && n <= 2) || (!strcmp(w[0], "sib1") && n >= 2)) phone_shell_radio(look, (char *[]){w[0], n > 1 ? w[1] : NULL, n > 2 ? w[2] : NULL});
	else if (!strcmp(w[0], "signin")) {
		struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
		config.tower.dl_khz = n > 1 ? (uint32_t)khz_of(w[1]) : 0, config.tower.pci = (uint16_t)(n > 3 ? atoi(w[3]) : -1);
		config.tx_gain = (int8_t)(n > 2 ? atoi(w[2]) : CONFIG_LTE_NETIF_TX_GAIN), config.texts = true;
		phone_shell_signin(&config);
	} else return false;
	return true;
}

void app_main(void) { phone_shell_start("nr_phone", run); }
