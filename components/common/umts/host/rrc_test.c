/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The messages that no recorded sign-in carries to a reader outside: the bearers of a call against the bits that an ASN.1 library (pycrate) made of
 * 25.331 13.7.3's values, and the packets' on a dedicated channel, which the same library reads as meant and writes as the same bits; and random messages for the sanitizers. tshark reads all the others: session_check.py. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dch.h"
#include "umts_rrc.h"

static const char speech[] = "38006aa7400044238830030002b88300b00233883013004301d06084186a100014027418a5063a8c0015111d064a4196a500094867419ad067a9c00353208058090525a4c49a95cafc18022144001381051023c74088067088ef404200f0222ea01900882239f66380088000204e0414408f1d5603040a101c34fbf88005684e1201420001056800014200";

static const char *const packets = UMTS_TURNS ?	/* (one board; checked against two boards' by tshark: the sizes, the counts, the attributes and spreading factor 16 are all that differs) */
	"38006aa740017125b37eb392c3af2d098c00c000c0741821061a840005009d0629418ea30005444741929065a940025219d066b419ea7000d4c8200e024148490ca3c080204342233f61880882237f6410220008206102860e2048a163068e1e4088600004350304314724b3127bac0c0022088e7da7dfc4002b41709002a000105680000480" : "38006aa740017125b37eb392c3af2d048c00c000c0741821061a840005009d0629418ea30005444741929065a940025219d066b419ea7000d4c8200e024148490ca3c080004382229f61900882239f6410260008206102860e2048a163068e1e40892261800011948c10c51c92cd3927bac0e1a7dfc4002b41f09002a000105680000480";

int main(int argc, char **argv)
{
	if (argc > 1) {		/* for bearer_check.py */
		uint8_t m[300];
		(void)argv;
		for (int i = 0, n = umts_rrc_write(&(struct umts_rrc){.kind = UMTS_BEARER_SETUP, .transaction = 1, .rab = 5, .fast = true}, false, m, sizeof(m)); i < n; i++) printf("%02x", m[i]);
		for (int k = 0; k < 2; k++) for (int i = 0; i < DCH_TRCHS; i++) {
			const struct dch_trch *const t = &(k ? dch_down : dch_up)[DCH_PACKETS].t[i];
			if (t->tfs) printf("\n%s %d %d %d %d", k ? "down" : "up", i + 1, t->frames, t->rm, t->turbo);
		}
		return puts(""), 0;
	}
	uint8_t msg[300];
	char hex[601] = "";
	struct umts_rrc r;
	const int n = umts_rrc_write(&(struct umts_rrc){.kind = UMTS_BEARER_SETUP, .transaction = 1, .rab = 1, .speech = true}, false, msg, sizeof(msg));
	for (int i = 0; i < n; i++) sprintf(hex + 2 * i, "%02x", msg[i]);
	const int bad = strcmp(hex, speech) || umts_rrc_read(UMTS_DL_DCCH, msg, 8U * (unsigned)n, &r) || !r.speech || r.rab != 1 || r.state != UMTS_CELL_DCH;
	printf("  the call's bearers, %d bytes: %s\n", n, bad ? "FAIL" : "as the library writes them");
	const int size = umts_rrc_write(&(struct umts_rrc){.kind = UMTS_BEARER_SETUP, .transaction = 1, .rab = 5, .fast = true}, false, msg, sizeof(msg));
	for (int i = 0; i < size; i++) sprintf(hex + 2 * i, "%02x", msg[i]);
	const int unlike = strcmp(hex, packets) || umts_rrc_read(UMTS_DL_DCCH, msg, 8U * (unsigned)size, &r) || !r.fast || r.speech || r.rab != 5;
	printf("  the packets' bearer on a dedicated channel: %s\n", unlike ? "FAIL" : "as the library writes it");
	unsigned good = 0;
	for (unsigned i = 0; i < 2000000; i++) {
		const size_t bits = (size_t)rand() % 400;
		uint8_t *const exact = malloc(bits / 8 + 1);		/* a byte too far is seen */
		for (size_t k = 0; k <= bits / 8; k++) exact[k] = (uint8_t)(rand() >> 7);
		good += umts_rrc_read((unsigned)rand() % 4 * 32, exact, bits, &r) == 0;
		free(exact);
	}
	printf("  2000000 random messages, %u of them could be read\n", good);
	return bad || unlike;
}
