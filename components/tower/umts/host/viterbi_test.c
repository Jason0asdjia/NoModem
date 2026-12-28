/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* wcdma_viterbi() on noisy blocks of both rates: run.sh builds it with the plain C steps and with gen_k9.py's vector code in the interpreter; the lines must
 * be the same. */
#include <stdio.h>
#include <stdlib.h>

#include "pie_emu.h"
#include "wcdma.h"

struct k9_job;
void k9_acs2_pie(struct k9_job *j) { pie_emu_call("k9_acs2_pie", (uint32_t)(uintptr_t)j); }
void k9_acs3_pie(struct k9_job *j) { pie_emu_call("k9_acs3_pie", (uint32_t)(uintptr_t)j); }

int main(void)
{
	static uint8_t block[32], coded[900], bits[300], trace[300 * 32 + 16] __attribute__((aligned(16)));
	static int8_t soft[900 + 16] __attribute__((aligned(16)));
	if (pie_emu_load("k9_pie.S")) return 2;
	for (unsigned k = 0; k < 40; k++) {
		const unsigned rate = 2 + k % 2, n = 40 + (unsigned)rand() % 200, noise = 20 + 12 * k;
		for (int i = 0; i < 32; i++) block[i] = (uint8_t)(rand() >> 7);
		const unsigned size = wcdma_encode(block, n, 16, rate, coded);
		for (unsigned i = 0; i < size; i++) {
			const int v = (coded[i] ? -20 : 20) + (int)((unsigned)rand() % noise) - (int)noise / 2;
			soft[i] = (int8_t)(v > 60 ? 60 : v < -60 ? -60 : v);
		}
		wcdma_viterbi(soft, size / rate, rate, 16, bits, trace);
		uint32_t h = 2166136261U;
		for (unsigned i = 0; i < size / rate * 33; i++) h = (h ^ (i < size / rate ? bits[i] : trace[i - size / rate])) * 16777619U;
		printf("rate 1/%u, %3u bits, noise %3u: %s %08x\n", rate, n, noise, wcdma_crc_good(bits, n, 16) ? "good" : "bad ", h);
	}
	return 0;
}
