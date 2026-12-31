/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* srsRAN 4G's NB-IoT receiver on a recording at 1.92 MS/s: finds the cell, reads the MIB, SIB1 and SIB2, then grants for a device and their blocks, and measures. judge_dl <file> [<cell>]
 * Its search for the cell's number knows the secondary signal of one frame in four only (nsss.c leaves out the cyclic shift), so the number can be given. */
#include <stdio.h>
#include <stdlib.h>

#include "srsran/srsran.h"
#include "srsran/phy/ue/ue_cell_search_nbiot.h"
#include "srsran/phy/ue/ue_dl_nbiot.h"
#include "srsran/phy/ue/ue_mib_nbiot.h"
#include "srsran/phy/ue/ue_sync_nbiot.h"

static int more(void *f, cf_t *to[SRSRAN_MAX_CHANNELS], uint32_t n, srsran_timestamp_t *t)
{
	(void)t;
	return fread(to[0], sizeof(cf_t), n, f) == n ? (int)n : -1;
}

static void hex(const char *name, const uint8_t *b, int n)
{
	printf("%s ", name);
	for (int i = 0; i < n; i++) printf("%02x", b[i]);
	printf("\n");
}

int main(int argc, char **argv)
{
	FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;
	static srsran_ue_cellsearch_nbiot_t search;
	static srsran_nbiot_ue_sync_t sync;
	static srsran_ue_mib_nbiot_t mib_rx;
	static srsran_nbiot_ue_dl_t dl;
	srsran_nbiot_ue_cellsearch_result_t found[4] = {0};
	srsran_nbiot_cell_t cell = {.base = {.nof_prb = SRSRAN_NBIOT_DEFAULT_NUM_PRB_BASECELL, .cp = SRSRAN_CP_NORM}, .nbiot_prb = SRSRAN_NBIOT_DEFAULT_PRB_OFFSET, .is_r14 = true};
	cf_t *buf[SRSRAN_MAX_PORTS] = {srsran_vec_cf_malloc(SRSRAN_SF_LEN_PRB_NBIOT * 10)};
	uint8_t bch[SRSRAN_MIB_NB_LEN], tb[256] = {0};
	const srsran_nbiot_si_params_t si = {.n = 1, .si_periodicity = 64, .si_repetition_pattern = 8, .si_tb = 208, .si_window_length = 160, .si_radio_frame_offset = 0};
	if (!f || srsran_ue_cellsearch_nbiot_init(&search, 40, more, f)) return 2;
	if (srsran_ue_cellsearch_nbiot_scan(&search) || srsran_ue_cellsearch_nbiot_detect(&search, found)) return printf("no cell\n"), 1;
	printf("cell %u offset %.0f Hz\n", found[0].n_id_ncell, (double)found[0].cfo);
	cell.n_id_ncell = argc > 2 ? (uint32_t)atoi(argv[2]) : found[0].n_id_ncell;
	rewind(f);
	if (srsran_ue_sync_nbiot_init_multi(&sync, SRSRAN_NBIOT_MAX_PRB, more, 1, f) || srsran_ue_sync_nbiot_set_cell(&sync, cell) || srsran_ue_mib_nbiot_init(&mib_rx, buf, SRSRAN_NBIOT_MAX_PRB) || srsran_ue_mib_nbiot_set_cell(&mib_rx, cell)) return 2;
	srsran_ue_sync_nbiot_set_cfo(&sync, found[0].cfo);
	sync.correct_cfo = true;
	int step = 0, good[2] = {0}, bad[2] = {0}, grants = 0, blocks = 0;
	uint32_t sfn = 0;
	double snr = 0;
	int measured = 0;
	for (int rc; (rc = srsran_ue_sync_nbiot_zerocopy_multi(&sync, buf)) >= 0;) {
		const uint32_t sf = srsran_ue_sync_nbiot_get_sfidx(&sync);
		int late;
		if (rc != 1) continue;
		if (!step && sf == 0 && srsran_ue_mib_nbiot_decode(&mib_rx, buf[0], bch, &cell.nof_ports, &late) == SRSRAN_UE_MIB_NBIOT_FOUND) {
			srsran_mib_nb_t mib;
			srsran_npbch_mib_unpack(bch, &mib);
			sfn = (mib.sfn + (uint32_t)late) % 1024U, cell.mode = mib.mode, cell.base.nof_ports = cell.nof_ports;
			printf("ports %u frame %u\n", cell.nof_ports, sfn);
			srsran_bit_pack_vector(bch, tb, SRSRAN_MIB_NB_CRC_LEN);
			hex("mib", tb, 5);
			if (srsran_nbiot_ue_dl_init(&dl, buf, SRSRAN_NBIOT_MAX_PRB, SRSRAN_NBIOT_NUM_RX_ANTENNAS) || srsran_nbiot_ue_dl_set_cell(&dl, cell)) return 2;
			srsran_nbiot_ue_dl_set_mib(&dl, mib), srsran_nbiot_ue_dl_set_rnti(&dl, SRSRAN_SIRNTI);
			srsran_nbiot_ue_dl_decode_sib1(&dl, sfn);
			step = 1;
		} else if (step == 3) {
			srsran_dci_msg_t m;
			srsran_ra_nbiot_dl_dci_t d;
			srsran_ra_nbiot_dl_grant_t g;
			if (srsran_nbiot_ue_dl_has_grant(&dl)) {
				if (srsran_nbiot_ue_dl_decode_npdsch(&dl, buf[0], tb, sfn, sf, 0x1234) == SRSRAN_SUCCESS) {
					int right = 1;
					for (int i = 1; i < 41; i++) right &= tb[i] == (uint8_t)(tb[0] + i);
					blocks += right;
				}
			} else if (srsran_nbiot_ue_dl_decode_npdcch(&dl, buf[0], sfn, sf, 0x1234, &m) == SRSRAN_NBIOT_UE_DL_FOUND_DCI &&
				   !srsran_nbiot_dci_msg_to_dl_grant(&m, 0x1234, &d, &g, sfn, sf, 1, cell.mode)) grants++, srsran_nbiot_ue_dl_set_grant(&dl, &g);
		} else if (step && (step == 1 || !srsran_nbiot_ue_dl_is_sib1_sf(&dl, sfn, sf))) {
			const int two = step == 2;
			rc = srsran_nbiot_ue_dl_decode_npdsch(&dl, buf[0], tb, sfn, sf, SRSRAN_SIRNTI);
			if (rc == SRSRAN_SUCCESS && !good[two]++) hex(two ? "sib2" : "sib1", tb, 26);
			if (rc == SRSRAN_ERROR) bad[two]++;
			if (!srsran_nbiot_ue_dl_has_grant(&dl)) {
				step = good[1] ? 3 : good[0] ? 2 : 1;
				if (step == 1) srsran_nbiot_ue_dl_decode_sib1(&dl, sfn);
				if (step == 3) srsran_nbiot_ue_dl_set_rnti(&dl, 0x1234);
				if (step == 2) srsran_nbiot_ue_dl_decode_sib(&dl, 0, sfn, SRSRAN_NBIOT_SI_TYPE_SIB2, si);
			}
			const double noise = (double)srsran_chest_dl_nbiot_get_noise_estimate(&dl.chest), power = (double)srsran_chest_dl_nbiot_get_rsrp(&dl.chest);
			if (noise > 0 && isnormal(power / noise)) snr += 10 * log10(power / noise), measured++;
		}
		if (sf == 9) sfn = (sfn + 1) % 1024U;
	}
	printf("sib1 good %d bad %d, sib2 good %d bad %d, grants %d with %d blocks, offset %.0f Hz, pilots %.1f dB\n", good[0], bad[0], good[1], bad[1], grants, blocks, (double)srsran_ue_sync_nbiot_get_cfo(&sync), measured ? snr / measured : 0.0);
	return !(good[0] && good[1]) || bad[0] || bad[1] || grants < 10 || blocks < grants - 1;
}
