/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The phone's PUSCH and PUCCH read by srsRAN 4G's own cell (srsran_enb_ul), under every setting of a SIB2 for pilots and sounding.
 * judge_ul <PRB 50|100> <rounds>. */
#include <math.h>
#include <stdlib.h>

#include "srsran/srsran.h"

#include "phone.h"

enum { rnti = 0x3a5 };
static double gauss(void) { return sqrt(-2 * log(1 - drand48())) * cos(2 * M_PI * drand48()); }

int main(int argc, char **argv)
{
	const int nprb = atoi(argv[1]), rounds = atoi(argv[2]);
	static const struct { const char *name; struct phone_ul u; } cells[] = {
		{"plain", {0}}, {"group hopping", {.group_hopping = 1}}, {"sequence hopping", {.sequence_hopping = 1}}, {"other group and shift", {.group = 17, .shift = 5}},
		{"all of it", {.group_hopping = 1, .group = 9, .shift = 3}}, {"sounding, wide", {.srs = 0x80 | 0 << 4 | 7}}, {"sounding, narrow", {.srs = 0x80 | 7 << 4 | 0, .srs_ack = 1}},
		{"sounding, in most subframes", {.srs = 0x80 | 2 << 4 | 13, .srs_ack = 1, .group_hopping = 1}}};
	srsran_enb_ul_t enb = {0};
	srsran_softbuffer_rx_t soft;
	cf_t *const buffer = srsran_vec_cf_malloc(SRSRAN_SF_LEN_PRB(nprb));
	int bad = 0;
	(void)argc;
	if (srsran_enb_ul_init(&enb, buffer, (uint32_t)nprb) || srsran_softbuffer_rx_init(&soft, (uint32_t)nprb)) return 2;
	for (unsigned k = 0; k < sizeof(cells) / sizeof(*cells); k++) {
		int blocks = 0, right = 0, acks = 0, heard = 0, asked = 0, requests = 0, empty = 0, cut = 0;
		for (int r = 0; r < rounds; r++) {
			struct phone_ul u = cells[k].u;
			static srsran_cell_t cell;
			const bool other = r % 25 == 0;	/* srsRAN takes long to set one up */
			if (other) cell = (srsran_cell_t){.nof_prb = (uint32_t)nprb, .nof_ports = 2, .id = (uint32_t)(lrand48() % 504), .cp = SRSRAN_CP_NORM};
			srsran_refsignal_dmrs_pusch_cfg_t pilots = {.cyclic_shift = (uint32_t)u.shift, .delta_ss = (uint32_t)u.group, .group_hopping_en = u.group_hopping, .sequence_hopping_en = u.sequence_hopping};
			srsran_refsignal_srs_cfg_t srs = {.subframe_config = (uint32_t)u.srs & 15, .bw_cfg = (uint32_t)u.srs >> 4 & 7, .simul_ack = u.srs_ack, .common_enabled = u.srs != 0, .configured = u.srs != 0, .I_srs = 417 /* our own: never, we send none */};
			if (other && srsran_enb_ul_set_cell(&enb, cell, &pilots, &srs)) return 2;
			u.nprb = nprb, u.pci = (int)cell.id, u.sf = (int)(lrand48() % 10);
			static const int widths[] = {1, 2, 3, 4, 5, 6, 8};
			const int prbs = widths[lrand48() % 7], rb = (int)(lrand48() % (nprb - prbs)), mcs = (int)(lrand48() % 9), dmrs = (int)(lrand48() % 8), size = phone_block_size(prbs, mcs);
			if (8 * size + 24 > 288 * prbs) continue;	/* 1 PRB, MCS 6: 328 bits, more than one block of it can carry */
			const bool ack = lrand48() % 2;
			uint8_t mac[400], got[1000];
			for (int i = 0; i < size; i++) mac[i] = (uint8_t)lrand48();
			srsran_ul_sf_cfg_t sf = {.tti = (uint32_t)u.sf};
			srsran_dci_ul_t dci = {.rnti = rnti, .type2_alloc = {.riv = srsran_ra_type2_to_riv((uint32_t)prbs, (uint32_t)rb, (uint32_t)nprb)}, .freq_hop_fl = SRSRAN_RA_PUSCH_HOP_DISABLED,
					       .tb = {.mcs_idx = (uint32_t)mcs, .rv = 0}, .n_dmrs = (uint32_t)dmrs};
			srsran_pusch_hopping_cfg_t hop = {.n_sb = 1};
			srsran_pusch_cfg_t cfg = {.rnti = rnti, .max_nof_iterations = 8, .softbuffers.rx = &soft, .uci_offset = {.I_offset_ack = 9}, .meas_epre_en = true};
			cfg.uci_cfg.ack[0].nof_acks = ack;
			/* srsRAN's own word on whether this block leaves out its last symbol. */
			if (srsran_ra_ul_dci_to_grant(&cell, &sf, &hop, &dci, &cfg.grant)) return printf("FAIL: refused, %d\n", __LINE__), 2;
			srsran_refsignal_srs_pusch_shortened(&enb.chest.dmrs_signal, &sf, &srs, &cfg);
			cut += sf.shortened;
			srsran_ra_ul_compute_nof_re(&cfg.grant, cell.cp, sf.shortened);
			srsran_softbuffer_rx_reset(&soft);
			if (phone_pusch(&u, rnti, rb, prbs, mcs, 0, dmrs, ack, mac, size, enb.sf_symbols)) return printf("FAIL: refused, %d\n", __LINE__), 2;
			for (int i = 0; i < 14 * 12 * nprb; i++) enb.sf_symbols[i] = enb.sf_symbols[i] * cexpf(0.7f * I) + 0.08f * (float)gauss() + I * 0.08f * (float)gauss();
			srsran_pusch_res_t res = {.data = got};
			if (srsran_enb_ul_get_pusch(&enb, &sf, &cfg, &res)) return printf("FAIL: refused, %d\n", __LINE__), 2;
			blocks++, right += res.crc && !memcmp(got, mac, (size_t)size), acks += !ack || res.uci.ack.ack_value[0] == 1;

			for (int kind = 0; kind < 3; kind++) {	/* a request, an ACK, nothing */
				srsran_ul_sf_cfg_t at = {.tti = (uint32_t)u.sf};
				srsran_pucch_cfg_t pc = {.rnti = rnti, .delta_pucch_shift = 2, .n_rb_2 = 2, .N_pucch_1 = 0, .group_hopping_en = u.group_hopping, .n_pucch_sr = (uint32_t)(lrand48() % 60), .sr_configured = true,
							 .threshold_format1 = 0.5f, .threshold_data_valid_format1a = 0.5f};
				srsran_pucch_res_t pr = {0};
				const unsigned resource = pc.n_pucch_sr;
				if (kind == 1) pc.uci_cfg.ack[0].nof_acks = 1, pc.n_pucch_1[0] = resource, pc.N_pucch_1 = resource;
				else pc.uci_cfg.is_scheduling_request_tti = true;
				srsran_refsignal_srs_pucch_shortened(&enb.chest.dmrs_signal, &at, &srs, &pc);
				if (phone_pucch(&u, resource, kind == 1, enb.sf_symbols)) return printf("FAIL: refused, %d\n", __LINE__), 2;
				for (int i = 0; i < 14 * 12 * nprb; i++) enb.sf_symbols[i] = (kind == 2 ? 0 : enb.sf_symbols[i] * cexpf(0.7f * I)) + 0.3f * (float)gauss() + I * 0.3f * (float)gauss();
				if (srsran_enb_ul_get_pucch(&enb, &at, &pc, &pr)) return printf("FAIL: refused, %d\n", __LINE__), 2;
				if (kind == 0) requests += pr.detected;
				if (kind == 1) heard += pr.detected && pr.uci_data.ack.ack_value[0] == 1;
				if (kind == 2) empty += pr.detected;
			}
			asked++;
		}
		const int ok = right * 100 >= 98 * blocks && acks * 100 >= 98 * blocks && requests * 100 >= 98 * asked && heard * 100 >= 98 * asked && empty * 100 <= 5 * asked;
		printf("%s: %d PRB, %s: of %d blocks %d read (%d cut), their ACKs %d; of %d requests %d heard, ACKs %d, out of nothing %d\n", ok ? "ok" : "FAIL", nprb, cells[k].name, blocks, right, cut, acks,
		       asked, requests, heard, empty);
		bad += !ok;
	}
	return bad != 0;
}
