/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Subframes made by srsRAN 4G's own cell (srsran_enb_dl): a grant in the format of each transmission mode and its block; through two ports, noise and the
 * phone's converter into our receivers. judge_dl <PRB 50|100> <SNR dB> <rounds>. */
#include <math.h>
#include <stdlib.h>

#include "srsran/srsran.h"

#include "phone.h"

enum { rnti = 0x3a5, pci = 211 };

static double gauss(void) { return sqrt(-2 * log(1 - drand48())) * cos(2 * M_PI * drand48()); }
/* in at rate a to out at rate b (Hz), a windowed sinc of 32 samples a side; out[lead] is in[0]. */
static void resample(const cf_t *in, int n, double a, cf_t *out, int count, int lead, double b)
{
	for (int k = 0; k < count; k++) {
		const double p = (k - lead) * a / b;
		cf_t v = 0;
		for (int i = (int)ceil(p - 32); i <= (int)floor(p + 32); i++) {
			const double u = p - i, x = M_PI * u, w = 0.5 + 0.5 * cos(x / 32);
			if (i >= 0 && i < n) v += in[i] * (float)((fabs(u) < 1e-9 ? 1 : sin(x) / x) * w);
		}
		out[k] = v;
	}
}

int main(int argc, char **argv)
{
	const int nprb = atoi(argv[1]), rounds = atoi(argv[3]);
	const double snr = atof(argv[2]), to = nprb == 50 ? 16e6 : 40e6;
	srsran_cell_t cell = {.nof_prb = (uint32_t)nprb, .nof_ports = 2, .id = pci, .cp = SRSRAN_CP_NORM, .phich_length = SRSRAN_PHICH_NORM, .phich_resources = SRSRAN_PHICH_R_1};
	static const struct { const char *name; int tm; srsran_dci_format_t format; } modes[] = {
		{"mode 1/2, format 1", 2, SRSRAN_DCI_FORMAT1}, {"mode 2, format 1A", 2, SRSRAN_DCI_FORMAT1A}, {"mode 3, format 2A", 3, SRSRAN_DCI_FORMAT2A},
		{"mode 3, format 1A", 3, SRSRAN_DCI_FORMAT1A}, {"mode 4, format 2", 4, SRSRAN_DCI_FORMAT2}};
	cf_t *port[SRSRAN_MAX_PORTS] = {0};
	srsran_enb_dl_t enb = {0};
	srsran_softbuffer_tx_t soft;
	int bad = 0;
	(void)argc;
	srsran_use_standard_symbol_size(true);
	const int n = (int)SRSRAN_SF_LEN_PRB(nprb), lead = nprb == 50 ? 600 : 400, count = nprb == 50 ? 16380 : 41200;
	for (int p = 0; p < SRSRAN_MAX_PORTS; p++) port[p] = srsran_vec_cf_malloc((uint32_t)n);
	cf_t *const air = srsran_vec_cf_malloc((uint32_t)n), *const iq = srsran_vec_cf_malloc((uint32_t)count);
	if (srsran_enb_dl_init(&enb, port, (uint32_t)nprb) || srsran_enb_dl_set_cell(&enb, cell) || srsran_softbuffer_tx_init(&soft, (uint32_t)nprb) || phone_cell(nprb, pci, 2)) return 2;
	for (unsigned m = 0; m < sizeof(modes) / sizeof(*modes); m++) {
		int found = 0, right = 0, tried = 0;
		for (int r = 0; r < rounds; r++) {
			static const int sfs[] = {1, 2, 3, 4, 6, 7, 8, 9};
			const int sf = sfs[lrand48() % 8], level = (int)(lrand48() % 3) + 1;
			srsran_dl_sf_cfg_t cfg = {.tti = (uint32_t)sf, .cfi = (uint32_t)(1 + lrand48() % 3), .sf_type = SRSRAN_SF_NORM};
			srsran_dci_location_t where[SRSRAN_MAX_CANDIDATES_UE];
			const uint32_t places = srsran_pdcch_ue_locations(&enb.pdcch, &cfg, where, SRSRAN_MAX_CANDIDATES_UE, rnti);
			uint32_t k = 0;
			while (k < places && where[k].L != (uint32_t)level) k++;
			if (k == places) continue;
			srsran_dci_dl_t dci = {.rnti = rnti, .format = modes[m].format, .location = where[k], .pid = 3};
			const uint32_t prbs = 3 + (uint32_t)(lrand48() % 6), first = (uint32_t)(lrand48() % (nprb - 32));
			if (dci.format == SRSRAN_DCI_FORMAT1A) {
				dci.alloc_type = SRSRAN_RA_ALLOC_TYPE2;
				dci.type2_alloc.mode = SRSRAN_RA_TYPE2_LOC;
				dci.type2_alloc.riv = srsran_ra_type2_to_riv(prbs, first, (uint32_t)nprb);
			} else {
				const uint32_t groups = nprb == 50 ? 17 : 25;
				dci.alloc_type = SRSRAN_RA_ALLOC_TYPE0;
				dci.type0_alloc.rbg_bitmask = 3U << lrand48() % (groups - 1);
			}
			dci.tb[0] = (srsran_dci_tb_t){.mcs_idx = 2 + (uint32_t)(lrand48() % 8), .rv = 0, .ndi = true};
			dci.tb[1] = (srsran_dci_tb_t){.mcs_idx = 0, .rv = 1, .cw_idx = 1};	/* switched off */
			dci.pinfo = dci.format == SRSRAN_DCI_FORMAT2 ? (uint32_t)(lrand48() % 5) : 0;
			srsran_dci_cfg_t dcfg = {0};
			srsran_pdsch_cfg_t pdsch = {.rnti = rnti, .p_a = 0, .softbuffers.tx = {&soft, &soft}};
			if (srsran_ra_dl_dci_to_grant(&cell, &cfg, (srsran_tm_t)(modes[m].tm - 1), false, &dci, &pdsch.grant)) continue;
			const int size = pdsch.grant.tb[0].tbs / 8;
			uint8_t data[1000], got[1000] = {0}, *blocks[SRSRAN_MAX_CODEWORDS] = {data, data};
			if (size <= 0 || size > 760) continue;
			for (int i = 0; i < size; i++) data[i] = (uint8_t)lrand48();
			srsran_softbuffer_tx_reset(&soft);
			srsran_enb_dl_put_base(&enb, &cfg);
			if (srsran_enb_dl_put_pdcch_dl(&enb, &dcfg, &dci) || srsran_enb_dl_put_pdsch(&enb, &pdsch, blocks)) continue;
			srsran_enb_dl_gen_signal(&enb);
			const cf_t h0 = cexpf(I * 6.28f * (float)drand48()), h1 = 0.8f * cexpf(I * 6.28f * (float)drand48());
			float power = 0;
			for (int i = 0; i < n; i++) air[i] = h0 * port[0][i] + h1 * port[1][i], power += crealf(air[i] * conjf(air[i])) / (float)n;
			const float sigma = sqrtf(srsran_convert_dB_to_power((float)-snr) / 2);	/* against a full subframe's power: this one is mostly empty */
			(void)power;
			for (int i = 0; i < n; i++) air[i] += sigma * (float)(gauss()) * 0.02f + I * sigma * (float)gauss() * 0.02f;
			resample(air, n, nprb == 50 ? 15.36e6 : 30.72e6, iq, count, lead, to);
			int format, mcs = -1;
			const int len = phone_block(nprb, iq, count, lead, sf, modes[m].tm, rnti, got, sizeof(got), &format, &mcs);
			tried++;
			found += format != 0 && mcs == (int)dci.tb[0].mcs_idx;
			right += len == size && !memcmp(got, data, (size_t)size);
		}
		const int ok = tried >= rounds / 2 && right * 100 >= 95 * tried;
		printf("%s: %d PRB, %s: %d subframes, the grant found in %d, the block right in %d\n", ok ? "ok" : "FAIL", nprb, modes[m].name, tried, found, right);
		bad += !ok;
	}
	for (int res = 0; res < 4 && nprb == 50; res++) {	/* the answers to our blocks, with each of the cell's settings for them */
		int right = 0;
		cell.phich_resources = (srsran_phich_r_t)res, cell.id = pci + 1 + (uint32_t)res;	/* srsRAN looks at the rest only for a new number */
		if (srsran_enb_dl_set_cell(&enb, cell) || phone_cell(nprb, (int)cell.id, res)) return 2;
		for (int r = 0; r < rounds; r++) {
			const int sf = 1 + (int)(lrand48() % 4), rb = (int)(lrand48() % 50), dmrs = (int)(lrand48() % 8), ack = (int)(lrand48() % 2);
			srsran_dl_sf_cfg_t cfg = {.tti = (uint32_t)sf, .cfi = 2, .sf_type = SRSRAN_SF_NORM};
			srsran_phich_grant_t g = {.n_prb_lowest = (uint32_t)rb, .n_dmrs = (uint32_t)dmrs};
			srsran_enb_dl_put_base(&enb, &cfg);
			srsran_enb_dl_put_phich(&enb, &g, ack);
			srsran_enb_dl_gen_signal(&enb);
			for (int i = 0; i < n; i++) air[i] = port[0][i] + 0.8f * I * port[1][i] + 0.002f * (float)gauss();
			resample(air, n, 15.36e6, iq, count, lead, to);
			right += phone_phich(iq, count, lead, sf, rb, dmrs) == ack;
		}
		printf("%s: %d PRB, PHICH setting %d: %d of %d answers right\n", right == rounds ? "ok" : "FAIL", nprb, res, right, rounds);
		bad += right != rounds;
	}
	return bad != 0;
}
