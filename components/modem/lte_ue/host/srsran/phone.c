/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The phone's receivers for 10 and 20 MHz cells behind plain calls, as a library of its own: srsRAN's functions have some of our names. */
#include <complex.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "lte20_priv.h"
#include "lte_phy_internal.h"
#include "pie_kernels.h"
#define l20_unpack_pie unpack
#define l20_resamp_pie resamp
#include "../../../../common/nr/host/pie_model.h"
#undef l20_unpack_pie
#undef l20_resamp_pie
#include "phone.h"

/* What the encoder's radio paths name; they are never called here. */
typedef int sdr_atomic_t, sdr_atomic_val_t;
#define sdr_atomic_set(p, v) (*(p) = (v))
#define sdr_atomic_get(p) (*(p))
#define sdr_atomic_or(p, v) __atomic_fetch_or(p, v, __ATOMIC_SEQ_CST)
#define sdr_atomic_and(p, v) __atomic_fetch_and(p, v, __ATOMIC_SEQ_CST)
#define sdr_atomic_cas(p, a, b) (*(p) == (a) ? (*(p) = (b), true) : false)
#define sdr_wait_cycle(t) ((void)(t))
#include "msg3_real_encode.c"	/* for its state */

void l20_unpack_pie(uint32_t *w, int quads) { unpack(w, quads); }
const int16_t *l20_resamp_pie(const int16_t *x, int16_t *out, const int16_t *coef, const int32_t *step, int n, int shift) { return resamp(x, out, coef, step, n, shift); }
void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *s, size_t from, size_t n, uint32_t *out) { memcpy(out, s->seg[0].words + from, 4 * n); }

#define OPEN __attribute__((visibility("default")))

OPEN int phone_cell(int nprb, int pci, int phich)
{
	esp_sdr_dl_set_pci(pci);
	if (pusch_arena_init()) return -1;
	if (nprb == 50) return esp_sdr_cell_regs_build(pci, phich, false);
	return lte20_cell_set(pci, 2, phich, false, 100);
}

static uint32_t words[48000] __attribute__((aligned(16)));
static void convert(const float complex *iq, int count)
{
	float peak = 0;
	for (int i = 0; i < count; i++) peak = fmaxf(peak, fmaxf(fabsf(crealf(iq[i])), fabsf(cimagf(iq[i]))));
	for (int i = 0; i < count; i++) words[i] = ((uint32_t)lrintf(crealf(iq[i]) * 400 / peak) & 1023U) << 10 | ((uint32_t)lrintf(cimagf(iq[i]) * 400 / peak) & 1023U);
}

OPEN int phone_phich(const float complex *iq, int count, int lead, int sf, int rb, int dmrs)
{
	convert(iq, count);
	esp_sdr_dl_set_cfo(0);
	return esp_sdr_phich_ack(words, count, esp_sdr_dl_refine_cp(words, count, (int)lround(lead * 0.96)), sf, setup_phich_rb((unsigned)rb, (unsigned)dmrs), NULL);
}

/* iq: subframe sf from sample `lead` on, at 16 or 40 MS/s, to be told to the converter. */
OPEN int phone_block(int nprb, const float complex *iq, int count, int lead, int sf, int tm, unsigned rnti, uint8_t *out, int cap, int *format, int *mcs)
{
	convert(iq, count);
	esp_sdr_dl_set_tm((unsigned)tm);
	*format = 0;
	if (nprb == 50) {
		struct esp_sdr_dl_assignment a;
		static uint8_t work[2 * 65536] __attribute__((aligned(16)));
		esp_sdr_dl_set_cfo(0);
		const int start = esp_sdr_dl_refine_cp(words, count, (int)lround(lead * 0.96)), n = esp_sdr_dl_crnti_decode(words, count, start, (unsigned)sf, (uint16_t)rnti, out, (size_t)cap, &a, work, sizeof(work));
		*format = a.format, *mcs = a.mcs;
		return n;
	}
	const struct esp_sdr_rx_span span = {.segs = 1, .count = (uint32_t)count, .seg[0] = {.words = words, .count = (uint32_t)count}};
	const struct lte20_request req = {.rnti = (uint16_t)rnti, .want = LTE20_WANT_DL};
	struct lte20_control c;
	bool locked;
	float hz;
	l20_cfo_hz = 0;
	const int start = lte20_refine(&span, lead, 100, &locked, &hz), ret = lte20_control(&span, start, (unsigned)sf, &req, &c);
	if (ret || !c.dl_found) return ret ? ret : -ENOMSG;
	*format = 1, *mcs = c.dl.mcs;
	return lte20_pdsch(&span, start, (unsigned)sf, &c, &c.dl, out, (size_t)cap);
}

int pie_ul_symbol_sc16(const struct lte_ul_symbol *s, int l, float cs, unsigned ns, int16_t *out) { (void)s, (void)l, (void)cs, (void)ns, (void)out; return -1; }

static struct esp_sdr_sib2_rach cell_of(const struct phone_ul *u)
{
	return (struct esp_sdr_sib2_rach){.group_hopping = u->group_hopping, .sequence_hopping = u->sequence_hopping, .pusch_group = (uint8_t)u->group, .pusch_shift = (uint8_t)u->shift,
					  .srs = (uint8_t)u->srs, .srs_ack = u->srs_ack};
}

OPEN int phone_block_size(int prbs, int mcs)
{
	return esp_sdr_pusch_block_size(&(struct esp_sdr_pusch_allocation){.rb_count = (uint32_t)prbs, .mcs = (uint32_t)mcs, .bandwidth_prbs = 50});
}

OPEN int phone_pusch(const struct phone_ul *u, unsigned rnti, int rb, int prbs, int mcs, int rv, int dmrs, bool ack, const uint8_t *mac, int size, float complex *grid)
{
	const struct esp_sdr_sib2_rach c = cell_of(u);
	const struct esp_sdr_pusch_allocation a = {.rnti = (uint16_t)rnti, .rb_start = 20, .rb_count = (uint32_t)prbs, .mcs = (uint32_t)mcs, .slot = 2U * (unsigned)u->sf, .pci = (uint32_t)u->pci,
						   .bandwidth_prbs = 50, .rv = (uint32_t)rv, .n_dmrs = (uint8_t)dmrs, .ack_len = ack,
						   .cut = esp_sdr_srs_cuts(&c, (unsigned)u->nprb, (unsigned)u->sf, (unsigned)rb, (unsigned)prbs)};
	esp_sdr_pusch_set_cell(&c);
	const int ret = esp_sdr_pusch_encode_staged(&a, mac, (size_t)size);
	if (ret) return ret;
	memset(grid, 0, sizeof(*grid) * 14 * 12 * (size_t)u->nprb);
	for (int l = 0; l < 14; l++) memcpy(grid + (l * u->nprb + rb) * 12, msg3_symbol_allocation(g_msg3_state, l).bins, sizeof(*grid) * 12 * (size_t)prbs);
	return 0;
}

OPEN int phone_pucch(const struct phone_ul *u, unsigned resource, bool ack, float complex *grid)
{
	const struct esp_sdr_sib2_rach c = cell_of(u);
	const struct esp_sdr_pucch1a_config p = {.pci = (uint16_t)u->pci, .resource = (uint16_t)resource, .bandwidth_prbs = (uint8_t)u->nprb, .cqi_prbs = 2, .delta_shift = 2, .subframe = (uint8_t)u->sf,
						 .group_hopping = u->group_hopping, .cut = u->srs_ack && esp_sdr_srs_subframe(&c, (unsigned)u->sf)};
	static struct lte_pucch1a_frame f;
	const int ret = lte_pucch1a_build(&p, ack, &f);
	if (ret) return ret;
	memset(grid, 0, sizeof(*grid) * 14 * 12 * (size_t)u->nprb);
	for (int l = 0; l < 14; l++) memcpy(grid + (l * u->nprb + (int)f.prb[l / 7]) * 12, f.symbols[l], sizeof(f.symbols[l]));
	return 0;
}
