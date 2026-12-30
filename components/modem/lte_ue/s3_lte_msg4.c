/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The answer to our RRCConnectionRequest: contention resolution (lte_phy, mac_pdu.c), then the setup's radio configuration by the parser of
 * all later ones (s3_lte_dl.c). */
#include <errno.h>

#include <esp_sdr/dl_decode.h>

#include "lte_phy_internal.h"
#include "s3_lte_dl.h"

int s3_lte_msg4_setup(const uint8_t *pdu, size_t size, const uint8_t *request, struct esp_sdr_rrc_setup_sr *sr)
{
	struct esp_sdr_dl_ccch ccch = {0};
	struct s3_lte_rrc_rrcd rrcd;
	int ret = esp_sdr_msg4_contention(pdu, size, request, &ccch);
	if (ret == 0 && sr->ours && ccch.bytes) ret = 1;
	if (ret != 1) return 0;
	/* What a setup may leave out (36.331 9.2.1.1, 9.2.4). */
	*sr = (struct esp_sdr_rrc_setup_sr){.ta_command = ccch.ta_command, .ta_present = ccch.ta_present, .t_poll_ms = 45, .beta = 0xacf, .tm = 2};
	sr->ours = !ccch.bytes;
	if (sr->ours) return -ENODATA;
	struct rrc_bits in = {.bytes = ccch.bytes, .bits = ccch.size * 8};
	const unsigned message = rrc_read(&in, 3);
	if (message == 2) { /* RRCConnectionReject: r8, waitTime */
		if (rrc_read(&in, 3)) return -ENOTSUP;
		rrc_read(&in, 1);
		sr->wait_s = (uint8_t)(1U + rrc_read(&in, 4));
		return in.truncated ? -EBADMSG : -ECONNREFUSED;
	}
	if (message != 3) return in.truncated ? -EBADMSG : -ENOTSUP;
	sr->transaction = (uint8_t)rrc_read(&in, 2);
	if (rrc_read(&in, 4)) return -ENOTSUP; /* criticalExtensions c1, r8 */
	rrc_read(&in, 1); /* later releases' part, at the end */
	ret = s3_lte_rrc_radio_resource_config(ccch.bytes, ccch.size, in.pos, &rrcd);
	if (ret) return ret;
	const struct s3_lte_ded *d = &rrcd.ded;
	if (rrcd.srb.lcg != 0xff) sr->srb1_lcg = rrcd.srb.lcg;
	if (rrcd.srb.t_poll_ms) sr->t_poll_ms = rrcd.srb.t_poll_ms;
	if (d->beta) sr->beta = d->beta;
	if (d->tm) sr->tm = d->tm;
	sr->sr_present = d->sr, sr->resource = d->sr_resource, sr->index = d->sr_index;
	sr->cqi_present = d->cqi, sr->cqi_pmi_index = d->cqi_pmi_index, sr->cqi_subband = d->subband, sr->cqi_aperiodic = d->aperiodic;
	sr->ri_present = d->ri, sr->ri_index = d->ri_index;
	return 1;
}
