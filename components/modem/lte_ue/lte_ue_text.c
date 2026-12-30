/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What every radio behind lte_ue.h shares: the card, the errors in words, the crystal's value. */
#include <errno.h>
#include <string.h>

#include "lte_ue_priv.h"
#include "sdr_os.h"

#if CONFIG_LTE_BOARD_XTAL_PPB == 0
#include "board_xtal.h"

int32_t lte_ue_board_xtal_ppb(int32_t fallback)
{
	const bool stored = board_xtal_load(&fallback) == 0;
	sdr_console_printf("lte: crystal %ld ppb (%s)\n", (long)fallback, stored ? "stored by the scanner" : "nothing stored");
	return fallback;
}
#endif

lte_ue_err_t lte_ue_load_sim(lte_ue_t *ue, const struct lte_ue_sim *sim)
{
	if (!ue) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (ue->busy) return LTE_UE_ERR_RADIO_BUSY;
	if (!sim) {
		s3_softsim_clear();
		return LTE_UE_OK;
	}
	const size_t digits = strnlen(sim->imsi, sizeof(sim->imsi));
	if (digits < 6 || digits >= sizeof(sim->imsi) || strspn(sim->imsi, "0123456789") != digits) {
		return LTE_UE_ERR_INVALID_ARGUMENT;
	}
	struct s3_softsim_profile profile = {.classes = sim->classes};
	memcpy(profile.imsi, sim->imsi, digits);
	memcpy(profile.key, sim->k, sizeof(profile.key));
	memcpy(profile.opc, sim->opc, sizeof(profile.opc));
	s3_softsim_set(&profile);
	s3_softsim_profile_clear(&profile);
	return LTE_UE_OK;
}

int s3_softsim_install(const char *hex, size_t len)
{
	struct s3_softsim_profile candidate;
	int rc = len > S3_SOFTSIM_HEX_MAX ? -EINVAL : s3_softsim_decode(hex, len, &candidate);

	if (rc == 0) s3_softsim_set(&candidate);
	s3_softsim_profile_clear(&candidate);
	return rc;
}

const char *lte_ue_err_text(lte_ue_err_t err)
{
	static const char *const text[] = {
		[LTE_UE_OK] = "ok",
		[LTE_UE_ERR_INVALID_ARGUMENT] = "bad argument, or radio not started",
		[LTE_UE_ERR_RADIO_BUSY] = "the radio is in use",
		[LTE_UE_ERR_RADIO_FAILED] = "radio or internal fault",
		[LTE_UE_ERR_NO_SIM] = "no SIM loaded",
		[LTE_UE_ERR_NO_TOWER] = "no tower found on this frequency",
		[LTE_UE_ERR_TOWER_NOT_SUPPORTED] = "this tower type is not supported",
		[LTE_UE_ERR_NO_SYSTEM_INFO] = "tower found, but its settings could not be read",
		[LTE_UE_ERR_NO_ACCESS_RESPONSE] = "the tower did not answer the access request",
		[LTE_UE_ERR_ACCESS_LOST] = "access not confirmed by the tower",
		[LTE_UE_ERR_NO_UPLINK_GRANT] = "the tower gave no uplink turn",
		[LTE_UE_ERR_SIM_AUTH_FAILED] = "the SIM keys were not accepted",
		[LTE_UE_ERR_NETWORK_REJECTED] = "the network refused the subscriber",
		[LTE_UE_ERR_NO_ANSWER] = "the network stopped answering",
		[LTE_UE_ERR_NO_BEARER] = "attached, but no data connection",
		[LTE_UE_ERR_REPLY_TIMEOUT] = "message sent, no reply",
		[LTE_UE_ERR_LINK_LOST] = "the link to the tower was lost",
		[LTE_UE_ERR_NOT_CONFIRMED] = "the tower did not confirm the sign-in",
		[LTE_UE_ERR_PREAMBLE_MADE] = "preamble made for the tower's settings; the next sign-in uses it",
	};
	const unsigned i = (unsigned)err;
	return i < sizeof(text) / sizeof(text[0]) && text[i] ? text[i] : "unknown error";
}
