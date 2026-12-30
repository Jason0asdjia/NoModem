/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts_nas.h"

#include <string.h>

#include "sms.h"		/* nr_bcd() */
#include "lte_phy_internal.h"	/* rrc_read() */
#include "s3_lte_dl.h"		/* write_bits() */

const struct umts_names umts_names[2] = {{UMTS_MM, 0x18, 0x19, 0x12, 0x14, 0x11, 0x1c}, {UMTS_GMM, 0x15, 0x16, 0x12, 0x13, 0x14, 0x1c}};

const uint8_t *umts_ie(const uint8_t *p, size_t left, uint8_t tag, const char *fixed, size_t *n)
{
	while (left) {
		size_t head = 2, size = left > 1 ? 2U + p[1] : left + 1;
		for (const char *f = fixed; *f; f += 2) if (p[0] == (uint8_t)f[0]) head = 1, size = (uint8_t)f[1];
		if (p[0] & 0x80) head = size = 1;
		if (size > left) return NULL;
		if (p[0] == tag) return *n = size - head, p + head;
		p += size, left -= size;
	}
	return NULL;
}

size_t umts_mobile_imsi(const char *imsi, uint8_t *out)
{
	const size_t digits = strlen(imsi);
	out[1] = (uint8_t)((imsi[0] & 15) << 4 | (digits & 1) << 3 | 1);
	out[0] = (uint8_t)(1 + nr_bcd(out + 2, imsi + 1, digits - 1));
	return 1U + out[0];
}

size_t umts_mobile_tmsi(const uint8_t tmsi[4], uint8_t *out)
{
	out[0] = 5, out[1] = 0xf4;
	memcpy(out + 2, tmsi, 4);
	return 6;
}

static void copy(uint8_t **at, const void *from, size_t n) { memcpy(*at, from, n), *at += n; }

size_t umts_challenge(unsigned side, uint8_t ksi, const uint8_t rand[16], const uint8_t autn[16], uint8_t out[40])
{
	uint8_t *at = out;
	if (side == 0) copy(&at, (const uint8_t[]){UMTS_MM, 0x12, ksi}, 3), copy(&at, rand, 16), copy(&at, (const uint8_t[]){0x20, 16}, 2);
	else copy(&at, (const uint8_t[]){UMTS_GMM, 0x12, 0 /* no GPRS cipher */, 0x10 /* reference 1 */, 0x21}, 5), copy(&at, rand, 16),
	     copy(&at, (const uint8_t[]){0x80 | ksi, 0x28, 16}, 3);
	copy(&at, autn, 16);
	return (size_t)(at - out);
}

bool umts_challenge_read(unsigned side, const uint8_t *msg, size_t n, uint8_t *ksi, uint8_t *reference, const uint8_t **rand, const uint8_t **autn)
{
	size_t size = 0, more = 0;
	*reference = 0;
	if (side == 0) {
		if (n < 19) return false;
		*ksi = msg[2] & 7, *rand = msg + 3, size = 16;
		*autn = umts_ie(msg + 19, n - 19, 0x20, "", &more);
	} else {
		if (n < 4) return false;
		*reference = msg[3] >> 4;
		*rand = umts_ie(msg + 4, n - 4, 0x21, "\x21\x11", &size);
		*autn = umts_ie(msg + 4, n - 4, 0x28, "\x21\x11", &more);
		*ksi = n > 21 ? msg[21] & 7 : 7;
	}
	return *rand && *autn && size == 16 && more == 16;
}

/* RES in two parts: 4 bytes in their old place, the others behind. */
size_t umts_response(unsigned side, uint8_t reference, const uint8_t res[8], uint8_t out[16])
{
	uint8_t *at = out;
	if (side == 0) copy(&at, (const uint8_t[]){UMTS_MM, 0x14}, 2);
	else copy(&at, (const uint8_t[]){UMTS_GMM, 0x13, reference, 0x22}, 4);
	copy(&at, res, 4);
	copy(&at, (const uint8_t[]){side ? 0x29 : 0x21, 4}, 2);
	copy(&at, res + 4, 4);
	return (size_t)(at - out);
}

bool umts_response_read(unsigned side, const uint8_t *msg, size_t n, uint8_t res[8])
{
	static const char fixed[] = "\x22\x05";
	size_t size = 4, more = 0;
	if (n < 6) return false;
	const uint8_t *const first = side ? umts_ie(msg + 3, n - 3, 0x22, fixed, &size) : msg + 2, *const rest = side ? umts_ie(msg + 3, n - 3, 0x29, fixed, &more) : umts_ie(msg + 6, n - 6, 0x21, "", &more);
	if (!first || !rest || more != 4) return false;		/* a 2G answer; or a card with another length than ours */
	memcpy(res, first, 4), memcpy(res + 4, rest, 4);
	return true;
}

size_t umts_failure(unsigned side, uint8_t cause, const uint8_t auts[14], uint8_t out[20])
{
	memcpy(out, (const uint8_t[]){umts_names[side].protocol, 0x1c, cause, side ? 0x30 : 0x22, 14}, 5);
	if (cause != UMTS_CAUSE_SYNCH) return 3;
	memcpy(out + 5, auts, 14);
	return 19;
}

bool umts_failure_read(unsigned side, const uint8_t *msg, size_t n, uint8_t *cause, const uint8_t **auts)
{
	size_t size;
	if (n < 3) return false;
	*cause = msg[2];
	*auts = umts_ie(msg + 3, n - 3, side ? 0x30 : 0x22, "", &size);
	return *cause != UMTS_CAUSE_SYNCH || (*auts && size == 14);
}

/* 25.331 11.2, PCCH-Message: a list of one record, no change of system information; the core network's name, "terminating low priority signalling". */
void umts_page(unsigned side, const uint8_t tmsi[4], uint8_t block[30])
{
	size_t at = 0;
	memset(block, 0, 30);
	write_bits(block, &at, 0x20, 7), write_bits(block, &at, 0, 1);
	write_bits(block, &at, 5, 3), write_bits(block, &at, side, 1), write_bits(block, &at, side ? 2 : 1, 3);
	for (int i = 0; i < 4; i++) write_bits(block, &at, tmsi[i], 8);
}

int umts_paged(const uint8_t block[30], const uint8_t *const tmsi[2])
{
	struct rrc_bits in = {.bytes = block, .bits = 240};
	(void)rrc_read(&in, 1);
	const unsigned have = rrc_read(&in, 3);
	for (unsigned n = have & 4 ? rrc_read(&in, 3) + 1 : 0; n; n--) {
		if (rrc_read(&in, 1)) {						/* a phone named by its U-RNTI: one in a state we are never in */
			(void)rrc_read(&in, 32);
			if (rrc_read(&in, 1)) (void)rrc_read(&in, 6);
			continue;
		}
		(void)rrc_read(&in, 3);
		const unsigned side = rrc_read(&in, 1), kind = rrc_read(&in, 3);
		if (kind == 0) for (unsigned digits = rrc_read(&in, 4) + 6; digits; digits--) (void)rrc_read(&in, 4);
		else if (kind < 3) {
			const uint32_t is = rrc_read(&in, 32);
			const uint8_t *const own = tmsi[side];
			if (!in.truncated && own && is == ((uint32_t)own[0] << 24 | (uint32_t)own[1] << 16 | (uint32_t)own[2] << 8 | own[3])) return (int)side;
		} else return -1;
	}
	return -1;
}
