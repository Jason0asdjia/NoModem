/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "nr_nas.h"

#include <string.h>

size_t nr_ie_size(const uint8_t *p, size_t left, size_t *head)
{
	if (!left) return 0;
	const uint8_t i = p[0];
	size_t size = 1;
	*head = 1;				/* 8x to Fx: one octet */
	if (i == 0x12 || i == 0x56 || i == 0x57 || i == 0x58 || i == 0x59) size = 2;
	else if (i == 0x52) size = 7;		/* the last tracking area */
	else if (i == 0x55) size = 3;		/* packet filters */
	else if (i >> 4 == 7) *head = 3, size = left > 2 ? 3 + ((size_t)p[1] << 8 | p[2]) : left + 1;
	else if (i < 0x80) *head = 2, size = left > 1 ? 2U + p[1] : left + 1;
	return size > left ? 0 : size;
}

const uint8_t *nr_ie(const uint8_t *p, size_t left, uint8_t iei, size_t *n)
{
	for (size_t head, size; (size = nr_ie_size(p, left, &head)) > 0; p += size, left -= size)
		if (iei >= 0x80 ? (p[0] & 0xf0) == iei : p[0] == iei) return *n = size - head, p + (p[0] >= 0x80 ? 0 : head);
	return NULL;
}

size_t nr_suci(const char *imsi, int mnc_digits, uint8_t *out)
{
	const char plmn[6] = {imsi[0], imsi[1], imsi[2], mnc_digits == 3 ? imsi[5] : 15, imsi[3], imsi[4]};
	out[0] = 1;				/* SUCI, the number is an IMSI */
	(void)nr_bcd(out + 1, plmn, 6);
	out[4] = 0xf0, out[5] = 0xff;		/* routing indicator 0 */
	out[6] = 0, out[7] = 0;			/* null scheme, no key of the home network */
	imsi += 3 + mnc_digits;
	return 8 + nr_bcd(out + 8, imsi, strlen(imsi));
}

bool nr_suci_imsi(const uint8_t *id, size_t n, char imsi[16])
{
	if (n < 9 || n > 14 || (id[0] & 0x77) != 1 || id[6] & 15) return false;
	char p[7];
	nr_digits(id + 1, 3, p);
	nr_digits(id + 3, 2, p + 3);
	const bool three = id[2] >> 4 != 15;
	if (strlen(p) != 5) return false;
	if (three) p[5] = (char)('0' + (id[2] >> 4)), p[6] = '\0';
	const size_t head = strlen(p);
	char rest[13];
	nr_digits(id + 8, 2 * (n - 8), rest);
	if (head + strlen(rest) > 15) return false;
	memcpy(imsi, p, head);
	strcpy(imsi + head, rest);
	return true;
}
