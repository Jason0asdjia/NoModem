/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* IPv6 over a DECT NR+ link by the IPv6 profile (ETSI TS 103 874-3): whole packets of up to 1,280 bytes, not compressed (5.6: always allowed), with
 * the DLC's routing header (TS 103 636-5, 5.3.4) to and from the backend. There are no router or neighbour messages (5.5): prefix and name server come
 * as configuration data (TS 103 636-5 release 2, annex C; the profile's annex A), an address ends with the numbers of the sink and the device (5.4.2).
 * The fixed side is the sink. Not there: packets between devices, link-local ones and multicast. */
#ifndef DECT_IP_H_
#define DECT_IP_H_
#include "dect_mac.h"

enum {
	/* From ETSI's list of DECT-2020 NR endpoint multiplexing addresses: whole IPv6 packets; the IPv6 profile's part of the configuration data (its
	 * annex A.1); a request for these data, and the answer */
	DECT_EP_IPV6 = 0x8002, DECT_EP_PROFILE = 0x8003, DECT_EP_REQUEST = 0x8004, DECT_EP_ANSWER = 0x8005,
	DECT_CVG_HEAD = 5, DECT_IP_MOST = 1280,	/* bytes at most */
};
/* The convergence layer's header (part 5, clause 6), which says what the data is; the DLC below cuts and repeats. For data of this endpoint,
 * 0: none (Data Transparent IE, 6.3.6), else a Data EP IE (6.3.5) with the next number. Its size. */
static inline int dect_cvg_put(uint8_t *to, int endpoint, uint16_t *number)
{
	if (!endpoint) return to[0] = 3, 1;
	*number = (*number + 1) & 0xfff;
	return to[0] = 2, to[1] = (uint8_t)(endpoint >> 8), to[2] = (uint8_t)endpoint, to[3] = (uint8_t)(*number >> 8), to[4] = (uint8_t)*number, DECT_CVG_HEAD;
}
/* The data behind it: *size, from the whole to the data, and *endpoint; NULL: nothing we know, or cut into segments here. */
static inline const uint8_t *dect_cvg_get(const uint8_t *p, int *size, int *endpoint)
{
	const int ext = p[0] >> 6, kind = p[0] & 63;	/* also: header format 1 */
	const uint8_t *const end = p + *size;
	p += 1 + ext;
	if (*size < 1 + ext || ext == 3 || (kind != 2 && kind != 3)) return NULL;
	const int length = ext == 1 ? p[-1] : ext == 2 ? p[-2] << 8 | p[-1] : (int)(end - p);
	if (length > end - p) return NULL;
	*endpoint = 0, *size = length;
	if (kind == 3) return p;
	const int head = length > 2 && p[2] >> 5 & 1 ? 6 : 4;	/* with the whole's length */
	if (length < head || p[2] >> 6) return NULL;
	return *endpoint = p[0] << 8 | p[1], *size = length - head, p + head;
}

struct dect_ip {
	uint8_t address[16], dns[16];	/* FT: its own (the first 8 bytes are the prefix it gives) and the name server; PT: the same of ours, once known */
	bool known, fresh;		/* PT: they are here; they are new: whoever looks clears it */
	int (*next)(void *user, uint8_t *to);	/* the next packet to go, its size, 0: none */
	void (*got)(void *user, const uint8_t *packet, int size);
	void *user;
	bool owed;			/* FT: the configuration is asked for */
	uint32_t sink, asked;		/* PT: of the configuration we have; the frame of the last request */
	uint8_t sequence, hops;
	uint16_t number;
};
/* The fixed side's addresses under this prefix; its beacon says from now on that there is a configuration. */
void dect_ip_give(struct dect_ip *i, struct dect_mac *m, const uint8_t prefix[8], uint8_t sequence);
/* When the link asks for data: fills mac.out if there is something to send. frame: the link's, it times the requests. */
void dect_ip_out(struct dect_ip *i, struct dect_mac *m, uint32_t frame);
/* What the MAC's in() gets with a routing header. */
void dect_ip_in(struct dect_ip *i, struct dect_mac *m, const uint8_t *data, int size);
#endif
