/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See dect_ip.h. */
#include <string.h>

#include "dect_ip.h"

static const uint32_t backend = 0xfffffffe;
enum { UPLINK = 0, DOWNLINK = 3, NEAR = 5 };	/* routing types, part 5, 5.3.4-2 */

static uint8_t *put32(uint8_t *p, uint32_t v) { return p[0] = (uint8_t)(v >> 24), p[1] = (uint8_t)(v >> 16), p[2] = (uint8_t)(v >> 8), p[3] = (uint8_t)v, p + 4; }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

/* 5.2.8: the routing header to the partner, then the CVG's. IPv6 goes to or from the backend, the configuration from device to device. */
static uint8_t *head(struct dect_ip *i, const struct dect_mac *m, uint8_t *p, int endpoint)
{
	const bool ip = endpoint == DECT_EP_IPV6;
	const int type = !ip ? NEAR : m->fixed ? DOWNLINK : UPLINK, ends = m->fixed ? 3 /* from the backend */ : ip ? 2 /* to it */ : 0;
	*p++ = 0, *p++ = (uint8_t)(!ip << 7 | ends << 3 | type);
	if (ends != 3) p = put32(p, m->device);
	if (ends != 2) p = put32(p, m->peer);
	if (!ip) *p++ = 1, *p++ = 1;		/* hops: count and limit */
	if (type == NEAR || (type == DOWNLINK && m->release < 2)) *p++ = ++i->hops;	/* release 2 took the number out of the downlink */
	return p + dect_cvg_put(p, endpoint, &i->number);
}

void dect_ip_give(struct dect_ip *i, struct dect_mac *m, const uint8_t prefix[8], uint8_t sequence)
{
	memcpy(i->address, prefix, 8), (void)put32(put32(i->address + 8, m->device), m->device);
	memcpy(i->dns, i->address, 16);
	m->sink = m->device, m->sequence = sequence;
}

void dect_ip_out(struct dect_ip *i, struct dect_mac *m, uint32_t frame)
{
	if (!m->linked || m->waiting || !m->sink) return;
	const uint16_t number = i->number;
	const uint8_t hops = i->hops;
	uint8_t *p;
	if (m->fixed && i->owed) {
		/* C.3.2: from this sink, this version, one item: that of the profile, a control element, the prefix, the name server */
		p = put32(head(i, m, m->out, DECT_EP_ANSWER) + 1, m->sink), p[-5] = 0;
		*p++ = m->sequence, *p++ = 1, *p++ = DECT_EP_PROFILE >> 8, *p++ = DECT_EP_PROFILE & 0xff, *p++ = 1 + 9 + 18;
		*p++ = 0, *p++ = 1 << 6, memcpy(p, i->address, 8), p += 8;
		*p++ = 1 << 6 | 1 << 1, *p++ = 1, memcpy(p, i->dns, 16), p += 16;
		i->owed = false;
	} else if (!m->fixed && (!i->known || m->sink != i->sink || m->sequence != i->sequence) && (!i->asked || frame - i->asked > 100)) {
		p = head(i, m, m->out, DECT_EP_REQUEST), *p++ = 0, i->asked = frame ? frame : 1;
	} else {
		if (!m->fixed && !i->known) return;
		p = head(i, m, m->out, DECT_EP_IPV6);
		const int size = i->next(i->user, p);
		if (!size) return i->number = number, i->hops = hops, (void)0;
		p += size;
	}
	m->waiting = (uint16_t)(p - m->out), m->routed = true;
}

/* The profile's item: true: read to its end. The document gives a prefix 9 bytes and its table 10: `prefix` says which. */
static bool read_item(struct dect_ip *i, const struct dect_mac *m, uint32_t sink, const uint8_t *p, const uint8_t *end, int prefix)
{
	bool here = false;
	while (p < end) {
		const int kind = p[0] >> 6, size = kind == 0 ? 1 : kind > 1 ? end - p : p[0] & 2 ? 18 : prefix;
		if (size > end - p) return false;
		if (kind == 1 && size == 18 && (p[1] & 15) == 1) memcpy(i->dns, p + 2, 16);
		if (kind == 1 && size < 18 && !here) memcpy(i->address, p + size - 8, 8), (void)put32(put32(i->address + 8, sink), m->device), here = true;
		p += size;
	}
	return here;
}

void dect_ip_in(struct dect_ip *i, struct dect_mac *m, const uint8_t *data, int size)
{
	const uint8_t *p = data + 2, *const end = data + size;
	if (size < 12) return;
	const int hops = data[1] >> 6, ends = data[1] >> 3 & 7, type = data[1] & 7;
	const uint32_t from = ends < 3 ? get32(p) : backend;
	p += ends < 3 ? 4 : 0;
	const uint32_t to = ends == 0 || ends == 3 ? get32(p) : ends == 2 ? backend : 0 /* everybody: not read */;
	p += (ends == 0 || ends == 3 ? 4 : 0) + hops + (data[0] & 1) * 4 + (type == NEAR);
	if (ends > 4 || hops > 2 || (to != m->device && !(to == backend && m->fixed))) return;
	const uint8_t *body = NULL;
	int endpoint = 0, left = 0;
	/* On the way down there is a number in between by release 1 and none by release 2: where what follows makes sense. */
	for (int skip = 0; skip <= (type == DOWNLINK) && !(body && endpoint >> 4 == DECT_EP_IPV6 >> 4); skip++)
		if ((left = (int)(end - p) - skip) > 0) body = dect_cvg_get(p + skip, &left, &endpoint);
	if (!body) return;
	if (endpoint == DECT_EP_IPV6 && left >= 40 && left <= DECT_IP_MOST && body[0] >> 4 == 6 && 40 + (body[4] << 8 | body[5]) == left) {
		uint8_t whose[8];	/* a device sends from its own address only */
		(void)put32(put32(whose, m->sink), from);
		if (!m->fixed || !memcmp(body + 16, whose, 8)) i->got(i->user, body, left);
	} else if (endpoint == DECT_EP_REQUEST && m->fixed && left && !(body[0] & 31)) i->owed = true;
	else if (endpoint == DECT_EP_ANSWER && !m->fixed && left >= 7 && !(body[0] & 31)) {
		const uint32_t sink = get32(body + 1);
		const uint8_t *item = body + 7;
		for (int k = 0; k < body[6] && body + left - item > 3 && item[2] <= body + left - item - 3; k++, item += 3 + item[2]) {
			if ((item[0] << 8 | item[1]) != DECT_EP_PROFILE) continue;
			if (!read_item(i, m, sink, item + 3, item + 3 + item[2], 9) && !read_item(i, m, sink, item + 3, item + 3 + item[2], 10)) continue;
			i->known = i->fresh = true, i->sink = sink, i->sequence = body[5];
		}
	}
}
