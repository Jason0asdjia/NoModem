/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See dect_mac.h. Clauses are part 4's. */
#include <string.h>

#include "dect_mac.h"
#include "s3_lte_sec.h"

enum { DATA_HEADER, BEACON_HEADER, UNICAST_HEADER };	/* 6.3.2-2 */
enum { PADDING, USER_DATA = 3, CLUSTER_BEACON = 9, REQUEST, RESPONSE, RELEASE, SECURITY = 16, ROUTE_INFO, ALLOCATION, RACH_RESOURCE, CAPABILITY, SHORT = 64, KEEP_ALIVE = SHORT + 2 };	/* 6.3.4-2, -3 */
enum { subslots = 2, in_length = 0x40, mic_bytes = 5 };
static const uint16_t periods[] = {1, 5, 10, 50, 100, 150, 200, 400, 800, 1600, 3200};	/* cluster beacon period, frames */

static uint8_t *put32(uint8_t *p, uint32_t v) { return p[0] = (uint8_t)(v >> 24), p[1] = (uint8_t)(v >> 16), p[2] = (uint8_t)(v >> 8), p[3] = (uint8_t)v, p + 4; }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static uint8_t *put(uint8_t *p, int kind, const uint8_t *ie, int size) { return p[0] = (uint8_t)kind, memcpy(p + 1, ie, (size_t)size), p + 1 + size; }	/* its size follows from what is in it */

/* 6.4.3.5: release 1, DLC service types 0 to 3, one antenna, MCS 4, 16,000 bytes, one process, feedback after 6 subslots, half a frame's delay understood. */
static uint8_t *put_capability(uint8_t *p, const struct dect_mac *m)
{
	const uint8_t c[7] = {1, (uint8_t)(m->fixed << 2 | 1), (uint8_t)(m->secure << 5 /* mode 1 */ | 4 << 2), 3 << 4 /* 10 dBm */, 5 << 4 /* 0 dB */ | 4, 0, 6 << 4 | 1 << 3};
	return put(p, CAPABILITY, c, sizeof(c));
}

/* The length of a message that does not carry it. */
static int size_of(int kind, const uint8_t *p, int left)
{
	if (left < 1) return -1;
	const int f = p[0], g = left > 1 ? p[1] : 0, flows = f >> 2 & 7, some = flows == 7 ? 0 : flows;
	switch (kind) {
	case CLUSTER_BEACON: return 4 + (g >> 4 & 1) + (g >> 2 & 1) + (g & 2) + (g & 1) * 4;
	case REQUEST: return 4 + some + (f & 1) * 7 + (g >> 7) * 2;
	case RESPONSE: return f & 0x80 ? 1 + (f >> 5 & 1) * 2 + some + (f & 2) : 2;
	case RELEASE: return 1;
	case ALLOCATION: return f >> 6 ? 4 + (f >> 6 == 3) * 2 + (f >> 4 & 1) * 2 + (f >> 1 & 7 ? 2 : 0) + (f & 1) + (g >> 7) * 2 + (g >> 6 & 1) : 1;
	case RACH_RESOURCE: return 5 + (f >> 3 & 3 ? 2 : 0) + (f >> 2 & 1) + (f & 2) + (f & 1) * 2;
	case CAPABILITY: return 7 + 5 * (f >> 5);
	case ROUTE_INFO: return 6;
	case SECURITY: return 5;
	default: return -1;
	}
}

/* 6.3.4: the next message: its kind, begin and size; NULL: no more, or one of unknown length. */
static const uint8_t *next(const uint8_t *p, const uint8_t *end, int *kind, int *size)
{
	if (p >= end) return NULL;
	const int ext = p[0] >> 6;
	*kind = p[0] & 63;
	if (ext == 3) *kind = SHORT + (p[0] & 31), *size = p[0] >> 5 & 1, p++;
	else if (ext) {
		if (end - p < 1 + ext) return NULL;
		*size = ext == 1 ? p[1] : p[1] << 8 | p[2], p += 1 + ext;
	} else p++, *size = size_of(*kind, p, (int)(end - p));
	return *kind % SHORT == PADDING || *size < 0 || *size > end - p ? NULL : p;
}

/* 5.9, mode 1. The counter block: who sends to whom, the packet's count (HPC and sequence number), and a block number from 0 at the first ciphered byte. */
static void cipher(const struct dect_mac *m, uint32_t from, uint32_t to, uint64_t count, uint8_t *p, int size)
{
	uint8_t block[16];
	(void)put32(put32(put32(put32(block, from), to), (uint32_t)(count >> 12)), (uint32_t)count << 20);
	s3_lte_ctr(m->keys + 16, block, p, (size_t)size, p);
}
/* An HPC that we send with. None may come twice with the same keys, also after a restart: a higher one is kept before it is used. That takes 2 ms: the fixed
 * side, with 10 a second, keeps far ahead and in good time (early), not when it has to answer. So the portable side keeps few ahead: after a start it goes on
 * from there, and the fixed side follows it. */
static void used(struct dect_mac *m, uint32_t hpc, bool early)
{
	const uint32_t step = m->fixed ? 0x10000 : 0x100;
	if (hpc > m->hpc) m->hpc = hpc;
	if (hpc + (early ? step / 2 : 0) > m->kept) m->kept = hpc + step, m->keep(m);
}
void dect_mac_secure(struct dect_mac *m, const uint8_t keys[32], uint32_t kept, void (*keep)(struct dect_mac *m))
{
	memcpy(m->keys, keys, 32), m->secure = true, m->hpc = m->kept = kept, m->keep = keep, m->tx = m->rx = (uint64_t)kept << 12 | 0xfff, m->seen = ~0ULL;
}
/* A packet we hear, deciphered in its place: false: not from somebody with our keys, or heard before. Its header (`head` bytes) stays readable. */
static bool genuine(struct dect_mac *m, uint8_t *block, int size, int head, uint32_t from)
{
	const bool beacon = (block[0] & 15) == BEACON_HEADER;
	const uint32_t number = beacon ? 0 : (uint32_t)(block[1] & 15) << 8 | block[2];
	uint64_t count = m->rx - 0x800 + ((number - (uint32_t)m->rx + 0x800) & 0xfff);	/* the nearest to the last one */
	uint8_t *body = block + head, mic[16], wrong = 0;
	bool told = false;
	if (block[0] >> 4 == 2) {
		int kind, length;
		const uint8_t *const ie = next(body, block + size, &kind, &length);
		if (!ie || (kind != SECURITY && kind != SHORT + SECURITY)) return false;
		told = length == 5 && !(ie[0] >> 6), body = block + (ie - block) + length;
		if (told) count = (uint64_t)get32(ie + 1) << 12 | number;
	} else if (beacon || block[0] >> 4 > 1) return false;
	const uint64_t behind = m->rx - count;
	if (beacon ? !told || (from == m->beacon_from && count >> 12 <= m->beacon_hpc) : count <= m->rx && (behind > 63 || m->seen >> behind & 1)) return m->n.twice++, false;
	cipher(m, from, beacon ? 0xffffffff : m->device, count, body, (int)(block + size - body));
	s3_lte_cmac(m->keys, block, (size_t)(size - mic_bytes), mic);
	for (int i = 0; i < mic_bytes; i++) wrong |= mic[i] ^ block[size - mic_bytes + i];
	if (wrong) return m->n.foreign++, false;
	if (beacon) return m->beacon_from = from, m->beacon_hpc = (uint32_t)(count >> 12), m->hpc = m->hpc > m->beacon_hpc ? m->hpc : m->beacon_hpc, true;
	if (count > m->rx) m->seen = count - m->rx > 63 ? 1 : m->seen << (count - m->rx) | 1, m->rx = count;
	else m->seen |= 1ULL << behind;
	used(m, (uint32_t)(count >> 12), false);
	/* From here on in both directions; a lower one than ours would come twice. */
	if (told && count >> 12 > m->tx >> 12) m->tx = count >> 12 << 12 | (block[1] >> 4 & 1 ? 0 : m->tx & 0xfff);
	return true;
}

static int packet_bytes(int length, int mcs) { return dect_bytes((struct dect_shape){(uint8_t)length, (uint8_t)mcs}); }
/* What our place holds. */
static int longest(const struct dect_mac *m)
{
	const int place = m->fixed ? m->share.down_length : m->share.up_length;
	return place <= subslots || m->tight ? subslots : place > DECT_LONGEST ? DECT_LONGEST : place;
}
int dect_mac_room(const struct dect_mac *m) { return packet_bytes(longest(m), m->now) - 7 - (m->secure ? mic_bytes : 0); }	/* 3 of headers, 2 of the message, 2 of the DLC */

int dect_mac_make(struct dect_mac *m, enum dect_what what, uint8_t control[10], uint8_t *block)
{
	const bool piece = what == DECT_DATA && m->waiting && !m->held && !m->brief;	/* the other ones want no feedback: format 001 */
	/* 5.2.6 of part 5: a segment that does not get through at its MCS is taken back, for shorter ones at a lower MCS. Only after a
	 * NACK: a receiver that saw none of its packets would take the turned indication for the one before, which it has. */
	if (piece && m->on_way && m->tries >= 6 && m->refused && m->on_mcs > m->now) m->on_way = false, m->new_out = !m->new_out;
	const bool again = piece && m->on_way;
	const int left = m->waiting - m->through, head = m->through ? 4 : 2;	/* part 5, 5.3.3.1: the offset if it is not the first segment */
	const int secure = !m->secure ? 0 : what == DECT_BEACON || what == DECT_REQUEST ? 2 /* the HPC goes along */ : 1, mic = secure ? mic_bytes : 0;
	if (piece && !again) m->on_mcs = m->now, m->tries = 0, m->refused = false, m->on_length = (uint8_t)(left + 5 + head + mic > packet_bytes(subslots, m->now) ? longest(m) : subslots);
	const int type = what == DECT_BEACON ? 1 : 2, mcs = piece ? m->on_mcs : what == DECT_DATA && !m->brief ? m->now : what == DECT_DATA ? 0 : what == DECT_BEACON && secure ? 2 /* it is longer */ : 1, length = piece ? m->on_length : subslots, whole = packet_bytes(length, mcs), size = whole - mic;
	uint8_t *p = block, ie[8];
	if (what == DECT_DATA) m->brief = false, m->tight -= m->tight > 0;
	/* 6.2.1: the length in subslots less 1 */
	memset(control, 0, 10);
	control[0] = (uint8_t)((type == 2 && !piece) << 5 | (length - 1)), control[1] = (uint8_t)m->network;
	control[2] = (uint8_t)(m->id >> 8), control[3] = (uint8_t)m->id, control[4] = (uint8_t)(m->power << 4 | mcs);
	if (type == 2) control[5] = (uint8_t)(m->peer_id >> 8), control[6] = (uint8_t)m->peer_id;
	if (piece) control[7] = (uint8_t)(m->new_out << 3);	/* version 0, process 0 */
	/* 6.2.2: format 1, or 6 for a NACK: nothing is kept of a block that could not be read */
	if (what == DECT_DATA) control[8] = m->answer == 1 ? 1 << 4 | 1 : m->answer ? 6 << 4 : 4 << 4 /* none, but the CQI */, control[9] = m->cqi, m->answer = 0;
	memset(block, 0, (size_t)whole);
	/* The packet's number, from 1 after a request: at 0 the HPC goes up by one. A repeated one has its old number, and is the same to the bit. */
	if (secure == 2) used(m, m->hpc + 1, true);
	if (secure && what == DECT_REQUEST) m->tx = m->rx = (uint64_t)m->hpc << 12, m->seen = 1;
	const uint64_t count = what == DECT_BEACON ? (uint64_t)m->hpc << 12 : again ? m->number : ++m->tx;
	if (secure == 1) used(m, (uint32_t)(count >> 12), what == DECT_DATA);
	uint8_t security[5] = {what == DECT_REQUEST};	/* for this packet, or for both ways from now on */
	(void)put32(security + 1, m->hpc);
	*p++ = (uint8_t)(secure << 4 | (what == DECT_BEACON ? BEACON_HEADER : what == DECT_DATA ? DATA_HEADER : UNICAST_HEADER));
	if (what == DECT_BEACON) p = put32(p, m->network) - 1, p = put32(p, m->device);
	else *p++ = (uint8_t)((what == DECT_REQUEST || what == DECT_RESPONSE) << 4 /* the numbers begin */ | (count >> 8 & 15)), *p++ = (uint8_t)count;
	if (what != DECT_BEACON && what != DECT_DATA) p = put32(p, m->peer), p = put32(p, m->device);
	if (secure == 2) p = put(p, SECURITY, security, 5);
	uint8_t *const body = p;
	if (what == DECT_BEACON) {
		int code = 0;
		while (periods[code] < m->beacon_every) code++;
		p = put(p, CLUSTER_BEACON, (uint8_t[]){m->sfn, 0, (uint8_t)(1 << 4 | code) /* network beacon: 100 ms, none is sent */, 0}, 4);
		/* any MCS and up to 4 subslots; who gets no answer waits longer; valid until the beacon after the next one */
		p = put(p, RACH_RESOURCE, (uint8_t[]){1 << 3 | 1 << 2 /* from an SFN on */, m->rach.start, m->rach.length, (uint8_t)(4 << 3 | m->rach.cw_min / 8), (uint8_t)(m->rach.half << 7 | (m->rach.window - 1) << 3 | m->rach.cw_max / 256), m->rach.every, (uint8_t)(2 * m->beacon_every), (uint8_t)(m->sfn + m->rach.from)}, 8);
		if (m->sink) (void)put32(ie, m->sink), ie[4] = 0, ie[5] = m->sequence, p = put(p, ROUTE_INFO, ie, 6);	/* no hop to it */
	} else if (what == DECT_DATA) {
		if (piece) {
			/* All of it, its first, last or another segment. */
			const int room = size - 5 - head;
			if (!again) m->part = (uint16_t)(left < room ? left : room);
			const int si = m->part == left ? m->through ? 2 : 0 : m->through ? 3 : 1;
			ie[0] = in_length | USER_DATA, ie[1] = (uint8_t)(head + m->part), ie[2] = (uint8_t)((m->routed ? 2 : 3) << 4 | si << 2 | m->sn_out >> 8), ie[3] = (uint8_t)m->sn_out, ie[4] = (uint8_t)(m->through >> 8), ie[5] = (uint8_t)m->through;
			memcpy(p, ie, 2 + (size_t)head), memcpy(p + 2 + head, m->out + m->through, m->part), p += 2 + head + m->part;
			again ? m->n.again++ : m->n.sent++, m->on_way = true, m->number = count, m->tries += m->tries < 255;
		} else *p++ = 0xc0 | (KEEP_ALIVE - SHORT);
	} else {
		if (what == DECT_REQUEST) p = put(p, REQUEST, (uint8_t[]){1 << 2, 0, 1 << 5 | 30, 1 << 5 | 30, USER_DATA}, 5);	/* first association, one flow, one process each way, repeats within 500 ms */
		else if (what == DECT_RESPONSE) p = put(p, RESPONSE, (uint8_t[]){0x80 | 7 << 2}, 1);	/* all as asked for */
		else if (what == DECT_REFUSED) p = put(p, RESPONSE, (uint8_t[]){0, 4 << 4 | 2}, 2);	/* other reason, 10 s */
		else p = put(p, RELEASE, (uint8_t[]){0}, 1);
		if (what == DECT_REQUEST || what == DECT_RESPONSE) p = put_capability(p, m);
		if (what == DECT_RESPONSE)	/* both ways, again every so many frames, for good, from an SFN on */
			p = put(p, ALLOCATION, (uint8_t[]){3 << 6 | 1 << 1 | 1, 0, m->share.down, m->share.down_length, m->share.up, m->share.up_length, m->share.every, 255, (uint8_t)m->share.sfn}, 9);
	}
	/* 6.4.3.8 */
	const int rest = (int)(block + size - p);
	if (rest == 1) *p = 0xc0;
	else if (rest == 2) *p = 0xe0;
	else if (rest > 2) p[0] = in_length, p[1] = (uint8_t)(rest - 2);
	if (secure) {
		uint8_t code[16];
		s3_lte_cmac(m->keys, block, (size_t)size, code), memcpy(block + size, code, mic_bytes);
		cipher(m, m->device, what == DECT_BEACON ? 0xffffffff : m->peer, count, body, (int)(block + whole - body));
	}
	return type;
}

void dect_mac_answer(struct dect_mac *m, const uint8_t *control, bool good)
{
	if (!m->linked || (control[5] << 8 | control[6]) != m->id || (control[2] << 8 | control[3]) != m->peer_id) return;
	const int format = control[8] >> 4, info = (control[8] & 15) << 8 | control[9];
	/* 6.2.2: process 0 confirmed, in one of the formats that can say so */
	const bool yes = format == 1 || format == 5 ? info >> 8 == 1 : format == 3 ? info >> 8 == 1 || (info >> 4 & 15) == 1 : format == 4 && info >> 11;
	if (yes && m->on_way && !m->held) {
		m->on_way = false, m->new_out = !m->new_out, m->through += m->part;
		if (m->through >= m->waiting) m->waiting = m->through = 0, m->sn_out = (m->sn_out + 1) & 0x3ff, m->n.done++;
	}
	if (format && format != 5 && format < 7) m->now = (info & 15) > m->mcs ? m->mcs : (info & 15) ? (uint8_t)((info & 15) - 1) : 0;	/* 6.2.2-3 */
	m->refused |= !m->held && (format == 6 || format == 1) && !yes && !(info >> 9);
	if (!(control[0] >> 5) && !(control[7] & 7)) {
		const bool new = control[7] >> 3 & 1;
		if (!m->in_known || new != m->new_in) m->in_known = true, m->new_in = new, m->in_done = false;
		m->answer = good ? 1 : 2;
	}
	m->n.unread += !good;
}

enum dect_what dect_mac_heard(struct dect_mac *m, int type, const uint8_t *control, uint8_t *block, int size)
{
	const uint8_t *p = block + 1;
	const int header = block[0] & 15, id = control[2] << 8 | control[3];
	static const uint8_t sizes[] = {2, 7, 10};
	int kind, length;
	if (block[0] >> 6 || header > UNICAST_HEADER || size < 1 + sizes[header] + (m->secure ? mic_bytes : 0)) return DECT_NOTHING;	/* another version */
	if (type == 2 && (control[5] << 8 | control[6]) != m->id && (control[5] & control[6]) != 0xff) return DECT_NOTHING;
	const uint32_t network = (get32(p) & 0xffffff00U) | control[1], from = header == BEACON_HEADER ? get32(p + 3) : header == UNICAST_HEADER ? get32(p + 6) : m->peer;
	if (header == BEACON_HEADER ? m->fixed || (m->network && network != m->network) || (m->peer && from != m->peer) :
	    header == UNICAST_HEADER ? get32(p + 2) != m->device || ((!m->fixed || m->linked) && from != m->peer) : !m->linked || id != m->peer_id) return DECT_NOTHING;	/* (one link: another device must not move its counters) */
	/* With keys nobody without them is heard, and the other way round. */
	if (m->secure != !!(block[0] >> 4) || (m->secure && !genuine(m, block, size, 1 + sizes[header], from))) return DECT_NOTHING;
	const uint8_t *const end = block + size - (m->secure ? mic_bytes : 0);
	if (header == BEACON_HEADER) {
		bool beacon = false, open = false;
		uint32_t sink = 0;
		int begin = -1;
		for (p += 7; (p = next(p, end, &kind, &length)) != NULL; p += length) {
			if (kind == CLUSTER_BEACON && length >= 4) {
				m->sfn = p[0], m->beacon_every = periods[(p[2] & 15) < 11 ? p[2] & 15 : 10];
				m->frame_offset = p[1] & 4 && length > 4 + (p[1] >> 4 & 1) ? p[4 + (p[1] >> 4 & 1)] : 0, beacon = true;
			}
			if (kind == ROUTE_INFO && length >= 6) sink = get32(p), m->sequence = p[5];
			if (kind == RACH_RESOURCE && length >= 5) {
				const bool again = p[0] >> 3 & 3 && length >= 7;
				m->rach.start = p[1], m->rach.length = (uint8_t)((p[2] & 127) << (p[2] >> 7)), m->rach.half = p[4] >> 7, m->rach.window = (uint8_t)((p[4] >> 3 & 15) + 1), m->rach.cw_min = (uint16_t)((p[3] & 7) * 8), m->rach.cw_max = (uint16_t)((p[4] & 7) * 256);
				m->rach.every = again && (p[0] >> 3 & 3) == 1 && p[5] ? p[5] : (uint8_t)(m->beacon_every < 255 ? m->beacon_every : 255), open = true;
				if (p[0] & 4 && length > 5 + 2 * !!(p[0] >> 3 & 3)) begin = p[5 + 2 * !!(p[0] >> 3 & 3)];
			}
		}
		if (!beacon || (!open && !m->linked)) return DECT_NOTHING;
		m->sink = sink;
		m->rach.from = begin < 0 ? 0 : (uint8_t)(begin - m->sfn);
		if (!m->rach.every) m->rach.every = 1;	/* its message stood before the beacon's */
		m->network = network, m->peer = from, m->peer_id = (uint16_t)id, m->n.beacons++;
		return DECT_BEACON;
	}
	if (header == UNICAST_HEADER) {
		enum dect_what what = DECT_NOTHING;
		bool places = false;
		uint8_t release = 1;
		for (p += 10; (p = next(p, end, &kind, &length)) != NULL; p += length) {
			if (kind == REQUEST && m->fixed) what = DECT_REQUEST;
			if (kind == RESPONSE && !m->fixed && length) what = p[0] >> 7 ? DECT_RESPONSE : DECT_REFUSED;
			if (kind == CAPABILITY && length) release = p[0] & 31;
			if (kind == RELEASE && m->linked) what = DECT_RELEASE;
			if (kind == ALLOCATION && !m->fixed && length >= 8 && p[0] >> 6 == 3 && !(p[0] & 0x10)) {
				m->share.down = p[2], m->share.down_length = (uint8_t)((p[3] & 127) << (p[3] >> 7)), m->share.up = p[4], m->share.up_length = (uint8_t)((p[5] & 127) << (p[5] >> 7));
				m->share.every = (p[0] >> 1 & 7) == 1 && p[6] ? p[6] : 1, m->share.sfn = p[0] & 1 && length > 6 + 2 * !!(p[0] >> 1 & 7) ? p[6 + 2 * !!(p[0] >> 1 & 7)] : -1, places = true;
			}
		}
		if (what == DECT_REQUEST || what == DECT_RESPONSE) m->release = release;
		if (what == DECT_REQUEST) m->peer = from, m->peer_id = (uint16_t)id;
		if (what == DECT_RESPONSE && !places) m->share.every = 0;	/* a link by random access alone */
		if (what == DECT_REQUEST || what == DECT_RESPONSE) m->linked = true, m->on_way = m->held = m->in_known = false, m->answer = 0, m->now = 0;
		if (m->linked && from != m->partner) m->partner = from, m->waiting = m->through = 0, m->routed = false, m->sn_out = 0, m->sn_in = m->in_number = 0xffff;
		if (what == DECT_RELEASE) m->linked = false;
		return what;
	}
	if (!(control[0] >> 5)) {
		if (m->in_done) return m->n.twice++, DECT_DATA;	/* our answer was lost */
		m->in_done = true;
	}
	for (p += 2; (p = next(p, end, &kind, &length)) != NULL; p += length) {
		if (kind < USER_DATA || kind >= USER_DATA + 4 || length < 3 || !m->in) continue;
		const int dlc = p[0] >> 4, si = dlc > 1 ? p[0] >> 2 & 3 : 0, sn = (p[0] & 3) << 8 | p[1], head = dlc < 2 ? 1 : si > 1 ? 4 : 2;
		if (dlc > 3 || length <= head) continue;	/* control */
		if (dlc > 1 && sn == m->sn_in) {
			m->n.twice++;
			continue;
		}
		const uint8_t *from = p + head;
		int size = length - head;
		if (si) {	/* they come in order; one taken back and cut anew may overlap */
			const int at = si > 1 ? p[2] << 8 | p[3] : 0;
			if (!at) m->in_number = (uint16_t)sn, m->in_have = 0;
			if (sn != m->in_number || at > m->in_have || at + size > DECT_PIECE) continue;
			memcpy(m->in_part + at, from, (size_t)size), m->in_have = (uint16_t)(at + size);
			if (si != 2) continue;
			from = m->in_part, size = m->in_have;
		}
		if (dlc > 1) m->sn_in = (uint16_t)sn;
		m->n.heard++, m->in(m->user, from, size, !(dlc & 1));	/* 0 and 2: with a routing header */
	}
	return DECT_DATA;
}
