/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See dect_phone.h. */
#include <stdio.h>
#include <string.h>

#include <esp_sdr/esp_sdr_tx.h>

#include "board_xtal.h"
#include "dect_ip.h"
#include "dect_phone.h"
#include "lte_ue_priv.h"
#include "s3_lte_sec.h"
#include "sdr_os.h"

static struct lte_ue me;
static struct lte_ue_config settings;
static const struct lte_ue_hold *hooks;
static struct dect_link link;
static struct dect_ip ip;

static uint8_t keys[32];
static bool have_keys;
const uint8_t *dect_link_keys(void) { return have_keys ? keys : NULL; }
int dect_link_set_keys(const char *hex, size_t length)
{
	unsigned v;
	have_keys = false, wipe(keys, sizeof(keys));
	if (!hex) return 0;
	for (int i = 0; length == 64 && i < 32 && sscanf(hex + 2 * i, "%2x", &v) == 1; have_keys = ++i == 32) keys[i] = (uint8_t)v;
	return have_keys ? 0 : -1;
}
static const char counter[] = "dect_hpc";
static void keep(struct dect_mac *m)
{
	if (board_value_store(counter, (int32_t)m->kept)) sdr_console_printf("dect: the counter cannot be stored: off\n"), ((struct dect_link *)m)->stop = true;
}

bool dect_link_ready(struct dect_link *l, int32_t khz, int32_t ppb, int step)
{
	static const int8_t powers[] = {-40, -30, -20, -16, -12, -8, -4, 0, 4, 7, 10, 13, 16, 19, 21, 23};	/* dBm, part 4, table 6.2.1-3a */
	static void *work, *room;
	static uint32_t device;
	if (!work) work = heap_caps_aligned_alloc(16, DECT_WORK, MALLOC_CAP_INTERNAL);
	if (!room) room = heap_caps_aligned_alloc(16, 4 * DECT_ROOM, MALLOC_CAP_INTERNAL);
	if (!device) device = 0x01000000 | (esp_random() & 0xffffff);
	memset(l, 0, sizeof(*l));
	l->work = work, l->room = room, l->khz = khz, l->ppb = l->wanted = ppb;
	l->mac.device = device, l->mac.id = (uint16_t)(1 + esp_random() % 0xfffe), l->mac.mcs = 4;
	while (l->mac.power < 15 && 4 * powers[l->mac.power + 1] <= esp_sdr_tx_power(step)) l->mac.power++;
	/* The keys' counter goes on where it was, the first time from anywhere: then boards that lost theirs hardly meet again. */
	int32_t kept = (int32_t)(esp_random() >> 1);
	if (have_keys) (void)board_value_load(counter, &kept), dect_mac_secure(&l->mac, keys, (uint32_t)kept, keep);
	const bool over = have_keys && (uint32_t)kept >> 28 == 15;
	sdr_console_printf("dect: %s\n", over ? "the counter is at its end" : have_keys ? "encrypted, only with sides that have the same keys" : "NOT encrypted: no keys");
	return work && room && !over;
}

static int next(void *user, uint8_t *to) { return (void)user, (int)hooks->next_ul(hooks->arg, to, DECT_IP_MOST); }
static void got(void *user, const uint8_t *packet, int size) { (void)user, hooks->dl(hooks->arg, packet, (size_t)size); }
static void in(void *user, const uint8_t *data, int size, bool routed)
{
	(void)user;
	if (routed) dect_ip_in(&ip, &link.mac, data, size);
}
static void poll(struct dect_link *l)
{
	if (hooks->keep && !hooks->keep(hooks->arg)) l->stop = true;
	dect_ip_out(&ip, &l->mac, l->frame);
	if (ip.fresh) ip.fresh = false, me.status.stage = LTE_UE_STAGE_BEARER, hooks->up(hooks->arg, ip.address, ip.dns);
}

/* ---- lte_ue.h ---- */

const struct dect_link *dect_phone_link(void) { return link.work ? &link : NULL; }
struct lte_ue *lte_ue_get(void) { return &me; }
void lte_ue_status(const lte_ue_t *handle, struct lte_ue_status *out) { *out = handle->status, out->state = handle->state; }

lte_ue_err_t lte_ue_start(const struct lte_ue_config *config, lte_ue_t **handle)
{
	if (!config || !handle || config->tx_gain < 0 || config->tx_gain > 17) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (me.busy) return LTE_UE_ERR_RADIO_BUSY;
	settings = *config, *handle = &me, me.state = LTE_UE_STATE_IDLE;
	dect_init();
	return LTE_UE_OK;
}

lte_ue_err_t lte_ue_hold(lte_ue_t *handle, const struct lte_ue_tower *tower, const struct lte_ue_hold *h)
{
	if (!handle || !tower || !h || !h->up || !h->next_ul || !h->dl || !settings.allow_tx) return LTE_UE_ERR_INVALID_ARGUMENT;
	me.busy = true, me.state = LTE_UE_STATE_CONNECTING, me.status.stage = LTE_UE_STAGE_SYNC, hooks = h;
	ip = (struct dect_ip){.next = next, .got = got};
	int rc = dect_link_ready(&link, (int32_t)tower->dl_khz, settings.xtal_ppb, settings.tx_gain) ? 0 : -1;
	link.poll = poll, link.mac.in = in;
	if (rc == 0) rc = dect_air_start(link.khz, link.ppb, tower->pci, settings.tx_gain, &link.residual_hz);
	/* It joins again by itself after a lost link, with the same address: the end is that nobody is heard any more. */
	while (rc == 0 && !link.stop && dect_link_portable(&link, 10)) {
	}
	wipe(link.mac.keys, sizeof(link.mac.keys));
	me.busy = false, me.state = LTE_UE_STATE_IDLE;
	return me.status.last_error = rc ? LTE_UE_ERR_RADIO_FAILED : ip.known || link.stop ? LTE_UE_OK : link.mac.n.beacons ? LTE_UE_ERR_NO_BEARER : LTE_UE_ERR_NO_TOWER;
}

lte_ue_err_t lte_ue_disconnect(lte_ue_t *handle) { return handle && !handle->busy ? LTE_UE_OK : LTE_UE_ERR_RADIO_BUSY; }	/* the sender is on for its packets only */
lte_ue_err_t lte_ue_send_text(const char *number, const char *text) { return (void)number, (void)text, LTE_UE_ERR_INVALID_ARGUMENT; }

/* No SIM: as if one were there. */
void s3_softsim_set(const struct s3_softsim_profile *p) { (void)p; }
void s3_softsim_clear(void) { (void)dect_link_set_keys(NULL, 0); }
bool s3_softsim_loaded(void) { return true; }
void s3_softsim_keep(bool on) { (void)on; }
bool s3_softsim_recall(bool crashed) { return (void)crashed, false; }
