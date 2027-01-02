/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The NB-IoT cell's timetable: who sends when, on one radio that is mouth or ear. Devices do the same (half duplex, type B), and the standard leaves
 * them 8 ms and more between hearing and sending, so nothing here is in a hurry. One exchange at a time: a grant or a block on the common or the
 * device's own search space (one subframe in every 16), then what follows from it. Beside it the preambles' place, 6 ms in every 320. No radio, no
 * clock: subframes are numbered from the start. */
#ifndef NB_SITE_H_
#define NB_SITE_H_

#include "nb_dl.h"
#include "nb_ul.h"
#include "tower_core.h"

enum { NB_SILENCE_MOST = 35 /* ms */, NB_CARDS = 8, NB_DEVICES = 4 /* connected at once */ };

/* cards: subs[count] of c's network, which stay the caller's. random: fills with entropy. */
void nb_site_begin(const struct nb_cell *c, struct tower_sub *subs, unsigned count, void (*random)(void *, size_t));
/* What goes out in subframe n (from 0 on, in order, each once). Not 0: a silence of so many ms begins with it, in which the cell listens. */
unsigned nb_site_subframe(uint32_t n, struct nb_tone s[NB_SYMBOLS][NB_TONES]);
/* The silence that began with subframe n, times from there: reads what was awaited (the arithmetic: 1 to 20 ms, in any task) ... */
struct nb_heard { uint32_t n; bool good; int8_t ack; struct nb_knock knock; struct nb_ear_result r; uint8_t pdu[NB_UP_MOST / 8]; };
void nb_site_listen(uint32_t n, struct nb_air *a, struct nb_heard *h);
/* ... and what follows from it (between two subframes). */
void nb_site_heard(const struct nb_heard *h);

/* A text to a card's number (99910001: the first one's); 0 or why not. A resting device is paged for it. */
int nb_site_text(const char *to, const char *text);
void nb_site_ping(uint32_t seconds);	/* from now on so often, while a device is connected; 0: no more */

extern struct nb_site_count { uint32_t knocks, answers, up, up_bad, down, down_bad, pages, pings, pongs, lost, round /* ms, the last ping's */; } nb_site_count;

#endif
