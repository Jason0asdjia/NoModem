/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Internet through the PC: IPv4 packets between the cell's phones and scripts/lab/internet.py, over the console's USB
 * port. Only in a build with TOWER_HOST (the lab builds). Shared by the 4G and the 5G cell; no task, no queue: all of it
 * runs in the cell's task, inside tower_host_up() and tower_host_down().
 *
 *   board -> PC, console lines: "ip+" and up to 24 bytes of a phone's packet in hex, "ip-" and the next ones; and "ip? 1020 4000":
 *       a packet for a phone may come, of at most so many bytes; and so many a second a phone can send (0: not known)
 *   PC -> board, one answer to each question: the size (2 bytes), the packet; size 0: there is none, but I am here
 * A silent PC costs no connection: the phones' packets are dropped. After 30 questions without an answer, one a second, the
 * path is off and the cell refuses them as it always did (tower_answer_ip). */
#ifndef TOWER_HOST_H_
#define TOWER_HOST_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The largest packet, told to the phone in the attach and to the PC in every question: what the RLC takes behind two bytes
 * of PDCP (1020 in the 4G cell, seven of its blocks), or behind the NAS and RRC messages that carry it in NB-IoT. */
#include "s3_lte_dl.h"
#ifndef TOWER_HOST_HEAD
#define TOWER_HOST_HEAD 2
#endif
enum { TOWER_HOST_MTU = S3_LTE_RLC_SDU_BYTES - TOWER_HOST_HEAD };

/* on: the PC forwards. up: a phone's packet for the PC. down: a packet from the PC for the phone with address ue (NULL: any), into
 * ip; its size, 0 for none. Call it every frame or so while the phone has nothing else to get. capacity 0: nothing is asked
 * for, only what has come is read (what is typed, too). */
bool tower_host_on(void);
void tower_host_up(const uint8_t *ip, size_t size);
size_t tower_host_down(const uint8_t ue[4], uint8_t *ip, size_t capacity);
/* While nobody is connected, for the pages: asks for a packet, too. Is one here for the phone with address ue? It waits on for it;
 * keep false: it is dropped, others may be behind it. */
bool tower_host_waits(const uint8_t ue[4], bool keep);
/* The IPv4 packet that waits, if it is for none of the phones that are here: first is the first one's address, bit k of here the one k after it
 * (the third octet does not count). It waits no longer; it stays where it is until the port is read again. NULL: there is none. */
uint8_t *tower_host_stranger(const uint8_t first[4], uint32_t here, size_t *size);

/* What the PC sends outside of these answers (a line typed at the console), byte by byte; NULL: dropped. */
extern void (*tower_host_console)(uint8_t c);
extern uint32_t tower_host_uplink;	/* set by the cell: about so many bytes a second its phones can send together; 0: not known */
extern struct tower_host_count { uint32_t up, down, late; } tower_host_count;	/* packets; late: from the PC, but no phone took it in time */

#endif
