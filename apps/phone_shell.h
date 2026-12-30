/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A phone app's console over lte_netif, whatever its radio: it signs in and tries what an app would do with plain sockets. Beside lab_shell.h's commands:
 *   card <IMSI> <K> <OPc> [access class]   a card of a test network
 *   off                           signs off
 *   ping <seconds> [host] [every] one every so many seconds (1); the network's name server if no host is named
 *   name <host>, get <host>[:port][/path], text <number> <words>
 *   wait <seconds>                quiet, for scripts */
#ifndef PHONE_SHELL_H_
#define PHONE_SHELL_H_
#include "lte_netif.h"

/* own: the app's own commands, asked first (false: not one of them). Call once, from app_main(). */
void phone_shell_start(const char *name, bool (*own)(char **w, int n));
/* Online with these settings, and it stays so by itself until `off`; waits for the address for a minute. */
void phone_shell_signin(const struct lte_netif_config *config);
/* f(arg) on the radio's core with the radio started, off the air; waits for its end. */
void phone_shell_radio(void (*f)(void *arg), void *arg);
#endif
