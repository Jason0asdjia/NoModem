/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Stand-in for the device scratch arena. Fail the host test on overrun. */
#include <stdlib.h>
#include "lte_phy_internal.h"

static _Alignas(16) unsigned char arena[32768];
static size_t used;
void pusch_arena_reset(void) { used = 0; }
void *pusch_arena_alloc(uint32_t bytes)
{
	size_t pos = used;
	used += (bytes + 15u) & ~15u;
	if (used > sizeof arena) abort();
	return arena + pos;
}
