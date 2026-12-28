/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Is gen_code.py's constant what the chip would compute? */
#include <string.h>

#include "ear.h"
#include "umts_rrc.h"

extern const struct ear_code umts_cell_code;

int main(void)
{
	static struct ear_code c;
	ear_code_init(&c, UMTS_UL_CODE);
	return memcmp(&c, &umts_cell_code, sizeof(c)) != 0;
}
