/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Text messages: letters there and back, long texts, copies, memory full, odd messages. The CP messages go to sms.txt for tshark (run.sh). */
#include <stdio.h>
#include <string.h>

#include "sms.h"

static char got[NR_TEXT_LONG], from[21];
static unsigned n, failed;
static bool room = true;
static FILE *log_file;
static bool in(void *arg, const char *number, const char *text) { (void)arg; return room && (strcpy(from, number), strcpy(got, text), n++, true); }
static void post_in(void *arg, unsigned who, const char *number, const char *text) { (void)arg, (void)who, (void)number, (void)text, n++; }
static void check(bool ok, const char *what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what), failed += !ok; }
static void note(const uint8_t *cp, size_t size)
{
	fprintf(log_file, "0000");
	for (size_t i = 0; i < size; i++) fprintf(log_file, " %02x", cp[i]);
	fprintf(log_file, "\n");
}
static struct nr_inbox box = {.in = in};
static int give(const uint8_t *cp, size_t size, struct nr_text *t)	/* the report's cause, -1: no report, -2: no answer at all */
{
	uint8_t out[2][8];
	const int k = nr_text_got(&box, cp, size, t, out);
	note(cp, size);
	for (int i = 0; i < k; i++) note(out[i] + 1, out[i][0]);
	return k == 2 ? out[1][3 + 1] == 4 ? out[1][7] : 0 : k == 1 ? -1 : -2;
}
static size_t hex(const char *s, uint8_t *out)
{
	size_t k = 0;
	for (unsigned v; sscanf(s + 2 * k, "%2x", &v) == 1; k++) out[k] = (uint8_t)v;
	return k;
}

int main(int argc, char **argv)
{
	uint8_t cp[190], parts[3][190];
	size_t size[3];
	struct nr_text t;
	(void)argc;
	log_file = fopen(argv[1], "w");
	static const char *const all = "@£$¥èéùìòÇ\nØø\rÅåΔ_ΦΓΛΩΠΨΣΘΞÆæßÉ !\"#¤%&'()*+,-./0123456789:;<=>?¡ABCDEFGHIJKLMNOPQRSTUVWXYZÄÖÑÜ§¿abcdefghijklmnopqrstuvwxyzäöñüà^{}\\[~]|€";
	check(give(cp, nr_text_write(true, 0, 1, "0", "+15550100", all, cp, sizeof(cp)), &t) == 0 && !strcmp(got, all) && !strcmp(from, "+15550100"), "all letters of the 7 bit alphabet and its extension");
	check(give(cp, nr_text_write(true, 0, 1, "0", "1", "Привет 1", cp, sizeof(cp)), &t) == 0 && !strcmp(got, "?????? 1"), "letters it does not have: question marks");

	char big[480];
	for (unsigned i = 0; i < 459; i++) big[i] = (char)('A' + i % 26);
	big[459] = 0;
	bool ok = !nr_text_write(false, 0, 1, "0", "1", big, cp, sizeof(cp)) && !nr_text_part(false, 0, 1, "0", "1", big, 3, cp, sizeof(cp));
	for (unsigned i = 0; i < 3; i++) ok &= (size[i] = nr_text_part(true, 0, (uint8_t)(7 + i), "0", "15550100", big, i, parts[i], sizeof(parts[i]))) > 0;
	n = 0;
	check(ok && !give(parts[2], size[2], &t) && !give(parts[0], size[0], &t) && !give(parts[0], size[0], &t) && !n && !give(parts[1], size[1], &t) && n == 1 && !strcmp(got, big),
	      "459 letters in three parts, in any order, one of them twice: once, whole");
	check(!give(parts[1], size[1], &t) && !give(parts[2], size[2], &t) && n == 1, "copies after that: nothing");
	n = 0;
	big[152] = '{', big[200] = 0;
	for (unsigned i = 0; i < 2; i++) size[i] = nr_text_part(true, 0, (uint8_t)(20 + i), "0", "15550100", big, i, parts[i], sizeof(parts[i]));
	check(!give(parts[0], size[0], &t) && !give(parts[1], size[1], &t) && n == 1 && !strcmp(got, big), "an extension letter where the first part ends goes whole into the second");
	(void)nr_text_part(true, 0, 30, "0", "15550100", big, 0, parts[0], sizeof(parts[0]));
	size[2] = nr_text_write(true, 0, 1, "0", "2", "between", cp, sizeof(cp));
	check(!give(parts[0], size[0], &t) && !give(cp, size[2], &t) && n == 3 && !strcmp(got, "between"), "one that stays unfinished goes on when another text comes");
	check(!give(cp, size[2], &t) && n == 3, "a copy of a text: reported again, given once");
	room = false, size[2] = nr_text_write(true, 0, 1, "0", "2", "no room", cp, sizeof(cp));
	check(give(cp, size[2], &t) == NR_TEXT_FULL && box.full, "no room: memory capacity exceeded");
	room = true, note(parts[0], nr_text_room(0, 9, parts[0]));
	check(!give(cp, size[2], &t) && n == 4 && !strcmp(got, "no room"), "then again");

	/* The cell's side: a text whose report was lost comes again */
	struct nr_box one = {.number = "1"};
	const struct nr_post office = {.boxes = &one, .count = 1, .console = "15550100", .text_in = post_in};
	bool texting = false;
	int to;
	uint8_t out[2][8];
	n = 0;
	size[2] = nr_text_write(false, 0, 5, "+15550199", "15550100", "twice", cp, sizeof(cp));
	ok = nr_post_up(&office, 0, &texting, cp, size[2], out, &to) == 2 && n == 1;
	nr_text_again(cp), note(cp, size[2]);
	check(ok && nr_post_up(&office, 0, &texting, cp, size[2], out, &to) == 2 && out[1][4] == 3 && n == 1, "a phone's text sent again: reported again, given once");
	nr_text_read(true, (const uint8_t[]){0x89, 1, 9, 5, 5, 1, 38, 0x41, 3, 1, 0xc5, 0}, 12, &t);
	check(t.kind == NR_TEXT_REPORT, "the network says it has that text already: sent");

	/* Made by hand from TS 23.040: a name as the sender and 16 bit letters, one of them a pair; a status report; octets; a silent one. */
	static const char head[] = "0901%02x010507912143658709f000%02x%s";
	const struct { const char *tpdu, *want, *what; } odd[] = {
		{"040bd0cd309a5e2603" "0008" "62214200000000" "0c" "041f0440d83ddcde00200031", "Пр📞 1", "a sender with letters, 16 bit letters and a pair"},
		{"0605099151550510f0" "62214200000000" "62214210000000" "00", NULL, "a status report: only acknowledged"},
		{"0405815155f0" "0004" "62214200000000" "03" "010203", NULL, "octets: only acknowledged"},
		{"0405815155f0" "4000" "62214200000000" "01" "41", NULL, "a silent one (type 0): only acknowledged"},
		{"0405815155f0" "0000" "62214200000000" "a0" "41", NULL, "cut short: acknowledged, not given"},
	};
	for (unsigned i = 0; i < sizeof(odd) / sizeof(*odd); i++) {
		char s[200];
		const unsigned len = (unsigned)strlen(odd[i].tpdu) / 2;
		snprintf(s, sizeof(s), head, len + 12, len, odd[i].tpdu);
		const size_t k = hex(s, cp);
		n = 0;
		check(!give(cp, k, &t) && n == (odd[i].want != NULL) && (!n || !strcmp(got, odd[i].want)), odd[i].what);
		if (n) printf("     from \"%s\"\n", from);
	}
	for (unsigned seed = 1, i = 0; i < 200000; i++) {	/* noise must not be read past its end (run.sh: sanitizers) */
		uint8_t *exact = parts[0];
		const size_t k = nr_text_write(true, 0, 1, "0", "+15550100", "noise", exact, 190);
		for (unsigned j = 0; j < 3; j++) seed = seed * 69069U + 1U, exact[(seed >> 16) % k] = (uint8_t)(seed >> 8);
		nr_text_read(true, exact, k, &t);
	}
	fclose(log_file);
	return failed != 0;
}
