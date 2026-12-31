/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Our side of the test and the cable (wire.c); samples outside are I, Q at 3.456 MS/s. */
#ifdef __cplusplus
extern "C" {
#endif
#include <stdbool.h>
#include <stdint.h>
struct wire { float snr, hz, delay_us, ppm, rms, dc; };	/* dB in the 56 tones; the capture's level and DC in counts */
int wire_bytes(int subslots, int mcs);
/* Our packet through DAC words and the cable into iq[0 .. n), which has noise already or not (snr > 90). */
int wire_send(const struct wire *w, const uint8_t *control, int type, uint32_t network, const uint8_t *block, float *iq, int n);
void wire_noise(const struct wire *w, float *iq, int n);
/* n samples through the cable into our receiver. found: bits: 1 the start, 2 the control field, 4 the block. */
struct wire_heard { int found, type, bytes; uint8_t control[10], block[407]; float start_us, hz, snr; };
struct wire_heard wire_hear(const struct wire *w, const float *iq, int n, uint32_t network);
/* The MAC's packets; what: enum dect_what. v: SFN, the beacon's period in frames, the random access: start, length, every, window, half a frame, the places down and up with their lengths, every. */
int wire_mac_make(int what, uint8_t *control, uint8_t *block);
bool wire_mac_answered(const uint8_t *control);	/* it confirms our piece */
int wire_mac_heard(bool fixed, int type, const uint8_t *control, const uint8_t *block, int size, int v[12], char *said);
#ifdef __cplusplus
}
#endif
