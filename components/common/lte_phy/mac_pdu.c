/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* CCCH request, MAC contention resolution, and random access response framing. */
#include <errno.h>
#include <string.h>
#include "esp_sdr/dl_decode.h"
#include "lte_phy_internal.h"

void esp_sdr_msg3_request(uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES], const uint8_t random_id[5])
{
  /* Release 8 UL-CCCH, randomValue identity and mo-Signalling cause. */
  ccch[0] = 0x50U | (random_id[0] >> 4);
  for (unsigned i = 1; i < 5; i++) ccch[i] = (uint8_t)(random_id[i - 1] << 4) | (random_id[i] >> 4);
  ccch[5] = (uint8_t)(random_id[4] << 4) | 6U;
}

int esp_sdr_msg3_mac_pdu(uint8_t *out, uint32_t tbs_bytes, const uint8_t *ccch)
{
  if (out == NULL || ccch == NULL || tbs_bytes < ESP_SDR_MSG3_CCCH_BYTES + 1) return -EINVAL;

  if (ccch[0] == 0x3B) {
    /* Knock Msg3: ccch = {0x3B, C-RNTI hi, lo, short BSR}: C-RNTI MAC CE (LCID 27) and short BSR (LCID 29),
     * TS 36.321 6.1.3.2, 6.1.3.1; 7 bytes: two padding subheaders first, larger: padding last. */
    static const uint8_t fit[] = {0x3f, 0x3f, 0x3b, 0x1d}, more[] = {0x3b, 0x3d, 0x1f};
    const size_t header = tbs_bytes == 7 ? sizeof(fit) : sizeof(more);
    memcpy(out, tbs_bytes == 7 ? fit : more, header);
    memcpy(out + header, ccch + 1, 3);
    memset(out + header + 3, 0, tbs_bytes - header - 3);
    return 0;
  }
  size_t spare = tbs_bytes - ESP_SDR_MSG3_CCCH_BYTES - 1;
  if (spare <= 2) {
    /* TS 36.321 §6.1.2: one or two padding subheaders precede the final SDU. */
    memset(out, 0x3f, spare);
    out[spare] = 0x00;
    memcpy(out + spare + 1, ccch, ESP_SDR_MSG3_CCCH_BYTES);
  } else {
    /* With a following padding subheader, CCCH needs its explicit F/L octet. */
    out[0] = 0x20;
    out[1] = ESP_SDR_MSG3_CCCH_BYTES;
    out[2] = 0x1f;
    memcpy(out + 3, ccch, ESP_SDR_MSG3_CCCH_BYTES);
    memset(out + 3 + ESP_SDR_MSG3_CCCH_BYTES, 0, spare - 2);
  }
  return 0;
}

int esp_sdr_msg4_contention(const uint8_t *pdu, size_t size, const uint8_t *request, struct esp_sdr_dl_ccch *ccch)
{
  if (pdu == NULL || request == NULL || size == 0) return -EINVAL;

  size_t cursor = 0;
  size_t payload_size = 0;
  size_t identity = SIZE_MAX;
  size_t ta_offset = SIZE_MAX;
  size_t ccch_offset = SIZE_MAX;
  size_t ccch_size = 0;
  bool implicit_ccch = false;
  uint8_t header;

  do {
    if (cursor == size || (pdu[cursor] & 0xc0U) != 0) return -EBADMSG;
    header = pdu[cursor++];
    unsigned lcid = header & 0x1fU;
    size_t length = 0;

    if (lcid <= 10) {
      if (lcid == 0) {
        if (ccch && ccch_offset != SIZE_MAX) return -EBADMSG;
        ccch_offset = payload_size;
      }
      if (!(header & 0x20U)) {
        implicit_ccch = lcid == 0;
        break; /* The final SDU has an implicit length. */
      }
      if (cursor == size) return -EBADMSG;
      uint8_t encoded = pdu[cursor++];
      length = encoded & 0x7fU;
      if (encoded & 0x80U) {
        if (cursor == size) return -EBADMSG;
        length = (length << 8) | pdu[cursor++];
      }
      if (lcid == 0) ccch_size = length;
    } else if (lcid == 28 && identity == SIZE_MAX) {
      identity = payload_size;
      length = ESP_SDR_MSG3_CCCH_BYTES;
    } else if (lcid == 29) {
      if (ta_offset != SIZE_MAX) return -EBADMSG;
      ta_offset = payload_size;
      length = 1; /* Timing Advance Command. */
    } else if (lcid != 30 && lcid != 31) {
      return -EBADMSG;
    }
    if (length > size - payload_size) return -EBADMSG;
    payload_size += length;
  } while (header & 0x20U);

  if (payload_size > size - cursor) return -EBADMSG;
  if (ccch && ccch_offset != SIZE_MAX) {
    ccch->bytes = pdu + cursor + ccch_offset;
    ccch->size = implicit_ccch ? size - cursor - ccch_offset : ccch_size;
  }
  if (ccch && ta_offset != SIZE_MAX) {
    ccch->ta_present = true;
    ccch->ta_command = pdu[cursor + ta_offset] & 0x3fU;
  }
  return identity != SIZE_MAX && memcmp(pdu + cursor + identity, request, ESP_SDR_MSG3_CCCH_BYTES) == 0;
}

int esp_sdr_rar_parse_with_backoff(const uint8_t *pdu, size_t len, struct esp_sdr_rar *rars,
                                  size_t capacity, unsigned *backoff_ms)
{
  static const uint16_t backoff[] = {
    0, 10, 20, 30, 40, 60, 80, 120, 160, 240, 320, 480, 960, 960, 960, 960,
  };
  if (pdu == NULL || len == 0) return -EINVAL;

  size_t headers = 0;
  size_t entries = 0;
  unsigned backoff_time = 0;
  uint8_t header;

  /* Subheaders come before the payloads; a backoff header has no payload. */
  do {
    if (headers == len) return -EBADMSG;
    header = pdu[headers++];
    if (header & 0x40U) {
      entries++;
    } else {
      if (headers != 1) return -EBADMSG;
      backoff_time = backoff[header & 0x0fU];
    }
  } while (header & 0x80U);

  if (entries > (len - headers) / 6U) return -EBADMSG;
  if (entries > capacity || (entries != 0 && rars == NULL)) return -ENOSPC;
  if (backoff_ms) *backoff_ms = backoff_time;

  const uint8_t *payload = pdu + headers;
  for (size_t i = 0; i < headers; i++) {
    header = pdu[i];
    if (header & 0x40U) {
      *rars++ = (struct esp_sdr_rar){
        .ul_grant = ((uint32_t)(payload[1] & 0x0fU) << 16) |
                    ((uint32_t)payload[2] << 8) | payload[3],
        .timing_advance = ((uint16_t)(payload[0] & 0x7fU) << 4) | (payload[1] >> 4),
        .temp_crnti = ((uint16_t)payload[4] << 8) | payload[5],
        .rapid = header & 0x3fU,
      };
      payload += 6;
    }
  }
  return (int)entries;
}

int esp_sdr_rar_parse(const uint8_t *pdu, size_t len, struct esp_sdr_rar *rars, size_t capacity)
{
  return esp_sdr_rar_parse_with_backoff(pdu, len, rars, capacity, NULL);
}
