# Sockets over LTE

`components/modem/lte_netif` makes the LTE link a normal ESP-IDF network interface. Bring it up almost like Wi-Fi,
wait for the "got IP" event, then use ordinary sockets: `getaddrinfo`, `socket`, `sendto`, `recvfrom`,
`connect`, `send`, `recv`. On a 10 MHz cell, or with one build setting on a 20 MHz one. Lab use only (see the [README](../README.md)).

## Quick start

```c
static void on_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    /* the link has an address: wake the task that uses sockets */
}

void app_main(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
    esp_netif_t *lte = lte_netif_create(&config);
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_PPP_GOT_IP, on_ip, NULL, NULL));
    ESP_ERROR_CHECK(lte_netif_set_sim(&sim));      /* IMSI + K + OPc, from your own storage */
    ESP_ERROR_CHECK(lte_netif_start(lte));         /* signs in, and again whenever the link ends */
    /* ... wait for on_ip, then getaddrinfo / socket / sendto / connect as on Wi-Fi */
}
```

Once per project:

1. **Project settings.** The radio needs a 240 MHz CPU, a 1000 Hz tick, both cores, lwIP on core 0 and a few
   more options, all in one file. In your project's `CMakeLists.txt`, before `project.cmake`:
   `set(SDKCONFIG_DEFAULTS "<repo>/components/modem/lte_netif/sdkconfig.lte" "sdkconfig.defaults")`.
   The five that matter most are checked: a wrong one stops the build with a message that names it.
   The app partition must be 1.5 MB or more.
   For a 20 MHz cell add `<repo>/components/modem/lte_netif/sdkconfig.lte20` right after `sdkconfig.lte`: it turns
   `LTE_CELL_20MHZ` on and gives the receiver its memory. Your code stays the same.
2. **Permission to transmit.** In `menuconfig` → "Component config" → "LTE network interface", tick "The radio may transmit" only in
   an authorized, cabled lab. Without it `lte_netif_start` returns `ESP_ERR_NOT_ALLOWED` and nothing is sent.
3. **Components.** `REQUIRES lte_netif esp_netif esp_event lwip` in `main/CMakeLists.txt`, and the repo's
   `components/common` and `components/modem` folders in `EXTRA_COMPONENT_DIRS`.

The full example is `apps/lte_sockets`.

**5G instead of 4G** (work in progress, `apps/nr_phone` is the example): the same calls. Set `CONFIG_LTE_RADIO_5G=y`, add `nr_ue` to `REQUIRES` and the
partition `prach` of `apps/nr_phone/partitions.csv`, and name the cell by its SSB: `config.tower.dl_khz = 2139850`. What differs: packets up may have 576
bytes; a phone the network has let go listens for its page, so a packet or a text for it arrives after a second or two; after a refusal
the phone waits as long as the standard says, for some causes until another card is loaded. `dl_khz = 0`: it finds the cell itself. `sim.classes`: the
card's access classes, for cells that are reserved.

## Wi-Fi and LTE side by side

| Step | Wi-Fi | LTE |
|---|---|---|
| Interface | `esp_netif_create_default_wifi_sta()` | `lte_netif_create(&config)` |
| Settings | `WIFI_INIT_CONFIG_DEFAULT()` | `LTE_NETIF_CONFIG_DEFAULT()` |
| Who you are | `esp_wifi_set_config()` | `lte_netif_set_sim()` |
| Go | `esp_wifi_start()` + `esp_wifi_connect()` | `lte_netif_start()` (connects and reconnects by itself) |
| Ready | `IP_EVENT_STA_GOT_IP` | `IP_EVENT_PPP_GOT_IP` |
| Link lost | `WIFI_EVENT_STA_DISCONNECTED`, you reconnect | `IP_EVENT_PPP_LOST_IP` + `LTE_EVENT_DISCONNECTED`; reconnects by itself |
| Stop | `esp_wifi_stop()` | `lte_netif_stop()`, then `LTE_EVENT_STOPPED` |
| Sockets, DNS | BSD sockets, `getaddrinfo` | the same |

## The calls

All in `components/modem/lte_netif/include/lte_netif.h`; all may be called from any task, but `lte_netif_start` and `lte_netif_set_sim*` not from an
event handler.

| Call | What it does | Errors |
|---|---|---|
| `lte_netif_create(&config)` | Makes the interface (once). Does not touch the radio. | `NULL`: no memory or no config |
| `lte_netif_set_sim(&sim)` | Loads the SIM (`struct lte_ue_sim`: IMSI digits, K, OPc) into RAM; `NULL` clears it. | `ESP_ERR_INVALID_ARG` bad IMSI; `ESP_ERR_INVALID_STATE` while running |
| `lte_netif_set_sim_profile(hex, len)` | The same from a SoftSIM profile (hex text). | as above |
| `lte_netif_has_sim()` | True when a SIM is loaded. | none |
| `lte_netif_start(lte)` | Brings the radio up (tens of ms), then signs in and keeps signing in on its own task. | `ESP_ERR_INVALID_STATE` already started or no SIM; `ESP_ERR_NOT_ALLOWED` transmit not allowed; `ESP_ERR_NO_MEM`; `ESP_FAIL` radio did not come up; `ESP_ERR_INVALID_ARG` not an LTE interface |
| `lte_netif_stop(lte)` | Ends the link and stops; `LTE_EVENT_STOPPED` follows (usually within 2 s). | none |
| `lte_netif_send_text(number, text)` | Sends a text message in UTF-8, at most 459 letters, on this link or the next one; over 160 letters go in up to three parts. Letters outside the GSM alphabet become `?`. `LTE_EVENT_TEXT_DONE` follows. Needs `texts = true` in the config. Tried on our own cell only. | `ESP_ERR_INVALID_ARG` too long or no `texts`; `ESP_ERR_INVALID_STATE` the last one is not done |
| `lte_netif_stats(&out)` | Packet and sign-in counters. | none |

## Events

| Event | When | Data |
|---|---|---|
| `LTE_EVENT_STARTED` | radio up, first sign-in begins | none |
| `LTE_EVENT_CONNECTING` | a sign-in begins | try number, failures in a row |
| `LTE_EVENT_CONNECTED` | the link has an address | address, DNS server |
| `IP_EVENT_PPP_GOT_IP` | the same moment (standard event) | `ip_event_got_ip_t` |
| `IP_EVENT_PPP_LOST_IP` | the link ended | `ip_event_got_ip_t` |
| `LTE_EVENT_DISCONNECTED` | a sign-in failed or a link ended | reason (`lte_ue_err_text(reason)`), whether it had an address, whether a new sign-in follows |
| `LTE_EVENT_TEXT` | a text message came, a long one whole | its sender's number or name, the text in UTF-8 (up to 480 bytes) |
| `LTE_EVENT_TEXT_DONE` | the network has our text, or it did not go through | `bool` |
| `LTE_EVENT_STOPPED` | stopped: after `lte_netif_stop`, or an error retrying cannot fix | none |

**Reconnecting is automatic.** After a failed sign-in or a link's end the library signs in again at once; after
every 10 failures in a row it waits 10 s (both in `menuconfig`). It stops for good only for: no SIM, cell not
supported, or the network refusing the SIM three times in a row.

**A release by the network is no link end.** Networks let a phone go that has been quiet for some 10 s. The interface stays up and
keeps its address and connections. The phone rests and listens for the network's call (paging): a packet or a text message, its own
or one for it, brings it back, which takes one to a few seconds. An app that needs every packet to be quick sends a small one of its
own every 8 s: some 300 KB a day.

**After a crash it comes back by itself.** The SIM and the session stay in RTC memory while the library runs, with a checksum. After a
crash or a watchdog's reset `lte_netif_create` loads them again, and `lte_netif_start` goes on where the link was; after three crashes
in 10 minutes it stays off. They are wiped at a stop, a normal restart and power-on. To switch this off: `menuconfig` → "LTE network
interface".

**Silent links are given up.** If 3 or more packets in a row went out and nothing at all came down for 15 s, the library
ends the link and signs in again (reason "the network stopped answering"). If the next link goes silent too, the
time doubles (up to 16 times). The time is `dead_link_s` in the config
(0 = never; use 0 if your app only sends, or talks to peers that may stay silent).

**What your sockets see when a link ends.** Packets sent with no link are dropped; a UDP socket stays usable,
send again after the next "got IP". TCP connections are closed by lwIP when the address goes away: connect again
after the next "got IP".

## With the 3G phone

The same calls and events: `CONFIG_LTE_RADIO_3G` in your `sdkconfig.defaults`, and `umts_ue` beside `lte_netif` in `REQUIRES`. Packets are up to 576 bytes, on a
slow link: about 350 bytes a second down on our cell ([what else is different](getting-started.md#the-3g-cell-and-phone)).

## Limits

| Topic | Limit |
|---|---|
| Cell | One width per build. 10 MHz: the build's frequency ([your cell](getting-started.md#your-cell)); others are refused ("this tower type is not supported"). 20 MHz (experimental): `tower.dl_khz`, or 0 to find one of the cells you allow. On a cell of the other width the log names the build it needs. |
| Packet size | 4G: MTU 80 bytes: keep UDP payloads to 52 bytes. lwIP cuts TCP data into 40-byte pieces. |
| Speed | A small packet takes 0.4 to 2 s to go up. |
| Link life | Until the network refuses to take the phone back or six tries for it fail, then a new sign-in (the address usually stays the same, don't rely on it). |
| Reliability | Expect lost packets: retry UDP; TCP retries by itself while the link lasts. |
| IP | IPv4 only. |
| CPU | The radio task owns core 1 during a sign-in and a link; run your tasks on core 0. |
| Memory | Lowest free internal heap during the example app: about 37 KB; at 20 MHz about 12 KB. |
| Other cells | The cell must send with two antenna ports. At 10 MHz its middle must be on a whole MHz. Tested against srsRAN's own receiver and transmitter on a PC; on the air only with the cells named in the [README](../README.md). |
| Phone calls | None. Real 4G calls need a second sign-in and a call server (IMS), which this project does not have. |
| Missing | Cell search, roaming, power saving, IPv6. Web pages and TLS are too slow to be practical. |

**On a 20 MHz cell: small exchanges well, large downloads slow.** DNS, MQTT and short requests are what it is made for. LTE
wants an answer to every block of data within 4 ms, and reading one takes longer than that here. So the phone says "received" only
when a block it has read comes again, and says nothing otherwise; the cell then sends blocks more than once. In the
simulation a page of 12 KB takes 25 to 40 s.
