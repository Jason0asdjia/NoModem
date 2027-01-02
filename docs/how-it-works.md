# How it works

## The idea

An LTE phone has a modem chip. Here the ESP32-S3 does the modem's job itself:

- **Radio:** the S3's 2.4 GHz Wi-Fi radio is driven directly (registers, from the
  [esp-sdr](https://github.com/ESPARGOS/esp-sdr) project) and tuned to the LTE frequencies. It records raw
  samples of the cell's signal and plays back uplink samples the software has computed. `components/common/esp_sdr`.
- **Signal processing (PHY):** finding the cell, decoding the control and data channels, building the uplink
  signals. `components/common/lte_phy` (shared), `components/modem/phy10` (10 MHz), `components/modem/lte20` (20 MHz). Parts come from srsRAN.
- **Protocol stack:** MAC, RLC, PDCP, RRC, NAS and the SIM's authentication (Milenage), in
  `components/modem/lte_ue`.
- **Network interface:** `components/modem/lte_netif` hands IP packets between lwIP (the ESP-IDF TCP/IP stack) and
  the LTE link, so apps use ordinary sockets.

The radio work runs on CPU core 1 in one task ("lte"); a helper task on core 0 does part of the signal
processing. LTE timing is strict (1 ms subframes, uplink answers due 4 ms after the cell asks), so the hot code
is hand-tuned and placed in fast internal RAM.

## A sign-in, step by step

| Step | What happens |
|---|---|
| 1. Find the cell | Record a few ms of signal, find the cell's sync signals, measure timing and frequency error. |
| 2. Read the cell's settings | Decode its broadcast messages (MIB, SIB1, SIB2). |
| 3. Knock | Send a random-access preamble (made on the chip for the cell's settings, once, and kept in flash). |
| 4. First answer | The cell answers with a temporary ID, a timing correction and an uplink slot. |
| 5. Ask to connect | Send "RRC connection request" in that slot; the cell answers with the connection set-up. |
| 6. Attach | NAS attach: the network checks the SIM (authentication with K/OPc), turns on encryption and integrity, and gives an IP address and a DNS server. |
| 7. Link | Packets flow: every 1 ms the S3 checks whether the cell has data or an uplink slot for it, receives data, acknowledges it, and sends queued packets. |
| 8. End | When the cell lets go, a packet is lost for good, or nothing comes back, the link ends; `lte_netif` signs in again by itself. |

A failed step just ends that try; the next try starts at once (with a pause after 10 failures in a row).

## Why the limits

- **One width per build, and at 10 MHz one frequency:** the cell's number, its tables and its settings are found, made and read on the
  chip; only the frequency is a build setting. A 20 MHz build looks for that too.
- **Slow uplink:** each packet usually needs a new request for an uplink slot.
- **Crystal correction:** the S3 has no precise clock; the error is corrected with a per-board value (measured and
  stored by the cell scanner, or a menuconfig setting), and the remaining error is measured on every sign-in.

## The test cell

`apps/cell_tower` turns the roles around: the S3 is the cell. The stored parts of the signal (sync signals, MIB, SIB1,
SIB2) are computed once at start-up and played out without gaps; the parts that change are mixed in while it runs. One
radio cannot send and listen at the same time, so the cell stops sending for short moments in every 10 ms frame and
listens to the phone then. It tells phones in its settings (as MBSFN subframes) not to expect a full signal there.

Behind the radio sits a very small core network: it checks the test SIM (Milenage, the same shared code as the phone
side), turns on encryption and integrity, and gives the phone an IP address. The cards' keys stay in RAM.

## 5G

The 5G cell (`apps/nr_cell`) and the 5G phone (`apps/nr_phone`) share most of their code: signal processing in
`components/common/nr`, messages, keys and the link in `components/common/nr_l3`. That layer also holds the cell's small core
network, so that phone and cell can be tested against each other on a PC. The radio sides differ: `components/tower/nr` (cell)
and `components/modem/nr_ue` (phone). Both work with 10 MHz: the S3's converters are no faster. A cell may announce 20 or
30 MHz, but all it sends and hears stays in the middle 10 MHz.

A 5G cell has no signal that is always on. So ours builds each piece of signal shortly before it is due, sends it, and listens or
stays silent in between, all on one radio.

## 3G

The 3G cell (`apps/umts_cell`) and phone (`apps/umts_phone`) share `components/common/umts`: codes, coding, messages, keys and the small core
network. 3G has no time slots of its own: all phones and the cell send at the same time and are told apart by codes. One S3 radio cannot
do both at once, so a cell on one board falls silent for some frames (for a phone on its data channel: for most of every other frame), tells phones beforehand where they may knock, and hears them
then. The phone has one radio too: it hears its cell all the time while connected, and turns away for the 27 ms of a random access: a knock, the cell's answer, the message.
With a second board that only listens, the first one never has to stop: that is what a phone call needs.

## NB-IoT

The NB-IoT cell (`apps/nb_cell`) has the 4G cell's core network, channel coding and texts (`components/tower/core`, `enb_code.c`) under a radio side of its own,
`components/tower/nb`. The carrier is 200 kHz wide: twelve tones, and one of them carries all that a device sends. A device either sends or
hears, never both, and so does the cell: it falls silent for the 8 to 35 ms in which it has told a device to send, and every 320 ms for the
knocks of new ones. The signal down is made at 2.5 million values a second and drawn out to the converter's 40 million by straight lines. There is no channel
for data beside the signalling: each packet travels inside an encrypted message to the core.

## DECT NR+

`apps/dect` is either side of a DECT NR+ link (ETSI TS 103 636, version 1.5.1), the fixed one (FT, as an access point) or the portable one
(PT), 1.7 MHz wide between 1880 and 1900 MHz. Both share `components/common/dect`: the signal (`dect_send.c`, `dect_hear.c`), the messages
(`dect_mac.c`) and who sends when (`dect_link.c`). Every 100 ms the fixed side sends a beacon that says where others may knock; one that
knocks gets a place of its own each way every 20 ms. Reading and building packets fills the rest of that time. A piece of data is repeated
until the other side confirms it, so all of it arrives, once and in order; lost packets cost time only. Each side tells the other how fast a
signal it can read just now, from robust (MCS 0) to about ten times as fast (MCS 4). The portable side keeps its radio on the fixed side's
frequency all the time.

**IPv6** follows ETSI's profile for it (TS 103 874-3, version 1.2.1): `dect_ip.c`. Packets of up to 1,280 bytes go whole, not compressed, cut and put together again
by the link. The fixed side is the way to the backend, which is a PC here. There are no router messages: the portable side asks for the network's
prefix and name server (configuration data, release 2 of TS 103 636-5) and makes its address from them and the numbers of both devices. The
rest of the link is release 1.

**A computer behind the portable side** is the IPv6 device itself: it takes the board's address, and the board only passes packets between USB and radio. So
there is no second network and no address translation.

**Encryption** is the standard's mode 1 (part 4, 5.9): AES-128 in counter mode and a check code of 5 bytes (CMAC) in every packet, also in the beacon.
How the keys get into the devices the standard leaves open: here both boards are given the same ones. Each packet has a counter that must never come
twice with the same keys. So a board stores in its flash a value that it has not reached yet, and goes on from there after a restart; the fixed side
tells its counter in the beacon, and who joins begins above both. A packet that was changed, heard before or made without the keys is dropped. What
release 1 does not cover: the control field in front of each packet is open, so someone who sends can disturb a link, but not read it or put data in. And
a board that searches cannot tell an old beacon from a new one if it has not heard that fixed side since it began to search: a recorded one can hold it for
some seconds.
The standard does not say clearly at which byte the cipher's block number 0 begins; we take the first ciphered one.

**How it is tested:** by [DECT-NR-Plus-SDR](https://github.com/maximpenner/DECT-NR-Plus-SDR), an open program by Maxim Penner (AGPL-3.0). It reads
our signal and messages, and we read its. None of its code is in ours; the test links with it on a PC. It has no encryption: that is tested against a second writing of the
standard in Python and the examples of NIST.

**Two of our boards on a cable:** the chip makes 1890 MHz with a frequency divider that also lets out a second signal at 7/5 of it, 2646 MHz
(worked out from recordings, not measured there). Another ESP32-S3 hears that too, and if it hears 1890 MHz badly, the two disturb each other.
A filter for 1.9 GHz in the cable should help.

**Where it leaves the standard:** before a random access a device must listen until the moment it sends, and send only if the channel is free.
Our radio needs 0.036 ms to turn around (measured), and the program stops listening 0.15 ms before it sends. We found nothing in the standard
that allows such a gap. So the app sends in a lab build only, for boards on a cable. Also
missing: joining the good parts of a packet and its repeats, more than one link, and for IPv6 packets between devices and multicast.

## Where to look in the code

| You want to | Look at |
|---|---|
| Use LTE from your app | `components/modem/lte_netif/include/lte_netif.h`, `apps/lte_sockets/main/main.c` |
| Follow a sign-in | `components/modem/lte_netif/lte_netif.c` (`radio_task`: the retry loop), `components/modem/lte_ue/lte_ue_api.c` (one sign-in), `lte_ue_access.c`, `lte_ue_setup.c`, `lte_ue_session.c` |
| See the 10 MHz PHY steps | `components/modem/phy10/` |
| See the 20 MHz path | `components/modem/lte_ue/lte_ue_20.c` (sign-in and link), `lte_ue_20_find.c` (the cell search), `components/modem/lte20/` |
| See the test cell | `components/tower/enb/` (radio), `components/tower/core/` (sign-in), `apps/cell_tower/main/app_main.c` |
| See 5G | `components/tower/nr/nr_gnb.h` (cell), `components/modem/nr_ue/include/nr_connect.h` (phone), `components/common/nr_l3/include/` (messages, link, core) |
| See 3G | `components/tower/umts/` (cell), `components/modem/umts_ue/` (phone), `components/common/umts/include/` (messages, link, core) |
| See NB-IoT | `components/tower/nb/nb_site.h` (the timetable), `nb_dl.h` (down), `nb_ul.h` (up) |
| See the radio driver | `components/common/esp_sdr/include/esp_sdr/` |
