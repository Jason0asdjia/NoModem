# Roadmap

What comes next, roughly in order. Items marked **good first issue** need no lab and no transmitting: a board, an
antenna and a PC are enough.

## Cell scanner (`apps/cell_scan`)

| Item | Notes | |
|---|---|---|
| SIB1 details for 20 MHz cells | Done with lte20's decoders; their work memory goes to PSRAM (boards without PSRAM: not enough internal RAM yet) | |
| SIB1 details for 5 MHz cells (and 3 / 1.4 MHz) | 15 MHz done (lte20 at 75 PRB); today `details: 10, 15 and 20 MHz cells only for now`; the any-cell tables already cover 6-100 PRB | good first issue |
| SIB1 for 1-port cells | 2- and 4-port cells (SFBC-FSTD) done; 1-port cells show `details: 2- and 4-port cells only for now` | good first issue |
| Weak cells: MIB over several frames | One frame today: cells below about -4 dB SNR show `no MIB (weak?)` | |
| TDD cells | MIB of TDD cells (normal CP) done, SIB1 of 15 and 20 MHz ones too, with the UL/DL configuration. 10 MHz TDD cells: no SIB1 yet (the 50 PRB decoder knows FDD's DCI 1A size only). Extended CP: not supported | |
| Extended cyclic prefix | Rare; detection is weak today and there are no details | |
| 5G NR: SIB1 and the operator name | `nr` finds 5G cells and reads the MIB today (new, little tested). The 5G phone (`apps/nr_phone`) reads SIB1 already; the scanner does not use that code yet | |
| More bands | Only what the S3 radio tunes to (1840-2690 MHz in parts); a board that reaches more, or a report of what yours reaches | good first issue (board report) |
| Faster full scan | About 3000 points; the search per point could skip quiet points earlier | |
| Re-measure the crystal while signed in | The connecting firmwares start from the stored value but do not store what they learn | |

## Connecting (lab only)

| Item | Status |
|---|---|
| 20 MHz: sockets, with the same API | work: 10 of 10 runs of the example on a lab's cell |
| 20 MHz: links that last | address kept through 8 of 10 runs of 10 minutes, 363 of 379 name lookups answered; open: a rare crash, and a faster first answer after a quiet time (about 3 s) |
| 20 MHz: faster downloads | open; the phone cannot answer a data block in time, so what it misses comes again only later |
| Longer links (no reconnect every minute) | built, being tested |
| Faster uplink | |
| 10 MHz: signing in without per-cell tables | built, being tested |
| IPv6 | |

## Test cell (`apps/cell_tower`, lab only)

| Item | Status |
|---|---|
| A phone signs in with a test SIM | done with one Android phone, over a cable |
| Power control from the cell | works for the phone's data blocks; not for its scheduling requests |
| Timing corrections from the cell (the timing advance stays 0; a cabled phone holds 15 minutes without them) | next |
| Several phones at a time | tried in the lab with two phones; one of them still loses requests, so it is not in this code |
| Ping and DNS answered over the radio | works with one Android phone |
| Internet through a PC (`scripts/lab/internet.py`) | works with one Android phone, about 6 kB/s down and 4 kB/s up |
| Text messages, back from idle | work with one Android phone, over a cable |
| Our own S3 phone on our own cell | works over a cable with two build options of the cell ([how to](getting-started.md)): sign-in, name lookups, text messages both ways, also long ones and with special letters, back from idle when the cell calls |
| Our own phone when a cell lets it go | open: it leaves without confirming the release (36.331 5.3.8.3). Our cell repeats it for about a second and cannot hear the phone come back meanwhile |
| Our own cell, more like an ordinary one | next: all pilots in the subframe it pages in, and grants in more than one subframe of a frame. Then the phone's code for our cell alone can go (`raster`, `rach_late`, the silent pilots in `esp_sdr_dl_track_cfo`) |
| Phone: other makers' cells | 20 MHz: one lab base station. 10 MHz: open since the code changed; two antenna ports only |
| Phone: real calls | not planned: they need a call server (IMS) |

## 5G (`apps/nr_cell`, `apps/nr_phone`, lab only)

| Item | Status |
|---|---|
| Cell: sign-in, encryption, internet through a PC, text messages, back from idle | done with one commercial 5G modem, over a cable |
| Cell: really wider than 10 MHz | open; 20 and 30 MHz are only announced |
| Cell: a call with a commercial phone | open; needs a call server (IMS), which nobody has written here |
| Phone: internet, text messages, coming back | work on boards, with our own cell: 621 of 621 pings in 10 minutes, 5.2 kB/s down, texts both ways, also out of rest. It came back by itself after five rests of about 190 s, and when the cell was gone for 8 s and for about 45 s (one try each) |
| Phone: sign in to a cell that is not ours | open: a lab's network refused our card (cause 27, no 5G for it) before the SIM check; it takes a card that network allows. The settings of srsRAN 4G's 5G base station are read and accepted in a test on the PC |
| Phone: what other cells ask for | done on the PC: transmit power by the standard's rule, periodic channel reports, power headroom, timing timer, shared and brief answers. Open: a second bandwidth part, control regions of 2 or 3 symbols, blocks as a bitmap, 16QAM down, DFT uplink, reports on demand, the repeated registration of a phone that rests for long (T3512) |
| Phone: wider than 10 MHz | orders are read on up to 102 blocks (18 MHz), a data block on up to 48 blocks within 14.7 MHz: more the radio does not deliver for a whole slot |

## 3G

`apps/umts_cell`, `apps/umts_phone`, lab only.

| Item | Status |
|---|---|
| Cell on one board: sign-in, encryption, text messages | done with one Android phone, over a cable |
| Cell on two boards: the same, and phone calls | done with one Android phone, over a cable: 5 of 5 calls to the phone, 4 of 5 from it |
| Calls from the phone, every time | open; once the hearing board did not find the phone on the call's channel, and the call was given up after 12 s |
| Cell on two boards: internet | done with the same phone: 38 kB/s down for one file, 5.8 kB/s up, small web pages after 1 s |
| Internet: websites in the phone's browser | done: readable after 3 to 17 s; the first one after the sign-in 26 to 45 s before the faster channel, open |
| Internet: runs over 6 minutes | open |
| Internet: a second phone at the same time | open; one phone has the data channel, and the hearing board hears no other meanwhile |
| Internet on one board, at a usable speed | open; about 0.6 kB/s up |
| Internet: faster still | open; the phone's way up is the next limit, it needs a turbo decoder |
| Cell on two boards without a PC between them | open; the PC carries the hearing board's lines |
| Cell on one board: long runs | open; 2 minutes without a limit in sight on one board, on another the run ended at 95 C after 80 s |
| Two commercial phones at once | open; one together with our own phone worked with an older test program |
| Calls with encryption, or beside mobile data | open; the cell refuses them |
| Phone: sign in to a cell that is not ours | open; it knows our own cell's timetable only |
| Phone: text messages, calls | open |

Reports help too: a [scan report](../.github/ISSUE_TEMPLATE/scan-report.yml) or a
[board report](../.github/ISSUE_TEMPLATE/board-report.yml) tells which boards, antennas and bands work.
