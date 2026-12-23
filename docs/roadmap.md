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
| TDD cells | Found and named today (`TDD: not supported`); MIB/SIB1 need the TDD subframe layout | |
| Extended cyclic prefix | Rare; detection is weak today and there are no details | |
| 5G NR: SIB1 and the operator name | `nr` finds 5G cells and reads the MIB today (new, little tested). SIB1 needs decoders that are not written (PDCCH, LDPC). Only the scanner knows 5G: there is no 5G phone and no 5G test cell | |
| More bands | Only what the S3 radio tunes to (1840-2690 MHz in parts); a board that reaches more, or a report of what yours reaches | good first issue (board report) |
| Faster full scan | About 3000 points; the search per point could skip quiet points earlier | |
| Re-measure the crystal while signed in | The connecting firmwares start from the stored value but do not store what they learn | |

## Connecting (lab only)

| Item | Status |
|---|---|
| 20 MHz: DNS answered every time | in progress; the phone always reports a data block as received (fixed HARQ-ACK), so the cell does not repeat a missed one |
| 20 MHz: sockets (needs a smaller memory footprint first) | |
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
| Our own S3 phone on our own cell | works over a cable with a special build of the cell (smaller uplink grants, three copies of each block): one link of 12 minutes, 1449 of 1450 requests answered; not in the standard build yet |

Reports help too: a [scan report](../.github/ISSUE_TEMPLATE/scan-report.yml) or a
[board report](../.github/ISSUE_TEMPLATE/board-report.yml) tells which boards, antennas and bands work.
