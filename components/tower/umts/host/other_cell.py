#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""other_cell.py <repository> <new folder>: our cell's sources with other settings, all of them the standard's: scrambling code, signature, sub-channel, codes of the
AICH, the PICH and the S-CCPCH, an answer that comes 5,120 chips earlier (AICH timing 0), S-CCPCH frames that begin half a frame after the others. So the
phone, built from the unchanged sources, meets a cell that it can only know from its system information."""
import pathlib, shutil, sys
repo, to = map(pathlib.Path, sys.argv[1:3])
def change(name, *pairs):
    text = (to / name).read_text()
    for a, b in pairs:
        assert a in text, (name, a)
        text = text.replace(a, b)
    (to / name).write_text(text)
for name in 'components/common/umts', 'components/tower/umts', 'apps/umts_cell':
    shutil.copytree(repo / name, to / name, ignore=shutil.ignore_patterns('host'))
change('components/common/umts/include/umts_rrc.h', ('UMTS_PSC = 173', 'UMTS_PSC = 400'))
change('components/common/umts/include/wcdma.h', ('WCDMA_MSG_AT = 20480', 'WCDMA_MSG_AT = 15360'))
change('apps/umts_cell/main/cell.c', ('psc = 173', 'psc = 400'))
change('components/tower/umts/wcdma_sysinfo.h', ('PICH = 2, WCDMA_CODE_AICH = 3', 'PICH = 5, WCDMA_CODE_AICH = 4'), ('SCCPCH = 1', 'SCCPCH = 2'), ('AICH_TIMING = 1', 'AICH_TIMING = 0'),
       ('SIGNATURE = 0, WCDMA_RACH_SUBCHANNEL = 0', 'SIGNATURE = 3, WCDMA_RACH_SUBCHANNEL = 5'))
change('components/tower/umts/wcdma_sysinfo.c', ('put(0, 1); put(0, 3);           /* secondaryCCPCH-Info', 'put(0, 1); put(1, 3);           /* secondaryCCPCH-Info'),
       ('put(1, 1); put(1, 1);   /* no pilot symbols', 'put(1, 1); put(1, 1); put(75, 8);   /* no pilot symbols'))
change('components/tower/umts/wcdma_dl.c',      # the signal: the codes' signs, and the S-CCPCH out of the frame before
       ('c2 = x2 ^ (on2 & -(W >> 1 & 1U)), c3 = x3 ^ (on3 & -((W >> 1 ^ W >> 2) & 1U))', 'c2 = x2 ^ (on2 & -((W >> 2 ^ W) & 1U)), c3 = x3 ^ (on3 & -(W & 1U))'),
       ('data = fr->on && fr->frame == f ? fr->sccpch : NULL;', '{ const struct wcdma_frame *const of = W < 600 ? &c->ring[(f + WCDMA_RING - 1U) % WCDMA_RING] : fr; data = of->on && (W >= 600 || of->frame == f - 1U) ? of->sccpch : NULL; }'),
       ('b = (unsigned)data[W >> 3] >> (W & 6U);', 'at = W < 600 ? W + 600 : W - 600, b = (unsigned)data[at >> 3] >> (at & 6U);'),
       ('t = (d & (m0 ^ m1)) ^ -(W & 1U);\n			i4', 't = (d & (m0 ^ m1)) ^ 0xffff0000U;\n			i4'))
