#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""umts_two.py: this computer between the two boards of a 3G cell (apps/umts_cell), and the far end of its calls.

    python umts_two.py <port of the sending board> <port of the hearing board>

It is internet.py for the sending board (so the phones have internet, and what is typed here goes to that board: its start line, a text, "o <number> <from>"
for a call to a phone, "e" to hang up), and passes the boards' lines on (components/tower/umts/umts_line.h). A call is taken at once: the far end says
a made-up vowel, now and then a pause. What the phone says is only counted, never kept: its microphone hears the room. Needs the system's
speech coder library for a call (Debian, Ubuntu: libopencore-amrnb0). A cell on one board needs internet.py alone."""
import array, contextlib, ctypes, os, sys, time
import internet as net

Serial = net.serial.Serial
ear, call = None, None


def vowel(samples):
    """Pulses of 100 to 160 Hz and a little noise through a resonance."""
    noise = pulse = a = b = 0
    pcm = array.array('h')
    for at in range(samples):
        beat = at % 2667
        loud = beat if beat < 1333 else 2667 - beat
        noise, pulse = noise * 69069 + 1 & net.M, pulse + 1
        new = (noise >> 25) - 64
        if pulse >= 50 + loud // 44: pulse, new = 0, new + 3000
        a, b = new + int((a * 1690 - b * 922) / 1024), a
        pcm.append(int(a * loud / 1333))
    return pcm


def voice():
    """A second of the vowel and 0.6 s of silence in frames of 20 ms, AMR at 12.2 kbit/s with silence descriptors, as the library writes them."""
    amr = ctypes.CDLL('libopencore-amrnb.so.0')
    amr.Encoder_Interface_init.restype = ctypes.c_void_p
    coder, frames, pcm = ctypes.c_void_p(amr.Encoder_Interface_init(1)), [], vowel(8000) + array.array('h', bytes(9600))
    for at in range(0, 10 * len(pcm), 160):
        sound = (pcm + pcm)[at % len(pcm):at % len(pcm) + 160]
        frame = ctypes.create_string_buffer(32)
        n = amr.Encoder_Interface_Encode(coder, 7, (ctypes.c_short * 160)(*sound), frame, 0)
        frames.append(frame.raw[:n])
    return frames


class Call:
    def __init__(self):
        self.on, self.heard = True, {'speech': 0, 'silence': 0, 'bad': 0}
        net.thread(self.speak)

    def speak(self):
        """Thread: a frame every 20 ms while the call is up."""
        frames, begin, n = voice(), time.monotonic(), 0
        while self.on:
            net.out.put(b'h ' + frames[n % len(frames)].hex().encode() + b'\n')
            n += 1
            time.sleep(max(0, begin + 0.02 * n - time.monotonic()))

    def hear(self, first): self.heard['bad' if not first & 4 else 'speech' if first >> 3 == 7 else 'silence'] += 1


def from_cell(line):
    global call
    if line in (b'S', b'D'):
        with contextlib.suppress(OSError, TypeError): ear.write(line)
    if line.startswith(b'data: phone') and line.endswith(b' up'): net.uplink = int(line.split()[-2])   # its data channel: bytes a second
    if not line.startswith(b'call ') or len(line.split()) < 3 or not line.split()[1].isdigit(): return
    up = line.split()[2] == b'4'
    if up and not call: call = Call()
    elif call and not up:
        call.on, heard, call = False, call.heard, None
        print(f'call: over; from the phone {heard} frames', flush=True)


def hear():
    """(Re)opens the hearing board's port."""
    ear.close()
    ear.open()
    if os.name != 'nt': os.system(f'stty -hupcl < {ear.port}')


def listen():
    """Thread: the hearing board's lines."""
    text = b''
    while True:
        try: *lines, text = (text + ear.read(max(ear.in_waiting, 1))).split(b'\n')
        except (OSError, TypeError):                                         # the board has restarted: its port again
            time.sleep(0.5)
            with contextlib.suppress(Exception): hear()
            continue
        for line in map(bytes.strip, lines):
            if line[:2] in (b'r ', b'u ', b'd ', b'v '): net.out.put(line + b'\n')
            elif line[:2] == b'h ': call and call.hear(int(line[2:4], 16))
            else: print(line.decode('ascii', 'replace'), flush=True)


class Port(Serial):
    """The sending board's port as internet.py opens and reads it; its lines are looked at on the way."""
    rest = b''

    def read(self, size=1):
        data = super().read(size)
        *whole, self.rest = (self.rest + data).split(b'\n')
        for line in whole: from_cell(line.strip())
        return data


if __name__ == '__main__':
    if len(sys.argv) != 3: sys.exit(__doc__)
    Serial._update_dtr_state = Serial._update_rts_state = lambda self: None  # see internet.py: never the chip's reset line
    ear = Serial(timeout=0.05, exclusive=True)
    ear.port = sys.argv[2]
    hear()
    net.thread(listen)
    net.serial.Serial = Port
    net.main(sys.argv[1:2])
