# SPDX-License-Identifier: AGPL-3.0-or-later
# The structures of nb_ul.h for ctypes.
import ctypes as C
class Ear(C.Structure): _fields_ = [('iq', C.POINTER(C.c_int16)), ('n', C.c_uint32), ('most', C.c_uint32), ('i', C.c_uint32), ('q', C.c_uint32), ('have', C.c_uint32), ('top', C.c_uint16)]
class Air(C.Structure): _fields_ = [('iq', C.POINTER(C.c_int16)), ('n', C.c_int), ('first', C.c_double), ('step', C.c_double), ('hz', C.c_double), ('late', C.c_double)]
class Knock(C.Structure): _fields_ = [('tone', C.c_int), ('late', C.c_float), ('hz', C.c_float), ('snr', C.c_float)]
class Up(C.Structure): _fields_ = [('pci', C.c_uint16), ('rnti', C.c_uint16), ('subframe', C.c_uint32), ('tone', C.c_int), ('bits', C.c_int), ('units', C.c_uint8), ('order', C.c_uint8)]
class Result(C.Structure): _fields_ = [('snr', C.c_float), ('hz', C.c_float), ('level', C.c_float)]
class Tone(C.Structure): _fields_ = [('re', C.c_float), ('im', C.c_float)]
