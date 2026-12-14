#!/usr/bin/env python3
"""Writes comlynx_test.o, a tiny BLL homebrew program for the link proof.

It sets ComLynx to 62500 baud and loops: each byte Mikey receives is kept at
0x0200 and counted at 0x0201; whenever the transmitter is idle it waits a
count-dependent while, then sends its send count (0x0202) plus the buttons
held. Cabled units send at once and often, so many bytes collide on the wire
and are heard as one frame, the AND of them.

    python3 make_comlynx_test.py OUT.o
"""
import struct
import sys

ORG = 0x0400
code = bytearray()
labels = {}
fixups = []   # (offset, label, kind)

def emit(*b):
    code.extend(b)

def label(name):
    labels[name] = ORG + len(code)

def branch(op, name):
    emit(op, 0)
    fixups.append((len(code) - 1, name, 'rel'))

def jmp(name):
    emit(0x4C, 0, 0)
    fixups.append((len(code) - 2, name, 'abs'))

emit(0x78)                      # SEI
emit(0xA9, 0x01)                # LDA #1
emit(0x8D, 0x10, 0xFD)          # STA TIM4BKUP
emit(0xA9, 0x18)                # LDA #$18: reload, count, 1 MHz
emit(0x8D, 0x11, 0xFD)          # STA TIM4CTLA
emit(0xA9, 0x08)                # LDA #$08: clear errors
emit(0x8D, 0x8C, 0xFD)          # STA SERCTL
label('loop')
emit(0xAD, 0x8C, 0xFD)          # LDA SERCTL
emit(0x29, 0x40)                # AND #RXRDY
branch(0xF0, 'notrx')           # BEQ notrx
emit(0xAD, 0x8D, 0xFD)          # LDA SERDAT
emit(0x8D, 0x00, 0x02)          # STA $0200
emit(0xEE, 0x01, 0x02)          # INC $0201
label('notrx')
emit(0xAD, 0x8C, 0xFD)          # LDA SERCTL
emit(0x29, 0x20)                # AND #TXEMPTY
branch(0xF0, 'loop')            # BEQ loop
emit(0xAE, 0x02, 0x02)          # LDX $0202
label('wait')
emit(0xCA)                      # DEX
branch(0xD0, 'wait')            # BNE wait
emit(0xEE, 0x02, 0x02)          # INC $0202
emit(0xAD, 0x02, 0x02)          # LDA $0202
emit(0x18)                      # CLC
emit(0x6D, 0xB0, 0xFC)          # ADC JOYSTICK
emit(0x8D, 0x8D, 0xFD)          # STA SERDAT
jmp('loop')

for off, name, kind in fixups:
    target = labels[name]
    if kind == 'rel':
        d = target - (ORG + off + 1)
        assert -128 <= d < 128
        code[off] = d & 0xFF
    else:
        code[off:off + 2] = struct.pack('<H', target)

# BS93 header: BRA over itself, the load address and the size, big endian.
header = bytes([0x80, 0x08]) + struct.pack('>HH', ORG, len(code) + 10) + b'BS93'
with open(sys.argv[1], 'wb') as f:
    f.write(header + code)
