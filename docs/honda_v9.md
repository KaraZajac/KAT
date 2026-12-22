---
layout: default
---

# Honda V9 Protocol

**Rust module:** `kat-core/src/protocols/honda_v9.rs`
**Reference:** `REFERENCES/FoxFW/lib/subghz/protocols/honda_v9.c` / `.h` (FoxFW only; itself a port of KeeLoq-RX
`arke_honda.py` `HondaV9`), as of FoxFW v2.1.1 (2026-11-22), which replaced its earlier 112-bit frame with a 136-bit
one checked by a CRC-8; KAT followed in 1.33.0. **Decode only**: FoxFW v2.1.1 sends a saved frame back unchanged (its
shared `enc_recon_manchester`); KAT does not build these frames, and a recorded capture can still be replayed.

## Overview

A Honda/Acura keyfob protocol (315 / 433.92 MHz, flagged AM and FM): Manchester, 134 to 136 bits, the last 6 to 8 of
them a CRC-8.

## Timing / modulation

| Parameter | Value |
|-----------|-------|
| te short / long / delta | 63 / 126 / 25 µs (inclusive) |
| Samples | a short pulse stores 1 half-bit sample of its level, a long one 2 (at most 512) |
| Burst end | a pulse of neither width; with at least 36 samples the burst is decoded |

The decoder needs a run of at least 20 alternating samples; the data starts at sample 110 when the run reaches 110 (55
preamble cycles), else at the end of the run. Sample pairs are Manchester bits ((0, 1) = 1 in normal polarity, the
reverse in inverted polarity) until two equal samples or 136 bits; at least 134 must be read. Normal polarity is tried
first.

## Frame (17 bytes, MSB first)

| Bytes | Field |
|-------|-------|
| 0 high nibble | header |
| 1..3 high nibble | serial (20 bits, not 0 or 0xFFFFF) |
| 3 low nibble | flags |
| 4..8 | fingerprint (32 bits, not 0 or 0xFFFFFFFF) |
| 8 | the command (0x42 Lock, 0x44 Unlock) |
| 12..14 | counter (16 bits) |
| 9..12, 14..16 | carried, not read |
| 16 | CRC-8 over bytes 0..16: polynomial 0x2F, initial 0, final XOR 0x0C |

A frame of 134, 135 or 136 bits carries 6, 7 or 8 CRC bits; their top bits must match the CRC's
(`crc >> (8 − n) == byte16 >> (8 − n)`, n = bits − 128). There is no tolerance: one wrong bit drops the frame.

## Field mapping

`data` = bytes 0..8 big-endian, `extra` = bytes 8..16, `data_count_bit` = the bits read (134..136), `serial`,
`button` = the command byte, `counter`, `crc_valid` true. Byte 16 is the CRC's top bits (the rest zero, as the C's
buffer), so it follows from the other bytes and the bit count. Key file, as FoxFW v2.1.1 writes it:
`Protocol: Honda V9`, `Bit` (134..136), `Key`, `Serial`, `Btn`, `Cnt`, `Fingerprint`, `CRC`, `TailHi`, `TailLo`, and
`Data` (the 17 frame bytes). KAT loads 134- to 136-bit files whose frame passes the CRC. FoxFW's own loader takes
`Bit: 134` only, so it cannot reopen its 135- and 136-bit saves. KAT's 1.32.0 files (`Bit: 112`, the old frame) are
refused.

## Evidence

None: no capture of this protocol exists in the test corpus, so the port is validated on synthetic pulse sequences only.
FoxFW v2.1.1's oracle and KAT decode the same frames (134, 135 and 136 bits, both polarities, preambles of 110 and 60
samples) with the same fields, `Data` and CRC byte included, and reject the same ones: 133 bits, a CRC bit or a data
bit off, a serial of 0, a fingerprint of 0, a short preamble. The IMPORTS sweep shows no Honda V9 decode, before or
after.
