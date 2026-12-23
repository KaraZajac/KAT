---
layout: default
---

# Kia Forte Protocol

**Rust module:** `kat-core/src/protocols/kia_forte.rs` (KAT's own decoder, decode only)
**Reference:** none reads this signal, and no FCC filing has been matched to it. The name is the recording's.

## Overview

A 315 MHz Kia remote that sends an **88-bit Manchester frame four times a press**. The button is in the clear;
four bytes change with every press, and one is a check over them. Worked out from one recording of one fob
(`IMPORTS/kia-hyundai/more/forte_315mhz_fm.sub`, 2026-11, Flipper preset FM476, ten presses, two buttons): **decode and
display only**.

## Timing / modulation

| Parameter | Value | Notes |
|-----------|-------|-------|
| Half bit | 489.8 µs | 1021 bit/s (± 150 µs in the decoder) |
| Line code | Manchester | read at the polarity in which the burst begins with zeros |
| Frame | 88 bits, 86.7 ms | |
| Press | four frames | the first behind a run of zero bits; one every 90.1 ms, about 3.4 ms between them |

2-FSK, 315 MHz. The four copies of a press are alike.

## Frame (88 bits, 11 bytes)

| Byte | Field | Notes |
|------|-------|-------|
| 0 | `01` | in every frame |
| 1 | Button | `01` in the first five presses, `02` in the last five |
| 2..4 | Fob | `99 0E CD` in every press of the one fob (an ID, or part of the protocol: one fob cannot tell) |
| 5..8 | Code | changes with every press |
| 9 | Check | the XOR of bytes 1..8 |
| 10 | | high nibble changes, low nibble `D` in every press |

## Checksum

Byte 9 is the XOR of bytes 1 to 8, the button and the fob's bytes among them. It holds in all 20 frames of the
recording (10 different ones). KAT shows a frame that fails it as failed. Byte 10 is not covered, and what its high
nibble says is not known: no CRC-4, sum or XOR of the other bytes gives it. Up to 1.61 KAT knew no checksum here.

## Decoder

There is no sync word. A burst (`kat-core/src/protocols/burst.rs`) is a frame when it begins with
zero bits, at least the seven of byte 0, has its first one bit as the last bit of byte 0 and ends with the 88th
bit (at most 8 half bits behind it), without one Manchester violation. A frame is reported when **the burst
before it held the same frame**, less than 300 ms earlier: the first copy of a press is not listed, and a press
of which one copy was caught is not read. KAT starts every decoder afresh after a frame, so a press of four
copies is listed twice. The check is no condition: a frame that fails it is reported, as failed.

## Field mapping

`button` = byte 1, `serial` = bytes 2..4, `data` = bytes 3..10, `extra` = bytes 0..2, `data_count_bit` = 88,
`counter` None, `crc_valid` = the check, `encoder_capable` false. No key file.

## Validation

- `forte_315mhz_fm.sub`: 20 frames, two for each of the ten presses; button 1 in five presses, 2 in five; ten
  different codes.
- No other file in IMPORTS changes.
- Unit tests: four copies (three reported without a reset, two with), either polarity, the check (each wrong bit of
  bytes 1 to 9 is noticed, one of byte 10 is not), the gate (one copy, frames
  that differ, the same frame half a second later, another byte 0), the recording.
