---
layout: default
---

# BMW Protocol

**Rust module:** `kat-core/src/protocols/bmw.rs`
**Reference:** `Flipper-ARF lib/subghz/protocols/bmw.c` (doctor-firmware ships the same wire protocol)

## Overview

BMW rolling-code keyfobs as decoded by Flipper-ARF's `"BMW"` protocol: 62 µs Manchester chips, a long
alternating preamble, a 16-bit sync word and a 128-bit frame carrying a 32-bit serial, a 2-bit button, a
17-bit counter and an encrypted hop: a 40-bit code and [the frame's CRC](#the-crc-kat). The ARF and doctor-firmware copies are identical on the wire;
they differ only in Flipper custom-button plumbing (ARF: UP→Lock, DOWN→Unlock, LEFT→Trunk). KAT follows
ARF, whose Lock/Unlock/Trunk mapping lines up 1:1 with KAT's generic button codes.

Flipper-ARF added this protocol in October 2026 as the replacement for its BMW CAS4 decoder, which it
had disabled in September; KAT followed and retired its BMW CAS4 port. Every BMW chip is 40–160 µs and
any pulse ≥400 µs is a frame gap here, so slower Manchester streams never enter this decoder.

## Timing

| Parameter        | Value          | Notes                                         |
|------------------|----------------|-----------------------------------------------|
| TE (chip)        | 62 µs          | 1T window 40–90 µs                            |
| 2T               | 124 µs         | window 100–160 µs                             |
| Frame gap        | ≥400 µs        | ends the frame; may complete the last bit     |
| Preamble         | 32–280 chips   | counted LOW chips; encoder sends 212 "1" bits |
| Header hunt      | ≤40 bits       | for sync `0x599E` / inverted `0xA661`         |
| Repeat gap       | 200 ms         | encoder; 3 copies                             |
| Frame            | 128 bits       |                                               |

Any other duration resets the decoder. With a HackRF or RTL-SDR (and for IQ files), KAT's receive chain
(`kat-core/src/radio/pipeline.rs`) keeps its first slicing pass for a frame whose element is under 100 µs: 20 µs averaging,
levels under 30 µs dropped, no per-frame coherent pass. Live capture of this 62 µs protocol therefore needs a
clean, strong signal; raw `.sub` imports are unaffected.

## Frame Layout (128 bits, MSB first)

Manchester chips are paired: `(0,1)` = bit 1 (low→high), `(1,0)` = bit 0 (high→low).

| Bits      | Field                | Notes                                              |
|-----------|----------------------|----------------------------------------------------|
| 127–112   | sync                 | `0x599E` (inverted capture: `0xA661`, payload inverted back) |
| 111–80    | serial (32)          |                                                    |
| 79–72     | button byte          | `0x01 \| (xx << 3)`; xx: 1 = Unlock, 2 = Lock, 3 = Trunk |
| 71–64     | fixed                | `0x89`                                             |
| 63–48     | counter[16:1]        |                                                    |
| 47        | counter[0]           | 17-bit counter                                     |
| 46–0      | hop (47)             | the encrypted rolling code (40 bits) and the CRC's first 7 bits |

KAT packing: `data` = bits 127–64 (sync, serial, button byte, 0x89), `extra` = bits 63–0 (counter + hop),
`data_count_bit` = 128. `button` = xx (the protocol's own code), `counter` = the low 16 bits of the 17-bit
counter (the full counter stays in `extra`), `crc_valid` = the gate and the CRC.

## The CRC (KAT)

The references know no checksum in this frame, but it has one. The remote sends 129 bits, one more than they read, and
its bytes begin with the second of them:

| Bytes | In `bmw_working.sub` | Content |
|---|---|---|
| 0, 1 | `B3 3D` | sync |
| 2..5 | `5D AD E7 60` | serial |
| 6 | `23` | button (three values for three buttons) |
| 7 | `12` | the same in every frame |
| 8, 9 | `9E 8A` | counter |
| 10..14 | `A7 A3 DC 47 61` | the rolling code, 40 bits |
| 15 | `16` | **CRC-8** of bytes 1 to 14: polynomial `0x1D`, start value `0xFF`, highest bit first |

`IMPORTS/bmw/more/bmw_working.sub` has 173 frames of one key, from 44 presses of all three buttons. The CRC holds in every
one, and no other polynomial and start value fits. Counted from any later byte, with the serial left out, it would
need an odd start value; from byte 1 it is the usual one. That recording is the only one of this signal, so no second
key has confirmed it yet.

KAT checks the 7 bits of it that are within the 128: **OK** when they fit, **FAIL** when they do not, and "-" for a key
file of Flipper-ARF, which has only the first half of the frame. Up to 1.61 every frame that passed the gate below
said OK. KAT-GUI's checksum finder found the CRC.

## RF

- **Encoding:** Manchester (62 µs chips, decoded pairwise)
- **RF modulation:** AM/OOK
- **Encryption:** rolling code (40 bits, no key available) — gated on sync, fixed byte and button template
- **Frequencies:** 433.92 MHz (the reference only sets `SubGhzProtocolFlag_433`)

## Decoder Steps

1. **Reset / AGC** — an optional 2T HIGH AGC burst followed by LOWs, or straight into the preamble.
2. **Preamble** — alternating 1T chips; LOW chips are counted (32–280). The first 2T pulse with ≥32
   counted enters **Header**, keeping its second chip as the first half of the first header bit.
3. **Header** — pair chips into bits and shift them into a 16-bit register until it equals `0x599E`
   (normal) or `0xA661` (inverted polarity: all following bits are inverted); give up after 40 bits.
4. **Data** — the 128-bit register is seeded with the 16 sync bits and filled to exactly 128 bits; a
   ≥400 µs gap completes a last bit whose second chip merged into the gap.
5. **Validate** — button byte `& 0xE7 == 0x01` with xx ≠ 0 and fixed byte `0x89`; emit, then reset. (KAT: with the CRC
   checked.)

## Encoder

Supported, as in the C (`bmw_get_upload`). The hop is encrypted and no key is available, so the encoder
rebuilds the payload from the captured serial, counter and hop (no counter bump — the C has none) and only
re-stamps the button for a Lock/Unlock/Trunk command (other commands keep the captured button). Upload:
212 preamble "1" bits, the 128 frame bits (62 µs chips, adjacent levels merged) and a 200 ms LOW gap,
repeated 3 times (the C's `BMW_REPEAT_DEFAULT`; a key file's `Repeat` line sets the count, as in the C). The C knows
no CRC: its frame ends one bit before the CRC does, and with another button than the recorded one the CRC does
not fit.

## Key files

`bmw.c` saves through the generic writer, and the references' generic writers differ: Flipper-ARF's writes only
`Protocol: BMW`, `Bit: 128` and `Key` (bits 127–64), so a key ARF saves loses the counter and hop. KAT writes
doctor-firmware's lines: `Serial`, `Btn` (xx), `Cnt` (17-bit), `ValidationField` (the fixed 0x89), `TE` (62),
`Key_2` (bits 63–0) and `Key_3` (the 47-bit hop), each left out when zero. Loading follows
`subghz_protocol_decoder_bmw_deserialize`: exactly 128 bits, `Key_2` (or `Key2`) as the low half (zero when absent),
an inverted-sync payload flipped back; the fields come from the payload (the file's `Serial`, `Btn`, `Cnt` are not
read back, as in the C). Any payload loads; `crc_valid` reports the decoder's gate and the CRC on it.

## Validation

Real capture: `IMPORTS/bmw/more/bmw_working.sub` (433.14 MHz, one key, the only one of this signal): 173 frames, 44
different, all with the right CRC. Unit tests cover the CRC on a real frame of each button and on each of its bits
wrong once, the field packing, encode→decode
round trips for every button mapping (3 decodes per upload), inverted-polarity decoding via the `0xA661` sync, a
last bit completed by the gap, rejection of a corrupted fixed byte / button template / zero button / too-short
and too-long preambles, a registry check that BMW frames decode only as `BMW` while a CAS4-rate stream never
leaves the BMW decoder's reset state, and key files: doctor-firmware's lines round-trip every field, a
Flipper-ARF file (`Key` only) loads with a zero low half, an inverted-sync key is flipped back, other bit counts
are refused, and TX from a reloaded key decodes.
