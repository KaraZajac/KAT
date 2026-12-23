---
layout: default
---

# BMW FZV Protocol

**Rust module:** `kat-core/src/protocols/bmw_fzv.rs`
**Reference:** KAT-own — reverse-engineered from testers' captures (2026-11-25), no public decoder

## Overview

A BMW remote central-locking fob (German *Funkzentralverriegelung*), **decode only**. It was
reverse-engineered from two cars' captures (`40_*_bmw_fzv.sub` and `Bmw_x20_*.sub`: 40 presses of each
of three buttons, and 20 of each of two). It is a different format from every other BMW KAT reads — not the
`0x599E` 62 µs frame (`bmw.md`), not the FoxFW BMW V2/V3 fobs, not the CAS3 HITAG2 telegram. It
shares its **physical layer with Nissan V0**: AM, ~500 µs differential Manchester. Before this
decoder, some of its frames slipped through to Nissan V0 and were mis-reported (that decoder's weak
12-bit lock coincidentally matched); BMW FZV is registered ahead of Nissan V0 and claims them first.

## Line code and frame

Each pulse is 1 or 2 half-bit samples of its level by length (320..=700 µs gives 1, 800..=1230 gives
2; anything else, as the 1950 µs LOW between copies, ends the burst). A stateless differential
Manchester pairs them (two differing samples form a bit, 0,1 gives 1 and 1,0 gives 0; two equal
samples slip by one), the same as Nissan V0.

A frame that ends with a 0 ends low, and its last half bit is part of the pause behind it, which is
then 2450 µs long. Up to 1.61 KAT did not count that half: such a frame had 63 bits and was dropped,
and with it **almost half of all presses**: of the 160 in the recordings KAT read 85. Every frame it
listed ended in a 1.

**Frame** (64 bits, MSB first): `30 | e1 e2 e3 e4 e5 | id | check`.

- Byte 0 is the constant sync **`0x30`**.
- Byte 6 (`id`) is a **per-car cleartext byte**: `0x40` on the `40_*` car, `0x25` on the other,
  constant across every press and button of a car. KAT reports it as `serial`.
- Bytes 1..5 are a **40-bit encrypted rolling code** — full-entropy, changing every press, with no
  cleartext counter. KAT is replay-only here.
- Byte 7 is a **check**: the sum of the seven bytes before it, plus 6.

## Checksum

Byte 7 = `06 + byte 0 + byte 1 + … + byte 6`, in eight bits. It holds in all 700 frames of the five
recordings: 180 different frames, of both cars. KAT shows a frame that fails it as failed.

Up to 1.61 KAT said that the frame has no checksum: a CRC-8 sweep had found none, and byte 7 was taken
for a part of the rolling code. KAT-GUI's checksum finder found the sum.

## Release

Each of the 20 presses of the `Bmw_x20` car's trunk button sends its code 4 to 6 times, and 0.1 to 0.6
seconds later once or twice more **with every bit of byte 7 turned over**. The time between the two
differs from press to press, so it is most likely sent when the button is let go, as BMW's CAS3 keys
send a frame of their own for that ([bmw_v3.md](bmw_v3.md)). KAT calls it "Release". The lock button
of that car and the three buttons of the other car send no such frame.

## Gate

A burst that is one frame from end to end, with the sync `0x30` and a check that holds, is reported at
once: a release is often sent only once. Any other frame is reported only after the decoder has seen
the **same 64-bit frame twice** (a fob sends each four to six times): one that fails its check, which
is then listed as failed, or one inside a longer burst. No other recording in the library gives a frame
this way. (As with every KAT decoder, a report resets the whole registry, so each copy is listed.)

**KAT packing:** `data` = the 64-bit frame, `data_count_bit` = 64, `serial` = the `id` byte;
`button` and `counter` are None (encrypted), but for a release, which has button 0; `crc_valid` = the
check in byte 7.

## RF

- **Encoding:** Manchester (differential)
- **RF modulation:** AM
- **Encryption:** rolling code (40-bit, not recovered)
- **Frequencies:** 315 MHz, 433.92 MHz
- **Check:** byte 7, a sum

## Not established

- The exact BMW generation/years (the ASK modulation and ~1 kbit/s rate suggest an older E-series
  central-locking remote; no module dump or FCC ID for these cars yet).
- The cipher and the meaning of the `id` byte beyond "per-car constant"; whether a counter lives
  inside the encrypted bytes.
