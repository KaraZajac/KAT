---
layout: default
---

# Cham_Code (Chamberlain DIP-switch) Protocol

**Rust module:** `kat-core/src/protocols/chamberlain_code.rs`
**Reference:** Flipper-ARF garage app `applications/system/subghz_garage/protocols/chamberlain_code.c`
(primary; doctor-firmware and ARF's lib copy have the same wire behaviour)

## Overview

Chamberlain / LiftMaster's old fixed codes with 7, 8 or 9 DIP switches (300–390 MHz). Every symbol is a
LOW run followed by a HIGH run, 4 time units of 1 ms: stop `0001`, DIP 1 `0011`, DIP 0 `0111`. The
decoder collects symbol nibbles and only reports a frame whose stop symbols sit where one of the three
layouts puts them.

## Timing

| Parameter  | Value              | Notes                                              |
|------------|--------------------|----------------------------------------------------|
| Unit       | 1000 µs nominal    | KAT learns each frame's own unit (750–1250 µs) and reads each run to ± 0.2 unit; the C takes exactly 1000 µs, ± 200 µs |
| Start LOW  | 39 units ± 15 %    | 36 units of silence + the first stop's 3 LOW units (the C: 39000 ± 4000 µs) |
| End LOW    | > 5 units          |                                                    |

An old remote's oscillator can run fast or slow: one 390 MHz remote measured 932 µs per unit (7 %
fast), which put every 3-unit LOW (≈ 2.8 ms) just outside 3000 ± 200 µs, so the C's timing read
nothing from it. KAT measures the unit from the frame itself — the first HIGH, then the mean of the
symbols' periods (each symbol is 4 units) — needs every symbol's period within 15 % of it (30 % for the
first, measured against a single HIGH), and reads each LOW in its own symbol's unit.

## Frame Layout

- **9 DIP:** stop, d8..d0, stop (11 symbols);
- **8 DIP:** stop, d7..d3, stop, d1, d0, stop (10 symbols — d2, "DIP 6", is not sent and decodes as 0);
- **7 DIP:** stop, d6..d1, stop, stop, d0, stop (11 symbols).

`data` = the DIP code (bit i = DIP i), `data_count_bit` = 7, 8 or 9. No other fields.

## RF

- **Encoding:** PWM (4-unit symbols)
- **RF modulation:** AM (OOK); 315 MHz band (doctor also flags 433.92)
- **Encryption:** none (fixed code)

## Decoder Steps

1. **Reset** — a LOW that could be 39 units of a clock in range → FoundStartBit.
2. **FoundStartBit** — a 1-unit HIGH (the first stop), the frame's first measure of its unit → symbols.
3. **SaveDuration / CheckDuration** — LOW 3 + HIGH 1 = stop, 2 + 2 = 1, 1 + 3 = 0 (in the frame's unit),
   else Reset; a LOW > 5 units ends the frame: the unit must be in range and the start LOW 39 of its units,
   then 10..=11 symbols must match the 7-, then 8-, then 9-DIP stop mask and every DIP nibble must be
   `0011`/`0111` (`check_mask_and_parse`). Then Reset (the next frame needs a new start LOW).

## Encoder

`subghz_protocol_encoder_chamb_code_get_upload`, `encoder.repeat` = 3: 36 zero units + the frame's 44 (7/9
DIP) or 40 (8 DIP) units, run-length coded at 1000 µs per unit
(`subghz_protocol_blocks_get_upload_from_bit_array`). Only 7/8/9-bit keys transmit; `button` is ignored.

## Key file

`Protocol: Cham_Code`, `Bit` (≤ 10 to load, 7..=9 to transmit), `Key`.

## Tri-state extension (`Cham_Tristate`, KAT's own decoder)

Some 390 MHz Chamberlain / LiftMaster remotes send the same 4-unit symbols in a different frame: a
leading sync stop, then **10 data symbols** that use all three shapes — including `(LOW 3, HIGH 1)`, the
binary decoder's stop — so no 7/8/9-DIP mask fits. Remotes with a **3-position** DIP switch (the
purple-button era; Chamberlain's 125C20 encoder) send it, and so does at least one older remote with a
**12-way two-position** DIP and the same chip.
KAT reads such a frame as **`Cham_Tristate`**: `data` the 10 symbols as digits in base 3 (`(1,3)` → 0,
`(2,2)` → 1, `(3,1)` → 2; the first most significant), `data_count_bit` 10. No firmware reference —
reverse-engineered from 390 MHz captures. The binary `Cham_Code` path above is tried first, so a
genuine 7/8/9-DIP frame is never read as tri-state. Fixed code, no checksum.

**The switches.** The 10 symbols are **nine switches, then a 10th symbol** that is not a DIP switch. A
switch at **`+`** sends `(2,2)`, at **`0`** (middle) `(3,1)` and at **`−`** `(1,3)`; on a two-position
switch, on is `+` and off is `0`. Switches 1–6 are sent in order, then the **last three in reverse**:
the 7th symbol is switch 9 and the 9th is switch 7. Checked against the switches of two 390 MHz remotes
— a 9-switch three-position one (all three positions, and the reversal) and a Chamberlain **G-3494**
(12-way two-position DIP, 125C20 encoder) — and against a published
[teardown of a Sears remote with the same 125C20 encoder](https://maxwelldulin.com/BlogPost/Sears-Garage-Door-Signal-Reverse-Engineering):
its `+` `1001`, `0` `1000` and `−` `1011` are these symbols seen one unit earlier, and its "bits 7 and 9
swapped" is the reversal.

**The 10th symbol** is `0` on both those remotes (the teardown takes it for an ending), but `+` on a
[LiftMaster 81LM recording](https://forum.flipper.net/t/chamberlain-billion-code/3593) (encoder 125C79)
and `−` on a 433 MHz LiftMaster recording, so it is data — most likely the button of a multi-button
remote, which has only nine code switches. On the G-3494, switches 10–12 each have their own resistor
beside them (switches 1–9 have none), the way button lines are wired, so they most likely set it; they
were all off in its recordings, so that is not confirmed. Nothing after the 10th symbol has been seen.
KAT's detail panel shows a tri-state frame as **`DIP:`**: switches 1–9 as marked (`+`, `0`, `-`), then
the 10th symbol. A three-position remote with no switch at `0` and a 10th symbol `0` sends a frame that
is also a valid two-position 9-DIP frame, so KAT lists it as `Cham_Code`.

Chamberlain's earlier two-position system is described in its patents
[US 3,906,348](https://patents.google.com/patent/US3906348A/en) and
[US 4,037,201](https://patents.google.com/patent/US4037201A/en) (C. B. Willmott, 1975 and 1977; both on
the G-3494's label): a fixed first pulse and nine switch pulses of 1 ms (closed) or 3 ms (open) in 4 ms
slots, about 40 ms of pulses and 40 ms of silence, the receiver acting on four correct frames.

**Repeats.** While the button is held the remote repeats the frame, each time after 36 units of silence
and the sync stop; on the 12-way remote the **first frame of a press has no sync** (on air the press
starts with switch 1).
The decoder needs the start LOW and the sync, so it reads from the second frame on.

Key file: `Protocol: Cham_Tristate`, `Bit: 10`, `Key` (the base-3 value); the encoder rebuilds the
frame for replay (`encoder.repeat` = 3, the sync before every frame, 1 ms units), as `Cham_Code` does.

## Validation

There is no Flipper unit-test capture for this protocol. Garage C oracle (`decode --protocol Cham_Code`):
236 identical decodes on 3420 fuzz files; none on the unit-test corpus or IMPORTS. (That comparison
predates KAT's learned unit: KAT now also reads frames whose clock is off by up to 25 %, which the C
rejects; at 1 ms the two read the same. Every IMPORTS and `more/` decode was unchanged by it.) The UberGuidoZ
`Chamberlain-9bit-*` brute-force files (tobiabocchi's generator) put 10 DIP symbols between the stops, so
neither the C nor KAT decodes them. Encoder: 25 random 7/8/9-DIP keys equal both oracles' uploads pulse
for pulse.
