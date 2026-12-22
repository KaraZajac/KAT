---
layout: default
---

# PPA Protocol

**Rust module:** `kat-core/src/protocols/ppa.rs`
**Reference:** `REFERENCES/unleashed-firmware/lib/subghz/protocols/ppa.c` (Unleashed added it on 2026-12-11, commit
`cc8e73869` with the fix `84fe9144e`; read at `dev`). RogueMaster merged the same file the same day. No other
reference has it, and neither ships a capture of a remote.

## Overview

The remotes of PPA gate and garage-door operators (PPA, Brazil), of two kinds that share one air format:

- a **static** remote that repeats one 28-bit code (a 22-bit serial and a 2-bit button);
- a **rolling** remote whose press is that 28-bit code followed by a faster 28-bit word carrying an 11-bit press
  counter under a per-remote mask.

A rolling remote's counter and its per-remote origin are solved back from one frame, so one capture is enough to
make the next press. A static remote's code never changes.

## Timing / modulation

PWM: each bit is a LOW then a HIGH — 0 = LOW Te + HIGH 2·Te, 1 = LOW 2·Te + HIGH Te. A frame is a gap (LOW), a
pilot HIGH of one Te, then 28 bits MSB first. Two speeds:

| | Te | Pilot | Gap before it | Frame gap |
|---|---|---|---|---|
| SLOW (every frame of a static press; a rolling press's first 4) | 500 µs | 350..700 µs | ≥ 8500 µs | 12 260 µs |
| FAST (a rolling press's last 3) | 250 µs | 150..350 µs | < 8500 µs | 6 280 µs |

AM (OOK), 433.92 MHz (`SubGhzProtocolFlag_433 | AM`). A LOW of at least 4500 µs ends the frame in progress; a LOW
over 20 ms ends the press; a LOW over 40 ms forgets it.

## Frame layout

A SLOW word is `serial (22) | button (2) | 0x5`; a FAST word is `payload (24) | 0x8`. The low nibble (the C's
"anti" marker, `0x5` SLOW / `0x8` FAST) is the only check — there is **no checksum**, so `crc_valid` stays false.

| Kind | `data` | bits |
|---|---|---|
| Static | the 28-bit SLOW word | 28 |
| Rolling | SLOW word << 28 \| FAST word | 56 |

## Counter (rolling)

`payload = base(serial) XOR L(n)`, where

- `L(n)` maps the 11-bit counter `n` linearly over GF(2) to 24 bits (`ppa_linear_mask`: the XOR of a basis vector
  per set bit);
- `base(serial)` is a per-remote mask (`ppa_base_mask`): a fixed value for two serials, and a CRC-8 (poly 0x31)
  derivation of the serial's three bytes for every other.

The counter is read back with a left inverse of `L` on the low 16 bits of `payload XOR base`
(`ppa_solve_counter`), and the origin `payload XOR L(n)` is kept. A remote whose real mask is **not** the derived
one reads a counter that is not its own, but its next press is still `payload XOR L(n) XOR L(n+1)`, i.e. its own
sequence ("preserves any unknown remote's coset across TX").

## Decoder steps

1. A LOW ≥ 4500 µs ends the frame in progress (counted when it holds exactly 28 bits), opens the next and, past
   20 ms, may close the press.
2. Pilot: a HIGH after a long gap (≥ 8500 µs, 350..700 µs) starts a SLOW frame; after a short gap, with a SLOW
   word already seen in this press (150..350 µs), a FAST frame.
3. Cells: LOW then HIGH, the period and halves within the speed's windows (SLOW ±220/±200/±220, FAST ±130/±120/±130).
4. A SLOW word with the 0x5 marker counts its identical repeats; a FAST word with the 0x8 marker reports the
   press (56 bits) once. A static remote is reported at its **7th** identical SLOW frame, or at the press end
   (a gap over 20 ms) after 5 or 6 of them, when no FAST frame came.

The app resets the receiver in the decode callback, and the C opens the next frame after it; KAT keeps that state
through the registry's reset that follows its own report. So a rolling press reports once (its later FAST frames
follow no SLOW word), and a held static button once every 7 frames.

## Field mapping

`serial` (22 bits), `button` (2 bits) as the C (`subghz_protocol_ppa_check_remote_controller`); `counter` is the
counter read for a rolling frame, None for a static one (the C's "Static", `cnt = 0`); `data` as above;
`crc_valid` false; `encoder_capable` true.

## Encoder

`subghz_protocol_encoder_ppa_get_upload`. The button is the requested one (0..3) or the captured one.

- **Static:** the SLOW word rebuilt from serial and button, 8 frames at the SLOW speed.
- **Rolling:** counter + 1 (11 bits: `0x7FF` → 0), `payload = origin XOR L(counter)`, then 4 SLOW and 3 FAST
  frames.

`encoder.repeat` = 1 and a key file's `Repeat` line is read, so KAT sends one upload by default and `Repeat: n`
sends n (`tx_copies.rs`). Each frame starts with its own gap, so a receiver reads them all.

## Key file

`Protocol: PPA`, `Bit: 28` or `56` (required), `Key`.

## Add Manually

- **PPA** (Unleashed's `GenPPA`): a rolling remote — a random 22-bit serial, button 1, counter 1, the derived
  mask.
- **PPA Static** (`subghz_gen_info.c`'s "PPA Static"): a static remote — the 28-bit word of a random serial with
  button 1.

Both 433.92 MHz AM650. See [Add Manually](add_manually.md).

## Validation

Host build of Unleashed's C (`REFERENCES/tools/oracle/bin/subghz_oracle_unleashed`, built from `dev` c7fd9ffef):

- **1000 generated RAW files** (one or two remotes per file, static and rolling, 1–4 presses, per-pulse jitter up
  to the window edges, dropped and split pulses, flipped bits, wrong markers, short presses, odd inter-press gaps,
  no trailing gap) decode the same in KAT and the C, in the same order: 1508 decodes, every file identical.
- **600 key files** (static and rolling; the derived mask, the reference's two own masks, and random origins for a
  remote of unknown mask; the counter wrap `0x7FF` among them) load with the same serial, button and counter in
  both, and give the same upload pulse for pulse. `Bit: 57` is refused by both.
- A remote created with `:new` (PPA and PPA Static) exports a key file the C loads with KAT's fields, and the C's
  transmission of it decodes in KAT as that remote.

Unit tests (`kat-core/src/protocols/ppa.rs`): the left inverse over all 2^11 counters, the base-mask derivation by hand, the
field layout, a rolling press decoded once, a static press at its 7th frame and at the press end, rejection of bad
frames and markers, the next press and button switching (including the counter wrap and a remote of unknown mask),
the upload timing, the key file, and the uploads through the whole registry at every test frequency (PPA alone
reads them).
