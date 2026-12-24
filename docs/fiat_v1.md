---
layout: default
---

# Fiat V1 Protocol (Magneti Marelli BCM / PCF7946, HITAG2)

**Rust module:** `kat-core/src/protocols/fiat_v1.rs` (cipher: `kat-core/src/protocols/hitag2.rs`)
**Reference:** `REFERENCES/ProtoPirate/protocols/fiat_v1.c` (current version — rewritten upstream in
62b31bf "Fix Fiat V1 decoder and add HITAG2 key TX support" and 1287d10 "fix Fiat V1 encoder"; later
commits only drop `furi_check`s). Also compared: Flipper-ARF `lib/subghz/protocols/fiat_v1.c` + its
"Hitag2 BF" cascade (`applications/main/subghz/helpers/subghz_hitag2_bf*.c`), and doctor-firmware's
`lib/subghz/protocols/hitag2.c` (since 2026-11 one decoder for Fiat V1, Fiat V2 and Renault V1; before
that `fiat_v1.c`, ProtoPirate's file with firmware glue).

## Overview

Fiat V1 is the Magneti Marelli BCM keyfob protocol (PCF7946 transponder), found on Fiat Panda, Grande
Punto and other Fiat/Lancia/Alfa models of ~2003-2012. Each press sends a 104-bit Manchester frame
carrying the 32-bit transponder UID, a 4-bit button, a 10-bit counter ("control") and a 32-bit
HITAG2 authenticator ("hop"), protected by an XOR byte. It is a different protocol from Fiat V0.

KAT follows the current ProtoPirate decoder: no sync detection at all, both TE variants decoded in
parallel from half-bit cells, strict frame validation, and verification of the hop against HITAG2
keys. All three references have this decoder (ARF's file is ProtoPirate's with firmware glue;
doctor-firmware's merged decoder keeps it and reads type-B frames a second way, the adaptive path
below, which KAT also has). What they add, and KAT therefore also does:

| Capability | ProtoPirate | Flipper-ARF | doctor-firmware | KAT |
|---|---|---|---|---|
| Embedded keys | 9 | 8 (PP's first 8) | 9 | 9 |
| Typed-in "Hitag2 Key" (+ epoch) | yes | yes (from its BF scene) | yes | no prompt; the `Hitag2 Key` line of a loaded key file is used |
| Key dictionary + heuristics (L2/L4) | — | on demand (BF scene) | — | automatic, every frame |
| Hitag2Hell key recovery (L5) | — | on demand, needs 2 captures for a unique key | — | on demand: **Recover key (HiTag2)**, 2 captures ([HiTag2 key recovery](hitag2_hell.md)) |
| UID → key database | — | yes | yes | yes (`hitag2_keys.txt`, same format) |
| TX with a key | fresh frame | fresh frame | fresh frame | fresh frame |
| TX without a key | refuses | byte-identical replay | replay ("Hitag2 replay only") | byte-identical replay, as **Replay** only (no car commands) |

## Timing

Two variants with the same frame, decoded simultaneously:

| Variant | Short | Long | Tolerance | Encoder lead (HIGH) | Encoder gap (LOW) | Example |
|---------|-------|------|-----------|---------------------|-------------------|---------|
| A | 250 µs | 500 µs | ±150 µs (the references: ±100) | 2033 µs | 3252 µs | Panda |
| B | 100 µs | 200 µs | ±50 µs | 850 µs | 1230 µs | Grande Punto |

A LOW of ≥ 800 µs that is not a data pulse ends a frame (its first half-bit is counted as one LOW cell).

**Variant A's window is wider than the references'.** ProtoPirate, Flipper-ARF and FoxFW take a pulse within ±100 µs;
KAT takes ±150 (a short is tried first, so 351-399 µs is a short). On a tester's Flipper recordings of 300 presses of
one remote (2026-11), the remote sends one full frame per press (while the button is held it then repeats only the lead,
the 0x0001 prefix and about ten more bits, every 42 ms), so a single pulse outside the window loses the press: ±100
reads 132 frames, as the three references do, and ±150 reads 185. Every one of them is signed by the remote's HITAG2 key (one
of ProtoPirate's), so each frame's 32-bit hop shows it is not a misread. Most frames that stay unread begin with pulses
under 100 µs, the receiver settling. The IMPORTS recordings give the same frames under both windows; in 19 of the
`more/` recordings KAT reads more copies of them (1418 → 1446 in the largest).

**A frame whose beginning was damaged is read from its end.** What a receiver spoils while it settles is the beginning
of a transmission, and the first 16 bits are the same in every frame (`00 01`), so nothing is lost with them. At the
pause behind such a frame KAT takes the 88 bits from the UID to the XOR byte, when the XOR is right and the last 4 of the
16 came through. That reads 46 more of the 300 presses (185 → 231), each with a counter value that was missing between
its neighbours. No other recording in the library gives a frame it does not have.

## Frame Layout (104 wire bits = 13 bytes, MSB first)

| Byte(s) | Content |
|---------|---------|
| 0-1 | `00 01` (sync / family) |
| 2-5 | UID (32 bits) |
| 6 | button (4) ‖ control[9:6] |
| 7 | control[5:0] ‖ hop[31:30] |
| 8-10 | hop[29:6] |
| 11 | hop[5:0] ‖ tail (2 bits, usually `10`) |
| 12 | XOR = `0x01 ^ byte0 ^ … ^ byte11` |

ProtoPirate reports 102 "logical" bits (the frame without the 2 tail bits); KAT reports the 104 wire bits.

**Buttons:** `0x1` Close, `0x2` Trunk, `0x4` Lock, `0x8` Unlock (KAT shows the raw Fiat code), and `0x0` for a release.

### Release

Many of the remotes end a press with one more frame: the same UID and counter, button `0x0` and a hop of its own. It
comes when the button is let go: in `IMPORTS/vag/more/audi_v1_touareglock_long.sub`, where Lock is held each time, 6
seconds after the press began. The references accept the four buttons only and drop it, as KAT did up to 1.61.

KAT lists it as "Release". There are 1,014 in 28 recordings, all but 4 with the counter of a press read in the same
file: the Audi and VW Touareg keys, the 2022 Panda, the Giulietta, two Fiats of 2024, a Ford Ka and an Opel Vectra. The
remote of the 300 presses, the Porsche Cayenne's and the Nissan Qashqai's send none. A release is there to be seen. It is
no command: KAT does not send it, writes no Flipper key file of it (no firmware would load one), and *Recover key
(HiTag2)* does not pair it with a press.

**Authenticator:** `hop = HITAG2(key, uid, IV)` with register `uid ‖ key[4] key[5]`, injected key bits
`key[0..4]` and `IV = epoch(18) ‖ control(10) ‖ button(4)` (`fiat_v1_bcm_generate_authenticator`; the
embedded keys use epoch 0). See `hitag2.rs` for the shared cipher core.

### KAT `DecodedSignal` packing

| Field | Value |
|-------|-------|
| `serial` | UID |
| `button` | Fiat button code (1/2/4/8; 0 = release) |
| `counter` | control (10 bits) |
| `crc_valid` | XOR verified (always true on emission) |
| `data` | wire bits 0-63 = bytes 0-7 (top 16 bits are `0001`) |
| `extra` | wire bits 64-103 = bytes 8-12, right-aligned, plus the TE variant at bit 40 (0 = A, 1 = B) |
| `data_count_bit` | 104 |
| `encoder_capable` | true for a press (fresh frames with a key, replay without), false for a release |

## The key's transponder (PCF7946 page map)

The physical key is a PCF7946 — a HITAG2 transponder (the 125 kHz immobiliser chip) and the RF remote
in one package. Its EEPROM is eight 4-byte pages (P0–P7), and a locksmith "precodes" a virgin key by
writing the remote pages by hand, with values a programmer (TrueCode and the like) supplies for the car,
before the key is learned to the car over OBD. Those pages are where the fields KAT reads off the air live:

| Page | Name | KAT field |
|------|------|-----------|
| P0 | IDE | the 32-bit **UID** (frame bytes 2–5); factory-set, never rewritten |
| P1–P3 | config / immobiliser key | the 125 kHz HITAG2 immobiliser secret and its config — not used by the RF remote |
| P4–P5 | RSK LOW / RSK HIGH | the 48-bit **HITAG2 key** that signs the rolling `hop` — the key KAT recovers with **Recover key (HiTag2)** and keeps in `hitag2_keys.txt` |
| P6 | RCF | remote config, a fixed constant tied to the key's board (it differs by the RF chip's package) |
| P7 | SYNC | the rolling **counter** (KAT's `control`) |

So a key's RF identity is three of its pages: the UID it was born with (P0), the secret key its locksmith
wrote (P4–P5) and the counter it keeps (P7). Recovering the HITAG2 key from two captures
([HiTag2 key recovery](hitag2_hell.md)) recovers exactly what P4–P5 hold, which is why a recovered key then
lets KAT emit fresh frames rather than replay.

**Marelli vs Delphi.** Fiat/PSA sold these keys behind two BSI suppliers, Magneti Marelli and Delphi, and a
blank key is switched between the two systems by a button sequence — but both use the same PCF7946/HITAG2
transponder and send the **same frame on the air**. There is no separate "Marelli" RF format: KAT decodes a
key of either system as Fiat V1, and registers [MARELLI](fiat_marelli.md) only so that Flipper-ARF's saved key
files still load and transmit. The difference is in how the BSI is coded, not in the radio.

**Not only Fiat's.** The platform turns up across the VW group too: a tester's 2008 Porsche Cayenne (957) key
(`vag/more/2008_porsche_cayenne_*`) sends Fiat V1 frames, and its remote is signed with the **default all-ones
HITAG2 key** (`FF FF FF FF FF FF`), so KAT reads it, verifies the hop and rolls it forward with no key search at
all — the remote's only barrier is its rolling counter. (That is the UHF remote key; the ID46 immobiliser secret
is a separate per-car key and is not carried in the button frame.)

## The epoch, and the counter wrap

The authenticator's IV is `epoch(18) ‖ control(10) ‖ button(4)`. Only the 10-bit `control` rides on the air
(KAT's **counter**); the 18-bit **epoch** is the high part of the transponder's `SYNC` page, which steps by one
every time `control` wraps `1023 → 0`. So the full press counter is `epoch · 1024 + control`, and a remote in
everyday use sits at some epoch the radio never reveals.

Key recovery only ever sees `control`, so it recovers the **epoch-0-equivalent** key: in the cipher,
`authenticator(key, epoch)` is unchanged if you XOR `epoch ^ d` into the epoch *and* `d << 14` into the key's
top bytes (bytes 0–2 in the cipher's order), so the key KAT finds is `real ^ (epoch << 14)` — identical to the
real key except in those top bytes. That is why, when the counter crosses a wrap, a tester sees the recovered
key "change" in bytes 3–5 (standard order) while the UID and the lower bytes stay put: it is the same physical
key, re-expressed for the new epoch.

**KAT keeps the key stable across a wrap.** When a saved key stops verifying because `control` has wrapped since
it was stored, KAT retries it at the 18 epochs one wrap can reach — `epoch ^ (2^(t+1) − 1)` for `t = 0..18`,
because `E ^ (E+1)` is always a run of trailing ones for the unknown real epoch `E` — and adopts the one that
fits (`resolve_saved_key`). The **key stays the same and only its Epoch moves**, instead of a fresh search
returning a different equivalent key. This runs only after the plain lookup fails, so the common path is
untouched. Two or more wraps with no decode in between (a remote KAT recovered long ago and only sees again
after a very long gap) are past that single step, so they no longer fit the passive retry. KAT then runs a full
epoch sweep of the saved key (`0..2^18`, ~0.2 s, `saved_key_any_epoch`) **by itself**, as soon as such a capture
arrives (`refit_fiat_v1_epochs`, each tick, over captures newer than a watermark; a remote with no saved key
costs nothing and is not swept again): if the key fits at any epoch, KAT re-saves it at that Epoch with no brute
force and no second press, and the capture resolves on its own — no **Recover key (HiTag2)** needed. (That menu
entry runs the identical sweep as its own first step, so it still works, but by the time you reach it the sweep
is usually already done.) Only a genuinely unknown key falls through to the Hitag2Hell search.

**Transmitting across the wrap itself.** The one frame KAT cannot sign is the first code *after* a wrap built
from a capture taken *before* it: the car is now at `epoch + 1`, but the real epoch is not on the air, so KAT
has no way to know the new value from the old capture alone (the equivalent-key algebra needs it). Capture one
frame after the wrap and KAT re-syncs by the rule above; until then a code sent across the boundary may be
rejected. In normal use the counter wraps only once every 1024 presses, and KAT re-syncs on the next decode.

## RF

- **Encoding:** Manchester (bit 1 = HIGH then LOW)
- **RF modulation:** AM/FM — ProtoPirate flags AM, Flipper-ARF and doctor-firmware AM | FM (the union; every
  capture so far is OOK, and KAT transmits AM650)
- **Encryption:** HITAG2 (32-bit authenticator, 48-bit key)
- **Frequencies:** 315 MHz, 433.92 MHz (ProtoPirate flags 315 | 433)

## Decoder Steps

1. **Reset** — wait for any pulse that is short or long for either variant; clear both windows, enter Data.
2. **Data** — for each variant independently: a short pulse appends one cell (= the pulse level), a long
   pulse two cells, to a sliding 208-cell window; any other pulse clears that variant's window (a LOW
   ≥ 800 µs first appends one LOW cell). If no variant matched, return to Reset.
3. **Window read** — every time a window holds 208 cells it is read as 104 cell pairs; each pair must be
   a transition (`first != second`), bit = `first`. If that is not a valid frame, the inverted read is tried.
   KAT: at a pause (LOW ≥ 800 µs) behind a window that is not full, its last 92 cell pairs are read as the end
   of a frame, the first 4 of them being `0001`.
4. **Validate** (`fiat_v1_frame_valid`) — bytes 0-1 = `00 01`, XOR byte, button ∈ {1, 2, 4, 8} (in KAT also 0, a
   release), UID not `00000000`/`FFFFFFFF`. A frame identical to the previous one is suppressed until `reset()` (KAT's
   registry resets every decoder after a hit, so each repeat is reported).

**Adaptive path** (doctor-firmware `hitag2.c`, `adaptive_feed`). A type-B frame comes behind the gap of
the copy before it (1230 µs) and its 850 µs lead, and that is a header [Renault V1](renault_v1.md)'s
reader takes (LOW 1150–2200 µs, HIGH 800–1150 µs). The reader follows the remote's own half-bit length,
so it reads frames with pulses that are no cell: a long pulse of 251 µs is outside 200 ± 50. The frame
is Fiat V1's, type B, when the header's HIGH is at most 949 µs, the header is not Renault's narrow one
(LOW of 1400 µs or more with a HIGH of 920 µs or more) and the frame passes the validation of step 4;
otherwise it is Renault V1's. It is reported at the middle of its last bit, as in the C, which leaves
the gap after it to be the next copy's header. Cells that took every pulse of the frame so far get one
more pulse to report it themselves, so a frame the cells read is reported as before.

Three things of doctor-firmware's merged decoder are not taken:
- its cells start only behind a lead of 2033 or 850 µs ± 100; KAT's start anywhere (ProtoPirate's rule,
  which reads a frame whose lead was cut);
- its wide-header path drops every frame whose UID has the hex digit 3 in the second-lowest place
  (`((key >> 32) & 0xF0) != 0x30`, no reason given); KAT reports those;
- behind the narrow Renault header it reports Renault V1 one pulse before its cells complete; in KAT
  the cells still go first.

## Encoder

**Key resolution** (`resolve_key`, run by `encode()`): (a) ProtoPirate: each of the 9 embedded keys
(epoch 0), for the frame's button, then for buttons 1/2/4/8; then the key saved for the UID in
`hitag2_keys.txt` (ARF's `hitag2_key_db_find` lookup after its L1; e.g. one **Recover key (HiTag2)**
found), with its epoch, the frame's button or any of 1/2/4/8; (b) Flipper-ARF L2: its 95-entry flash
dictionary (ASCII/default keys, mutations of the known keys; its L3 SD file `assets/hitag2` repeats
L1+L2), epoch 0, the frame's button; (c) ARF L4: `(UID ^ mask) ‖ tail` for 12 masks × 20 tails, each of
ARF's 8 known keys with its last byte ±1..±16, and those 8 keys with epoch 1..7. The first match is
ProtoPirate's "KEY:OK"; ≈1000 authenticators, well under 1 ms in a release build. A random hop matches
by chance with probability ≈ 2^-20. (ARF runs L2-L4 only when the user starts its "Hitag2 BF" scene;
KAT runs them on every transmit.)

**With a key** (ProtoPirate's encoder + emulate plugin; ARF and doctor-firmware build the same frame), a
**fresh** frame is built:

- **Button:** KAT Lock → `0x4`, Unlock → `0x8`, Trunk → `0x2`; Panic (no Fiat V1 code) keeps the captured button. The signal menu's **Send button…** (`docs/add_manually.md`) lists the four native buttons instead and signs the chosen one straight (`encode_button`), so `0x1` **Close** — which no car command maps to — can also be sent.
- **Counter:** captured control + 1, masked to 10 bits (ProtoPirate's emulate plugin increments `Cnt` per
  press; ARF/doctor add the rolling multiplier, 1).
- **Hop:** `fiat_bcm_authenticator(uid, button, control, key, epoch)` with the resolved key and epoch; tail
  bits are kept from the capture.

**Without a key** ProtoPirate refuses; Flipper-ARF replays the captured 13-byte frame byte-for-byte
(`TX(replay)`, any button), and doctor-firmware does the same under its "Hitag2 replay only" setting. KAT
replays. ARF always uses variant-A timing for its upload; KAT keeps the captured variant, as
doctor-firmware does (identical for variant-A captures such as the Panda). KAT offers that only as
**Replay**: a remote whose key it does not know gets no TX Lock / Unlock / Trunk / Panic, which would send
the captured press whatever button they name, and `:lock` and the other commands refuse it. A key file's
capture, which has no recorded pulses, replays its encoder's rebuild of the captured frame.

**Waveform** (all paths): lead HIGH (2033 µs A / 850 µs B), 104 Manchester bits at the variant's short TE,
LOW gap (3252 µs A / 1230 µs B), adjacent levels merged — repeated 6 times (all three references).

**Hitag2Hell (ARF L5)** is the signal menu's **Recover key (HiTag2)**, ported from qDoctor's C
([HiTag2 key recovery](hitag2_hell.md)): a guess-and-determine attack (Verstegen et al., 2018) that
enumerates the internal states consistent with one 32-bit hop. One frame leaves about 2^16 equally
valid keys, so KAT pairs the capture with a **second press of the same remote** (same UID, another
hop) from the captures list; ARF scans the saved capture's folder for such siblings and, with one
capture only, accepts the first consistent key (wrong with probability ≈ 1 − 2^-16), which KAT does
not. The key is saved for the UID in `hitag2_keys.txt` in KAT's config folder, the file ARF and
doctor-firmware keep in `subghz/assets/` (same format and byte order, so it can be copied either way),
and the remote's captures then transmit fresh frames. The Panda capture contains a single frame, so
its key cannot be recovered.

### The `Hitag2 Key` line of a key file

When an embedded key or the remote's saved key reproduces the frame's hop, KAT writes it into the key file
as `Hitag2 Key` and `Hitag2 Epoch`. The firmwares do not agree on the order of the six bytes:

| Firmware | `Hitag2 Key` in a Fiat V1 file | The same key |
|---|---|---|
| doctor-firmware (also its typed-in key) | the standard HITAG2 order | `4B 41 54 31 2E 38` |
| ProtoPirate, Flipper-ARF | as the Fiat cipher takes the bytes: the standard order with its first two bytes at the end | `54 31 2E 38 4B 41` |
| **KAT** | as doctor-firmware | `4B 41 54 31 2E 38` |

Each side refuses the other's line. With one frame signed by that key, doctor-firmware's compiled C shows
`KEY:OK` for the first line and `KEY:??` for the second, ProtoPirate's the reverse, and Flipper-ARF shows the
key only for the second. So no line serves all three. Up to 1.16 KAT wrote the second, and doctor-firmware
did not take a recovered key from a KAT file; KAT now writes doctor-firmware's, and ProtoPirate and
Flipper-ARF do not take it. (For the nine embedded keys this changes nothing in what they send: each
finds those in its own list.)

**Loading.** KAT reads the line in either order. The key that reproduces the frame's hop, with the line's
epoch, for the frame's button or any of 1/2/4/8, becomes the remote's saved key: for this run, and in
`hitag2_keys.txt`, as doctor-firmware saves a file's key in its own database. A key that does not fit is
ignored. So a file from any of the three firmwares, and a file an older KAT wrote, brings its key along.

**`hitag2_keys.txt` has the other order.** In that file a Fiat V1 key is stored as the cipher takes it, in
doctor-firmware's own database as in KAT's (the file can be copied either way). A key read out of it by
hand is therefore not what doctor-firmware's prompt wants: move its last two bytes to the front.

**In the app.** The detail panel of a capture whose key KAT has (an embedded key, the remote's saved key, or one
the ARF dictionary or heuristics find) shows it in a **HiTag2** row: first in the standard order, which
doctor-firmware's prompt and KAT's `Hitag2 Key` line take, then as **Fiat order**, the order of `hitag2_keys.txt`
and of ProtoPirate's and Flipper-ARF's `Hitag2 Key` line, and with its epoch when that is not 0. The overlay that
opens when **Recover key (HiTag2)** finds a key shows both orders too
([HiTag2 key recovery](hitag2_hell.md#the-key-file)).

**Not ported:** a prompt for a typed-in key. A key can be added to `hitag2_keys.txt` by hand, in either
order.

## Validation

- `IMPORTS/fiat/fiat_panda.sub` decodes (variant A, UID `EFB82D66`, button `0x2` Trunk, control `0x08D`,
  hop `299BD53E`, 7 repeats, all the same frame). Its hop is signed by none of ProtoPirate's keys
  (`KEY:??`) nor any ARF L2/L4 candidate, and it is not a Renault serial-derived-key frame either (the
  Renault V1 seed search reports not found). ProtoPirate cannot transmit it; KAT, like ARF, replays it.
- `IMPORTS/opel/2008_opel_vectra.sub` (type B, UID `468F5D25`, six presses, control `0x053` to `0x059`):
  all six are Fiat V1, as in doctor-firmware's merged decoder. Up to 1.12.0 the press with control
  `0x057` was listed as Renault V1: each of its copies has one pulse of 251–253 µs, which no cell
  takes, and only Renault V1's reader read it (ProtoPirate's C names that press Renault V1 alone).
- On 262 real RAW files (IMPORTS as of 1.13.0, the Flipper unit-test folders, rtl_433's recordings) KAT and
  doctor-firmware's merged decoder name the same presses Fiat V1: the Panda's one and the Opel's six.
- `IMPORTS/vag/test_55_unlock_and_55_lock_suran.sub` (a VW Suran) was decoded twice as Fiat V1 by the
  old, checksum-less decoder; both were false matches and it no longer decodes as Fiat V1.
- `IMPORTS/fiat/2010_fiat_bravo_s_croce_433_88_am650.sub` is not Fiat V1: its ~175-200 µs / ~350-390 µs
  Manchester with 6.1 ms gaps fits neither variant. It decodes as 11 [Fiat V0](fiat_v0.md) frames.
- The decoder was compared pulse-for-pulse with ProtoPirate's `fiat_v1.c` compiled on the host (same
  decodes at the same pulse on every IMPORTS capture, both polarities).
- C oracles built from the unmodified reference files: key resolution equals ARF's cascade (L1-L4) on
  382 frames (signed with every L1/L2 key, sampled L4 keys incl. epochs 1-7, random hops, the Panda)
  except, as intended, frames signed with ProtoPirate's 9th key (absent from ARF). The encoder equals
  ProtoPirate on 60 keyed frames (both variants, all buttons), ARF on 263 frames whose key only ARF's
  cascade finds, ARF's replay on 35 variant-A frames and doctor-firmware's replay on 61 frames (both
  variants), pulse for pulse.
- The three recordings of 100 presses each (`IMPORTS/fiat/more/fiatv1_100_*.sub`) give 69, 79 and 83 presses, their
  counters going up by one or more from each to the next; of the long presses of the Touareg key 17 presses and 17
  releases.
- Unit tests cover frames cut off at each of their first 30 bits, for both variants and either last bit, with every
  single bit wrong, a release (listed, not sent, no key file), the C upload for both variants, synthetic and inverted frames, duplicate suppression,
  the gate (XOR, sync, button, UID), ARF cascade keys (dictionary, three heuristics, epoch), the key-less
  replay, the encode → decode round trip, and the two captures above.
