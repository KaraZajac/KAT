---
layout: default
---

# JLR V2 Protocol

**Rust module:** `kat-core/src/protocols/jlr_v2.rs` (KAT's own decoder)
**Reference:** KAT's own reading, worked out from Flipper recordings of two keys: a user's **2023 Land Rover
Defender (L663)** key, an ID49 (HITAG Pro) smart key — four recordings, 250 presses of Lock, Unlock and Trunk — and
a **2021 Range Rover Velar** ultra-wideband smart key (HITAG Pro, its transponder locked) from KAT's specialist
[Tomasz Drewczynski](team.md) — five recordings, 20 presses each of Lock, Unlock, Trunk, Panic and Lights. A
doctor-firmware fork has a first decoder of the Defender's frame, `lib/subghz/protocols/ford_v1_jlr_v2.c`
([whatthefxck/doctor-firmware `526a33be`](https://github.com/whatthefxck/doctor-firmware/blob/526a33be575beef7ca473cb7c06da0a9394f0c69/lib/subghz/protocols/ford_v1_jlr_v2.c),
"jlr v2 test", 2026-12-13); KAT takes its name. How the two readings differ is [below](#the-doctor-firmware-forks-reading).

> **Research report:** [Land Rover Defender (2023): an unauthenticated rolling code](reports/jlr-defender.pdf) — the
> Defender finding, written up as a PDF, with the rest of KAT's [research reports](reports.md). On the working
> assumption [below](#two-forms-open-and-locked-keys), the key it describes was an *open* key: a locked key sends the
> encrypted form, whose code cannot be worked out.

## Overview

The key sends an **18-byte frame** in the air format of the [Ford V1](ford_v1.md) family, which the older Jaguar
Land Rover keyless fobs also use ([Ford V1 (JLR)](ford_v1_jlr.md)). The older fobs encipher the button, counter
and ID with AES-128 under the car's key. This frame comes in two forms, told apart by its type byte:

- **Type `27`, the cleartext form** (the Defender key). The button and counter are **in the clear, masked with the
  fob's own ID**, and the ID is in the same frame, next to them. So **nothing in the frame is secret**: from one
  recorded press, every other press of the key can be worked out, any button and any counter. KAT reads these
  frames in full and can also **build the next code** — it rebuilds the press at the counter the car has not seen
  yet, re-masks it with the ID and refreshes the CRC (`--emit-next`, or "Send next code" in the app).
- **Type `24`, the encrypted form** (the Velar key). The same envelope carries an **encrypted 8-byte payload**, as
  the older fobs' frame does; only the ID folded to 16 bits travels in the clear. KAT reads its header and lists it
  as **JLR V2 (encrypted)**, decode-only: it can read no button, counter or ID from it and builds no code.

A CRC-16 closes both. Whether a car acts on a built cleartext frame on its own, or checks the key in another way
before it opens (the Defender is one of the cars Jaguar Land Rover fits with ultra-wideband keyless entry), is not
known: that needs a test on a car, not a KAT one. See [Transmitting](#transmitting) below.

## Two forms: open and locked keys

Which form a key sends seems to follow the state of its transponder. Tomasz's experience as a key specialist is that
**an open key** — its transponder unlocked, as an aftermarket key, or one programmed without locking it, can be —
**sends no encryption, and a locked key does**. The two keys recorded fit that. The Velar key's programmer reads it
as locked, and it sends type `24`. The Defender key that sent type `27` was not checked, and may have been an
aftermarket key; it is no longer available to check.

KAT works on that assumption: **type `27` is an open key, type `24` a locked one.** With one key of each recorded,
it is a working assumption, not a finding. The two keys also used different sync bytes (`D3 74 54` and `D3 2C F4`).
Whether those go with the model or with the key's state is not known, so KAT accepts each only with the type it
came with.

## Timing

| Parameter | Value | Notes |
|-----------|-------|-------|
| Modulation | 2-FSK, ±14.28 kHz | KAT's F4 preset; both keys' recordings were made with it |
| Frequency | 433.92 MHz | 315 MHz assumed for North America (the doctor-firmware fork flags both) |
| Line code | Manchester | half-bit ≈ 63.4 µs (7.9 kbit/s); HIGH then LOW is 1 |
| Wake-up preamble | ≈ 97 ms of `1010…` | then ≈ 2.04 ms of one level, then a short `1010…` preamble |
| Short preamble | ≈ 12 bits of `1010…` | on repeats and releases |

## A press on air

A press sends its frame twice, each time behind the wake-up preamble: the first send (flags `40`), then about
90 ms later the second (flags `48`). While the button is held, a repeat pair follows (flags `41` and `49`)
behind short preambles. When it is let go, a release pair follows (button 0, the counter's bit 0 set). A short
press is 4 frames, a held one 6 or more. In its recordings the locked Velar key sends no release pair — each press
is its two sends — and once, on the first send of a held press, its flags read `80` instead of `40`; what that
marks is not known.

In a Flipper recording **the second send of every pair arrives polarity-inverted**: every bit flipped, the 2 ms
level LOW instead of HIGH. The likeliest reason is that it goes out on a second channel, which the Flipper's
receiver hears on its image frequency (the F4 preset's 152 kHz IF puts the image about 305 kHz below the tuned
frequency). That is not proven. Either way, KAT reads both polarities.

## Frame (18 bytes, most significant bit first)

| Bytes | Cleartext form (type `27`, an open key) | Encrypted form (type `24`, a locked key) |
|-------|------|------|
| 0–2 | `D3 74 54`: sync | `D3 2C F4`: sync |
| 3 | `0E`: length, 14 bytes follow | the same |
| 4 | `27`: type (the older JLR frame has `26` here) | `24`: type |
| 5 | flags: `40`, plus `08` on the second send, plus `01` on a repeat | the same (and once `80`, see above) |
| 6–7 | the ID folded: ID bytes 0–1 XOR ID bytes 2–3 (as in the older frame) | the same |
| 8 | button XOR ID byte 0: `01` Lock, `02` Unlock, `04` Trunk, `00` release | encrypted payload, bytes 8–15 |
| 9 | `04` XOR ID byte 1 on the key recorded (a constant, or the top of the counter) | (encrypted) |
| 10–11 | 16-bit counter XOR ID bytes 2–3: up 2 a press; bit 0 set on the release frames | (encrypted) |
| 12–15 | the key's ID, the same as its ID49 transponder's ID | (encrypted) |
| 16–17 | CRC-16/XMODEM (polynomial `0x1021`, start 0) over bytes 4–15 | the same |

For example, a key with the (made-up) ID `8A31C6E5`, pressing Lock at its 12 488th press (counter field
`6190`), sends `D3 74 54 0E 27 40 4C D4 8B 35 A7 75 8A 31 C6 E5 D2 E3`, then
`D3 74 54 0E 27 48 4C D4 8B 35 A7 75 8A 31 C6 E5 70 6D` (the second send: flags `48`, a new CRC).

**How sure — the cleartext form.** All 1076 frames in the Defender recordings pass the CRC, and each is rebuilt
exactly from the ID, the button, the counter and the flags. The mask on bytes 10–11 is certain: every bit of the
counter that the carries uncover is masked with the ID's bit. That bytes 8 and 9 are masked with the ID too is the
reading that fits, but one key cannot show it: this key's ID starts with `80`, so `button XOR 80` and "`80` OR
button" are the same here. A second key would settle it.

**How sure — the encrypted form.** All 202 frames in the Velar recordings pass the same CRC, and their folded ID
matches the key ID that a key programmer reads from the fob. Their payload behaves as real encryption, not masking:
its 100 presses span all 64 bits of the payload (the Defender's span 12, and 51 of its bits never change), and one
press changes 32 of the 64 bits on average, as random data would (the Defender's: 3). Both sends of a press carry
the same payload. It is not the older fobs' cipher (an AES-128 Feistel, see [Ford V1 (JLR)](ford_v1_jlr.md)) under
any of the weak car keys of the 2015–2018 modules, so it is that cipher under a full-strength key, or a new one.

## Compared with the older JLR frame

| | Ford V1 (JLR), 2015–2018 keyless fobs | JLR V2, cleartext (2023 Defender) | JLR V2 (encrypted) (2021 Velar) |
|---|---|---|---|
| Frame | 17 bytes | 18 bytes | 18 bytes |
| Sync and length | `D3 95`, `0E` | `D3 74 54`, `0E` | `D3 2C F4`, `0E` |
| Type | `26` | `27` | `24` |
| Flags | `00`, `08` second send | `40`, `48` second send, `+01` repeat | as the Defender's |
| Folded ID | bytes 5–6 | bytes 6–7 | bytes 6–7 |
| Payload, 8 bytes | button, counter, ID enciphered (AES-128 Feistel, the car's key) | button, counter XOR the ID, then the ID | encrypted (the cipher is not known) |
| CRC-16 | `0x1021`, start 0, from the type byte | the same | the same |

## What KAT shows

| Field | Cleartext form (JLR V2) | Encrypted form (JLR V2 (encrypted)) |
|-------|------|------|
| Serial | the ID, bytes 12–15 | the folded ID, bytes 6–7 (16 bits; the full ID is encrypted) |
| Button | byte 8 XOR the ID's first byte; 0 shows as "Release" | — (encrypted) |
| Counter | bytes 10–11 XOR the ID's last two bytes, halved (presses) | — (encrypted) |
| CRC | checked; a frame is only reported when it holds | the same |
| Data | bytes 8–15: the press (button, counter, ID) | bytes 8–15: the encrypted payload |
| Extra | bytes 4–7 and the CRC: type, flags, folded ID | the same |

The two sends of a press and its repeats differ only in `extra`, so the app lists them as one capture; a cleartext
key's release is a capture of its own. A frame is reported only with one of the two 40-bit headers and its CRC, so
the decoder reads no other protocol's frames and no noise.

## Transmitting

Only the cleartext form is transmitted. A frame of the encrypted form is decode-only: KAT can read no press from it,
so it builds no code from it.

For the cleartext form, KAT's encoder rebuilds the press at **counter + 1** from the captured fields, re-masks the
button and counter with the ID, and refreshes the CRC. It preserves the type byte and the aux byte (byte 9) from the capture, so a fob
that puts other values there still round-trips. It sends the press as the fob does, flags `40` then `48`, each
behind the preamble. `--emit-next` writes it as a transmittable `.sub` (`--button lock|unlock|trunk` to send an
action other than the captured one); "Send next code" and the Lock/Unlock/Trunk commands do the same in the app.
A release frame is read-only — resending "button let go" with a fresh counter does nothing.

The encoder is checked three ways: every one of the 1076 captured frames is rebuilt **byte-for-byte**; each
re-encoded press **decodes back** at counter + 1; and the independent doctor-firmware fork's decoder **reads KAT's
emitted frames** (right UID, button and CRC).

Because nothing in the frame is secret, a built code is a frame the car has not seen — not a replay of a spent one.
Whether a given car opens on it alone is unproven and is a question for a test on a car. Transmitting is real RF and
only where it is lawful; KAT builds the `.sub` but never keys a radio by itself.

## The doctor-firmware fork's reading

The fork's `ford_v1_jlr_v2.c` reads the same header, CRC, button and ID, and its decodes of the recordings all pass
their CRC. Run over the 250 presses, it differs from KAT in two places:

- **Counter.** It shows bytes 9–11 as recorded, still masked, and a "lin" value that undoes three of the mask's
  bits. "lin" runs backwards by 63 seven times in the 250 presses and jumps ahead by 193 twice, each time the
  count carries into a masked bit. KAT's counter, unmasked with the ID, goes up by one at every press.
- **Frames read.** It starts only after a preamble of 50 or more long pulses, so it reads the two wake-up sends of
  a press and none of the repeats or releases. KAT reads every frame.

It is decode-only; KAT also encodes the cleartext form. It does not read the encrypted form.

## Open questions

- **Does the car act on a cleartext frame alone?** Nothing in the frame proves that the key sent it.
- **Open and locked keys.** That type `27` comes from an open key and `24` from a locked one rests on one key of
  each. A recording of a locked Defender key, or of an open Velar key, would test it, and show whether the sync
  bytes go with the model or with the key's state.
- **The encrypted payload.** Is it the older fobs' AES-128 Feistel under a full-strength key, or a new cipher? A
  dump of the car's keyless or receiver module would tell.
- **Flags `80`**, seen once on the Velar key, on the first send of a held press.
- **A second cleartext key** would settle bytes 8 and 9 (the mask, or fixed bytes).
- **The recordings themselves.** The 220-press recording and the three 10-press ones carry the same ID, but their
  counters overlap (the same counter values were used with other buttons), and their bit clocks differ by 0.4 %
  while each is steady to a hundredth of that within its own recording. That looks like two keys sharing one ID and
  one counter, or one key whose counter went back between the sessions.
- **North America.** A 315 MHz key with the same frame is assumed, not seen.
