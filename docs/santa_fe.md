---
layout: default
---

# SantaFe 13-16 Protocol

**Rust module:** `kat-core/src/protocols/santa_fe.rs`
**Reference:** FoxFW `lib/subghz/protocols/santa_fe.c` (`SANTA_FE_PROTOCOL_NAME = "SantaFe 13-16"`) and its SD-card
encoder plugin `applications/main/subghz/protocols_ext/enc_santa_fe.c` (with the `pp_auto_common.c` helpers the
firmware hands it).

## Overview

An 80-bit frame with a CRC-8, for the 2013-2016 Hyundai Santa Fe fob. The reference flags it
`SubGhzProtocolTypeStatic`, `433 | AM`; KAT declares AM/FM with FM476 first (see [RF](#rf)). KAT decodes it and
transmits it as FoxFW's encoder does. No remote that sends this frame is known (see [The remote](#the-remote)).

**Provenance.** The format comes from Flipper-ARF's `lib/subghz/protocols/auto_rke_protocols.c` ("Additional automotive
RKE protocols — ported from Pandora DXL 5000 firmware": its SantaFe 13-16, ID 0x1A, the Hyundai Santa Fe / Solaris TRW fob), a reverse-engineering file ARF never registers, like its
other Pandora-derived decoders (Audi, Hyundai, Mazda Infinity, which KAT keeps unregistered). A KAT fork (limbo111111/KAT,
written by Google's Jules bot in May 2026) ported it to Rust, "aligned with Flipper-ARF reference: `auto_rke_protocols.c`".
FoxFW's C, whose header says "ported from KAT `src/protocols/santa_fe.rs`", comes from that fork, and KAT's module is
ported from FoxFW's C. KAT registers it because FoxFW does (owner's decision, 2026-11-07). No capture of the remote exists
in any reference or in KAT's corpus.

## The remote

The 2013-2016 Hyundai Santa Fe (platform DM) has two kinds of remote. The FCC filings of both say 2-FSK, and
neither sends this frame:

| Remote | FCC ID, part number | Filed | What it sends |
|--------|---------------------|-------|---------------|
| Flip key (Hyundai Mobis) | `TQ8-RKE-3F04` (315 MHz, 95430-4Z100); `TQ8-RKE-4F31` (433.92 MHz, 95430-2W110, 2015-2019); in Europe RKE-4F08 (95430-2W400, sold as 433 MHz FSK) | FSK (both test reports) | 1 kbps Manchester: a 260-bit header, then two 52-bit frames (8-bit user code, 24-bit ID, 4-bit function, 12-bit rolling code, 4-bit parity), 380 ms per press (`TQ8-RKE-3F04` manual; `-4F31`: 0.38 s). That is the layout and rate of the [Kia V2](kia_v2.md) frame (32-bit serial, 4-bit button, 12-bit counter, CRC-4); no recording of this car's flip key confirms it |
| Smart key (Continental Korea) | `SY5DMFNA04` (315 MHz); `SY5DMFNA433`, `SY5MDFNA433` (433.92 MHz) | FSK (all three; `SY5DMFNA433`: `141K0F1D`) | one unbroken block of about 0.46 s per press; KAT reads none yet (the [2018 Santa Fe](unidentified_captures.md#2018-hyundai-santa-fe) recordings) |

SantaFe 13-16 is three copies of about 67 ms: a 375 µs pulse, 12 ms with the carrier off, 80 bits in 40 ms, then
15 ms off. None of the catalogue entries or filings checked names a TRW remote for the car. Flipper-ARF states "All
use OOK AM modulation" for its five Pandora-derived protocols together, with no source for it.

## Timing

| Parameter | Value | Notes |
|-----------|-------|-------|
| Short | 125 µs | te_delta 100 µs |
| Long | 375 µs | |
| Sync | HIGH 375 + LOW 12000 µs (±1800) | |
| Bit `1` | HIGH 375 µs | the LOW after it (125 or 375 µs) carries nothing |
| Bit `0` | HIGH 125 µs | |

The frame is reported on the LOW of the 80th pair when the CRC holds (bits past 80 are ignored).

## Frame Layout (10 bytes, MSB first)

| Bytes | Field |
|-------|-------|
| 0..3 | rolling (32 bits) |
| 4..6 | **serial** (24 bits) |
| 7 | **counter** (8 bits) |
| 8 | **button** |
| 9 | CRC-8 (poly 0x31, init 0xFF) over bytes 0..8 |

`DecodedSignal.data` = bytes 0..7 (the C's `generic.data`), `extra` = `button << 8 | crc`, `data_count_bit` = 80.

## Key file

`Protocol: SantaFe 13-16`, `Bit: 80`, `Key` (bytes 0..7), then `Serial`, `Btn`, `Cnt` and `Rolling` (decimal). KAT loads
a file as FoxFW's encoder (`subghz_protocol_encoder_santa_fe_deserialize`) reads it, into the frame that encoder sends:

| Field | From |
|-------|------|
| rolling | `Rolling`, else Key bits 63..32 |
| serial | `Serial` (its low 24 bits), else Key bits 31..8 |
| counter | `Cnt` (its low 8 bits), else Key bits 7..0 |
| button | `Btn` (its low 8 bits), else 0 (the encoder's zeroed `generic.btn`) |
| CRC | recomputed |

Any 8-byte Key at exactly 80 bits loads. FoxFW's decoder `deserialize` takes serial and counter from the Key and reads
no button; on every file FoxFW writes the two agree. The C finds `Rolling` only after the `Key` line, where FoxFW
writes it; KAT reads it anywhere in the file.

## Transmit

`subghz_protocol_encoder_santa_fe_deserialize` + `sf_build_upload`: the frame with the button asked for and a fresh
CRC, **3 copies** (`ppa_encoder_read_repeat`'s default) of:

| Part | Pulses |
|------|--------|
| Sync | HIGH 375, LOW 12000 µs |
| Data | 80 bits MSB first: `1` = HIGH 375 + LOW 125, `0` = HIGH 125 + LOW 375 |
| End | LOW 15000 µs (a pulse of its own after the last bit's LOW, as the C yields it) |

The C sends the file's `Btn` and keeps the rolling word, serial and counter: nothing advances, so a transmission
leaves the capture as it is. KAT's **TX Lock / Unlock / Trunk / Panic send buttons 0x01 / 0x02 / 0x04 / 0x08**, the
codes Flipper-ARF's `auto_rke_protocols.c` names (`SFE_BTN_LOCK`, `_UNLOCK`, `_TRUNK`, `_PANIC`); "Send next code"
sends the capture's own button. A `Repeat` line in a key file is not applied (FoxFW deletes it before saving a file).

## RF

- **Encoding:** PWM (pulse width)
- **RF modulation:** AM/FM, FM476 first (FM476 + AM650). FoxFW flags it AM, but every remote of the car it names
  is 2-FSK ([The remote](#the-remote)). So an FSK recording reaches the decoder, a frame without a preset of its
  own (a key file without a `Preset` line) goes out FM476, and a capture with its own OOK preset keeps it. Before
  KAT 1.37.4 it was AM650 only.
- **Encryption:** CRC-8 only; the rolling word is not decrypted

## Validation

- No capture exists in the corpus.
- Transmit: KAT against FoxFW's encoder on the host oracle (`subghz_oracle_foxfwenc encode`) for 110 made-up key files
  (FoxFW's layout with buttons 1, 2, 4, 8 and 0..255; `Serial`, `Cnt`, `Rolling` and `Btn` lines that differ from
  the Key or exceed their field; files without `Btn` or without any line; 5 with 79, 81, 64 or 0 bits or a short
  Key): the 105 the C transmits are equal pulse for pulse, and both refuse the other 5. Sent as the app sends it
  (twice, 20 ms apart, equal levels merged), every one of the 105 decodes in KAT's registry and in FoxFW's decoder
  to the frame the C's own transmission decodes to.
- The unit tests keep the oracle's transmission of FoxFW's key file of a decode and check the button mapping, the
  key-file rules and the registry round trip.
- Synthetic frames (made-up values) decode identically in the FoxFW C decoder (host oracle) and in KAT, including the
  rolling word, serial, counter and button. A wrong CRC, 79 bits and a 9 ms sync are rejected by both.
- No change to any file of IMPORTS or the Flipper unit-test corpus.
