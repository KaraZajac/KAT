---
layout: default
---

# Hyundai/Kia RIO Protocol

**Rust module:** `kat-core/src/protocols/hyundai_kia_rio.rs`
**Reference:** FoxFW `lib/subghz/protocols/hyundai_kia_rio.c` (`HYUNDAI_KIA_RIO_PROTOCOL_NAME = "Hyundai/Kia RIO"`) and
its SD-card encoder plugin `applications/main/subghz/protocols_ext/enc_hyundai_kia_rio.c` (with the `pp_auto_common.c`
helpers the firmware hands it).

## Overview

A 64-bit fixed-code frame with a 16-bit checksum. The reference flags it `SubGhzProtocolTypeStatic`, `433 | AM`.
KAT decodes it and transmits it as FoxFW's encoder does.

**Provenance.** The format comes from Flipper-ARF's `lib/subghz/protocols/auto_rke_protocols.c` ("Additional automotive
RKE protocols — ported from Pandora DXL 5000 firmware": its Hyundai/KiaRIO, ID 0x11, early Hyundai/Kia fobs: Accent, Rio, Elantra ~2001-2008), a reverse-engineering file ARF never registers, like its
other Pandora-derived decoders (Audi, Hyundai, Mazda Infinity, which KAT keeps unregistered). A KAT fork (limbo111111/KAT,
written by Google's Jules bot in May 2026) ported it to Rust, "aligned with Flipper-ARF reference: `auto_rke_protocols.c`".
FoxFW's C, whose header says "ported from KAT `src/protocols/hyundai_kia_rio.rs`", comes from that fork, and KAT's module is
ported from FoxFW's C. KAT registers it because FoxFW does (owner's decision, 2026-11-07). No capture of the remote exists
in any reference or in KAT's corpus.

## The remote

No remote that sends this frame is known (checked 2026-12-03, as for [SantaFe 13-16](santa_fe.md#the-remote)):

- The firmware's string is only "Hyundai/KiaRIO"; the models and years are Flipper-ARF's description.
- The FCC filings of 21 remotes by Hyundai's and Kia's Korean suppliers from 1999-2009 were read, among them those
  that sellers list for the Accent, Rio and Elantra. None describes this frame (pulse widths at about 960 bit/s, 64
  bits that are the same at every press), and all but `PINHA-T001` are on 307.9-315 MHz, where the reference gives
  433 MHz:

  | Maker, FCC ID (cars in sellers' listings) | Filed | MHz | Modulation | Signal |
  |---|---|---|---|---|
  | Omron Korea, `OSLOKA-100T` to `-640T` (12 filings; Hyundai or Kia printed on five of their fob drawings) | 1999-2004 | 307.9, 313.85 | FSK | 100-1000 bit/s; 30 synchronous codes (`OSLOKA-310T`: 320 bits), a 24-bit ID, a 16-bit code that changes at every press, a function code (`OSLOKA-310T`: 4 bits and an 8-bit CRC) |
  | Bontec, `PLNHM-T002` (Accent, Rio, Santa Fe) | 2005 | 315 | AM | [Kia V1](kia_v1.md)'s frame: 625 bit/s Manchester, a 178-bit header, 56 bits |
  | Bontec, `PLNHM-T011` (Kia Rondo, Sorento), `-T012`; Hyundai Autonet, `PINHA-T038` (Accent, Santa Fe, Rio) | 2005-2009 | 315 | FSK | Kia V1's frame |
  | Hyundai Autonet (now Mobis), `PINHA-T008` (Elantra, Forte), `-T036` (Kia Rio, Sorento) | 2007-2009 | 315 | FSK | [Kia V2](kia_v2.md)'s frame: 1 kbit/s Manchester, a 260-bit header, two 52-bit frames |
  | Hyundai Autonet (made by ALPS Electric Korea), `PINHA-T001` | 2006 | 433.92 | ASK | Kia V2's frame |
  | Bontec, `PLNBONTEC-T016` | 2003 | 315 | ASK | KeeLoq (Microchip HCS370), 1.2 ms bits |
  | Hyundai Autonet, `PINHACOEF311T` (Sonata alarm) | 2001 | 311 | ASK | KeeLoq (Microchip HCS300), 1.2 ms bits |

- From 2011 the Accent and Rio have Mobis's RKE-3F0x flip keys (`TQ8-RKE-3F02`, `-3F03`, `-3F05`); the family's
  filing (`TQ8-RKE-3F04`) describes the [Kia V2](kia_v2.md) frame, sent FSK.
- The Hyundai/Kia remotes in KAT's recordings are FSK (Kia V0, V2–V6, Kia Mobis, Kia Denso) and on-off keyed (Kia
  V1: four recordings made with OOK650), so the make alone does not decide it.
- Read as if OOK, none of the 265 FSK recordings in the library and the testers' uploads holds this frame.

Unlike the 2013-2016 Santa Fe, whose filed remotes are all FSK, the cars Flipper-ARF names had AM remotes as well as
FSK ones; their frames are Kia V1's, Kia V2's, Omron's and KeeLoq, none of them this one; and the one 433.92 MHz remote
among these 21 is ASK. So KAT keeps the
reference's AM650. A recording of a remote that sends this frame would settle it.

## Timing

| Parameter | Value | Notes |
|-----------|-------|-------|
| Short | 312 µs | te_delta 150 µs |
| Long | 728 µs | |
| Sync | HIGH 312 + LOW 10400 µs (±1560) | |
| Bit `1` | HIGH 728 µs | the LOW after it (312 or 728 µs) carries nothing |
| Bit `0` | HIGH 312 µs | |

The frame is reported on the LOW of the 64th pair when the checksum holds.

## Frame Layout

`serial` (32) | `mask` (16) | `checksum` (16), MSB first. `checksum = !((serial ^ (serial >> 16)) ^ mask)` (16 bits).
**button** = 1, 2, 4, 8 for masks 0x0100, 0x0200, 0x0400, 0x0800, otherwise `mask >> 8`. No counter.

## Key file

`Protocol: Hyundai/Kia RIO`, `Bit: 64`, `Key`, then `Serial` and `Btn` (decimal). Both C deserializers load any 8-byte
Key at exactly 64 bits. The decoder's derives serial and button from the Key; the encoder's takes `Serial` and `Btn`
(its low 8 bits) over them, rebuilds the frame (serial, mask `Btn << 8`, checksum) and writes that Key back into the
file. KAT loads a key whose checksum holds and whose `Serial` / `Btn` lines (when present) agree with it as it is (a
frame the decoder reports); any other key, a bad checksum included, loads as the frame the encoder rebuilds.

## Transmit

`subghz_protocol_encoder_hyundai_kia_rio_deserialize` + `hkr_build_upload`: the serial, the mask
`hkr_button_to_mask(button)` (`button << 8` for every code) and its checksum, **3 copies**
(`ppa_encoder_read_repeat`'s default) of:

| Part | Pulses |
|------|--------|
| Sync | HIGH 312, LOW 10400 µs |
| Data | 64 bits MSB first: `1` = HIGH 728 + LOW 312, `0` = HIGH 312 + LOW 728 |
| End | LOW 10000 µs (a pulse of its own after the last bit's LOW, as the C yields it) |

A mask with a low byte (it decodes as button `mask >> 8`) goes out as `button << 8`, as the C sends it. There is no
counter, so a transmission leaves the capture as it is. KAT's **TX Lock / Unlock / Trunk / Panic send buttons 0x01 /
0x02 / 0x04 / 0x08**, i.e. the masks 0x0100 / 0x0200 / 0x0400 / 0x0800 that Flipper-ARF's `auto_rke_protocols.c`
names `HKR_BTN_LOCK`, `_UNLOCK`, `_TRUNK` and `_PANIC`; "Send next code" sends the capture's own button. A `Repeat`
line in a key file is not applied (FoxFW deletes it before saving a file).

## RF

- **Encoding:** PWM (pulse width)
- **RF modulation:** AM (AM650), the reference's flag; no source says otherwise ([The remote](#the-remote))
- **Encryption:** fixed code, 16-bit checksum

## Validation

- No capture exists in the corpus.
- Transmit: KAT against FoxFW's encoder on the host oracle (`subghz_oracle_foxfwenc encode`) for 112 made-up key files
  (FoxFW's layout with the four keys and 42 other masks, low bytes included; bad checksums with and without lines;
  `Serial` / `Btn` lines over the Key, `Btn` past 255; 5 with 63, 65, 0 or 80 bits or a short Key): the 107 the C
  transmits are equal pulse for pulse, and both refuse the other 5. Sent as the app sends it (twice, 20 ms apart,
  equal levels merged), every one of the 107 decodes in KAT's registry and in FoxFW's decoder to the frame the C's
  own transmission decodes to.
- The unit tests keep the oracle's transmission of FoxFW's key file of a decode (the same pulses as for mask
  0x0123) and check the button-to-mask mapping, the key-file rules and the registry round trip.
- Synthetic frames (made-up serials, the four keys, an unlisted mask) decode identically in the FoxFW C decoder (host
  oracle) and in KAT. A wrong checksum, 63 bits and a 7 ms sync are rejected by both.
- No change to any file of IMPORTS or the Flipper unit-test corpus.
