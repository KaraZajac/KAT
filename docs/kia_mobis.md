---
layout: default
---

# Kia Mobis Protocol

**Rust module:** `kat-core/src/protocols/kia_mobis.rs` (KAT's own decoder, decode only)
**Reference:** none reads this signal. The name is KAT's: the smart keys Hyundai Mobis builds for Kia and Hyundai.

## Overview

Kia and Hyundai smart keys of about 2017 to 2022 (a Kia Niro, K7 and Sportage QL and a Hyundai Ioniq in the
recordings) that send a **104-bit Manchester burst** with the press counter and the button in the clear, a 32-bit
code that changes with every press and a check byte. The cipher is not known: **decode and display only**.

The decoder was worked out from three recordings of Kia keys in `IMPORTS/kia-hyundai/more/` (2026-11, 433.92 MHz,
Flipper preset FM476, ten presses each). Before it, FoxFW's Ford V3 took one clipped burst of two of the files for a
frame of its own (both frames are 104 bits long). The Hyundai Ioniq came in 2026-12 with three presses of a 2019
European key, which sdebby gave the
[FOB Research Library](https://github.com/KaraZajac/FOB_Research_Library/tree/main/Hyundai): the same frame behind
another word, a little slower. They also say which button is which.

## Timing / modulation

| Parameter | Value | Notes |
|-----------|-------|-------|
| Half bit | 194.8 µs on the Kia keys, 202.7 µs on the Ioniq's | 2567 and 2467 bit/s; ± 60 µs in the decoder, ± 90 µs where that finds no frame |
| Line code | Manchester | either polarity of the two tones is read |
| Burst | 104 bits, 40.5 ms (Kia) or 42.2 ms (Ioniq) | 16 one bits, a word, 72 bits |
| Word | `0x6AC2` on the Kia keys, `0xAEC2` on the Ioniq's | the check takes in its last byte, `C2` in both |
| Repeats | up to three per press | 135 to 170 ms apart (Kia; each of the Ioniq's captures holds one burst) |

2-FSK, 433.92 MHz.

## FCC filings

| FCC ID | Remote | What the filing shows |
|--------|--------|-----------------------|
| `TQ8-FOB-4F34` | the K7's (Hyundai Mobis "Fob Smart Key", 2019; five buttons: lock, unlock, panic, tailgate, remote start) | three bursts of 41.0 ms, 167.4 ms apart, 0.38 s a press; the lower tone 40.5 kHz under 433.92 MHz; 98.4 kHz of bandwidth |
| `TQ8-FOB-4F17` to `TQ8-FOB-4F26` | other Mobis smart keys of those years | three bursts of 41.5 to 42.0 ms, the two tones 80 kHz apart. That is between the two lengths above: which word they send, the filings do not tell |

The K7 recording agrees with its filing: 40.5 ms of bits a burst, bursts 159 to 168 ms apart (once 136), up to
three a press. The FCC IDs of the Niro's and the Sportage's remotes are not known, and the Ioniq's is a European key.

## Frame (72 bits behind the word)

| Bits | Field | Notes |
|------|-------|-------|
| 0..27 | Counter | up by one with every press on all four fobs. The Kia keys' stood at 1 to 14; the Ioniq's at `2348F3D` to `2348F3F`. How many of the upper bits belong to the counter is not known |
| 28..31 | Button | `1` Lock, `2` Unlock, `7` Trunk, as the Ioniq's captures are named. On the Kia keys `1` and `2` were seen (two of the recordings change after five presses); other codes show as Other |
| 32..63 | Code | changes with every press; a few of its first bits stay per fob |
| 64..71 | Check | see below |

No fob ID is in the clear.

## Checksum

The last byte is the XOR of the eight bytes before it and of `C2`, the last byte of the word: from `C2` to the end
all bytes come to 0. It holds in all 46 frames of the recordings (30 different ones, four fobs). KAT shows a
frame that fails it as failed. Up to 1.61 KAT knew no checksum here: the XOR had been looked for without the word.

## Decoder

The decoder collects the half bits of a burst (pulses of one or two half bits) and reads the burst when a pulse
of another length ends it (`kat-core/src/protocols/burst.rs`). A frame needs:

1. at least 6 one bits, then the word `0x6AC2` or `0xAEC2`;
2. 72 bits without one Manchester violation;
3. the burst ending with the frame: at most 8 half bits behind it (an FM receiver's noise sets in as the carrier
   drops, and a few of its pulses pass for half bits).

Both phases and both polarities are tried. A pulse may be 60 µs off; a burst that gives no frame so is read once more
with 90 µs. The Ioniq's Trunk press needs that (the receiver lost 0.1 ms in the middle of a pulse), and it finds
press 1 of the Niro's recording and press 11 of the Sportage's. 90 µs alone would lose others, since noise behind a burst
then passes for bits of it. The check is no condition: a frame that fails it is reported, as failed.
The registry places Kia Mobis behind every Flipper reference's decoders.

## Field mapping

`data` = frame bits 8..71, `extra` = frame bits 0..7, `data_count_bit` = 72, `counter` = the counter's low 16
bits, `button` = the nibble, `serial` None, `crc_valid` = the check, `encoder_capable` false. No key file: no
firmware has a format for this frame.

## Validation

- `kia_niro_late_model_433_92_fm.sub`: 13 frames, counters 1 to 10 (all ten presses), button 1.
- `kia_k7_433_92_fm.sub`: 12 frames, counters 2 to 10 (6 and 8 not caught), buttons 1 then 2.
- `2019_2022_kia_sportage_ql_433_92_fm.sub`: 18 frames, counters 5 to 14 (all ten presses), buttons 1 then 2.
- `2019_hyundai_ioniq_t1.sub`, `_l1`, `_u1`: one frame each, counters `8F3D`, `8F3E`, `8F3F` (the low 16 bits), buttons
  7, 1 and 2.
- The two false Ford V3 lines on these files are gone; no other file in IMPORTS changes.
- Unit tests: a synthetic burst at either polarity, the check (a frame of each fob holds, and none with one wrong
  bit), the gate (five ones, a wrong word, a burst too long or too short, a pulse out of tolerance), the Ioniq's frames
  and its Trunk press as received, the three recordings of Kia keys.
