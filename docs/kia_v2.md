---
layout: default
---

# Kia V2 Protocol

**Rust module:** `kat-core/src/protocols/kia_v2.rs`  
**Reference:** `REFERENCES/ProtoPirate/protocols/kia_v2.c` (Flipper-ARF `kia_v2.c` decodes and encodes identically)

## Overview

Kia Manchester keyfob at 500/1000 µs. 53-bit frame with a byte-swapped 12-bit counter and a CRC-4 (displayed
only; the C reports every frame).

## Timing

| Parameter | Value   | Notes                |
|-----------|---------|----------------------|
| Short     | 500 µs  | ±200 µs (strict `<`; doctor-firmware's, ProtoPirate ±150) |
| Long      | 1000 µs | ±200 µs              |
| Preamble  | ≥ 100 long pulses | then a short HIGH = sync |
| Min bits  | 53      |                      |

### Timing tolerance (doctor-firmware's)

ProtoPirate accepts a pulse within ±150 µs, doctor-firmware's copy ±200 µs; KAT uses ±200. Measured on KAT's
simulated radio (synthetic IQ through the receive pipeline; the two IMPORTS keys sent by the encoder, OOK and FSK,
120 trials per setting): with 50 µs pulse jitter ±200 decodes 98 % against 54–62 %, FSK at −6 dB 70 % against
33 %, and with SNR 4 dB, 60 µs jitter and a ±10 % fob clock 40–47 % against 1–2 %, with no wrong frame (Kia V2
reports only CRC-valid frames either way). The one cost seen: a Kia V1 fob whose clock ran 30 % fast read as Kia
V2 in 9 of 60 trials (3 with ±150). No IMPORTS capture changes.

## Frame Layout (53 bits)

`1 << 52 | serial32 << 20 | button4 << 16 | raw_cnt12 << 4 | crc4`, `raw_cnt = cnt_lo8 << 4 | cnt_hi4`.
The start bit (52) is not sent; the sync stands for bit 51 (the serial's MSB). CRC-4 = XOR of every nibble
of bits 4–51, plus 1.

## Buttons

| Code | Name | From |
|------|------|------|
| 0x1 | Lock | ProtoPirate's and Flipper-ARF's D-pad codes; doctor-firmware "Close" |
| 0x2 | Unlock | the same; doctor-firmware "Open" |
| 0x9 | Trunk | Hyundai's remotes: five i30 remotes' boot button ([issue #12](https://github.com/KaraZajac/KAT/issues/12)), and the library's own Hyundai key |
| 0x3 | Trunk | the D-pad codes; doctor-firmware "Boot" |
| 0x4 | Panic | the D-pad codes |

Hyundai's remotes send 0x9 for the trunk, as Hyundai's other protocol in KAT does
([Hyundai](hyundai.md)): five Hyundai i30 remotes (95430-A5100 and -A5101), read with KAT, and the key file
`IMPORTS/kia-hyundai/hyu_v2_n1.sub`, another Hyundai remote's. Up to 1.44.0 KAT showed it as "Other".
**TX Trunk** sends the captured remote's own trunk code when the capture is a trunk press (0x9 or 3), and 0x9
from a capture of another button; up to 1.44.0 it sent 3, a code no remote was seen sending.

### Remotes

- Hyundai i30 ("GD"): 95430-A5100 and 95430-A5101, board marked `GD`, label `RKE-4F04`, `MP12F-31`; 0x9 for the
  boot button (issue #12). The five remotes' serials all begin `D7`; the library's other Kia V2 remote's begins
  `E1`. Whether the first digits tell a family of remotes apart is not known: it would take serials from other
  models' remotes.

## RF

- **Encoding:** Manchester, common.rs port with `pp_manchester_event` (`level ? ShortLow : ShortHigh`)
- **RF modulation:** AM/FM. The references disagree: ProtoPirate's flag and catalog route say AM (as do
  Flipper-ARF and doctor-firmware), its help text ("V2 [FM476 315/433]") and README say FM476, and both Kia V2
  key files in `IMPORTS/HYUNDAI` were received with FM476. Since v1.5 KAT takes the union and transmits 2-FSK
  ±47.6 kHz (FM476) unless the capture carries its own preset; see [transmit.md](transmit.md).
- **Frequencies:** 315 MHz, 433.92 MHz

## Decoder Steps (`kia_protocol_decoder_v2_feed`)

1. **Reset** — a long HIGH starts the preamble; Manchester state Mid1.
2. **CheckPreamble** — count long pulses; a short HIGH after ≥ 100 is the sync (adds `1`); other pulse
   widths restart.
3. **CollectRawBits** — Manchester-decode; any out-of-tolerance pulse restarts; reported at bit 53.

KAT's earlier port used a hand-written Manchester table with the opposite event sense; it reproduced none of
the C's frames.

## Encoder

Supported (`kia_protocol_encoder_v2_deserialize` + `get_upload`): frame rebuilt from the fields, CRC
recomputed; 2 bursts, each 252 × (LOW 1000, HIGH 1000), LOW 500, bits 51..0 as Manchester (1 → HIGH, LOW;
0 → LOW, HIGH; 500 µs halves); adjacent equal levels merged. Counter + 1 (12 bits); KAT's generic button
maps to Lock 1, Unlock 2, Panic 4 (ProtoPirate / ARF D-pad), Trunk the captured trunk code or else 0x9 (see
Buttons); anything else keeps the captured one.

## Validation

C oracle: 600 random frames × 2 bursts — uploads identical, the decoder reports the C's 743 frames exactly.
The library holds two Kia V2 key files of one Hyundai remote (`kia-hyundai/hyu_v2_n1.sub`, button 0x9, and
`kia-hyundai/hyu_v2_random_habar.sub`, button 0x2): both CRC-valid, and the encoder rebuilds each frame from its
fields. No RAW recording in it contains Kia V2.
