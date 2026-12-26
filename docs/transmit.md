---
layout: default
---

# Transmit: OOK, 2-FSK and presets

**Rust modules:** `kat-core/src/radio/tx.rs` (waveform, TX stream), `kat-core/src/radio/preset.rs` (CC1101 presets),
`kat-core/radio/src/hackrf.rs` (HackRF TX path), `kat-core/src/protocols/info.rs` + each protocol module's `INFO` (per-protocol
presets), `src/app/tx.rs` (queue, TX power)

KAT transmits with a HackRF (or a Flipper Zero, which plays the same transmission from a RAW `.sub`
with the preset of its modulation: [flipper_radio.md](flipper_radio.md)). With several radios, one
transmits (`:txradio`, config `tx_radio`) while the others go on receiving, and their captures of
the transmission are marked as KAT's own ([several radios](radio.md#several-radios)). Since v1.5 it keys the carrier the way the protocol (or the capture) calls for:
on-off keying for AM protocols, continuous-phase 2-FSK with the right deviation for FM protocols. Up to v1.4
every transmission was OOK at full power, so FM protocols went out as OOK.

## The waveform

A transmission is the protocol encoder's level/duration pairs (or a capture's raw pairs, for Replay) turned into
8-bit IQ at **2 MS/s, exactly 2 samples per µs** (pair boundaries are rounded from the cumulative time, so
nothing drifts).

- **OOK:** carrier on while the level is high, exact zeros while it is low.
- **2-FSK:** the carrier never switches off; **high = carrier + deviation, low = carrier − deviation**, with
  continuous phase across every bit boundary. This is the CC1101's asynchronous 2-FSK mode that the reference
  firmwares transmit with, and KAT's FM receive convention (frequency above the carrier = high). Leading and
  trailing low time is sent as the lower tone, as on a Flipper.
- **Offset TX:** the HackRF LO is tuned **500 kHz below the carrier** and the waveform is shifted up digitally.
  The HackRF leaks some LO (a CW tone at the LO frequency); with the LO on the carrier, that leakage filled every
  OOK "off" period. At 500 kHz away it is outside a key fob receiver's channel (also outside the 650 kHz-wide
  AM650 filter). 500 kHz = fs/4 keeps the shifted signal (±47.6 kHz at most) well inside the 1.75 MHz baseband
  filter KAT sets for TX, and puts the IQ-imbalance image 1 MHz below the carrier.
- **Completion:** KAT waits for the TX callback's progress, not a fixed sleep. libhackrf keeps 4 USB transfers in
  flight and calls the TX callback to refill one each time one completes; when the callback that wrote the last
  sample was call *L*, that buffer has left the host at call *L* + 4. KAT then waits 25 ms for the HackRF's own
  USB buffer (32 KB ≈ 8 ms) and stops. A stalled stream times out after the air time + 2.3 s and is reported.
- **TX power:** `tx_vga_gain` (0–47 dB) and `tx_amp` (RF amplifier, about +11 dB) in `config.ini`, the **TX**
  settings tab, or `:txpower <0-47> [amp on|off]`. The defaults (47 dB, amp on) are KAT ≤ 1.4's full power.

## The bit clock

A protocol encoder builds its upload at the protocol's **nominal** base time element (TE) — 250 µs for a Fiat V1
variant A bit, say. But a real remote runs on its own crystal, a few percent off that nominal (the corpus shows
PSA fobs at −10 % and Fiat V1's fast variant at +4 %; `REFERENCES/.../timing`), and a Flipper recording captures
the remote's clock, not the preset's. So for a fresh, key-signed frame KAT **scales the whole upload to the clock
of the capture it came from**, re-emitting at the remote's timing rather than the encoder's nominal
(`protocols::tx_copies::transmission`):

- The capture's TE is, by default, the mean of the smallest well-populated cluster of its pulse widths
  (`Capture::tx_clock` → the protocol's `tx_clock` → `base_te`) — a Manchester half-bit, a PWM frame's short pulse.
  The upload's own TE is measured the same way, so any method bias cancels in their ratio, and the whole upload
  (lead, bits, gap) scales by that one factor — identical copies stay identical.
- **PSA measures its clock off the frame's own preamble** instead, as its decoder does (doctor-firmware's
  `timing_short`): in an FSK recording the smallest well-populated pulses can be noise — 36 µs in the 2016 Peugeot
  208's Flipper recordings, whose half bit is 110 µs.
- The scale is clamped to **0.80–1.25**. A real remote's clock is well inside this; a ratio outside it means the
  capture was too noisy to measure (or a harmonic was mis-picked), so the upload goes out at nominal instead.
- **Timing families too far apart to scale.** PSA remotes come with a half bit of 250 µs or of about 125 (the
  Peugeot 208's 110, FSK). An encoder may build the whole transmission itself at the measured clock
  (`encode_at_clock`), and PSA does for a clock of 76–174 µs: each code twice, back to back, after 54 preamble pairs
  and then 14, as the genuine 208 sends it ([PSA](psa.md)). `kat --emit-next` writes that transmission too.
- A key file loaded with no recording (a `.fob` without raw pairs) has no clock to read, so it, too, transmits at
  nominal. Replay already sends the capture's own pairs, so it is unaffected.

This subsumes per-protocol TE corrections: a Fiat V1 fast-variant capture now transmits at its measured ~104 µs
without changing the decoder's 100 µs definition.

## Choosing the modulation

For every transmission (Lock/Unlock/…, Send next code, Replay) KAT picks a preset, and with it OOK or 2-FSK and
the deviation (`radio::preset::choose_tx_preset`):

1. **The capture's own preset.** Imported `.sub` files carry one (`Preset:`, plus `Custom_preset_module` /
   `Custom_preset_data` for a custom CC1101 preset); `.fob` files written by KAT 1.5 persist one. It is used
   whenever KAT can decode it — except an OOK preset on an **FM-only protocol** (every preset in its row
   below is 2-FSK): such a remote is FSK and so is the car's receiver, which does not hear OOK, so an OOK
   recording of it (a Flipper's OOK `rx_raw`, a `.sub` saved with an OOK preset) is sent with the protocol's
   FSK preset.
2. **The receive path of a live capture** (`received_rf`, no deviation): AM → the protocol's OOK preset, or
   its FSK preset when it has no OOK one (an FM-only protocol); FM → the protocol's FSK preset (its
   deviation). A protocol the references only know as AM keeps its OOK preset (an FM-path decode of an OOK
   burst is possible); an unknown signal received as FM gets FM476, one received as AM AM650.
3. **The protocol's primary preset** (first in the table below), or AM650 for an unknown protocol.

Before KAT 1.37.4 the AM path and an OOK own preset gave an FM-only protocol AM650, so a Flipper's OOK
reception of an FSK remote was sent, and exported, OOK.

The status line names the choice, e.g. `Transmitted Unlock for #03 (2-FSK ±14.28 kHz, F4)`.

## Presets

A CC1101 preset is a register image: address/value pairs, `00 00`, then the 8-byte PA table. **MDMCFG2**
(0x12) bits 6:4 give the modulation (0 2-FSK, 1 GFSK, 3 ASK/OOK, 4 4-FSK, 7 MSK) and **DEVIATN** (0x15) the
deviation: f_dev = 26 MHz / 2^17 × (8 + m) × 2^e, m = bits 2:0, e = bits 6:4. GFSK, 4-FSK and MSK presets are
transmitted as 2-FSK with that deviation. A custom preset without MDMCFG2 counts as unknown (like ProtoPirate,
KAT does not guess); an FSK preset without DEVIATN gets the CC1101 reset value 0x47.

| Preset | Modulation | MDMCFG2 | DEVIATN | Deviation | `.sub` name | Source |
|--------|------------|---------|---------|-----------|-------------|--------|
| AM650 | OOK | 0x30 | — | — | `FuriHalSubGhzPresetOok650Async` | firmware `cc1101_configs.c` (stock) |
| AM270 | OOK | 0x30 | — | — | `FuriHalSubGhzPresetOok270Async` | firmware `cc1101_configs.c` (stock) |
| FM238 | 2-FSK | 0x04 | 0x04 | ±2.38 kHz | `FuriHalSubGhzPreset2FSKDev238Async` | firmware `cc1101_configs.c` (stock) |
| FM476 | 2-FSK | 0x04 | 0x47 | ±47.61 kHz | `FuriHalSubGhzPreset2FSKDev476Async` | firmware `cc1101_configs.c` (stock) |
| F4 | 2-FSK | 0x04 | 0x31 | ±14.28 kHz | custom | doctor-firmware `setting_user.example` |
| Honda1 | 2-FSK | 0x04 | 0x32 | ±15.87 kHz | custom | doctor-firmware `setting_user.example`, Flipper-ARF `setting_user` |
| F3 | 2-FSK | 0x80 | 0x42 | ±31.74 kHz | custom | doctor-firmware `setting_user.example` (ARF: same DEVIATN) |
| F2 | 2-FSK | 0x00 | 0x34 | ±19.04 kHz | custom | doctor-firmware `setting_user.example` |
| FM12K | 2-FSK | 0x04 | 0x30 | ±12.70 kHz | `FuriHalSubGhzPreset2FSKDev12KAsync` | Flipper-ARF / doctor-firmware built-in |
| FM14K | 2-FSK | 0x04 | 0x31 | ±14.28 kHz | `FM14K` | doctor-firmware built-in (same image as F4) |
| FM20K | 2-FSK | 0x00 | 0x30 | ±12.70 kHz | `FM20K` | doctor-firmware built-in "mercedes" preset (20 kBaud) |
| AM101 | OOK | 0x30 | — | — | `AM101` | doctor-firmware built-in |

On `.sub` export KAT writes the four presets every Flipper firmware has (AM650, AM270, FM238, FM476) by name
and every other preset as `FuriHalSubGhzPresetCustom` + `Custom_preset_module: CC1101` + its registers, so the
file loads on any firmware. Note that ProtoPirate's help legend calls F4 "4FSK": its MDMCFG2 (0x04) is 2-FSK.

## Per-protocol presets

The presets come from ProtoPirate's help text (`scenes/plugins/protopirate_welcome_plugin.c`, e.g.
"V1 [F4 315/433]"), its catalog routes (`protocols/protocol_items.c`), the references' protocol flags
(`SubGhzProtocolFlag_AM` / `_FM` in each protocol's `.c`) and real captures in `IMPORTS/`. Where a reference
flags a protocol FM without naming a preset, KAT uses FM476: the default FM preset of all three references
(doctor-firmware's dual receive defaults to AM650 + FM476, Flipper-ARF hops AM650 / FM476 / FM95, ProtoPirate's
emulate scene falls back to AM650, then FM476). The first preset is the primary one.

### FM and AM/FM protocols

| Protocol | RF | Presets | FSK deviation | Sources | Notes |
|----------|----|---------|---------------|---------|-------|
| Kia V0 | AM/FM | FM476 + AM650 | ±47.61 kHz | PP help "V0 [FM476 315/433]", PP flag FM, catalog FM default; ARF flags AM + FM | IMPORTS `KIA/HYU V0` key files were received with FM476 |
| Suzuki V0 | AM/FM | FM476 + AM650 | ±47.61 kHz | Kia V0 frame type (PP `kia_v0.c`) | IMPORTS `suzuki/suzuki_v0_kd.sub` was recorded with FM476 |
| Honda V0 | AM/FM | FM476 + AM650 | ±47.61 kHz | Kia V0 frame type (PP `kia_v0.c`) | |
| Kia V2 | AM/FM | FM476 + AM650 | ±47.61 kHz | PP help "V2 [FM476 315/433]" and README (FM table); PP flag AM and catalog AM default; ARF flag AM; doctor "AM" | The references disagree; both IMPORTS Kia V2 key files (`hyu_v2_n1.sub`, `hyu_v2_random_habar.sub`) were received with FM476. KAT ≤ 1.4 said AM. |
| Kia V3/V4 | FM | FM476 | ±47.61 kHz | PP help "V3/V4 [FM476]", PP flag FM; ARF flag FM | IMPORTS `Kia3_…`, `Kia4_…`, `KIA V3/V4 N1 RAW` recorded with FM476 |
| Kia V5 | FM | FM476 | ±47.61 kHz | PP help "V5 [FM476]", PP flag FM; ARF flag FM | IMPORTS `KIA V5 N1/N2 RAW`, `KIA_V5_x20` recorded with FM476 |
| Kia V6 | FM | FM476 | ±47.61 kHz | PP help "V6 [FM476]", PP flag FM; ARF flag FM | IMPORTS Kia V6 key files received with FM476 |
| Kia V7 | FM | FM476 | ±47.61 kHz | PP help "V7 [FM476]", PP flag FM; ARF flag FM | |
| Kia Mobis | FM | FM476 | ±47.61 kHz | KAT's own decoder; the three recordings of Kia keys in IMPORTS (`kia-hyundai/more/`: Niro, K7, Sportage QL) were received with FM476, and the Hyundai Ioniq's key has its tones 42 kHz to either side. The FCC filing of the K7's remote, `TQ8-FOB-4F34`, has the lower tone 40.5 kHz under 433.92 MHz; those of `TQ8-FOB-4F17` to `-4F26` show the two tones 80 kHz apart (±40 kHz) | decode only |
| Kia Denso | FM | FM476 | ±47.61 kHz | KAT's own decoder; both recordings in IMPORTS (`kia-hyundai/more/`: EV6, a late-model Kia) were received with FM476. The FCC filings of `CQOFD00790`, `CQOFD01340`, `CQOFN01050` show the two tones 60 kHz apart (±30 kHz) | decode only |
| Kia Forte | FM | FM476 | ±47.61 kHz | KAT's own decoder; the one recording in IMPORTS (`kia-hyundai/more/forte_315mhz_fm.sub`) was received with FM476 | decode only; the remote's deviation is not known |
| Lexus UX | FM | FM476 | ±47.61 kHz | KAT's own decoder; both recordings in IMPORTS (`toyota/2021_lexus_ux_250_lock.sub`, `unlock.sub`) were received with FM476. The FCC filing of the US key the catalogues give for the car, `HYQ14FBZ`, says FSK (F1D) with a −20 dB bandwidth of 37 kHz | decode only; the key's deviation is not known |
| Mitsubishi V0 | FM | FM476 | ±47.61 kHz | PP help "Mitsubishi V0 [FM476]"; ARF `mitsubishi_v0.c` flag FM | both the 61-bit (Kia V0 type) and 96-bit formats |
| Ford V1 | FM | F4 | ±14.28 kHz | PP help "V1 [F4 315/433]", catalog FM F4; ARF flag FM | |
| JLR V2 | FM | F4 | ±14.28 kHz | KAT's own decoder; the 2023 Land Rover Defender and 2021 Range Rover Velar recordings were received with F4 (the Ford V1 family's preset); the doctor-firmware fork's `ford_v1_jlr_v2.c` flags FM 315/433 | KAT's own encoder, for an open key's cleartext frame: the fob's press (flags 40 then 48), counter + 1, nothing secret in the frame. A locked key's encrypted frame ("JLR V2 (encrypted)") is decode-only |
| Ford V2 | FM | F4 | ±14.28 kHz | PP help "V2 [F4 434]", catalog FM F4; ARF flag FM | |
| Ford V3 | AM/FM | F4 + AM650 | ±14.28 kHz | PP help "V3 [AM650+F4 434]", PP flags AM + FM, catalog FM F4; ARF flags AM + FM | F4 first: 6 of the 7 `ford/` recordings, the 2026 Amarok's IQ recording and the testers' are 2-FSK; the one OOK recording (a 2022 Escape at 315 MHz) keeps its own preset |
| Honda V5 | AM/FM | Honda1 + AM650 | ±15.87 kHz | FoxFW flag AM (decode only: no TX); `honda/lock_honda.sub` / `unlock_honda.sub` were received with Honda1 | KAT declares AM/FM for the real FSK captures |
| Mitsubishi V1 | AM/FM | FM476 + AM650 | ±47.61 kHz | FoxFW `mitsubishi_v1.c` flags AM + FM; both fobs in IMPORTS (`mitsubishi/`) are 2-FSK, received with FM476 and with a custom 2-FSK preset | KAT's own encoder (FoxFW has none): the captured frame again, in the fob's press |
| Honda Static | FM | Honda1 | ±15.87 kHz | PP help "Static [Honda1 315/433]", catalog FM Honda1; ARF flag FM | IMPORTS `honda/*_honda.sub` were recorded with exactly Honda1's registers |
| Honda V2 | FM | F4 | ±14.28 kHz | PP help "V2 [F4 315/433]", catalog FM F4; ARF flag FM | formerly "Land Rover V0" |
| HondaV2&V3 | FM | FM476 | ±47.61 kHz | FoxFW `honda_v2_v3.c` header ("Modulation: 2-FSK (FuriHalSubGhzPreset2FSKDev476Async)", flag FM) | decode only (the C's encoder is an SD plugin, not ported): Replay only |
| Honda V6 | FM | FM476 | ±47.61 kHz | KAT's own decoder (the name is FoxFW's); every recording in IMPORTS (`honda/more/hondah1_*`, `honda_313_*`, `honda_v1_kd_*`) was received with FM476 | KAT's own encoder: the captured block again, in the fob's frame |
| Honda V9 | AM/FM | Honda1 + AM650 | ±15.87 kHz | FoxFW `honda_v9.c` flags AM + FM; Manchester te 63/126 µs, as the IMPORTS `honda/*_honda.sub` recorded with Honda1 | decode only; no recording of V9 itself, Honda1 by its timing |
| Honda V10 | AM/FM | FM476 + AM650 | ±47.61 kHz | FoxFW `honda_v10.c` flags AM + FM ("native 2-FSK") | decode only; no recording, deviation unknown → FM476 |
| Scher-Khan | AM/FM | FM476 + AM650 | ±47.61 kHz | PP help "Scher-Khan [FM 315/433]", PP flag FM, catalog FM default; ARF flags FM + AM | no named FM preset → FM476 |
| PSA | AM/FM | AM650 + F3 | ±31.74 kHz | PP help "[AM650+F3]", PP flags AM + FM, catalog by modulation; ARF flags AM + FM | IMPORTS `GROUPE PSA` captures are OOK |
| Mazda V0 | AM/FM | F2 + AM650 | ±19.04 kHz | PP help "Mazda V0 [AM650+F2 315/433]", PP flags AM + FM; ARF flag FM | F2 from doctor-firmware's `setting_user.example` (PP's README: "FM (F2?)"); F2 first: both recordings are 2-FSK |
| Mazda Siemens | FM | FM476 | ±47.61 kHz | ARF `mazda_siemens.c` flag FM | no named preset → FM476 |
| Mazda V1 | AM/FM | FM476 + AM650 | ±47.61 kHz | FoxFW `mazda_v1.c` flag AM (decode only: no TX); the IMPORTS `mazda/` recordings of real fobs were received with FM476 | KAT declares AM/FM for the real FSK captures, FM476 first as for Honda V5; KAT's own encoder: the captured frame again, in Mazda V2's upload |
| Mazda V2 | AM/FM | FM476 + AM650 | ±47.61 kHz | ARF `mazda_v2.c` flags AM + FM; doctor "AM/FM" | no named FM preset → FM476; the IMPORTS `mazda/` recordings (24) were all received with FM476, so it comes first |
| Mercedes V0 | FM | FM20K | ±12.70 kHz | ARF / doctor `mercedes_v0.c` flag FM (433 MHz); doctor's built-in "mercedes" preset (`subghz_device_cc1101_preset_mercedes_async_regs`, registered as FM20K) | |
| Mercedes V1 | FM | FM20K | ±12.70 kHz | ARF / doctor `mercedes_v1.c` flag FM (433 MHz); doctor's "mercedes" preset | FM20K's 20 kBaud matches V1's 50 µs chips |
| Fiat V1 | AM/FM | AM650 + FM476 | ±47.61 kHz | PP flags AM; ARF `fiat_v1.c` and doctor `hitag2.c` flag AM + FM | no named FM preset → FM476; every capture so far is AM |
| MARELLI | FM | FM476 | ±47.61 kHz | Flipper-ARF `fiat_marelli.c` flags 433 + FM (FoxFW the same, without Decodable) | key files only (no decoder): replays the saved frame; no named FM preset → FM476, a file's own preset first |
| Subaru | AM/FM | AM650 + FM476 | ±47.61 kHz | PP flags AM; Flipper-ARF and FoxFW `subaru.c` flag AM + FM | no named FM preset → FM476; every capture so far is AM (an FM-preset `.sub` now reaches the decoder) |
| Renault V1 | AM/FM | AM650 + FM476 | ±47.61 kHz | PP flags AM + FM, catalog by modulation, README AM650; doctor `hitag2.c` flags AM + FM | no named FM preset → FM476 |
| Renault V1 (ARF) | AM/FM | AM650 + FM476 | ±47.61 kHz | ARF `renault_v1.c` flags AM + FM | no named FM preset → FM476 |
| Renault V3 | AM/FM | AM650 + FM476 | ±47.61 kHz | FoxFW `renault_v3.c` flags AM + FM (2-FSK NRZ, 52 µs bits) | FoxFW decoder, receive only and not registered (it takes BMW frames); no named FM preset → FM476 |
| Datsun Lada | FM | FM476 | ±47.61 kHz | doctor `datsun_lada.c` flag FM (433 MHz) | no named preset → FM476 (doctor's default FM receive preset) |
| Holtek_HT12X | AM/FM | AM650 + FM476 | ±47.61 kHz | Flipper-ARF garage app / lib and doctor `holtek_ht12x.c` flag AM + FM | gate remote (HT12E); no named FM preset → FM476 |
| Ansonic | AM/FM | AM650 + FM476 | ±47.61 kHz | Flipper-ARF `ansonic.c` (garage app and lib) flag FM; doctor `ansonic.c` flag AM | gate remote; the Flipper unit-test capture `ansonic_raw.sub` was recorded with OOK650 and the UberGuidoZ Ansonic brute-force files use it; no named FM preset → FM476 |
| Hormann BiSecur | FM | F3 | ±31.74 kHz | Momentum / RogueMaster `hormann_bisecur.c` flag FM (868 MHz); their unit-test captures use a custom preset with DEVIATN 0x40 (±25.39 kHz) | that deviation lies exactly between F2 (±19.04) and F3 (±31.74); KAT transmits with a capture's own preset whenever it has one (the key files and the RAW capture carry it) |
| Cardin S508 | FM | FM12K | ±12.70 kHz | RogueMaster `cardin_s508.c` flag FM (868 MHz); its header: "read with the FM12K preset" | decode-only (rolling AES-128): Replay of the recording only |
| Subaru V2 | AM/FM | AM650 + FM476 | ±47.61 kHz | KAT's own reading ([subaru_v2.md](subaru_v2.md)): an Australian key on 433.92 MHz OOK, a 2016 BRZ key on 314.35 MHz 2-FSK | decode-only (encrypted rolling code): Replay of the recording only; no named FM preset → FM476. Until 2.0.1 it was listed AM only, and a `.sub` recorded with an FSK preset did not reach the decoder |
| Audi V3 | AM/FM | FM476 + AM650 | ±47.61 kHz | FoxFW `audi_v3.c` flags 433 / 315 + AM + FM (2-FSK per its header) | C's frames: decode-only (encrypted hop), Replay only. BCM2 frames: KAT makes a key's next press when the car's key is loaded ([audi_v3.md](audi_v3.md#encoding-the-bcm2-frame)); else Replay. No named FM preset → FM476, first: every key recorded (2008–2015 Audi A4s, 868.35 MHz) is 2-FSK, recorded with a custom preset of ±9.52 kHz, which a replay of its recording keeps |
| SantaFe 13-16 | AM/FM | FM476 + AM650 | ±47.61 kHz | FoxFW `santa_fe.c` flags 433 + AM (from Flipper-ARF's unregistered `auto_rke_protocols.c`: "All use OOK AM modulation") | no capture of this frame exists; every 2013–2016 Santa Fe remote filed with the FCC is 2-FSK (Mobis flip keys `TQ8-RKE-3F04`, `-4F31`; Continental smart keys `SY5DMFNA04`, `SY5DMFNA433`, `SY5MDFNA433`), so FM476 comes first; a capture's own OOK preset is kept |
| BMW/Mini V3 | AM/FM | FM476 + AM650 | ±47.61 kHz | FoxFW `bmw_v3.c` flags 433 / 315 + AM + FM ("2-FSK -> add FM") | decode-only (HITAG2 rolling code on CAS3, see [bmw_v3.md](bmw_v3.md)): Replay of the recording only; no named FM preset → FM476; a 2004 E60 capture (868.35 MHz, FSK476) |
| Continental-KR5V2X | FM | FM476 | ±47.61 kHz | rtl_433 `continental_car_remote.c` (`FSK_PULSE_MANCHESTER_ZEROBIT`) | rtl_433 port, receive only (replay of the recorded pulses); KAT measures ±43 kHz on the rtl_433_tests recordings → FM476 |
| Honda-KR5V2X1X | FM | FM476 | ±47.61 kHz | rtl_433 `continental_car_remote.c` `honda_keyfob` (`FSK_PULSE_MANCHESTER_ZEROBIT`) | rtl_433 port, receive only; no recording, deviation unknown → FM476 |
| Opel-Mokka | FM | FM476 | ±47.61 kHz | rtl_433 `opel_mokka.c` (`FSK_PULSE_MANCHESTER_ZEROBIT`) | rtl_433 port, receive only; no recording, deviation unknown → FM476 |
| Nidec RKE | FM | FM476 | ±47.61 kHz | FoxFW `nidec_rke.c` flag FM (315 MHz; rtl_433 `nidec_car_remote.c` is 313.8 MHz FSK) | receive only (FoxFW's encoder plugin refuses every key): Replay of the recording only; no named preset → FM476 |
| Alps-FWB1U545 | FM | F3 | ±31.74 kHz | rtl_433 `alps_fwb1u545.c` (`FSK_PULSE_MANCHESTER_ZEROBIT`); receive only | Replay only: the rtl_433_tests recordings show ±30–37 kHz, closest to F3 |
| Elero | FM | F3 | ±31.74 kHz | rtl_433 `elero.c` (FSK_PULSE_PCM, 13 µs bits) | shutter remote, receive only (rtl_433 port; Replay uses the preset): the rtl_433_tests recordings show ±38 kHz, F3 is the closest |
| Somfy-IOHC | FM | F2 | ±19.04 kHz | rtl_433 `somfy_iohc.c` (FSK_PULSE_PCM, 26 µs bits) | io-homecontrol (±19.2 kHz), receive only (rtl_433 port) |
| RojaFlex-Remote | FM | FM476 | ±47.61 kHz | rtl_433 `rojaflex.c` (FSK_PULSE_PCM, 100 µs bits) | shutter remote, receive only (rtl_433 port); no deviation documented → FM476 |

### AM protocols

AM650 (OOK): Kia V1, VAG, Ford V0, Honda V1, Honda V4, Honda V7, Fiat V0, Fiat V2, Star Line, Sheriff CFM,
KeeLoq (registry and generic fallback), Chrysler V0, Porsche Cayenne, Toyota, BMW, Opel V1, Renault V0, GM, FoxFW's
Tesla Charge and Hyundai/Kia RIO (flag AM; their encoder plugins transmit), and the unregistered
Land Rover RKE, Audi, Hyundai, Mazda Infinity and Honda V8. ProtoPirate's help lists AM650 for every one
it carries. doctor-firmware lists Fiat V2 as AM/FM; no reference names an FM preset for it and no capture shows
one, so KAT keeps it AM. Fiat V1 and Subaru, which Flipper-ARF and FoxFW flag AM + FM, are in the FM table above
(AM650 first: every capture so far is AM). FoxFW's SantaFe 13-16, flagged AM, is there too, with FM476 first
because the remotes of the car it names are 2-FSK. A capture of any of them with its own FSK preset (an imported `.sub`)
still transmits FSK.

`kat-core/src/protocols/info.rs` checks that this table lists every FM and AM/FM protocol with the presets the code uses.

## Frequency

KAT transmits a capture where its remote was heard: the frequency the receiver was tuned to plus the offset KAT's
receiver measured of the burst (the carrier of an OOK burst, the centre of an FSK burst's two tones), to the
nearest kHz (`Capture::heard_frequency`); a capture with no measurement (a `.sub` or `.fob` file, a Flipper's) goes
out on its own frequency. The `.sub` (RAW and key file) and `.fob` exports write that frequency too, so a Flipper
replaying them sends on it. The status line says so when it differs from the list's frequency ("Sent next code,
Lock (0x01) for #12 (2-FSK ±14.28 kHz, F4) at 433.591 MHz, where it was heard").

A HackRF at 2 MS/s hears ±1 MHz around its frequency, so a capture listed at 433.92 MHz can be a remote 300 kHz
or more away from it, on a channel of its own. Up to now KAT sent every capture on the listed frequency, and a
receiver that listens on the remote's channels does not hear that: a Ford V1 remote heard 330 kHz below and
480 kHz above 433.92 MHz, but not on it, was sent back on 433.92 MHz, and the car ignored it. The measured
offset includes the receiving radio's frequency error, which cancels when the same radio transmits; another
radio adds the difference of the two (a few kHz for a HackRF, up to some 25 kHz for an RTL-SDR without a TCXO).

KAT transmits only between 300 and 928 MHz, the band `:freq` and `default_frequency` accept. A capture from a file
goes out on the frequency the file names, and a typo there (`Frequency: 43392000`, a digit short) would key the
radio at 43 MHz: the transmission is refused instead, nothing advances, and the status line says "Transmit failed:
not sending at 43.392 MHz: KAT transmits only between 300 and 928 MHz (is the capture's frequency right?)". KAT
Mobile does the same.

## Copies per press

A Flipper encoder builds one upload and its TX loop sends it `encoder.repeat` times; most encoders read a key
file's optional `Repeat` line into that count. KAT sends the same number of copies, and the `Repeat` line where
the reference reads it (`kat-core/src/protocols/tx_copies.rs`):

| Copies | Encoders |
|---|---|
| 1 | CAME Atomo, Hormann HSM / BiSecur, Honda V1, Mercedes V0, Renault V0, Renault V1, Datsun Lada; Ford V1 (the remote's press, three sends with the flags bytes 00, 08, 10, see [Ford V1](ford_v1.md#encoder); ProtoPirate sends its first burst, flags 08, 10 times); Fiat V2 (the remote's press: a wake-up burst and five frames 125 ms apart, see [Fiat V2](fiat_v2.md); doctor-firmware sends 6 frames 2 ms apart); and KAT's own encoders, which send the fob's press once: Chrysler V0 (the frame twice behind one preamble; the references send their payloads A and B twice), the Kia V0 family (the press the recorded remotes send: Kia and Suzuki the frame twice, Mitsubishi twice with the 80-pair repeat, Honda one frame, or two for a trunk or panic long press; the references send their upload 3 times), Honda V6 (the block twice in one frame), Mitsubishi V1 (the wake-up and four copies of the frame), Suzuki TS002 (four copies of the frame), Opel Rolling (three), VW-1 (three), PPA (the remote's frames in one upload: a rolling press's 4 SLOW + 3 FAST, or a static one's 8); and the encoders KAT has not compared with a reference's, whose upload is the whole transmission: Beninca ARC, Cham_Code, Honeywell Sec, Jarolift, X10, Toyota |
| 3 | the gate and home remotes (CAME, Nice FLO, Princeton, Security+ …), BMW, BMW CAS3, Hyundai/Kia RIO, SantaFe 13-16, Sheriff CFM, Mazda V2, Mazda V1 (Mazda V2's upload); and Honda Static, Kia V7, Fiat V0, Ford V0 / V2, Honda V2, Kia V1 / V2 / V6, Mazda V0, Subaru, VAG |
| 4 | Ditec GOL4, Mercedes V1, Mazda Siemens |
| 5 | Allstar Firefly, KeyFinder, KeyFinder2, Tesla Charge, GM |
| 6 | Fiat V1, Kia V5 |
| 7 | Scher-Khan |
| 10 | Proteco |
| 16 | Kia V3/V4 (ProtoPirate's 16 bursts, each with another CRC nibble) |
| 40 | Star Line |

- **Car remotes.** Up to v1.8.7 KAT sent one upload where the references send several: 1 of ProtoPirate's 3 for
  Kia V0, Suzuki V0, Honda Static and Kia V7, 1 of 6 for Kia V5, 1 of 2 for Chrysler V0, 1 of Flipper-ARF's 4 / 5
  for Mazda Siemens / GM, and 1 of 10 for Fiat V0, Ford V0 / V1 / V2, Honda V2, Kia V1 / V2 / V6, Mazda V0, Subaru
  and VAG. For that last group KAT sends 3, not ProtoPirate's 10: ten copies last up to 12 s (a Kia V1 upload
  takes 1.2 s), ProtoPirate's own emulate screen stops at the button's release once 666 ms have passed, and
  doctor-firmware's copies of the same encoders send 3. A key file's `Repeat: 10` gives ProtoPirate's full count.
- **`kat --emit-next`** writes these copies into its file, so a Flipper playing it sends what "Send next code"
  sends. Through 1.38.0 it wrote one upload: for most car remotes a single frame, where the remote itself repeats
  its frame (a 2018 Audi Q3 sends five per press).
- **`Repeat` line.** Loading a key file keeps its `Repeat` line with the capture (and saving it as a key file
  writes it back). Every listed encoder except VAG's and Kia V3/V4's reads it, as their references do; KeeLoq,
  PSA, Porsche Cayenne, Telcoma/Cardin EDGE, Doorbell32 and MARELLI ignore it, as theirs do; Renault V1 (ARF)
  ignores it too, where Flipper-ARF reads it but raises a count below 10 to 10.
  `Repeat: 0` sends nothing, as on a Flipper whose encoder reads the line straight into its count (most of the
  firmwares' encoders); ProtoPirate's encoders, doctor-firmware's Kia V0 and Fiat V2 and Flipper-ARF's Fiat V2
  take 0 as their default count instead, and ProtoPirate caps a larger count at 50, which KAT does not.
  KAT reads the line wherever it is; a Flipper reads a file's lines in order and finds `Repeat` only when every
  line its loader looks for before it is there (Princeton: an optional `Guard_time`), so on such a file it
  ignores the line. A count whose transmission would last past the
  60 s limit is refused like any other.
- **Measured** on the references' C (host builds, `encode` with the default count and `--repeat 1 / 2 / 3 / 5`)
  for KAT's key files of every encoder-capable decode in the test corpus, of KAT's encoder vectors and of
  generated frames (268 files, 99 encoders): KAT's transmission has the reference's airtime (within 1 %, the
  counter KAT advances on each press changes a few bits) at the default count and at every `Repeat` value, for
  every listed encoder; for the ten-copy group the default equals ProtoPirate's `--repeat 3` and
  doctor-firmware's default. Kia V3/V4 ignores `Repeat` in KAT (the C would send its first n bursts). Ford V1
  no longer matches: KAT sends the remote's three sends where the C sends its first burst; the second send is the
  C's burst exactly.


## Checked against the remotes

Every encoder with a recording in the library was compared with the remotes' own presses: in each
recording KAT's decoder finds every frame (where a frame ends is exact), the same decoder finds the frames
in what KAT transmits for that remote, and the two are compared — the frame period inside a press, the
preamble ahead of a frame, the gap behind it and the frames in a press (the ignored test
`sweep_tx_envelope` writes the data). Changed to match the remotes:

| Protocol | The remotes | KAT sent | Now |
|---|---|---|---|
| [Fiat V2](fiat_v2.md) | a frame every 125 ms, five or more a press (FCC filings and every recording); a 53–64 ms wake-up burst ahead on the Maserati and Alfa Romeo fobs | 6 frames 2 ms apart (doctor-firmware's) | a 256-cell wake-up burst, then 5 frames 125 ms apart |
| [VAG](vag.md) Type 4 (Golf 4 era) | 46 preamble pairs ahead of every frame | the A3's 126 | 46; the A3 family keeps 126 |
| [Kia V5](kia_v5.md) | about 4 ms of carrier between the frames of a press | 400 µs: the copies ran into each other, and a receiver read one of six | 4 ms |
| [Ford V0](ford_v0.md) | a frame every 100 ms | 48 ms where two copies met | 100 ms throughout |
| [PSA 2-Button](psa_two_button.md) | the whole press, wake-up carrier included, every 240 ms while held | three frames 7 ms apart behind one wake-up | the press every 240 ms |
| [Kia V3/V4](kia_v3_v4.md) | a 60 ms carrier opening every press, straight into the first preamble | no carrier: the preamble first | the 60 ms carrier first |

Already as the remotes send them: Chrysler V0, Fiat V1, Ford V1, Honda V0 / V1 / V2 / V6, Kia V0 / V1 /
V7 (and V3 / V4 apart from the carrier), the KeeLoq gate remotes, Mazda V0 (wake-up burst included), Mercedes V1, Opel Rolling,
Renault V1, Security+ 2.0, Suzuki TS002, Toyota, VAG Type 1/2 (a 2018 Audi Q3: 214 preamble pairs against
KAT's 219, 7.0 ms between frames against 6.3) and Type 3 (the A3), VW-1. Where KAT sends more frames
than a short press, that is the references' count (a held button sends more).

Different, and not changed (no clear single envelope, or every copy KAT sends is a whole valid frame):

- **Mazda V1 / V2**: a remote sends its preamble once and the data twice, 74 ms apart; KAT sends three whole
  frames, each with its preamble, 257 ms apart.
- **PSA** (older code): the Delphi and Peugeot remotes repeat their frame every 220 to 245 ms; KAT sends
  ProtoPirate's ten copies back to back.
- **Mitsubishi V1**: one remote repeats every 125 ms, another every 67 ms; KAT every 65 ms.
- **BMW**: a frame every 203 ms; KAT every 242 ms.
- **Fiat V2**: the Maserati's frames carry 76 preamble cells, the Alfa Romeo, Jeep and Chrysler fobs' 29
  (KAT sends 29). **Fiat V1**: some remotes open a press with a 382-cell preamble, most do not (KAT does not).

Renault V0 is not compared yet. The remote this list compared it with until 1.44.0, a Kangoo repeating a frame every
28 ms behind a long first preamble, is a [Renault V1](renault_v1.md) remote: up to 1.43.0 Renault V0 misread some of
its frames, the ones Renault V1 lost. The library's one Renault V0 recording is
`renault/more/renault_v1_000r3x.sub`.

## After a transmission

What the references do once they have transmitted a decoded signal (rather than a raw recording):

- **Flipper-ARF and doctor-firmware** (`applications/main/subghz/helpers/subghz_txrx.c`): the encoder's
  `deserialize` builds the upload from the signal's data and, for a rolling code, advances the counter and
  writes the new `Key` (and fields such as `Cnt`) back into that data, so the next transmission of the same
  signal sends the code after. When TX stops, a `SubGhzProtocolTypeDynamic` protocol's data is saved back to
  the file it was loaded from (`subghz_txrx_tx_stop`: "if protocol dynamic then we save the last upload";
  doctor-firmware only when it sent its own data, `tx_from_internal_fff`). Static (fixed-code) protocols are
  not saved back.
- **ProtoPirate** (`scenes/plugins/protopirate_emulate_plugin.c`, car remotes): emulation runs on a saved
  file, which it opens for writing; every button press increments the counter (Renault V0: 8 bits) and writes
  `Cnt` and the pressed `Btn` into the file before transmitting (`emulate_update_data`).

KAT does the same for every encoder transmission — Send next code, Send button…, TX Lock / Unlock / Trunk /
Panic and `:lock` … `:panic` (`src/app/tx.rs`): once the transmission went out (a failed one changes
nothing), the capture holds the frame sent — counter, frame (`data`, `data_extra`), button and check flag, as
a receiver decodes it — while its recorded pulses, name, frequency, preset and metadata stay. The session
autosave keeps it, so the next press, or the next session, sends the code after; exports made afterwards
(`.fob`, Flipper key file) carry the advanced state. Up to v1.6.0 every press sent the same frame, and a
remote made with `:new` worked once after pairing.

- **Presses queued before the first went out** (`:lock 1 1`, Enter held in Send button…) each continue from
  the one queued before them, so they send successive codes; up to v1.34.1 they were all encoded from the
  capture and sent one code several times, which a car ignores. The capture still takes each frame only as
  it goes out.
- **A `.fob` of an advanced capture imports at the frame it had reached.** Its recorded pulses are the first
  press, which decode to the counter the capture started from; up to v1.34.1 the import took that decode,
  and the next press sent a code the car had already seen. The file's frame is kept when it is the same
  remote's later press (same protocol, serial and frame length, a counter the protocol counts as advanced);
  otherwise today's decode of the recording wins, as for any `.fob` an older KAT wrote.

- Only rolling codes change (the counter moved). Fixed codes keep their capture, also after Send button…; so
  do encoders that replay the captured frame because no key verifies it (Fiat V0 sends it byte for byte,
  as the references do).
- **A HiTag2 remote KAT can only replay** (Fiat V1, Fiat V2 and Renault V1 without a verified key, a Fiat
  V2 frame in the FCA fobs' or the Maserati keys' layout, Renault V1 (ARF)) is offered **Replay** only.
  Its encoder sends the captured frame byte for byte whatever button is asked, as the references do, so
  TX Lock / Unlock / Trunk / Panic would not send what they name; `:lock` and the other commands refuse
  it. A key saved in `hitag2_keys.txt`, e.g. by [Recover key (HiTag2)](hitag2_hell.md), verifies theirs
  and brings the commands back. Up to v1.44.1 the commands were offered and sent the captured press.
- **A car command the remote has no button for** is not sent. For a command its protocol has no code for,
  an encoder keeps the captured button (as the references' custom buttons do) or sends the code the
  references give it, which can be another button's: TX Panic on a captured Honda V2 Unlock sent a fresh
  Unlock, and on a Kia V7 it opened the trunk, both reported as Panic. KAT reads the button of the frame it
  built, and when that button is known to do something else it says so instead of sending it ("Not sent: KAT
  knows no Panic button of Honda V2 (it would send Unlock)"). A captured button nobody has a name for is
  sent, and called the captured button. `kat --emit-next --button` and KAT Mobile do the same.
- **A capture whose codes KAT cannot build** (a KeeLoq remote without its key, a FAAC SLH one without its
  seed) is offered no command, and `:lock` and the others refuse it: up to v1.61.0 they sent a frame no
  receiver takes. Replay sends the captured press.
- **Replay** sends the recorded pulses and changes nothing.
- KAT learns the frame sent by reading the upload with the protocol's own decoder (`sent_frame`). Encoder
  state the air does not carry stays the capture's: FAAC SLH's seed, with which the protocol re-reads the
  frame through its key file to get the counter. PSA reports the frame it built
  (`ProtocolDecoder::sent_signal`): a TEA frame only decrypts under the serial "Recover key" found.
  KeeLoq reports its frame too, read with the maker's key the capture names: on air the first key that fits
  names a frame, some frames of a remote also fit another maker's, and the capture then kept that reading's
  counter. So does Mitsubishi V0 for its 61-bit frames, which read as another type.
  KAT's PSA frames end like the genuine fobs' (900 µs, not the references' 1000 µs), so Flipper
  firmwares can read them also when the last bit is 0 ([docs/psa.md](psa.md)).
- Transmitting is refused while `:record` runs: TX stops the receiver, which would end the recording.

## Files

- **`.sub` import** reads `Preset:` (stock names, doctor-firmware's `FM20K` / `FM14K` / `AM101`, short names
  such as `AM650`) and `Custom_preset_module` / `Custom_preset_data`, and keeps them on the capture
  (`Capture::rf_preset`).
- **`.sub` export** (RAW and key file, and `kat --emit-next`) writes the capture's own preset back verbatim,
  unless KAT transmits it with another (an FM-only protocol recorded with an OOK preset is written with its
  FSK preset); otherwise the preset KAT transmits with (`radio::preset::choose_export_preset`). A file KAT
  writes for an FM-only protocol is never OOK. (KAT ≤ 1.4 wrote `FuriHalSubGhzPresetOok270Async` for
  everything; `--emit-next` ≤ 1.37.3 copied the capture's `Preset:` lines and wrote OOK650 when it had none.)
- **`.fob`** adds optional `signal.received_rf` ("AM" / "FM", live captures), `signal.preset`,
  `signal.custom_preset_module`, `signal.custom_preset_data` (hex, as in `.sub`) and an informational
  `signal.tx_modulation` ("2-FSK ±14.28 kHz"). For a live capture KAT persists the preset it chose, so the file
  transmits the same way after re-import. Files from KAT ≤ 1.4 (no such fields) load as before; their protocol's
  primary preset applies.

## Verification

Synthetic only — no hardware in the loop:

- Sample counts are exact (2 per µs); OOK "off" samples are exact zeros; the OOK tone sits at +500 kHz.
- 2-FSK: every sample's phase follows the ideal continuous-phase trajectory within 8-bit quantisation
  (< 0.001 cycles), so there is no phase jump at bit boundaries and no frequency drift; the per-pair average
  frequency is the offset ± deviation within 20 Hz; the envelope is constant.
- Loopback: real IMPORTS frames (Kia V5, Kia V4, Suzuki V0 at FM476; Honda Static at Honda1) and a Ford V1 frame
  (F4) are re-encoded, transmitted as 2-FSK on the offset, shifted back to the carrier and fed through KAT's
  receive-side `FmDemodulator` (no noise) and the registry: every one decodes with the original serial.
- The TX stream's buffer/zero filling and completion rule are unit-tested with simulated libhackrf callbacks.
- After a transmission (`src/app/tx.rs` tests): every rolling-code remote `:new` creates, and the IMPORTS car
  key files (Kia V0 / V2 / V5 / V6, VAG), send a new counter on each of three presses once the frame sent is
  kept; fixed codes keep their capture. PSA's reported frame equals the decode of its upload where that
  decodes, and two presses from the TEA fob's first frame give the fob's own later frame.

Over the air (v1.8.4 on): a Flipper Zero next to the HackRF streams what it receives (`subghz rx_raw`) and
the stream is decoded with the firmwares' decoders (host builds of the unmodified C) and KAT. What that showed:

- The Flipper's receiver drops the first ~40 ms of every transmission while its gain settles, with or without
  100 ms of carrier-off before the first pulse; a 50 ms carrier lead-in is absorbed instead, and every pulse
  after it arrives. The first copy of a short upload is therefore luck on that receiver (Mazda V2: 2–3 of 3
  copies per press), the later copies always arrive. KAT sends uploads as the references do, without a lead-in.
- A replayed capture carries its recording's pulse skew, and the receiver adds its own: the LDV Ford V3 EU
  frame, recorded with 513 µs HIGHs for 480, arrives with 545 µs ones, past the decoder's 60 µs tolerance, so
  no firmware reads that replay (nor KAT) although every one reads the file. A Flipper replaying the RAW file
  would send the same pulses.
- 315 MHz reception on the rig is marginal (pulses stretched by up to 120 µs).

Not verified: the HackRF's actual RF output (spectrum, LO leakage level, power at each TX setting), libhackrf's
callback timing on real hardware, and reception by a car.
