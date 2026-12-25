# KAT Protocol Documentation

This folder describes how each keyfob and gate/garage remote protocol supported by KAT works. Each document corresponds to a decoder/encoder in [kat-core](https://github.com/KaraZajac/kat-core), the library KAT, KAT-GUI and KAT Mobile share: `kat-core/src/protocols/` is its folder `src/protocols/`.

**The site:** [kat.karazajac.io](https://kat.karazajac.io) is built from this folder by `build.mjs`: every Markdown file becomes a page, and around the protocol pages it builds a reference work from the files in `data/`: a box of facts beside each protocol (`data/protocols.json`, written by kat-core's own test `site_data`), the recordings KAT reads with it and the FCC IDs tied to it (`data/captures.json`, `data/fcc.json`), and the tables [Protocols](https://kat.karazajac.io/protocols.html), [Makes](https://kat.karazajac.io/makes.html), [Recordings](https://kat.karazajac.io/captures.html), [FCC IDs](https://kat.karazajac.io/fcc.html) and [Coverage](https://kat.karazajac.io/coverage.html). `scripts/site_data.py` regenerates the data; `data/taxonomy.json` (which protocols, folders and catalogue makes belong to a make's page) is written by hand. Three pages are about the reference work itself: [glossary.md](glossary.md), [recording.md](recording.md) (which Flipper preset holds which signal, and how to check a recording) and [about.md](about.md) (where the facts come from and how sure each kind of statement is).

**Radio and app features:** [radio.md](radio.md) (receive pipeline, IQ recordings, `:record`, frequency hopping, RTL-SDR tuners, SoapySDR radios, several radios at once), [flipper_radio.md](flipper_radio.md) (a Flipper Zero on USB as the radio: `rx_raw` read as a stream, transmissions played with `tx_from_file`), [transmit.md](transmit.md) (OOK / 2-FSK transmit, per-protocol presets and deviations, TX power), [session.md](session.md) (session autosave and saved-fob matching), [analyze.md](analyze.md) (Analyze: what a capture is, decoded or not: OOK or FSK, pulse widths, TE, line coding, frames, a trial decode of the bits), [timing_analysis.md](timing_analysis.md) (its comparison with the protocol's timing, ProtoPirate's Timing Tuner), [compare.md](compare.md) (Compare: the frames of one remote's presses lined up, and what each bit does: fixed, counter, button, no pattern), [add_manually.md](add_manually.md) (`:new`: new gate / garage remotes of 113 Flipper-ARF / doctor-firmware / RogueMaster / FoxFW types, and the signal menu's "Send button…"), [hitag2_hell.md](hitag2_hell.md) (Recover key (HiTag2): the HiTag2 Hell attack for Fiat V1 / Renault V1 / Fiat V2 remotes, and the `hitag2_keys.txt` key file).

**Capture/encode model:** Decoded signals expose optional `extra` (e.g. VAG: Key2 + type + key index + counter high byte; protocols with frames longer than 64 bits keep the remaining bits there). When present, the app stores it in `Capture.data_extra` (persisted in `.fob` as `signal.data_extra`) so retransmit can encode from the capture without decoder instance state. See [vag.md](vag.md) for the VAG encode-from-capture flow.

**Flipper key files:** [flipper_key_files.md](flipper_key_files.md) — loading and saving decoded keys (`Protocol` / `Bit` / `Key` `.sub` files, as ProtoPirate and Flipper-ARF save every decode): the name and lines each protocol writes, and what loads.

**Unread recordings:** [unidentified_captures.md](unidentified_captures.md) — every recording in `IMPORTS/` that KAT reads nothing from: what each holds, why (most were made with a preset that cannot hold the remote's signal), what the remote sends according to its FCC filing, and what to record it with.

| Protocol | Rust module | Doc |
|----------|-------------|-----|
| Kia V0 (+ Suzuki V0, Honda V0, Mitsubishi V0 frame types) | `kia_v0.rs` | [kia_v0.md](kia_v0.md) |
| Kia V1 | `kia_v1.rs` | [kia_v1.md](kia_v1.md) |
| Kia V2 | `kia_v2.rs` | [kia_v2.md](kia_v2.md) |
| Kia V3/V4 | `kia_v3_v4.rs` | [kia_v3_v4.md](kia_v3_v4.md) |
| Kia V5 | `kia_v5.rs` | [kia_v5.md](kia_v5.md) |
| Kia V6 | `kia_v6.rs` | [kia_v6.md](kia_v6.md) |
| Kia V7 | `kia_v7.rs` | [kia_v7.md](kia_v7.md) |
| Ford V0 | `ford_v0.rs` | [ford_v0.md](ford_v0.md) |
| Ford V1 | `ford_v1.rs` | [ford_v1.md](ford_v1.md) |
| Ford V1 (JLR) | `ford_v1.rs` | [ford_v1_jlr.md](ford_v1_jlr.md) |
| JLR V2 (2023 Land Rover Defender, 2021 Range Rover Velar) | `jlr_v2.rs` | [jlr_v2.md](jlr_v2.md) |
| Ford V2 | `ford_v2.rs` | [ford_v2.md](ford_v2.md) |
| Ford V3 | `ford_v3.rs` | [ford_v3.md](ford_v3.md) |
| Honda Static | `honda_static.rs` | [honda_static.md](honda_static.md) |
| Honda V5 | `honda_v5.rs` | [honda_v5.md](honda_v5.md) |
| Honda V1 | `honda_v1.rs` | [honda_v1.md](honda_v1.md) |
| Honda V2 (formerly Land Rover V0) | `honda_v2.rs` | [honda_v2.md](honda_v2.md) |
| Chrysler V0 | `chrysler_v0.rs` | [chrysler_v0.md](chrysler_v0.md) |
| GM (Chevrolet/Buick/GMC/Cadillac) | `gm.rs` | [gm.md](gm.md) |
| Subaru | `subaru.rs` | [subaru.md](subaru.md) |
| Subaru V1 (US 2012-2019 remote-head key) | `subaru_v1.rs` | [subaru_v1.md](subaru_v1.md) |
| Subaru V2 (an Australian 433.92 MHz remote-head key and a 314.35 MHz 2016 BRZ key, decode-only) | `subaru_v2.rs` | [subaru_v2.md](subaru_v2.md) |
| Toyota | `toyota.rs` | [toyota.md](toyota.md) |
| VAG | `vag.rs` | [vag.md](vag.md) |
| Fiat V0 | `fiat_v0.rs` | [fiat_v0.md](fiat_v0.md) |
| Fiat V1 | `fiat_v1.rs` | [fiat_v1.md](fiat_v1.md) |
| MARELLI (key files) | `fiat_marelli.rs` | [fiat_marelli.md](fiat_marelli.md) |
| Fiat V2 (FCA: Fiat/Chrysler/Jeep) | `fiat_v2.rs` | [fiat_v2.md](fiat_v2.md) |
| Renault V0 | `renault_v0.rs` | [renault_v0.md](renault_v0.md) |
| Renault V1 (HITAG2) | `renault_v1.rs` | [renault_v1.md](renault_v1.md) |
| Renault V1 (ARF) — Flipper-ARF type-table frames | `renault_v1_arf.rs` | [renault_v1_arf.md](renault_v1_arf.md) |
| Mazda V0 | `mazda_v0.rs` | [mazda_v0.md](mazda_v0.md) |
| Mazda Siemens | `mazda_siemens.rs` | [mazda_siemens.md](mazda_siemens.md) |
| Mazda V2 | `mazda_v2.rs` | [mazda_v2.md](mazda_v2.md) |
| Mitsubishi V0 | `mitsubishi_v0.rs` | [mitsubishi_v0.md](mitsubishi_v0.md) |
| Land Rover RKE (**not registered** — ARF never registers it) | `land_rover_rke.rs` | [land_rover_rke.md](land_rover_rke.md) |
| BMW | `bmw.rs` | [bmw.md](bmw.md) |
| Mercedes V0 | `mercedes_v0.rs` | [mercedes_v0.md](mercedes_v0.md) |
| Mercedes V1 | `mercedes_v1.rs` | [mercedes_v1.md](mercedes_v1.md) |
| Opel V1 | `opel_v1.rs` | [opel_v1.md](opel_v1.md) |
| Datsun Lada | `datsun_lada.rs` | [datsun_lada.md](datsun_lada.md) |
| VAG Polo (FoxFW, decode only; the VW Atlas 2020 is KAT's addition) | `vag_polo.rs` | [vag_polo.md](vag_polo.md) |
| Chevrolet V0 (FoxFW, decode only; the whole GM 433 MHz family) | `chevrolet_v0.rs` | [chevrolet_v0.md](chevrolet_v0.md) |
| Tesla Charge (FoxFW) | `tesla_charge.rs` | [tesla_charge.md](tesla_charge.md) |
| Hyundai/Kia RIO (FoxFW) | `hyundai_kia_rio.rs` | [hyundai_kia_rio.md](hyundai_kia_rio.md) |
| SantaFe 13-16 (FoxFW) | `santa_fe.rs` | [santa_fe.md](santa_fe.md) |
| Hitag2 (FoxFW, decode only) | `hitag2_rke.rs` | [hitag2_rke.md](hitag2_rke.md) |
| Nidec RKE (FoxFW, decode only) | `nidec_rke.rs` | [nidec_rke.md](nidec_rke.md) |
| Renault/xHorse V4 (FoxFW, decode only) | `renault_v4.rs` | [renault_v4.md](renault_v4.md) |
| Fiat Ducato V0 (FoxFW, decode only) | `ducato_v0.rs` | [ducato_v0.md](ducato_v0.md) |
| Renault V2 (FoxFW, decode only) | `renault_v2.rs` | [renault_v2.md](renault_v2.md) |
| Opel V0 (FoxFW, decode only) | `opel_v0.rs` | [opel_v0.md](opel_v0.md) |
| Honda V4 (FoxFW, decode only) | `honda_v4.rs` | [honda_v4.md](honda_v4.md) |
| Honda V7 (FoxFW, decode only) | `honda_v7.rs` | [honda_v7.md](honda_v7.md) |
| Honda V9 (FoxFW, decode only) | `honda_v9.rs` | [honda_v9.md](honda_v9.md) |
| HondaV2&V3 (FoxFW, decode only) | `honda_v2_v3.rs` | [honda_v2_v3.md](honda_v2_v3.md) |
| Honda V10 (FoxFW, decode only) | `honda_v10.rs` | [honda_v10.md](honda_v10.md) |
| Honda V6 (KAT's own decoder and replay encoder; the name is FoxFW's) | `honda_v6.rs` | [honda_v6.md](honda_v6.md) |
| Kia Mobis (KAT's own decoder, decode only) | `kia_mobis.rs` | [kia_mobis.md](kia_mobis.md) |
| Kia Denso (KAT's own decoder, decode only) | `kia_denso.rs` | [kia_denso.md](kia_denso.md) |
| Kia Forte (KAT's own decoder, decode only) | `kia_forte.rs` | [kia_forte.md](kia_forte.md) |
| GM RFA (KAT's own decoder, decode only) | `gm_rfa.rs` | [gm_rfa.md](gm_rfa.md) |
| Isuzu Rolling (KAT's own decoder, decode only) | `isuzu_rolling.rs` | [isuzu_rolling.md](isuzu_rolling.md) |
| Isuzu Static (KAT's own decoder, decode only) | `isuzu_static.rs` | [isuzu_static.md](isuzu_static.md) |
| Suzuki TS002 (KAT's own decoder and encoder) | `suzuki_ts002.rs` | [suzuki_ts002.md](suzuki_ts002.md) |
| Opel Rolling (KAT's own decoder and encoder) | `opel_rolling.rs` | [opel_rolling.md](opel_rolling.md) |
| Renault 1-Button (KAT's own decoder, decode only) | `renault_one_button.rs` | [renault_one_button.md](renault_one_button.md) |
| Volvo S40 (KAT's own decoder, decode only) | `volvo_s40.rs` | [volvo_s40.md](volvo_s40.md) |
| Lexus UX (KAT's own decoder, decode only) | `lexus_ux.rs` | [lexus_ux.md](lexus_ux.md) |
| PSA 2-Button (KAT's own decoder, decode only) | `psa_two_button.rs` | [psa_two_button.md](psa_two_button.md) |
| VW-1 (KAT's own decoder and encoder) | `vw_1.rs` | [vw_1.md](vw_1.md) |
| Mitsubishi V1 (FoxFW; any fob, replay encoder) | `mitsubishi_v1.rs` | [mitsubishi_v1.md](mitsubishi_v1.md) |
| LDV V0 (FoxFW, decode only) | `ldv_v0.rs` | [ldv_v0.md](ldv_v0.md) |
| Lexus V0 (FoxFW, decode only) | `lexus_v0.rs` | [lexus_v0.md](lexus_v0.md) |
| Mazda V1 (FoxFW; replay encoder) | `mazda_v1.rs` | [mazda_v1.md](mazda_v1.md) |
| Nissan V0 (FoxFW, decode only) | `nissan_v0.rs` | [nissan_v0.md](nissan_v0.md) |
| Toyota (FoxFW, decode only) | `toyota_foxfw.rs` | [toyota_foxfw.md](toyota_foxfw.md) |
| BMW V2 (FoxFW, decode only) | `bmw_v2.rs` | [bmw_v2.md](bmw_v2.md) |
| BMW/Mini V3 (FoxFW, decode only) | `bmw_v3.rs` | [bmw_v3.md](bmw_v3.md) |
| Audi V3 (FoxFW, decode only) | `audi_v3.rs` | [audi_v3.md](audi_v3.md) |
| BMW CAS3 (FoxFW) | `bmw_cas3.rs` | [bmw_cas3.md](bmw_cas3.md) |
| Porsche Cayenne | `porsche_cayenne.rs` | [porsche_cayenne.md](porsche_cayenne.md) |
| Scher-Khan | `scher_khan.rs` | [scher_khan.md](scher_khan.md) |
| Star Line | `star_line.rs` | [star_line.md](star_line.md) |
| Sheriff CFM (car alarm) | `sheriff_cfm.rs` | [sheriff_cfm.md](sheriff_cfm.md) |
| KeeLoq (gates, garage doors, alarms) | `keeloq.rs` | [keeloq.md](keeloq.md) |
| PSA | `psa.rs` | [psa.md](psa.md) |
| Audi (experimental, Pandora RE — **not registered**) | `audi.rs` | [audi.md](audi.md) |
| Mazda Infinity (experimental, Pandora RE — **not registered**) | `mazda_infinity.rs` | [mazda_infinity.md](mazda_infinity.md) |
| Hyundai (experimental, Pandora RE — **not registered**) | `hyundai.rs` | [hyundai.md](hyundai.md) |
| KeeLoq generic (fallback) | `keeloq_generic.rs` | [keeloq_generic.md](keeloq_generic.md) |

### Garage door, gate, barrier and shutter remotes

Ported from Flipper-ARF's garage app (`applications/system/subghz_garage/protocols/`) and doctor-firmware, and from Momentum and RogueMaster for Hörmann BiSecur and Cardin S508; registered after every car protocol, most strongly gated first. Shared helpers: `g1_common.rs` … `g6_common.rs`, `f_common.rs`.

| Protocol | Rust module | Doc |
|----------|-------------|-----|
| Beninca ARC | `beninca_arc.rs` | [beninca_arc.md](beninca_arc.md) |
| KingGates Stylo4k | `kinggates_stylo_4k.rs` | [kinggates_stylo_4k.md](kinggates_stylo_4k.md) |
| Jarolift | `jarolift.rs` | [jarolift.md](jarolift.md) |
| Faac SLH | `faac_slh.rs` | [faac_slh.md](faac_slh.md) |
| Security+ 2.0 | `secplus_v2.rs` | [secplus_v2.md](secplus_v2.md) |
| Somfy Keytis | `somfy_keytis.rs` | [somfy_keytis.md](somfy_keytis.md) |
| Somfy Telis | `somfy_telis.rs` | [somfy_telis.md](somfy_telis.md) |
| Security+ 1.0 | `secplus_v1.rs` | [secplus_v1.md](secplus_v1.md) |
| Alutech AT-4N | `alutech_at_4n.rs` | [alutech_at_4n.md](alutech_at_4n.md) |
| Nice FloR-S / Nice One | `nice_flor_s.rs` | [nice_flor_s.md](nice_flor_s.md) |
| Ditec GOL4 | `ditec_gol4.rs` | [ditec_gol4.md](ditec_gol4.md) |
| CAME Atomo | `came_atomo.rs` | [came_atomo.md](came_atomo.md) |
| Power Smart | `power_smart.rs` | [power_smart.md](power_smart.md) |
| Urmet | `urmet.rs` | [urmet.md](urmet.md) |
| Revers RB2 | `revers_rb2.rs` | [revers_rb2.md](revers_rb2.md) |
| Telcoma/Cardin EDGE | `telcoma_edge.rs` | [telcoma_edge.md](telcoma_edge.md) |
| Phoenix V2 | `phoenix_v2.rs` | [phoenix_v2.md](phoenix_v2.md) |
| Dooya | `dooya.rs` | [dooya.md](dooya.md) |
| Roger | `roger.rs` | [roger.md](roger.md) |
| Hay21 | `hay21.rs` | [hay21.md](hay21.md) |
| Allstar Firefly | `allstar_firefly.rs` | [allstar_firefly.md](allstar_firefly.md) |
| Marantec | `marantec.rs` | [marantec.md](marantec.md) |
| Hörmann HSM | `hormann.rs` | [hormann.md](hormann.md) |
| Nero Radio | `nero_radio.rs` | [nero_radio.md](nero_radio.md) |
| Nero Sketch | `nero_sketch.rs` | [nero_sketch.md](nero_sketch.md) |
| iDo 117/111 | `ido.rs` | [ido.md](ido.md) |
| Dickert MAHS | `dickert_mahs.rs` | [dickert_mahs.md](dickert_mahs.md) |
| Doitrand | `doitrand.rs` | [doitrand.md](doitrand.md) |
| Mastercode | `mastercode.rs` | [mastercode.md](mastercode.md) |
| Marantec24 | `marantec24.rs` | [marantec24.md](marantec24.md) |
| Clemsa | `clemsa.rs` | [clemsa.md](clemsa.md) |
| BETT | `bett.rs` | [bett.md](bett.md) |
| Elplast | `elplast.rs` | [elplast.md](elplast.md) |
| Ansonic | `ansonic.rs` | [ansonic.md](ansonic.md) |
| Hörmann BiSecur (Momentum / RogueMaster) | `hormann_bisecur.rs` | [hormann_bisecur.md](hormann_bisecur.md) |
| GangQi | `gangqi.rs` | [gangqi.md](gangqi.md) |
| Hollarm | `hollarm.rs` | [hollarm.md](hollarm.md) |
| Cardin S508 (RogueMaster) | `cardin_s508.rs` | [cardin_s508.md](cardin_s508.md) |
| Freezer (RogueMaster) | `freezer.rs` | [freezer.md](freezer.md) |
| Faac TM (RogueMaster) | `faac_tm.rs` | [faac_tm.md](faac_tm.md) |
| Proteco (RogueMaster) | `proteco.rs` | [proteco.md](proteco.md) |
| BelKorn (RogueMaster, FoxFW) | `belkorn.rs` | [belkorn.md](belkorn.md) |
| PPA (Unleashed) | `ppa.rs` | [ppa.md](ppa.md) |
| Magellan (Paradox sensors) | `magellan.rs` | [magellan.md](magellan.md) |
| X10 | `x10.rs` | [x10.md](x10.md) |
| Legrand | `legrand.rs` | [legrand.md](legrand.md) |
| Doorbell32 | `doorbell32.rs` | [doorbell32.md](doorbell32.md) |
| Intertechno V3 | `intertechno_v3.rs` | [intertechno_v3.md](intertechno_v3.md) |
| KeyFinder | `keyfinder.rs` | [keyfinder.md](keyfinder.md) |
| Feron | `feron.rs` | [feron.md](feron.md) |
| KeyFinder2 | `keyfinder2.rs` | [keyfinder2.md](keyfinder2.md) |
| Honeywell Sec | `honeywell.rs` | [honeywell.md](honeywell.md) |
| Honeywell | `honeywell_wdb.rs` | [honeywell_wdb.md](honeywell_wdb.md) |
| Treadmill37 | `treadmill37.rs` | [treadmill37.md](treadmill37.md) |
| Nord ICE | `nord_ice.rs` | [nord_ice.md](nord_ice.md) |
| Holtek | `holtek.rs` | [holtek.md](holtek.md) |
| CAME TWEE | `came_twee.rs` | [came_twee.md](came_twee.md) |
| MegaCode | `megacode.rs` | [megacode.md](megacode.md) |
| Chamberlain Code (Cham_Code; Cham_Tristate — KAT's own 3-position DIP extension) | `chamberlain_code.rs` | [chamberlain_code.md](chamberlain_code.md) |
| GateTX | `gate_tx.rs` | [gate_tx.md](gate_tx.md) |
| Holtek HT12X | `holtek_ht12x.rs` | [holtek_ht12x.md](holtek_ht12x.md) |
| HT680 (KAT's own decoder, decode only) | `ht680.rs` | [ht680.md](ht680.md) |
| CAME | `came.rs` | [came.md](came.md) |
| Prastel | `prastel.rs` | [prastel.md](prastel.md) |
| Nice FLO | `nice_flo.rs` | [nice_flo.md](nice_flo.md) |
| Linear | `linear.rs` | [linear.md](linear.md) |
| Linear Delta3 | `linear_delta3.rs` | [linear_delta3.md](linear_delta3.md) |
| SMC5326 | `smc5326.rs` | [smc5326.md](smc5326.md) |
| Princeton (PT2262 / EV1527) | `princeton.rs` | [princeton.md](princeton.md) |

### Receive-only remotes from rtl_433

Ports of [rtl_433](https://github.com/merbanan/rtl_433) decoders (`src/devices/`) for remotes no Flipper firmware decoded; receive only, registered last. FoxFW has since ported five of them (Alps FWB1U545, Continental KR5V2X, Compustar 1WG3R, Astrostart 2000, Audiovox PRO-OE3B) with encoders that refuse every file; KAT saves and loads FoxFW's key files for those five. They share one exact port of rtl_433's receive chain, `kat-core/src/protocols/rtl433/`: the pulse detector, the pulse slicers (PWM, PPM, Manchester zero-bit, PIWM_DC, PCM) and the bit buffer, run over KAT's level/duration stream. A frame one of them reads is held back and reported only if no Flipper decoder reads the signal, and their hits reset only the rtl_433 ports (rtl_433 runs its devices independently): the Audiovox-PROOE3B port's weak checks also fit GateTX and Princeton frames, and before v1.8.7 its hit reset every decoder on the pulse those two needed, so such remotes were listed as Audiovox and never as GateTX / Princeton.

| Protocol | Rust module | Doc |
|----------|-------------|-----|
| Alps FWB1U545 | `alps_fwb1u545.rs` | [alps_fwb1u545.md](alps_fwb1u545.md) |
| Continental KR5V2X | `continental_kr5v2x.rs` | [continental_kr5v2x.md](continental_kr5v2x.md) |
| Honda KR5V2X/1X | `honda_kr5v2x1x.rs` | [honda_kr5v2x1x.md](honda_kr5v2x1x.md) |
| Siemens 5WY72XX | `siemens_5wy72xx.rs` | [siemens_5wy72xx.md](siemens_5wy72xx.md) |
| Chrysler car remote (315 MHz) | `chrysler_car_remote.rs` | [chrysler_car_remote.md](chrysler_car_remote.md) |
| Opel Mokka | `opel_mokka.rs` | [opel_mokka.md](opel_mokka.md) |
| MIC 6SC2 | `mic6sc2.rs` | [mic6sc2.md](mic6sc2.md) |
| Code Alarm FRDPC2002 | `code_alarm_frdpc2002.rs` | [code_alarm_frdpc2002.md](code_alarm_frdpc2002.md) |
| Compustar 1WG3R | `compustar_1wg3r.rs` | [compustar_1wg3r.md](compustar_1wg3r.md) |
| Astrostart 2000 | `astrostart_2000.rs` | [astrostart_2000.md](astrostart_2000.md) |
| Audiovox PRO-OE3B | `audiovox_pro_oe3b.rs` | [audiovox_pro_oe3b.md](audiovox_pro_oe3b.md) |
| Microchip HCS361 (KeeLoq) | `microchip_hcs361.rs` | [microchip_hcs361.md](microchip_hcs361.md) |
| Microchip HCS362 (KeeLoq) | `microchip_hcs362.rs` | [microchip_hcs362.md](microchip_hcs362.md) |
| Cardin S466-TX2 (27.195 MHz garage remote) | `cardin_s466.rs` | [cardin_s466.md](cardin_s466.md) |
| Elero (blinds, awnings) | `elero.rs` | [elero.md](elero.md) |
| Somfy io-homecontrol | `somfy_iohc.rs` | [somfy_iohc.md](somfy_iohc.md) |
| RojaFlex (shutters) | `rojaflex.rs` | [rojaflex.md](rojaflex.md) |
| Markisol (not registered) | `markisol.rs` | [markisol.md](markisol.md) |

rtl_433 decoders KAT does not duplicate (an existing decoder reads the same frames): [Ford-CarRemote → Ford V0](ford_car_remote.md), [Nidec-OUCG8D and Honda-CarRemote → Honda V0](nidec_oucg8d.md), [Akhan-100F14 → Princeton](akhan_100f14.md); rtl_433's GM-ABO1502T reads the frames of [GM](gm.md) with the same fields.

**Add Manually** (new remotes of a chosen type): see [add_manually.md](add_manually.md).

**Shared cipher modules:** `hitag2.rs` (HITAG2 keystream/authenticator, used by Fiat V1 and Renault V1), `aut64.rs`, `keeloq_common.rs`.

**Not registered (mirrors the references):** Audi, Mazda Infinity and Hyundai (Pandora-firmware reverse engineering, shipped disabled by ARF) and Land Rover RKE (an ARF helper that is never registered) are ported and tested but kept out of KAT's registry, exactly as ARF does, and so is Markisol, which rtl_433 ships disabled for its false positives; each is a one-line change in `ProtocolRegistry::new()` to enable. Retired: **BMW CAS4** (ARF replaced it with **BMW**), **Porsche Touareg** (ProtoPirate removed it; same frame as Porsche Cayenne), **Suzuki** (ProtoPirate folded it into Kia V0) and **PSA2** (PSA decodes those frames).

**KeeLoq generic** is not a registered decoder; it runs when no protocol matches and tries KeeLoq with every keystore manufacturer key (using `keeloq_common`). Successful decodes appear as **Keeloq (*keystore name*)**.

Implementations are aligned with the ProtoPirate reference in `REFERENCES/ProtoPirate/protocols/`.
