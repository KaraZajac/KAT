# Changelog

All notable changes to KAT are documented here.

## [2.5.2] - 2026-12-31

KAT hears more exactly next to a strong key: one signal for it, and the weaker key beside it. The decoders are as in 2.5.1
(kat-core 2.5.2). [KAT Mobile 2.5.2](https://github.com/KaraZajac/KAT-Mobile/releases/tag/v2.5.2), the Android app, works with
more RTL-SDR dongles.

### Fixed

- **A key close to the receiver gives one signal in the list, not several.** KAT also listed weak echoes of it on other
  frequencies as unknown signals. They are recognised now and left out ([Radio](docs/radio.md)). A capture by sdebby in the
  [FOB Research Library](https://github.com/KaraZajac/FOB_Research_Library/pull/2) showed the fault: it held such an echo.
- **A weaker key pressed while a strong one is on is received**, also when their frequencies are close: within some 400 kHz
  it was mostly lost, or came out as a second copy of the strong one.

## [2.5.1] - 2026-12-26

KAT is as in 2.5.0, and so are its decoders (kat-core 2.5.1): KAT, KAT-GUI, KAT Mobile and kat-core keep one version number.
[KAT Mobile 2.5.1](https://github.com/KaraZajac/KAT-Mobile/releases/tag/v2.5.1), the Android app, runs on 32-bit phones too,
as many small phones with Android Go are.

## [2.5.0] - 2026-12-26

The key of a 2019 Hyundai Ioniq is read (kat-core 2.5.0), and KAT finds and installs its updates where GitHub's API refuses.

### Added

- **The key of a 2019 Hyundai Ioniq is read** (Europe, 433.92 MHz, 2-FSK), by [Kia Mobis](docs/kia_mobis.md): the counter, the
  button and whether the check holds; decode only. The presses came from sdebby, through the
  [FOB Research Library](https://github.com/KaraZajac/FOB_Research_Library). They also say which button is which: 1 Lock and
  2 Unlock, as KAT took them to be on the Kia keys this decoder reads, and 7 Trunk.

### Fixed

- Kia Mobis finds presses it missed: a Kia Niro's and a Kia Sportage's recording give all ten.
- **The check for a new version, and the update, work where GitHub's API refuses**, as it does once 60 questions an hour have
  come from one address: in an office, on a mobile network. KAT then asks GitHub's website.
- Newer versions of two libraries with known faults, serde_json and anyhow. KAT was not open to them: a file made to crash
  serde_json is read as any other.

## [2.4.0] - 2026-12-26

KAT is as in 2.3.1, and so are its decoders (kat-core 2.4.0): KAT, KAT-GUI, KAT Mobile and kat-core keep one version number.
[KAT Mobile 2.4.0](https://github.com/KaraZajac/KAT-Mobile/releases/tag/v2.4.0), the Android app, shows and controls a
Flipper's screen and installs KAT Pocket Remote over Bluetooth.

## [2.3.1] - 2026-12-26

Hopping goes on where a receiver hears noise all the time (kat-core 2.3.1).

### Fixed

- **`:hop` no longer stays on one frequency for good where noise keeps the squelch open**, as at a high gain
  ([kat-core#1](https://github.com/KaraZajac/kat-core/pull/1)): with 32 dB of LNA and of VGA gain a HackRF One never left 390
  MHz. A signal that nothing decodes holds a frequency for four seconds at most, or for the dwell if that is longer. After a
  decode KAT stays for 50 dwells, as before.

## [2.3.0] - 2026-12-25

KAT is as in 2.2.0, and so are its decoders (kat-core 2.3.0): KAT, KAT-GUI, KAT Mobile and kat-core keep one version number.
[KAT-GUI 2.3.0](https://github.com/KaraZajac/KAT-GUI/releases/tag/v2.3.0), the desktop interface, records a key button by
button and tells what it finds in a signal no decoder reads.

## [2.2.0] - 2026-12-24

A Kia V0 press is no longer read as a Peugeot remote's as well, and Analyze compares a HondaV2&V3 recording of the V3 kind with
its own timing. Everything else is as in 2.1.0 (kat-core 2.2.0).

### Fixed

- **PSA: other remotes' presses are no longer read as Peugeot ones.** doctor-firmware's machine completes a frame at the 80th
  bit, whatever follows, and 6 of 400 made-up Kia V0 presses were read so: they passed the four-bit XOR checksum, with a
  serial, a button and a counter of their own. A frame whose Manchester goes on past its 80th bit is no PSA frame now
  ([psa.md](docs/psa.md#decoder)). A damaged press in `IMPORTS/psa/peugeot_307_open.sub`, cut off by the next one's preamble,
  is no longer listed.
- **Analyze: HondaV2&V3's V3 kind** (250/500 µs) is compared with its own timing, not with V2's (96/192 µs).

### Known issues

- Ford V3's EU frame has no check, and also reads a few Suzuki V0 presses (6 of 200 made-up ones). Nothing found in a genuine
  Ford frame tells them apart ([ford_v3.md](docs/ford_v3.md#validation)).

## [2.1.0] - 2026-12-24

A Subaru key recorded with an FSK preset is read, and so is the button that was pressed. Everything else is as in 2.0.1.

### Added

- **Subaru V2: the button is read.** KAT shows Lock, Unlock or Trunk for these keys: that byte of the frame is sent in clear.
  The counter is not read, it is in the encrypted part ([subaru_v2.md](docs/subaru_v2.md#buttons)).

### Fixed

- **Subaru V2: a recording of a 2-FSK key is read.** A 2016 Subaru BRZ's Denso smart key (FCC ID HYQ14AHC, North America)
  sends Subaru V2 at 314.35 MHz with 2-FSK, and KAT listed the protocol for on-off keying only, so a `.sub` recorded with an
  FSK preset read nothing ([subaru_v2.md](docs/subaru_v2.md#validation)). This was the "unidentified format" of that key on
  the Subaru V1 page. Its recordings also show that the number KAT reads is the key's own: the two keys recorded so far
  have different ones. The site's coverage lists the key, which the parts catalogues give for 2014–2018 Subarus, as read.

## [2.0.1] - 2026-12-24

Recover key no longer takes the graphics card where the CPU is the faster of the two. Everything else is as in 2.0.0.

### Changed

- **Recover key uses the faster of graphics card and CPU** (HiTag2 and KeeLoq). KAT took the graphics card whenever there was
  one, but one that is built into the processor can be the slower of the two: a whole HiTag2 search takes an Intel UHD 630
  over an hour and the CPU of the same laptop 20 minutes. A search now times both for a few seconds, trying keys all the
  while, and goes on with the faster one; the progress line says which, and `--keeloq-bf` prints both speeds
  ([hitag2_hell.md](docs/hitag2_hell.md#the-faster-of-the-two)). `KAT_GPU_BACKEND=vulkan` keeps a search on the card.

## [2.0.0] - 2026-12-24

KAT is a family of programs on one library now, and they carry one version number: KAT itself, the new
[KAT-GUI](https://github.com/KaraZajac/KAT-GUI), which shows signals in a window the way a logic analyzer does,
[KAT Mobile](https://github.com/KaraZajac/KAT-Mobile), and [kat-core](https://github.com/KaraZajac/kat-core), which holds
the decoders and radios. In KAT, the checksums of eight more protocols are checked, almost twice as many BMW FZV presses
are read, and a long bug hunt went through sending, receiving, files and key recovery.

### Added

- **Recordings of a 2013 Mercedes-Benz Vito key**, from the key specialist
  (`IMPORTS/mercedes/more/2013_mercedes_vito_unlock_01.sub` to `_10.sub`): ten saved Unlock presses of
  one key, all read as Mercedes V1 ([mercedes_v1.md](docs/mercedes_v1.md#validation)).
- **More of the key specialist's recordings:** an FCA fob of 2018 or later, make and model not given
  (`IMPORTS/fiat/more/fca_fob_*`: one Lock, 10 Unlock and 10 Trunk presses, Fiat V2 in the newer FCA fobs'
  layout), a Citroën key saved with two receive presets (`IMPORTS/psa/more/citroen_key_*`: F4's decrypts, F3's
  does not; [psa.md](docs/psa.md#rf)) and a VW Transporter T5 key (`IMPORTS/vag/more/vw_transporter_t5_unlock.sub`,
  VAG Type 2).

- **Mazda V1 and V2: the frame's checksum is checked.** The references say these frames have none. Sixteen of their bits
  are a CRC-16, found by KAT-GUI's checksum finder; it holds in all 5,730 frames of the 28 Mazda recordings. A damaged
  Mazda V2 frame says FAIL now, and noise that only begins like a Mazda V1 frame is no longer listed
  ([mazda_v2.md](docs/mazda_v2.md#checksum)).
- **Four more protocols whose frames KAT thought had no checksum:** BMW FZV ends in a sum, and Kia Mobis, Kia Forte and
  iDo 117/111 carry an XOR. All frames in the recordings hold: 700, 40, 20 and 12. Their CRC column says OK or FAIL now
  ([bmw_fzv.md](docs/bmw_fzv.md#checksum), [kia_mobis.md](docs/kia_mobis.md#checksum),
  [kia_forte.md](docs/kia_forte.md#checksum), [ido.md](docs/ido.md#checksum)).
- **BMW/Mini V3's CRC column says OK or FAIL.** KAT always checked these frames, but showed "-". A frame that ended before
  its check byte still says "-" ([bmw_v3.md](docs/bmw_v3.md)).
- **Chevrolet V0: the frame's sum is checked** (Chevrolet, Buick, GMC and Holden keys). KAT's page said these frames have
  none. Their last byte is the sum of the 12 before it, in all 492 frames that came in whole in the recordings of seven
  cars. The CRC column says OK or FAIL now, and two frames that were read wrong before are read right
  ([chevrolet_v0.md](docs/chevrolet_v0.md#the-sum-kat)).
- **BMW: the frame's CRC is checked.** Up to now every frame that looked like one said OK. It ends in a CRC-8, which holds
  in all 173 frames of the one key there is a recording of; a damaged frame says FAIL now
  ([bmw.md](docs/bmw.md#the-crc-kat)).

### Changed

- **KAT's decoders are in a library of their own, [kat-core](https://github.com/KaraZajac/kat-core)**, which KAT, KAT-GUI and KAT Mobile share: the
  decoders and encoders, file formats, keys, analysis and the receive pipeline, with their history and their
  tests. KAT reads and sends exactly what it did. A decoder is added or fixed once, in kat-core, and each program
  names the version it uses in its `Cargo.toml`.
- **The radios are in a library too**, kat-radio in the same repository, for KAT-GUI to use: HackRF, RTL-SDR,
  Flipper Zero and SoapySDR, hopping and recording. Nothing about them has changed in KAT.

### Fixed

A bug hunt through KAT and KAT Mobile: every command, encoder and file format against the recordings, the
receivers and radios by reading, and random input into the decoders.

**Sending**

- **A car command sends the button it names, or says it cannot.** For a command its protocol has no code for,
  KAT kept the captured button and reported the one asked for: TX Panic on a captured Honda V2 Unlock sent an
  Unlock, TX Lock on a Mitsubishi V1 or Fiat V0 Unlock sent an Unlock, and TX Panic on a Kia V7 opened the
  trunk. Such a command is refused now, with the button it would have sent; `kat --emit-next --button` does the
  same ([transmit.md](docs/transmit.md)).
- **KeeLoq: the counter after a send is the remote's own.** Some frames of a remote also fit another maker's
  key; the capture then took that reading's counter, and the press after it sent a code nowhere near the
  remote's. Checked over 1,100 presses each, 32 of 37 makers' remotes went astray, the worst on 12 presses in 100.
- **Ford V1: counters `0x20`, `0x1000` and their like** (one in 512) were read as another number, and "Send next
  code" went on from there ([ford_v1.md](docs/ford_v1.md)).
- **Honda V2: TX Lock is a Lock.** KAT copied a quirk of the reference encoders that sends the Lock command with
  one bit cleared, which is no command ([honda_v2.md](docs/honda_v2.md)).
- **Mitsubishi V0: the next code after the first.** The 61-bit frames KAT sent read back as another type, so the
  capture kept its counter and the next press sent the same code again.
- `:lock` … `:panic` and "Send next code" refuse a capture whose codes KAT cannot build (a KeeLoq remote without
  its key, a FAAC SLH one without its seed) instead of sending a frame no receiver takes.
- A large `.sub` sent through a Flipper no longer times out while it is copied to the Flipper, and then goes out
  after KAT had reported a failure.

**Receiving and files**

- **BMW FZV: almost half of all presses were not read.** A frame whose last bit is a 0 ends low and runs into the pause
  behind it; KAT did not count that last half bit and dropped the frame. Of the 160 presses in the five recordings it
  read 85, and now it reads every one. A frame that comes only once is read too, such as the one the trunk button of one car sends when it
  is let go, which KAT calls "Release" ([bmw_fzv.md](docs/bmw_fzv.md)).
- **Fiat V1: a press whose first bits were damaged is read.** A receiver spoils the beginning of a transmission while it
  settles, and some remotes send their frame only once a press. Its first 16 bits are the same in every frame, so KAT
  reads such a frame from its end now, by its check: 231 instead of 185 of the 300 presses in three recordings
  ([fiat_v1.md](docs/fiat_v1.md)).
- **Fiat V1: "Release".** Many Audi, VW, Fiat, Ford and Opel keys with this frame send one more when the button is let go, and
  KAT dropped it: 1,014 in 28 recordings. It is listed now, to be seen; it cannot be sent, and the selection stays on
  the press before it ([fiat_v1.md](docs/fiat_v1.md#release)).
- **A press is listed by a copy that came in whole.** A remote sends its frame several times, and KAT listed the first
  copy it read. When that one was damaged or cut short the press said FAIL or "-", although the next copy was
  right. The right one takes its place now, live, from a file, and when a `.fob` is opened again.
- **A session saved by an older KAT** no longer says FAIL for good frames of a protocol whose check KAT has learned since:
  such captures are checked again when the session is restored.
- **BMW/Mini V3 buttons have their own names.** A Lock was shown as "Panic", an Unlock as "Trunk" and a Trunk as
  "Unlock": KAT's generic names for those codes. The names now are what was pressed in the recordings of two Mini
  keys and a BMW E60; the telegram sent when a button is let go is "Release" ([bmw_v3.md](docs/bmw_v3.md#not-established)).
- **Fewer remotes that are not there.** A damaged frame of a Fiat V1, Renault V1 or old VW remote could be listed as
  a Renault/xHorse V4, Hitag2 or Nissan V0 remote, and hid the remote's own frames behind it. Those three decoders
  check little, so their frames now give way when another decoder reads the same signal. Ford V0 no longer takes a
  frame of zeros for a remote.
- **What a file or burst decodes to no longer depends on what came before it.** Decoder state survived from one
  input to the next: the second `.fob` of one GateTX remote read as Princeton. A frame that ends with the file is
  read too, and a stored Mitsubishi V0 keeps its name.
- **Every capture is stored with its own header.** Where frames follow each other without a pause, the second one's
  header was left with the first: its `.fob` read as another protocol (a Renault V1 key's as Renault/xHorse V4, which
  KAT cannot send), and Replay sent it headless. A `.fob` whose own remote is still among the frames in it keeps it.
- **An unplugged radio is noticed.** A SoapySDR radio kept showing RX for ever, and a Flipper unplugged while idle
  was not found again when it came back.
- A NanoVNA, a tinySA and other devices with the Flipper's USB id are no longer taken for a Flipper.
- `:freq` stops hopping also when it names the frequency hopping started from.
- Two presses with different counters in one burst are two captures with `ignore_duplicates` off as well.
- URH's recording names (`433_92MHz`) are read as 433.92 MHz, not 92 MHz. A `:record <name>` no longer takes the
  `.TXT` (and frequency) of an older recording of that name.
- An RTL-SDR's `:record` holds up to 8 s of a stalled disk instead of 1 s. The raw IQ kept with captures is limited
  to 512 MB, the oldest first, and a burst right after a hop no longer carries samples of the frequency before.
- Decoders, encoders and Analyze no longer overflow on absurd pulse lengths (a debug build stopped with an error).

**Key recovery and the command line**

- **KeeLoq: two presses no longer save a key.** They fit a wrong key in about one search of a type in eight, and
  a lone wrong one was saved and reported as recovered. It is used until KAT exits, and a third press confirms it
  ([keeloq.md](docs/keeloq.md)).
- **Fiat V2: a recovered key of a hardened HiTag2 fob is recognised afterwards.** It was saved, not found again,
  and the search offered once more.
- `kat --emit-next` goes on past the end of a counter shorter than 16 bits (JLR V2's 15, Renault V0's 8, Hay21's
  4), counts down where the remote does (Chrysler, Toyota), and says why Fiat V1's code after 1023 cannot be made.
- `--faac-seed-bf --save` saves the seed also when the newest frame is a programming frame. Two jobs in one command,
  or an option that belongs to another one, are errors instead of being ignored.
- **Fiat V2: no key search for the newer FCA fobs.** Their frames (Jeep Renegade and Wrangler, Alfa Romeo Giulia
  and Stelvio, Chrysler Pacifica, and others) come from Hitag AES fobs, whose key cannot be recovered from
  recordings. KAT offered Recover key (HiTag2), read most of them with another layout's counter and hop, and
  searched for up to 20 minutes for nothing. It now says why and replays them
  ([fiat_v2.md](docs/fiat_v2.md#the-fca-fobs-layout-kats-from-the-captures)).
- Only a Fiat V1 capture shows a remote's Nissan tag: another protocol's with the same serial did too.
- A `config.ini` saved with a byte-order mark (some Windows editors) keeps the settings of its first section.
- At its start KAT deletes only what one of its own updates left beside it. It took every `*.dll.old` in its folder, on
  Linux and macOS too, where no update leaves any.

## [1.61.0] - 2026-12-19

KAT and KAT Mobile stay in lockstep, so KAT takes 1.61.0 alongside
[KAT Mobile 1.61.0](https://github.com/KaraZajac/KAT-Mobile/releases/tag/v1.61.0) — IQ Studio tools
for saved recordings, an RF Lab that finds the best HackRF gains for a remote, Dual / Triple RX on one
HackRF, signal-group export and Elonics E4000 RTL-SDR dongles, all in the Android app. The KAT program
itself changes one line of wording.

### Changed

- **Fiat V1: "(possible Nissan)" now reads "(Renault-Nissan? tag it)".** An untagged Fiat V1 remote's
  signal detail carries a hint because Renault-Nissan Alliance remotes (a 2010 Nissan Qashqai's, for
  one) send the same frame on air. The old wording read as if KAT had identified Fiat recordings as
  Nissan ones; it is now a nudge to tag the remote in the signal menu if that is the car, not a claim.

## [1.60.1] - 2026-12-17

Jaguar Land Rover: KAT now labels 2016-and-newer keyless fobs' buttons correctly, and keeps a fob's
generation flag when you change the button on a code it builds — so a newer fob's next code is one its
car accepts. KAT Mobile is 1.60.1 too.

### Fixed

- **Ford V1 (JLR): 2016+ fobs' buttons.** A 2016-and-newer full-entropy JLR fob sets bit 7 of its
  button byte as a generation flag on every press (Lock is `0x81`, Unlock `0x82`, and so on). KAT now
  masks that flag when naming the button — so it reads "Lock"/"Unlock" instead of "Other" — and, when
  a loaded car key lets it build the next code, keeps the flag on a changed button (Unlock stays
  `0x82`, not `0x02`), so the frame the fob's own car expects goes out. 2015-2018 fobs are unaffected;
  the cipher and the car key are unchanged (a full-entropy key still comes only from the keyless
  module's memory, never the radio).

## [1.60.0] - 2026-12-17

A Fiat V1 remote whose counter has wrapped far past its saved key's epoch now re-fits on its own — the step that
was behind "Recover key" happens automatically as the capture arrives, so the remote keeps sending fresh codes with
nothing to tap. KAT Mobile is 1.60.0 too.

### Changed

- **Fiat V1: a saved key re-fits to the counter's epoch automatically.** When a capture arrives whose counter has
  wrapped two or more times past the epoch its saved key was stored at — too far for the passive one-wrap retry —
  KAT now runs the full epoch sweep by itself (`refit_fiat_v1_epochs`, ~0.2 s, no search and no second press),
  re-saves the key at the new epoch, and the remote's captures can send fresh codes without "Recover key" being
  needed. A remote KAT has no saved key for costs nothing (the sweep returns at once) and is never swept; a saved
  key that fits no epoch is swept once, then left alone until the saved keys change. "Recover key (HiTag2)" still
  runs the identical sweep as its first step, so it keeps working if you reach for it.

## [1.59.0] - 2026-12-17

The hardened-HiTag2 report now cites the HiTag2 Hell paper (Verstegen et al., WOOT 2018) that KAT's recovery engine
is named after and reimplements, and the key-recovery overlay spells out that a Fiat V1 / Renault V1 key is fixed —
only the rolling code changes — so one remote keeps the same key across presses and car starts. KAT Mobile is 1.59.0
too.

### Changed

- **"Recover key (HiTag2)" explains a Fiat V1 / Renault V1 key is fixed.** These remotes carry a hidden high counter
  (the "epoch"): the real key never changes — only the rolling code (the hop and counter) does, once per press, and
  starting the car does not touch it — and KAT re-fits the saved key as the epoch advances (every 1024 presses). So
  one remote captured at two epochs is recognised as one even though its epoch-0 key *bytes* differ: two saved keys
  that differ only in the 18-bit epoch<<14 region are the same key at two epochs, not two keys. The recovery overlay
  and [HiTag2 Hell](docs/hitag2_hell.md) now say so.

### Reports

- **[Recovering Keys from Hardened HiTag2 RKE](reports/2026-fca-hardened-hitag2-rke/report.pdf)** now cites Verstegen,
  Verdult and Bokslag, *Hitag 2 Hell — Brutally Optimizing Guess-and-Determine Attacks* (USENIX WOOT 2018) — the
  guess-and-determine attack KAT's recovery engine is named after and reimplements — alongside the Garcia (2016) and
  Benadjila (2017) work it already sourced.

## [1.58.0] - 2026-12-16

Hardened HiTag2 RKE: KAT recovers the key of Stellantis/FCA keyless fobs (Chrysler, Dodge, Ram, and the Maserati
keys) whose longer HiTag2 frame carries a random mask that had defeated the standard attack. A new research report
documents the scheme, sourcing the 2016 and 2017 academic work. KAT Mobile is 1.58.0 too, with the same recovery.

### Added

- **HiTag2 Hell (hardened): key recovery for the FCA / Maserati HiTag2 frame.** The longer, XOR-checked HiTag2 frame
  that `fiat_v2` reads from Chrysler 300, Dodge Durango and Ram 1500 fobs (and the Maserati keys) hides its 32-bit
  keystream behind a random 18-bit mask that the vehicle re-randomises — the hardening of Benadjila et al. (WOOT
  2017) — which stops the plain Garcia-2016 search cold. KAT now reads that keystream (the inverted bits 69–100,
  most-significant first) and recovers a **per-session equivalent key** from two presses of the **same button** that
  share the mask (captured in one burst, before the vehicle resynchronises): the one-hot button and the mask fold
  into the key, and the equivalent key signs every code of that mask session. "Recover key (HiTag2)" offers it like
  any other HiTag2 remote; the overlay names it a per-session key, since it stops working once the vehicle
  re-randomises the mask. On a commodity GPU a key drops out in seconds. See the new report and
  [HiTag2 Hell](docs/hitag2_hell.md).

### Reports

- **[Recovering Keys from Hardened HiTag2 RKE](reports/2026-fca-hardened-hitag2-rke/report.pdf)** — the FCA hardened
  HiTag2 scheme on US vehicles, the over-the-air frame layout, the equivalent-key recovery and the direct
  observation of the mask rotating in capture data, with Tomasz Drewczynski. Sources Garcia et al. (2016) and
  Benadjila et al. (2017).

## [1.57.0] - 2026-12-16

JLR V2 reads a locked Jaguar Land Rover key's encrypted frame, decode-only, and the Defender report is updated: on a
working assumption, open keys send their button messages in the clear and locked keys encrypt them. KAT Mobile is
1.57.0 too, with the same decoder.

### Added

- **JLR V2 reads a locked key's encrypted frame.** A 2021 Range Rover Velar ultra-wideband smart key sends the JLR
  V2 envelope around an encrypted 8-byte payload: sync `D3 2C F4`, type `24`, the same flags, folded ID and
  CRC-16. KAT now lists it as **JLR V2 (encrypted)**, decode-only: the folded ID as its serial, no button or
  counter, and no code built from it. The working assumption, from KAT's specialist: an open key (its transponder
  unlocked, or an aftermarket key) sends the cleartext form, type `27`, which KAT reads in full and re-encodes as
  before; a locked key sends type `24`. Each sync is accepted only with the type it was recorded with. The JLR V2
  page now says so, including beside the Defender report, whose key was on this assumption an open one. See
  [JLR V2](docs/jlr_v2.md#two-forms-open-and-locked-keys).

### Changed

- **The Defender report is updated.** The research report on the 2023 Land Rover Defender
  ([reports](docs/reports.md)) has an update box under its abstract and an addendum: on the working assumption
  above, the fob it describes was an open key, while a genuine locked key of the same family (the 2021 Range Rover
  Velar) sends the frame encrypted. Whether a vehicle with only genuine, locked keys accepts a cleartext message
  is not known. The original findings stand as published; the reports page notes the update.

## [1.56.0] - 2026-12-16

KAT and KAT Mobile stay in lockstep, so KAT takes 1.56.0 alongside
[KAT Mobile 1.56.0](https://github.com/KaraZajac/KAT-Mobile/releases/tag/v1.56.0) — a personalizable
workspace, an IQ player, a USB connection panel and a live RX-health view, all in the Android app. The
KAT program itself is unchanged from 1.55.0; the repository's only changes since are to the website (a
key-programmer tool-data library credited to ash, and Discord community links).

## [1.55.0] - 2026-12-15

The HiTag2 key search on Qualcomm Adreno GPUs (OpenCL) holds the GPU at full clock and runs leaner.

### Changed

- **Adreno OpenCL HiTag2 search** (KAT-Mobile #15): on a Qualcomm Adreno the OpenCL key search ran
  well below the phone's own CPU. Two causes, both addressed. The GPU's governor clocks down in the
  gaps between dispatches, so KAT now opens the OpenCL context with Qualcomm's `cl_qcom_perf_hint`
  (high) to hold the clocks up for the compute, and asks for an explicit work-group size (the device's
  preferred 64, clamped to what the kernel's register use allows) instead of leaving it to the driver.
  The kernel held a 32-word keystream-mask array that spills to slow private memory on an Adreno's
  small register file; that array is gone, each mask now computed inline from the scalar hop. The host
  also reads back only the survivor count when a batch has no hit, not the full slot buffer. The search
  and its result are bit-for-bit unchanged (verified on both the OpenCL and Vulkan backends); a driver
  without the perf-hint extension opens the context as before, and the desktop Vulkan path is untouched.

KAT and KAT Mobile are both 1.55.0.

## [1.54.0] - 2026-12-14

Old Chamberlain remotes whose clock runs off now read, and a DIP remote's switches show on screen.

### Fixed

- **Chamberlain / LiftMaster DIP remotes with an off clock** (`Cham_Code`, `Cham_Tristate`): the decoder
  took the time unit as exactly 1 ms (± 200 µs per pulse or gap, as the Flipper original does), so a remote
  whose oscillator runs fast or slow read as nothing. A 1983 Chamberlain G-3494 (390 MHz, 12-way DIP)
  runs at 932 µs per unit, 7 % fast, and had never decoded. KAT now measures each frame's own unit (750 to
  1250 µs accepted) and reads every pulse in it, as strictly as before. No decode in the recordings library
  changed.

### Added

- **DIP switches in the detail panel** for a tri-state Chamberlain / LiftMaster remote (`DIP:`): switches
  1–9 as marked on the remote (`+`, `0`, `-`; on a two-position switch `+` is on and `0` off), then the
  frame's 10th symbol, which is not a switch — for example `DIP: -0+0-++0- 0`. The layout was checked
  against two remotes' own switches (a 9-switch three-position remote and the G-3494) and a published
  teardown: the last three switches are sent in reverse. The 10th symbol varies between remotes (most
  likely the button of a multi-button remote; on the G-3494 probably its switches 10–12, not yet
  confirmed). See [Chamberlain Code](docs/chamberlain_code.md).

KAT and KAT Mobile are both 1.54.0.

## [1.53.0] - 2026-12-14

A clearer answer when a JLR car key cannot be recovered.

### Changed

- **"Recover key (JLR)" explains a full-entropy car**: when a search of the whole 32-bit key space
  finds nothing for a fob whose presses were confirmed to be one remote, the message now says why —
  the car most likely uses a **full-entropy key** (2016 and newer, Hitag-Pro / ID49), which cannot
  be recovered from radio captures and lives only in the module's memory dump. Before, the desktop
  suggested the presses might be "from more than one fob, or not this scheme" (both already ruled
  out before the search runs), and KAT Mobile told users to "capture another press and try again",
  which can never help for such a car. See [Ford V1 (JLR)](docs/ford_v1_jlr.md).

KAT and KAT Mobile are both 1.53.0.

## [1.52.0] - 2026-12-14

GPU key recovery: an OpenCL backend for the HiTag2 search, and a GPU that stops answering says where.

### Added

- **OpenCL for the HiTag2 search**: the HiTag2 Hell kernel now also runs on OpenCL
  (`src/gpu/hitag2.cl`, checked bit-exact against the same known keys as the Vulkan kernel). KAT
  loads the system's OpenCL library when a search starts, so there is nothing to install, and a
  machine without one is unaffected. The desktop keeps Vulkan, Metal or DirectX 12 unless
  `KAT_GPU_BACKEND=opencl` is set. KAT Mobile uses OpenCL first on a Qualcomm Adreno, whose Vulkan
  path stopped answering partway through a search
  ([KAT Mobile #15](https://github.com/KaraZajac/KAT-Mobile/issues/15)). When a backend fails, only
  that backend is set aside. See [HiTag2 Hell](docs/hitag2_hell.md#opencl).
- **A stalled GPU says where it stalled**: when KAT sets a card aside, the reason now names the step
  the card never finished ("compiling the kernel for 60.0 s", "running dispatch 37 (128 candidates)
  for 15.0 s"), the dispatches before it, and what the driver reported, such as a lost device.

KAT and KAT Mobile are both 1.52.0: KAT skips 1.51.0 so the two version numbers match again.

## [1.50.0] - 2026-12-13

Save files carry more, and the UI shows it.

### Added

- **Richer `.fob` save files (format 2.1)**: every capture now records, alongside the decoded
  frame, the **capture time**, the raw **SubGHz pulses**, and — for a capture from an SDR or an IQ
  recording — the burst's raw **IQ** samples, embedded Base64 so the file is self-contained. When a
  capture is tagged with a **location** (an IQ recording's sidecar on desktop; a phone's GPS on KAT
  Mobile), that is saved too. A location is written only into the file; KAT never sends it anywhere.
  The receive pipeline keeps each burst's IQ window; old 2.0 / v1 files still read. (`docs/jlr_v2.md`
  aside — see the [glossary](glossary.md).)
- **Analyze shows it**: where a capture was heard ("Heard at: …") and the burst's raw IQ
  ("Raw IQ: N samples …"), when the capture carries them.
- **"What's new" popup**: when a newer KAT is found, its changelog (the GitHub release notes) is
  shown in a popup — once when found, and on `:whatsnew` (or `:changelog`) any time.

## [1.49.0] - 2026-12-13

A new decoder and encoder for the 2023 Land Rover Defender key fob, and a research report on it.

### Added

- **JLR V2 (2023 Land Rover Defender)**: a new KAT-own decoder and encoder for the Defender (L663)
  keyless fob's RKE button messages — Ford V1's 433.92 MHz, 65/130 µs 2-FSK Manchester framing with
  an 18-byte frame (`docs/jlr_v2.md`). KAT reads the button, counter and the key's ID, and can build
  the next code (`--emit-next`, "Send next code"). The frame carries **no cryptographic
  authentication**: the button and counter are only XOR-masked with the fob's own identity, which
  travels in the clear in the same frame, under an unkeyed CRC-16 — so one captured press determines
  every future code. The finding is written up as a [research report](reports.md). Credited with
  Tomasz Drewczynski. An independent decoder of the same frame appeared the same day in a
  doctor-firmware fork; KAT takes its "JLR V2" name and reads the counter and the repeat/release
  frames it leaves out.
- The `--emit-next` frame picker now builds on the newest code a capture holds that KAT can resend,
  skipping a trailing read-only frame (a JLR V2 capture ends on a "release" frame).

## [1.48.0] - 2026-12-12

Fiat V1 remotes can transmit every button, including Close.

### Added

- **"Send button…" for Fiat V1**: the signal menu now offers Fiat V1's four native buttons by name —
  `0x1` Close, `0x2` Trunk, `0x4` Lock, `0x8` Unlock — and a typed hex code, next to the generic
  Lock/Unlock/Trunk/Panic commands. Close, which no generic command could reach (`map_button` has no
  code for it), is now sendable: the encoder signs the chosen native button straight (a new
  `encode_button` path) instead of reading it as a car-command code. A remote whose key KAT does not
  know stays replay-only and is not offered the menu.

## [1.47.1] - 2026-12-12

GPU key recovery no longer stalls on a high-latency GPU.

### Fixed

- **A GPU key search sized its dispatches by wall-clock time, which starves a high-latency GPU.** The HiTag2 and KeeLoq GPU searches size each dispatch to a target time; measuring wall-clock, a GPU whose fixed per-dispatch CPU↔GPU round-trip dwarfs a small dispatch's compute — a phone, over KAT Mobile — read every dispatch as "too slow" and shrank the batch to a single candidate per round-trip, leaving the GPU all but idle and stretching a search of minutes to tens of hours. Sizing now follows GPU compute time (wall-clock minus the measured round-trip), so the batch grows to amortise the round-trip and keep the GPU busy. Desktops, whose round-trip is negligible, are unchanged.

## [1.47.0] - 2026-12-12

Nice FloR-S and Nice One transmit out of the box.

### Added

- **Nice FloR-S / Nice One transmit**: KAT now ships the decrypted 32-byte Nice "rainbow table", so Nice
  FloR-S and Nice One remotes decode their serial, button and counter and transmit — **Send next code** (the
  captured press's successor) and **Replay** (the captured press re-sent unchanged, all 16 parcels at its own
  counter) — out of the box, the way doctor-firmware does on a Flipper whose secure enclave decrypts the
  firmware asset. The table is the public one published in rtl_433 (`src/devices/nice_flor_s.c` `leaf_node[]`),
  verified against the Flipper firmware's own worked example (frame `0x1C5783607F7B3` → serial `0436C682`,
  counter `0444`). Before this KAT could only decode these frames, with the fields blank, unless the table was
  supplied as `~/.config/KAT/nice_flor_s.bin`; that file still overrides the embedded one. "Add Manually"
  creates Nice FloR-S and Nice One remotes too (92 of the 116 types). doctor's Nice O-Code keys, captured with
  their installer code, transmit as before; creating O-Code remotes from scratch is still not ported.

## [1.45.0] - 2026-12-11

The PPA gate/garage protocol from Unleashed, and a set of fixes from a sweep of the reference firmwares.

### Added

- **PPA** (Unleashed's new protocol, also in RogueMaster): the remotes of PPA gate and garage-door operators,
  decode and transmit. Two kinds share one 433.92 MHz AM format — a static 28-bit code (serial + button) and a
  rolling 56-bit one whose 11-bit counter rides under a per-remote mask, solved back from one capture so KAT can
  send the next press. **Add Manually** gains "PPA" and "PPA Static". The decoder, encoder and both new types
  match Unleashed's compiled C bit for bit (1508 decodes over 1000 fuzzed streams, 600 key files and uploads).
  Unleashed is now a tracked reference firmware. ([docs/ppa.md](docs/ppa.md)) KAT reads **170 protocols**.

### Fixed

- **Security+ 1.0 sends the right next code.** The rolling code steps by **2** per press (the references' normal
  counter mode), wrapping past 0xFFFFFFFF to 0 and staying within 20 base-3 digits; KAT used the old
  "+1, floor 0xE6000000" overflow step, so its codes were wrong. The first pulse of each packet is now read with a
  wider window (±300 µs), as the references do, so a remote whose lead-in stretches the start pulse still decodes.
- **Feron rejects frames that fail its checksum.** A Feron frame's low byte is the command byte complemented
  (`subghz_protocol_feron_checksum`); KAT checked nothing and reported a false Feron frame in one gate recording.
  The encoder sets that byte too, as the C does. KAT's own end-marker rule stays, so it still reads two rtl_433
  Feron recordings the C misses.
- **Holtek HT12X does not report a false repeat after an unrelated reset.** The decoder reports a frame only on
  its second identical copy; it kept the first copy across a reset (when reception stops, or another protocol
  decodes the same pulses), so a much later matching frame could report on its own. Its `reset` now clears that
  state, as the C's does (it removes eight false frames from one recording), while a report's own reset still
  keeps it.
- **Nice O-Code counters are descrambled.** An O-Code (Nice One with an installer code) remote scrambles its
  counter on air (`nice_o_cnt_swap` / `_enc`, constant 0x8B89); KAT read and wrote the raw value, so its counters
  and next codes were wrong for any such remote. (There is no O-Code recording to confirm it against; the maps are
  ported verbatim from the reference C.)
- **`kat --emit-next` builds a next code for more remotes.** It no longer refuses a checksum-less protocol
  (VW-1, Security+ 1.0), whose frame it cannot confirm with a check, and it follows each remote's real counter
  step — Ford V1 (JLR) by 2 and Audi V3 by 3, where it used to expect one. The app's "Send next code" was already
  correct.
- **An IQ recording's file name is read right when a number has no unit.** A bare number in the name
  (a long serial or a timestamp) could be taken as the sample rate or frequency and beat the real `433.92M_250k`;
  a token with a unit now wins, and bare numbers only fill the gaps.
- **Recovered HiTag2 keys load outside the TUI.** `kat --decode` and `--emit-next` now read `hitag2_keys.txt`
  (the keys "Recover key (HiTag2)" saves), so a recovered Fiat/Renault remote's captures decode and send from the
  command line, not only in the full app.

## [1.44.2] - 2026-12-11

A HiTag2 remote whose key KAT does not know is offered Replay, not car commands that would send its captured
press.

### Fixed

- **TX Lock, Unlock, Trunk and Panic no longer replay a HiTag2 remote whose key KAT does not know.** Without a
  known, saved or serial-derived key, KAT's Fiat V1, Fiat V2 and Renault V1 encoders send the captured frame byte
  for byte, whatever button is asked, as the references do. The signal menu still offered the car commands, so
  TX Lock could send a captured Unlock press and report Lock sent. Such a remote is now offered Replay and
  Recover key (HiTag2), and `:lock` and the other commands refuse it and say why; once its key is known, the
  commands send fresh codes again. Renault V1 (ARF) frames, which KAT only replays, and Fiat V2 frames in the
  FCA fobs' or the Maserati keys' layout, which it replays even with a known key, get Replay only too. A key
  file's capture of such a remote, which has no recorded pulses, replays its encoder's rebuild of the captured
  frame (docs/transmit.md).

## [1.44.1] - 2026-12-10

Two Hyundai remotes' boot buttons, as users read them from their own remotes: named Trunk, and TX Trunk sends
what the remotes send.

### Fixed

- **Kia V5: a Hyundai i40 remote's boot button is named Trunk, and TX Trunk sends what it sends**
  ([#11](https://github.com/KaraZajac/KAT/issues/11)). The remote (95430-3Z522) sends 0x5 for its boot button,
  which KAT showed as "Other"; its Lock and Unlock (0x1, 0x2) were already right. 0x5 is named Trunk, as are
  0x3 (doctor-firmware's "Boot") and 0x4 (Flipper-ARF's "Trunk"). TX Trunk sends the remote's own trunk code
  when the capture is a trunk press, and 0x5 otherwise, where it sent 0x4, a code no remote was seen sending.
  The frame is laid out like Microchip's HCS360 code word, whose four button bits are four inputs: the boot
  button sets two of them (docs/kia_v5.md).
- **Kia V2: Hyundai's trunk code 0x9 is named Trunk, and TX Trunk sends it**
  ([#12](https://github.com/KaraZajac/KAT/issues/12)). Five Hyundai i30 remotes (95430-A5100 / -A5101) send
  0x9 for their boot button, as does the library's own Hyundai key file and as Hyundai's other protocol in KAT
  does; KAT showed it as "Other". TX Trunk sends the remote's own trunk code when the capture is a trunk press,
  and 0x9 otherwise, where it sent 3, ProtoPirate's D-pad code. Kia V2 has its own button names now (it shared
  Kia V1's).

## [1.44.0] - 2026-12-09

KAT updates itself from its GitHub releases (`:update`), a key search whose GPU stops answering goes on on the CPU
from where the GPU got to, KeeLoq's GPU search cannot hang any more, and Renault V1 reads both long frames of a press.
This is the first release with `:update`: from 1.43.0 or older, download it once by hand.

### Added

- **`:update`: KAT updates itself from its GitHub releases.** At start KAT asks GitHub in the background whether a
  newer release is out; when one is, the status bar's title says so (`KAT 1.45.0 is out: type :update`), and its
  message line once. `:update`, or `kat --update` in a terminal, downloads this platform's archive, checks it against
  the SHA-256 the release gives for it (its `.sha256` file and GitHub's own), checks that the new binary starts here
  (`--version`), and puts it in place of the running one. On Windows, which does not let a running program's file be
  replaced, the old `kat.exe` and DLLs move aside to `.old` and are deleted at the next start. The KAT that runs
  carries on; the new version starts with the next start of KAT. Only GitHub is asked, over HTTPS with Mozilla's root
  certificates, and nothing is sent but KAT's version. `update_check = false` in config.ini's `[general]` stops the
  question at start (`:update` still asks). A KAT built from source is not replaced (`git pull`, `cargo build`), and a
  folder KAT cannot write to is named with what to do (`sudo kat --update`). New dependencies: ureq, rustls (ring),
  webpki-roots, sha2, flate2, tar and zip.

### Changed

- **A HiTag2 or KeeLoq key search whose GPU stops answering or fails partway goes on from where the GPU got to**,
  not from 0 %. A dispatch the GPU reported counts once the GPU has answered the next one (a card that Windows
  resets can report the dispatch it was running as done, with a stale result), so the CPU searches at most one
  dispatch again; KeeLoq keys the GPU found before it stopped are kept. The progress line says "(CPU from 37%: the
  GPU stopped responding)" or "(CPU from 37%: the GPU failed)", and "from the start" when the GPU got through less
  than 1 %, or reported a HiTag2 candidate the CPU did not confirm (the CPU then searches the whole range).

### Fixed

- **KeeLoq key recovery can no longer hang on a GPU.** The magic-serial search had the waits HiTag2's had before
  1.43.0: nothing had a time limit, the result was read only after the whole range, and Cancel was looked at only
  between dispatches, so a driver call that never returned, or a dispatch longer than Windows' 2 s limit, left it
  waiting for good. Its GPU work now runs on the same watched thread as HiTag2's (src/gpu/watch.rs, shared by
  both): a GPU that finishes no dispatch within 60 s of the start or 15 s of the last one, whose device is lost, or
  that does not stop within 2 s of a Cancel is set aside until KAT exits, for both searches. Each dispatch is sized
  to take about 150 ms (it was a fixed 2^26 candidates), and the keys it keeps are read back before the next one.
  The progress line says what this search runs on, "(starting the GPU)", "(GPU)" or the CPU's note above; it used to
  say "(GPU)" whenever any search had brought the GPU up. `kat --keeloq-bf` no longer starts the GPU before the
  search, where nothing watched it: it prints the GPU's name once the search runs on it, and a line when the CPU
  takes over.
- **Renault V1 lost the second long frame of a press** whenever the first ended in a 1 bit. That bit's last half, a
  LOW, merges into the next frame's header LOW; the frame is reported on that pulse (one pulse after it ends, see
  docs/renault_v1.md), and the reset that follows every report threw the header away. The pulse is now read again
  after the reset. The 2010 Renault Symbol recording reads 18 frames instead of 15; its other two are cut short in
  the recording. Across the 23 Renault V1 recordings in KAT-Recordings, 2102 frames instead of 1580 (the same 897
  distinct ones), and 245 lines that other decoders listed for the lost frames, misreads, are gone (223
  Renault/xHorse V4, 22 Renault V0).

## [1.43.0] - 2026-12-09

Testers' reports: a Flipper's receive preset chosen in the app (F4 for Ford and Jaguar Land Rover keys),
a HiTag2 key recovery that hung on a Windows GPU, and one capture per press of a fast Citroën key.

### Added

- **A Flipper's receive preset, while KAT runs:** the settings bar's **Preset** tab (Tab, with the Flipper selected)
  and `:flipper preset <name|off>` choose what doctor-firmware's `rx_raw` receives with, and a running `rx_raw`
  starts again with it. Until now only `flipper_preset` in config.ini set it, so a tester asking "how do I set the
  modulation to F4?" had no answer in the app. The tab lists KAT's presets with the remotes each reads: F4 for Ford
  and Jaguar Land Rover keys, FM476 for Kia, F3 for PSA, and the rest. The choice lasts for the session.
  ([A Flipper Zero as the radio](docs/flipper_radio.md))
  - A preset is tried before it is taken, also while the Flipper is not receiving. One the Flipper lacks is refused,
    and the preset before stays: doctor-firmware knows F3, F2 and Honda1 only from `subghz/assets/setting_user` on
    its SD card, and the message now says so. The firmware's own answer only printed its usage line.
  - A preset of the user's own `setting_user` receives as AM or FM by its registers, which KAT reads from the SD
    card, not by its name: doctor-firmware's example has an OOK "A3".
  - The header, `:radios` and `:flipper` show the preset KAT asks for. `flipper_preset = off` in config.ini means
    the firmware's own AM, as `:flipper preset off` does.
- **Recording library:** a 2010 Renault Symbol (Thalia) key, ten Lock presses, all read as Renault V1
  (`IMPORTS/renault/more/2010_renault_symbol_thalia_lock_x10.sub`).

### Fixed

- **HiTag2 key recovery no longer sits at "0% (GPU), at most ? left".** A tester's Windows machine recovering Renault
  and Fiat keys stayed there however long it ran. Nothing in the GPU search had a time limit, and Cancel was
  checked only between dispatches, so a driver call that never returned left the search waiting with no way out.
  Most likely that was the DX12 compile of the search's kernel: not one dispatch had finished.
  - The GPU work now runs on a thread of its own that the search watches.
  - A GPU that finishes no dispatch within 60 s of the start, or within 15 s of the last one, is set aside until KAT
    exits, and the search starts over on the CPU, from 0 %. So is a GPU whose device is lost, and one that does not
    stop within 2 s of a Cancel.
  - Cancel stops the search at once.
  - Each dispatch is sized to take about 150 ms, well inside the 2 s after which Windows resets a busy GPU.
  - The progress line says what the search runs on: "(starting the GPU)", "(GPU)", or "(CPU from the start: …)"
    with why. Its time left is measured on what runs now, so it no longer counts the GPU's minutes against the CPU.
  - A whole range without a hit counts only once the GPU is seen to be still there after its last dispatch.
  - The JLR and FAAC SLH searches no longer say "(GPU)": they run on the CPU.
- **PSA: one press of a fast Citroën key is one capture, and its Unlock is named Unlock.** A tester's Citroën key
  (BF2, TEA) gave two captures for one press: PSA, with its key recovered, and "Opel-Mokka". rtl_433's Opel Mokka
  decoder reads a fast PSA remote's message when its first preamble is 88 pairs. Its "key ID" and "event" are the
  frame's header, its "payload" the rest of the same 80 bits. When PSA's key search finds the key of that frame,
  the Opel-Mokka capture now becomes the PSA one. A real Opel Mokka key, whose frame no PSA key decrypts, stays
  Opel-Mokka. The 2016 Peugeot 208 sends 54 preamble pairs and was never read twice.
  ([Opel-Mokka](docs/opel_mokka.md))
  - A BF2 remote numbers its buttons in a byte of its own: `0x00` Lock, `0x08` Unlock, `0x10` Trunk, plus `0x20`
    or `0x60` while held. KAT named them with BF1's numbers, so the key's Unlock showed as "Other (0x08)". The
    status line after a send and `kat --emit-next` name them that way too.
  - KAT's Lock, Unlock and Trunk on a BF2 remote sent BF1's 0, 1 and 2, codes the remote never sends. They now
    send `0x00`, `0x08` and `0x10`. "Send next code" from a held press's frame sends the button as a new press
    does, without the held bits. ([PSA, Buttons](docs/psa.md#buttons))
- **A Flipper whose `rx_raw` takes no preset is no longer refused when `flipper_preset` is set.** It receives with
  its own AM and the status line says why, and sending, which never depended on the preset, works.
- **A Flipper whose console closes while a preset change, a radio check or a transmission has paused receiving**
  now says so. Before, the app went on showing it receiving.

## [1.42.2] - 2026-12-08

KAT sends a fast PSA remote's next code as the remote does — at its own half bit, framed as it sends each code — so
the 2016 Peugeot 208 that 1.42.1 learned to read is answered at its own speed; and "Send next code" on a PSA remote
keeps the button it captured.

### Fixed

- **PSA: fast remotes are sent at their own speed.** PSA remotes come with a half bit of 250 µs or of about 125,
  like the 2016 Peugeot 208's 110 µs (FSK), and KAT sent every PSA code at 250. A remote of the fast family is now
  sent at its measured half bit, each code twice back to back — after 54 preamble pairs and again after 14 — as the
  genuine 208 sends it (all 18 presses of its IQ recording), with the remote's own next frame inside, bit for bit.
  `kat --emit-next` writes that transmission too. ([PSA](docs/psa.md#encoder),
  [The bit clock](docs/transmit.md#the-bit-clock))
- **PSA: the transmit clock comes from the frame's preamble.** KAT re-times an upload to the remote's own clock,
  measured as the recording's smallest well-populated pulse width — in an FSK recording that can be noise (36 µs in
  the 208's Flipper recordings). PSA now measures it off the frame's preamble, as its decoder does. That also
  re-times a slow remote whose recording is noisy: the 2016-era Peugeot 307's Lock recording now goes out at its
  227 µs, where its noise (146 µs) had sent it at the nominal 250.
- **PSA: "Send next code" keeps the captured button.** PSA's own button codes overlap KAT's generic commands, and
  the next code of a captured button went through that mapping, so a captured Unlock was sent as Lock and a third
  button as Unlock. The app now builds, and records as sent, the captured button's next code.

## [1.42.1] - 2026-12-08

KAT recovers PSA remotes of the second key range (BF2), which it never had, and builds their next code the
way the remote does. A 2016 Peugeot 208's recordings, which doctor-firmware reads and KAT did not, now read
as their remote.

### Fixed

- **PSA: BF2 frames are recovered.** A PSA remote of the TEA kind uses one of two key ranges. KAT's check
  of a frame in the second (BF2) took ProtoPirate's order of the CRC's bytes, with the third and fourth
  swapped, which no genuine frame passes, so KAT never recovered a BF2 remote; doctor-firmware has the
  right order, and reads them. The library's 2016 Peugeot 208 recordings (a Silca HU83R21 key: five .sub
  files and an IQ capture), which KAT had listed as unread, now read as one remote, serial AE74FA, its
  counter running on across the files. ([PSA](docs/psa.md),
  [Unread recordings](docs/unidentified_captures.md#peugeot-208-2016-silca-hu83r21-key))
- **PSA: a BF2 frame's fields and its next code.** BF2 lays out its plaintext differently from BF1 — a
  16-bit counter and a whole button byte — and is encrypted under its own key. KAT read BF2 with BF1's
  layout and built a next code under BF1's key, one the car would not know. It now reads and builds BF2 as
  BF2: for four pairs of the Peugeot's consecutive presses, KAT's next code from the first is, bit for
  bit, the second. A BF2 remote's key file gains doctor-firmware's `Bf: 2`, so that firmware sends it
  right too.

### Known issues

- KAT sends PSA at 250 µs a half bit, and this Peugeot uses about 110 µs (FSK): a next code sent to it is
  not yet at its speed.

## [1.42.0] - 2026-12-08

KAT recovers a FAAC SLH gate remote's 32-bit seed from a handful of captured presses, so it can read
that remote's counter and roll fresh codes forward — for a scheme whose manufacturer key is public and
whose only per-remote secret is that seed.

### Added

- **Recover seed (FAAC SLH).** A FAAC SLH gate remote derives its KeeLoq key from a 32-bit
  per-remote seed through the public FAAC_SLH manufacturer key, so the seed is the only secret it
  carries — and a 2³² search recovers it from three or more captured presses of one remote. Once
  found, the seed is saved by serial in `faac_slh_seeds` and every later press of that remote then
  decodes with its counter and rolls forward, with no repeat search. The signal menu offers
  **Recover seed (FAAC SLH)** once a remote has three distinct frames; on the command line it is
  `kat --faac-seed-bf <files>… [--save] [--show]`. A captured programming frame carries the seed in
  the clear, with no search at all. Based on a patch contributed by [@eubine](https://github.com/eubine). The recovered seed
  is never printed or written unless you ask for it (`--show` / `--save`); three frames leave a ~6%
  chance of a seed that fits by accident, so KAT asks for three at a minimum and notes that four or
  more makes the result certain. ([FAAC SLH](docs/faac_slh.md))

## [1.41.0] - 2026-12-07

KAT reads Holtek HT680 tri-state remotes, BMW FZV captures no longer show a false checksum failure, and the
recording library grows by 102 reference captures. KAT Mobile 1.41.0 is released alongside with this release's
receive core, so the Android app reads every protocol KAT reads; and the site gains an About page and an Android
download.

### Added

- **HT680 — Holtek HT680 tri-state remotes (KAT's own decoder, decode-only).** A PT2262 / x1527-family
  OOK remote with 18 tri-state positions behind a 5-bit `10101` sync, used in cheap garage, gate and
  generic remotes at 433.92 / 315 MHz. KAT's stock `Holtek`, `Holtek_HT12X` and `Princeton` decoders
  did not read its 41-symbol frame, so it returned nothing. Ported from rtl_433's `ht680.c` and
  validated against that project's own reference captures (one remote, id `0xEAA3A`), now carried as
  IQ captures in the recordings. ([HT680](docs/ht680.md))
- **102 reference recordings** in the library: the Flipper firmware's own Sub-GHz test captures (the Unleashed
  unit-test corpus, 82 files), 18 public gate, garage, barrier and pager captures (UberGuidoZ's Flipper collection)
  and HT680's two IQ captures from rtl_433's test set, each kept byte for byte with its source named. Among them is a
  second Chamberlain / LiftMaster tri-state remote, at 433.92 MHz, which reads as Cham_Tristate: an independent
  check of 1.40.0's decoder. The library now holds 711 files, and 138 protocols have an example recording (90
  before). ([Recordings](https://kat.karazajac.io/captures.html))
- **KAT Mobile 1.41.0** for Android, released together with this version: its receive core is this release's, so it
  reads all 170 of KAT's decoders. Checked by running that core over every RAW recording in the library against
  KAT's own results. ([KAT Mobile 1.41.0](https://github.com/KaraZajac/KAT-Mobile/releases/tag/v1.41.0))
- **An About page** on the site: the team — Kara Zajac (KAT), AcidCooKie (KAT Mobile) and research partner Tomasz
  Drewczynski — with thanks to contributors and testers. The home page now offers KAT Mobile as the Android
  download. ([About KAT](docs/team.md))

### Fixed

- **BMW FZV captures no longer show "CRC FAIL".** The decoder never checks its frame (it is encrypted,
  with no recoverable checksum), but BMW FZV was missing from the list of protocols without a check, so
  every capture was flagged in red — and KAT Mobile, which hides failed checks, showed none at all.
  Found while checking that KAT Mobile reads every protocol KAT does. ([BMW FZV](docs/bmw_fzv.md))

## [1.40.0] - 2026-12-07

KAT reads Chamberlain / LiftMaster garage remotes with a **three-position** DIP switch — the tri-state
fixed code that the binary `Cham_Code` decoder could not, now decoded as `Cham_Tristate`.

### Added

- **Cham_Tristate — 3-position (tri-state) DIP-switch Chamberlain / LiftMaster.** These 390 MHz
  remotes send a ternary fixed code that uses all three of `Cham_Code`'s 1 ms symbols, including the
  one the binary decoder treats as a frame stop, so no 7/8/9-DIP layout matched and the frame decoded
  as nothing. KAT now reads such a frame as `Cham_Tristate`: the leading sync stop then ten ternary
  digits, carried as a base-3 value. Decode, replay and key files; the binary `Cham_Code` path is
  tried first, so a two-position DIP frame is never read as tri-state. Reverse-engineered from a
  capture, no firmware reference. ([Cham_Tristate](docs/chamberlain_code.md))

## [1.39.2] - 2026-12-05

`kat --emit-next` now also builds the next rolling code for a PSA **TEA** fob — the mode whose serial
is not in the frame but recovered by the brute force — completing PSA resync on the command line.

### Fixed

- **`--emit-next` for PSA TEA remotes.** A TEA frame (PSA mode `0x36`) carries no serial; KAT finds
  it by a brute force (`autobf`), after which the frame is sendable. `--emit-next` did not run that
  search, so a TEA fob reported `cannot resend it` though the app's "Send next code" handled it. KAT
  now recovers the serial in line — on both the input decode and the verify decode-back, as
  `--decode` does — so a TEA fob's next code, and with `--count` the consecutive resync codes, are
  built too. XOR and older-code PSA already worked (v1.39.1).

## [1.39.1] - 2026-12-05

`kat --emit-next` now builds the next rolling code for PSA (Peugeot/Citroën) remotes — including, with
`--count`, the consecutive codes a desynchronised car needs to resync (two in a row for the receivers
that ask for it). Ford V0/V1 fobs, already re-sendable, resync the same way.

### Fixed

- **`--emit-next` for PSA (Peugeot/Citroën) remotes.** The command failed on every PSA capture with
  `could not build a valid next PSA code`, though the decoder reported the frame transmittable
  (`tx=1`). KAT verified — and wrote — the encoder's raw pulse train, whose Manchester cells abut
  pulses of the same level that a demodulator and the transmitting hardware coalesce but KAT's own
  decoder did not, so it read nothing back. KAT now verifies and writes the coalesced on-air form, so
  it builds the next code and reads its own `.sub` back. Ford and VAG `--emit-next` are unchanged
  (their uploads already read back). A TEA fob (serial from the brute force) still has its next code
  built in the app's "Send next code", not yet on the command line.

## [1.39.0] - 2026-12-04

KAT Mobile gains a Flipper tab with live USB pulse plots and Bluetooth monitoring (desktop KAT unchanged); plus a
2008 Porsche Cayenne key in the library.

### Added

- **A 2008 Porsche Cayenne (957) key** (`vag/more/2008_porsche_cayenne_close.sub`, `_unlock.sub`): 10 Close then
  10 Unlock presses, fob `996F314E`. KAT reads it as [Fiat V1](docs/fiat_v1.md) — the Cayenne of this era uses the
  Delphi/Marelli HITAG2 remote platform — the counter running one up per press, `0x1D` to `0x30` without a gap.
  A new make for Fiat V1, which KAT already decodes, keys and rolls forward.

## [1.38.3] - 2026-12-04

A 2017 Ford C-Max key recorded on the channel it sends on: KAT reads all 50 presses, and now reads its Trunk button
as Trunk.

### Added

- **A 2017 Ford C-Max's key, recorded cleanly**: 50 presses of one fob on 434.25 MHz, every one read, 49 of them
  twice with both copies agreeing (`ford/more/2017_ford_c_max_l10_u4.sub`, `_u18.sub`, `_t18.sub`: 10 Lock,
  22 Unlock, 18 Trunk). The first recordings of that key were made 334 kHz from the channel it was sending on and
  are too noisy to read. Its rolling code is not HITAG2 (KAT's HITAG2 attack finds no key), so, as with the 2026
  VW Amarok's, KAT reads every press but cannot compute the next one ([Ford V3](docs/ford_v3.md#validation)).
- **An unidentified KeeLoq remote**: three captures of one remote, serial `2883E6`, buttons 2 and 4
  (`misc/keeloq_btn2_key.sub`, `keeloq_btn4_key.sub`, `keeloq_btn4.sub`). No known manufacturer key decrypts it,
  and the magic-serial searches (types 6, 7 and 8) find nothing; what it belongs to is not known yet.

### Fixed

- **[Ford V3](docs/ford_v3.md) (EU): a Trunk press read as Lock.** The EU button byte is Ford's code inverted —
  `0xFE` Lock, `0xFD` Unlock, `0xF8` Trunk — and the references read only its bit 0, so the C-Max's 18 Trunk
  presses came out as Lock. KAT reads the inverted byte when it is one of Ford's codes (Lock, Unlock, Trunk,
  Panic) and keeps the references' rule for any other byte.
- **[Volvo S40](docs/volvo_s40.md)**: a wrapped line began with "255.", which the site's Markdown read as the start of
  a numbered list, so the page split the sentence "…passes from 0 to 255. Here it would make the counter `8DEC`…"
  into a list. The line is wrapped so that no line starts with the number.

## [1.38.2] - 2026-12-04

Every transmission checked against the remotes' own presses in the recording library: where a remote's
envelope differs from what KAT sent — the time between frames, the preamble, a wake-up — KAT now sends the
remote's. [Transmit](docs/transmit.md#checked-against-the-remotes) lists what was compared, what changed and
what still differs.

### Changed

- **Fiat V2** (Alfa Romeo, Maserati, Jeep and Chrysler fobs): a press is a wake-up burst and five frames 125 ms
  apart, as the family's FCC filings ("only one [frame] may occur within any given 100 ms window", "every
  125 ms until a minimum of 5 packets") and every recording have it. KAT sent doctor-firmware's six frames 2 ms
  apart, about 300 ms in all.
- **VAG Type 4** (the Golf 4 era's VW, Skoda and Seat fobs): a 46-pair preamble, as those remotes send; 1.37.3
  had given them the Audi A3's 126 (the A3 family keeps its 126).
- **Kia V3/V4**: a press opens with the 60 ms carrier that every recorded remote sends before its first frame.
- **PSA 2-Button**: the press repeats every 240 ms, wake-up carrier included, as a held key sends it; KAT sent
  three frames 7 ms apart behind one wake-up.

### Fixed

- **Kia V5's copies ran into each other**: the references close a frame with 400 µs of carrier, so the next
  preamble followed the last bit at once and a receiver (KAT's own decoder too) read one frame of six. KAT closes
  each frame with the 4 ms of carrier a remote holds between its frames.
- **Ford V0**: where two copies of the press met, a frame followed the previous one 48 ms after it started; a
  remote's frames are 100 ms apart, and KAT's now are throughout.

## [1.38.1] - 2026-12-04

A pass over the whole library and the site. Every recording, firmware image and ECU file was already on the site;
this ties them together: recordings to their cars and remotes, firmware to its remotes and makes, remotes to their
filings and families. And VAG, checked against a 2018 Audi Q3's remote and every VAG recording press by press:
next codes step as each remote counts, and decodes no longer invent remotes.

### Added

- **A 2018 Audi Q3's remote** (VAG Type 2: XTEA, 434.42 MHz), ten presses each of Lock, Unlock and Trunk, in the
  recording library (`vag/more/2018_audi_q3_*_x10.sub`). KAT reads 29 of the 30 presses (one Trunk press was
  recorded too faintly), and its next code after a press is the remote's own next press, bit for bit.

- **The Range Rover smart key** (Lear, FCC ID `KOBJTF10A`, the [Ford V1 (JLR)](docs/ford_v1_jlr.md) fob): its filing
  read (2009: a "Range Rover fob" and a "Land Rover fob" with five buttons; 315 MHz on three channels, ASK and FSK
  words in turn; one board for every 315 MHz version, another for every 433.92 MHz European one) and its photographs,
  with pictures of a research partner's key and its board, whose controller is an NXP PCF7953. Tied to Ford V1 (JLR)
  as likely, by its timing; the firmware library's Land Rover `5E0U40247` renewal file is linked to it. New chip
  pages: PCF7953, PCF7900 (its transmitter in TRW's Chrysler key), PCF7952.
- **62 more FCC filings read**, with notes on their remote's page (173 remotes have them now, from 111): every
  remote the site ties to a protocol now has its own filing read where one is online, and so do the remotes of KAT's
  recordings and firmware. Continental's Kia, Nissan, GM, Alfa Romeo and VW keys, Denso's Hyundai, Kia, GM and Toyota
  keys, Hyundai Mobis, Alps, Omron, TRW, Marquardt, Strattec, Huf and Siemens VDO keys. Nine are new on the site (223
  FCC IDs, from 214); five of them were downloaded for this: the newer Lear JLR key and four of the firmware library's
  fobs.
- **Remote families:** GM's Denso keys (read as [Chevrolet V0](docs/chevrolet_v0.md)), Ford's 315 MHz Continental
  smart key ([Ford V3](docs/ford_v3.md)), the Alfa Romeo and Maserati FOBIKs (with the Chrysler ones,
  [Fiat V2](docs/fiat_v2.md)), two more Chrysler keys whose filings give the FOBIK's timing (likely Fiat V2), and
  Jaguar Land Rover's Lear keys, the 2009 fob and the 2017 one with UWB, which files the same signal; three Toyota
  remote-head keys join Denso's family and a Strattec key the Siemens FOBIK's.
- **Firmware linked to its remotes:** 15 more key-fob renewal files link to their remote's page, where the file's
  part number is the filing's product code (SVI-DMFNA04 is FCC ID `SY5DMFNA04`, 5WK49127 is `KR55WK49127`, …).
- **Make pages list the make's firmware images and ECU tuning files**, beside its protocols, recordings and FCC IDs.
- **A remote's page lists the recordings of the cars it is listed for** (46 remotes, 104 recordings), with the
  caution that a car can have more than one remote.

### Changed

- **47 more recordings name their car** on the site (249 with a model, 397 with a make): file names that give the
  model without the make (`2008_focus_lock`, `giulietta_open`, `tundra19_lock`, `25mazda_cx50…`, `pt_lck100`) or
  a misspelt make.
- **[Unread recordings](docs/unidentified_captures.md) covers every unread file again** (102 of the library's 601):
  new sections for the Peugeot 208 Silca key (five recordings and an IQ capture: clean PSA frames that do not
  decrypt), the Mazda ute and a Volvo key; counts brought up to date there and in [Recording a remote](docs/recording.md).
- On the firmware page, Land Rover's renewal files are under "Jaguar / Land Rover" with the JLR modules.

### Fixed

- **VAG next codes step as the remote counts.** Only the Audi A3-family fobs (Type 3) move the counter 3 per press;
  Types 1, 2 and 4 move it 1 — measured press by press on every VAG recording (the Q3, Passats, Golf 4,
  Skoda/Seat, a VW Suran's 60 presses). Since 1.37.0 KAT advanced every VAG type by 3: the car accepts such a
  code, but the remote then needs extra presses to catch up, and two codes written for a resync were not
  consecutive. [VAG](docs/vag.md#counter-step) lists the recordings.
- **VAG decodes no longer invent remotes.** The references' check lets a wrong AUT64 key through about one time in
  five, and for a 500 µs frame they try key 3 first, so about one Audi A3 press in five was shown as a Type 4 frame
  of a remote with a random serial (211 such decodes in the library, in every A3 recording), and the real press
  went missing. KAT now accepts a key only when the decrypted button byte is exactly the button the frame sends
  in clear, which every genuine frame of every type satisfies; the A3 presses read as the A3's own.
- **`--emit-next` builds on the newest press** of a capture holding several; it took the first, whose next code the
  remote had already sent, so the car ignores it (for the Q3's Unlock recording it wrote counter 0x12, a code the
  remote sends later in the same file).
- **`--emit-next` writes what "Send next code" transmits**: the encoder's copies for one press (three for VAG and
  most car remotes), not one upload. A VAG Type 1/2 file held a single frame; the Q3 itself sends five.
- [VAG](docs/vag.md) described the Type 3/4 upload as ProtoPirate's 45-pair one and the counter as +1; it now
  describes the encoder as it is, the counter step of each type and the real remotes' envelopes.

- **`KR5FS14`** was shown as read (VAG Polo): its filing is a 434.42 MHz key, and the recording that tied it, a
  2020 Atlas's, is at 315 MHz. The coverage map now checks a recording's band against the read filing's own
  frequency, not only the parts catalogues'.
- **The Siemens 5WY72XX remote's page showed none of its six recordings** since the library was reorganised (its
  link still named the old folder). The site build now stops on such a link, on extra pictures for an FCC ID the site
  does not have, and on a firmware link to a page that does not exist.
- **109 recording names on 32 pages** still read as before the library's reorganisation in 1.35.0
  (`PT_300xUNL.sub`, `HondaCivic2008.sub`, …); they now name the files as the library has them.
- **`CQOFD01240`'s page showed photographs of a microwave oven** since 1.16.0: its filing's internal-photo exhibit is
  the wrong document. Its pictures are gone; every other remote's first picture was checked by eye.
- A parts catalogue's "Jaguar Range Rover" is a Land Rover, and its "Land Rover Cruiser" a Toyota Land Cruiser (it
  had listed a Toyota key among the Land Rover remotes).

## [1.38.0] - 2026-12-04

Twenty-one more FCC filings on the site: the Hyundai and Kia remotes of 1999-2009, read from their exhibits, with
pictures of their boards. Four of them send a frame KAT reads.

### Added

- **21 FCC filings of Hyundai and Kia remotes, 1999-2009**, on the [FCC ID](https://kat.karazajac.io/fcc.html) and
  [remote](https://kat.karazajac.io/remotes.html) pages, each with notes taken from its test report, operational
  description and manual (frequency, modulation, timing, frame, the parts it names) and, for the 18 that have them,
  its internal photos: Omron Korea's OKA remotes (307.9 or 313.85 MHz FSK; a 24-bit ID and a 16-bit code that changes
  at every press), Bontec's and Hyundai Autonet's (311 to 433.92 MHz).
- **Remotes tied to Kia V1 and Kia V2 by their filings.** Hyundai Autonet's HA-T001, HA-T008 and HA-T036 file the
  frame KAT reads as [Kia V2](docs/kia_v2.md) field for field (1 kbit/s Manchester, a 260-bit header, two 52-bit
  frames); HA-T001 sends it on-off keyed at 433.92 MHz. Bontec's HM-T002 files [Kia V1](docs/kia_v1.md)'s (625 bit/s
  Manchester, 56 bits), on-off keyed. Bontec's HM-T011 and HM-T012 and Autonet's HA-T038 send Kia V1's frame FSK,
  which KAT's Kia V1 decoder, AM only, does not take: they are listed, not tied.

### Changed

- **Hyundai/Kia RIO stays AM** ([The remote](docs/hyundai_kia_rio.md#the-remote)). None of those filings describes
  its frame (pulse widths at about 960 bit/s, 64 bits that are the same at every press); the cars Flipper-ARF names
  had AM remotes as well as FSK ones, and the one 433.92 MHz remote among them is ASK.
- **The 2013-2016 Santa Fe's Continental smart keys and the rest of their family** (Hyundai, Genesis and Kia keys) are
  listed as filed: since 1.37.4 nothing ties them to SantaFe 13-16, and the FCC data now says so.

## [1.37.4] - 2026-12-03

FM remotes are written and sent FSK: KAT no longer makes an OOK file or transmission of a remote whose
car listens for FSK.

### Fixed

- **Files and transmissions of FM remotes are no longer OOK.** A protocol whose remotes are FSK only
  (Kia V3–V7, Ford V1/V2, Honda Static/V2/V6, Mitsubishi V0, Mercedes, Hörmann BiSecur … every preset
  in its row of [transmit.md](docs/transmit.md#per-protocol-presets) is 2-FSK) was sent, and exported
  as `.sub` / `.fob` / key file, with AM650 when it reached KAT through an OOK receiver (a Flipper's
  `rx_raw`, the AM path) or came in a key file saved with an OOK preset. The car's receiver is FSK and
  never hears that. Such a capture now goes out, and is written, with its protocol's FSK preset; a
  capture's own FSK preset (another deviation, a custom image) still wins, and AM/FM protocols keep
  the OOK they were received with ([Choosing the modulation](docs/transmit.md#choosing-the-modulation)).
- **`kat --emit-next` writes the preset KAT would send with.** It copied the capture's `Preset:` lines
  and wrote OOK650 when there were none; it now chooses as `.sub` export does, so an FM remote's next
  code is never written OOK.
- **Audi V3, Ford V3, Mazda V0, Mazda V1 and Mazda V2 put their FSK preset first.** Every recording of
  them in the library is 2-FSK (Mazda V2 24 of 24, Audi V3 7 of 7, Ford V3 6 of 7, with the testers'
  recordings agreeing), yet a capture with no preset or receive path of its own went out AM650.
- **SantaFe 13-16 is AM/FM, FM476 first.** FoxFW flags it AM, but every 2013–2016 Santa Fe remote filed
  with the FCC is 2-FSK: the Hyundai Mobis flip keys, which file Kia V2's frame, and the Continental
  smart keys. An FSK recording now reaches its decoder, and a key file without a preset goes out
  FM476; an OOK capture keeps its own preset. [Its page](docs/santa_fe.md#the-remote) now says what the
  car's remotes send: none of them sends this frame. The FCC map no longer ties the Continental Santa
  Fe / Azera / Genesis smart keys to it; that tie was an assumption, and their single 0.46 s block does
  not fit.

## [1.37.3] - 2026-12-02

### Fixed

- **VAG remotes now transmit the long preamble a real car needs to wake up.** The Type 3/4 encoder
  (every Audi/VW/Seat/Škoda fob) copied ProtoPirate's 45-pair (~45 ms) preamble and 10 ms repeat
  gap. A Flipper in receive mode re-decodes that, but a car's receiver is asleep and needs the full
  preamble to wake and settle its gain before it looks for the sync — so the cryptographically
  correct frame was ignored and the car did nothing. Every real Type 3/4 fob KAT has captured sends
  a 126-pair (~126 ms) preamble and repeats ~1 ms apart; KAT now transmits that measured envelope.
  This is the missing half of the v1.37.0 +3-counter fix: the counter made the value right, the
  preamble makes the car listen. The frame content is unchanged — `kat --emit-next` still reproduces
  a real fob's next code bit-for-bit.

## [1.37.2] - 2026-12-02

### Fixed

- **Jaguar Land Rover key recovery (`--jlr-recover`) no longer needs the fob pressed on a button KAT
  names.** Recovery and decode now accept a deciphered frame on the fold of its ID alone — the
  cryptographic check that pins the car key — and read the button out rather than requiring it to be
  Lock, Unlock or Trunk. A fob captured only on its Panic or Light button could not be recovered
  before, because the correct key deciphered to a button the filter rejected. The two codes are now
  named too (`08` Light, `10` Panic), and any other shows as its raw code.

## [1.37.1] - 2026-12-01

### Changed

- **`kat --emit-next` names the button it sends, and reminds you of `--button`.** Each line now reads
  `captured Lock | … next Lock` (the remote's own button name), and when no `--button` is given KAT
  notes that it kept the captured button and how to change it — so a next code built from a Lock
  capture isn't transmitted as Lock when the intent was to open the car.

## [1.37.0] - 2026-12-01

The recordings and firmware move to repositories of their own, `kat --emit-next` writes a remote's
next rolling code from the command line, and VAG remotes' rolling counter is corrected to advance by
three per press — the step a real fob uses.

### Changed

- **The recordings and the firmware in repositories of their own.** The recording library is
  [KAT-Recordings](https://github.com/KaraZajac/KAT-Recordings), which KAT includes as a git submodule at
  `IMPORTS/` (clone with `--recurse-submodules`); the firmware images and the ECU tuning files are in
  [KAT-Dumps](https://github.com/KaraZajac/KAT-Dumps). KAT's history was rewritten without them, so the
  repository is about a tenth of its size, and a clone made before has to be made again. The site links
  every file there: the Firmware page's files are no longer served from kat.karazajac.io itself.

### Added

- **The ECU tuning-file library, by make**: two collections that are public on the internet, the
  youyoukiller.free.fr mirror and the DUMPS collection (a 38-part RAR archive), rehosted as they were
  published with nothing left out: 19,736 files of 54 makes, every archive inside them unpacked (the 10
  that are damaged or locked are kept packed), car folders under their own names, a page for each make,
  and every file's origin in `MANIFEST.tsv`. A car or ECU is tied to its engine-ECU family where its file
  names or the ECU's own text name one (never from a size); Engine-ECU families counts each family's cars
  and ECUs and links to them. A filter box takes its words from the address (`?q=bosch edc16`).
  `scripts/ecu_library.py` writes the site's data from a clone of KAT-Dumps.
- **`kat --emit-next`**: write a decoded remote's next rolling code as a transmittable RAW `.sub`,
  from the command line, the way the terminal interface's "Send next code" does. A captured code is
  single-use — the receiver has already seen its counter — so KAT advances the counter, re-encrypts
  with the fob's own key, and before writing each file decodes the frame it built back to check the
  serial is unchanged, the counter advanced by one press and the checksum valid. `--button` picks the
  button (default: the captured one), `--count` writes successive codes for a receiver that needs two
  in a row to resync, and `-o`/`--out` names the output. A decode KAT cannot resend (a receive-only
  decoder, or a remote it holds no key for) is refused, and nothing is written.

### Fixed

- **VAG remotes advance the rolling counter by 3 per press, not 1.** Measured across 15 consecutive
  presses of one Audi A3 fob (`IMPORTS/vag/more/audi_a3_p8.sub`): every step is +3, whatever the
  button. "Send next code" and `--emit-next` now re-encrypt at counter + 3, so the frame they build
  is the one the fob would send on its next press. A counter + 1 code — what KAT produced before —
  is one the fob never sends, so the car ignores it even though the decode and the cipher are right.

## [1.36.0] - 2026-11-30

Every firmware dump KAT has, on the Firmware page; a collection of ECU tuning files; and 23 more recordings.

### Added

- **Every firmware dump KAT has, on the Firmware page**: the images that were held back are published
  too, 242 files in all: the Porsche, Maserati and Ferrari modules, the Audi A5 BCM2's data flash, the
  2024 Fiat body computer, the 2017 Jaguar XJ's RFA and a second JLR RFA, the Peugeot 307 body
  computers and engine ECU, 33 engine-ECU and immobiliser dumps (each linked from its ECU page) and two
  key transponder reads. What is blanked follows one rule: what could identify the car. VINs, remote
  keys and fob IDs are blanked, and so is anything a program image copies from the module's data;
  where two cars' images of a module exist, every byte that differs between them is blanked; a module
  whose layout is not mapped yet keeps only its structure and text; engine-ECU and immobiliser dumps,
  which belong to no known car, keep their PINs and codes. An immobiliser-removed image is left out.
- **ECU tuning files**: the youyoukiller.free.fr collection of ECU tuning files (original reads,
  modified maps, photos and notes) is in the repository, `docs/ecu-files/`, with a page that lists it
  by car and links every file. VIN-shaped text is overwritten with X; every file about removing the
  immobiliser is left out, and so is every photo in which a VIN could be read.
- **23 more recordings**: Mini keys read as BMW/Mini V3, BMW FZV and BMW remotes, a 2010 Nissan
  Qashqai (Fiat V1), the Citroën two-button key's long recordings (335 and 350 presses), two Volvo
  recordings KAT does not read, and six more presses of the 2017 Jaguar XJ's second key.

### Changed

- **CI checks out the repository without `docs/ecu-files/`** (a sparse checkout in every workflow):
  the tests and the builds do not need the 1.5 GB collection.

## [1.35.0] - 2026-11-30

The recording library in order by make and model, twenty more recordings from testers and the first IQ captures, and a Recordings page to match.

### Changed

- **The recording library is in order.** `IMPORTS/` has one folder per make, named like the make's
  page on the site (`kia-hyundai`, `gm`, `stellantis-us`, `fiat`, `vag`, `land-rover`, …; gate
  remotes in `gates`, mixed files in `misc`), and every file is named one way, in lower case with
  the year first: `stellantis-us/2019_chrysler_pacifica_…`, `fiat/more/2016_2025_alfa_romeo_giulia_lock.sub`.
  Seven files that were byte-for-byte copies of others are gone (four Kia, two Skyline, a Honda
  CR-V). The move changes no decode: the pinned lists differ only in the paths and the dropped
  copies. A script or note that names a recording by its old path needs the new one;
  `IMPORTS/README.md` lists the folders and the naming.

### Added

- **20 recordings from testers**: a 2017 Ford C-Max (Ford V3: lock, unlock, trunk and a key file),
  a 2016 Peugeot 208's aftermarket Silca key (five recordings KAT does not read yet), three Subaru V2
  recordings of one remote, three 100-press Fiat V1 recordings, four of a Mazda ute's remote and one
  of a ute not identified (neither read yet).
- **IQ captures in the library**: five zipped IQ recordings, in an `iq/` folder of their make: a 2019
  Honda Civic EX from a PortaPack (Honda V5), a 2026 VW Amarok's lock and unlock (Ford V3), the
  Peugeot 208's Silca key from an RTL-SDR, and an unidentified device near 433.55 MHz. Each holds the
  centre frequency and sample rate in its file name or a PortaPack `.TXT`, so `kat --decode` reads
  the unzipped file as it is. `python3 scripts/site_data.py --iq-decodes` pins what the release
  binary reads from them (`testdata/imports_iq_decodes.txt`), with no keys of the machine's own
  keystore.
- **Recordings page**: a table by make (recordings, read, not read, IQ captures, models, the
  protocols read most), a Car column with the year, make and model a file's name gives, recordings
  ordered by car, and buttons that show only what KAT reads, what it does not, the IQ captures or
  the key files. The Car column is on the make, protocol and remote pages too.
- **Firmware**: the program flash of a JLR RFA body module (DPLA part numbers, NXP MC9S12XET256), from
  research partner Tomasz Drewczynski, is on the Firmware page and the Ford V1 (JLR) page. It needed no
  blanking: no VIN and none of the known keys are in it. The module's data flash and EEE, which hold the
  car's key, fob records and VIN, are not published, nor is a second program-flash read that holds bytes
  of them.

### Fixed

- **Why a remote can't be sent**: asking KAT to send a code of a protocol it only reads now says
  why, instead of "Protocol … does not support encoding": KAT has no transmitter for that protocol,
  or the code is a rolling or encrypted one, so a captured press can't be replayed.

## [1.34.4] - 2026-11-29

Transmitting at the captured remote's clock, and the Fiat V1 key held across a counter wrap.

### Added

- **Transmit at the captured remote's clock**: a fresh, key-signed frame now goes out at the bit
  clock measured from the capture it came from, not the encoder's nominal preset timing, so the
  HackRF re-emits at the remote's own timing (PSA fobs run about 10 % off nominal, Fiat V1's fast
  variant about 4 %). The whole upload scales by the one factor — frame structure and copies kept —
  clamped to a safe band so a noisy capture falls back to nominal, and a key file loaded without a
  recording still transmits at nominal ([docs/transmit.md](docs/transmit.md)).

### Fixed

- **The Fiat V1 recovered key across a counter wrap**: when the 10-bit counter wraps the 18-bit
  epoch steps, and the equivalent key KAT had recovered stopped verifying — the detail panel showed
  a "different" key in its upper bytes and a fresh search returned yet another. KAT now re-fits the
  saved key at the stepped epoch, so the key stays the same and only its Epoch moves; "Recover key
  (HiTag2)" sweeps a saved key across the full epoch range before the brute force, and the module
  documents the epoch and why a code sent exactly across the wrap may be rejected
  ([docs/fiat_v1.md](docs/fiat_v1.md)).

## [1.34.3] - 2026-11-29

Fixes in key recovery: KeeLoq from two captures, JLR on an unconfigured module, the HiTag2 search offered after a tag change, and the GPU search falling back to the CPU.

### Fixed

- **"Recover key (HiTag2)" after a Nissan tag**: tagging a Fiat V1 capture Nissan changes which key signs its frames,
  but the menu kept its earlier answer (the search not offered) until another capture was selected; it follows the
  remote tags now, as the detail panel's key does.
- **KeeLoq key recovery from two captures**: two captures can match a wrong key about once every 2^35 tried, so the
  search now tries every requested learning type and keeps all the keys that fit (a false key on type 6 used to hide
  the true key on type 7, which was then never searched). A key is saved to the keystore only when it is the sole fit;
  when more than one fits, none is saved and KAT asks for a third press to tell them apart. Keys found before the
  search is cancelled are kept (`:klbf`, `kat --keeloq-bf`).
- **JLR key recovery on an unconfigured module**: such a module uses the all-zero key, which the 2^32 search never
  produces, so "Recover key (JLR)" and `kat --jlr-recover` reported "no key". The all-zero key is tried first now, and
  those fobs are recovered at once.
- **The GPU key search falling back to the CPU** (KeeLoq and HiTag2): the progress bar no longer runs past 100 % with
  a stuck ETA when the GPU is unavailable or errors mid-search, and a GPU hit the CPU cannot confirm no longer ends a
  HiTag2 search as "no key" — the CPU scan finishes the range.

## [1.34.2] - 2026-11-28

"Send next code" never sends one code twice, and two fixes around the JLR key search.

### Fixed

- **Presses queued before the first went out sent one code several times** (`:lock 1 1`, Enter held in Send
  button…): each was encoded from the capture, which takes a frame only once it goes out, and a car ignores a code it
  has seen. Each now continues from the press queued before it ([docs/transmit.md](docs/transmit.md)).
- **A `.fob` of a capture "Send next code" had advanced imported at its first press**: the import re-read the
  recording, which is the first press, and took its counter, so the next send repeated a code the car had seen. The
  file's frame is kept when it is the same remote's later press.
- **Quitting during "Recover key (JLR)"** asks first, as during the KeeLoq and HiTag2 searches (it threw the search
  away).
- **`--keeloq-bf` with `--jlr-recover`** is an argument error (exit 2): it ran the KeeLoq search alone, over both
  files.

## [1.34.1] - 2026-11-28

Fixes from a hunt for bugs through KAT's flows, files and radios.

### Changed

- **No transmission outside 300–928 MHz**, the band `:freq` and `default_frequency` accept. A capture goes out on the
  frequency its file names, and a typo there (`Frequency: 43392000`) keyed a HackRF at 43 MHz; the status line now
  says why nothing was sent ([docs/transmit.md](docs/transmit.md#frequency)).
- **`config.ini` comments are whole lines** starting with `;` or `#`, as KAT writes them: a value keeps those
  characters, so `export_directory = ~/Flipper #2/exports` is no longer cut at the `#`.
- **`:record <name>` writes `<name>.TXT`** beside the recording (a PortaPack's `center_frequency` and `sample_rate`,
  and `target_frequency`). The samples are tuned below the channel, which only KAT's own file names said, so `:iq`
  read such a recording 250 kHz high ([docs/radio.md](docs/radio.md)).
- **`kat --decode` exits 2 for a path that does not exist**, as `--help` says (it exited 1), once the other paths are
  decoded; a folder it cannot read is reported and counts as a failure.

### Fixed

- **A burst's captures got another frame's pulses** when its frames overlapped (an unchecked PSA frame of `autobf`
  lies inside the next frame): each capture now has its own frame's pulses, for Replay, export and Analyze.
- **The signal menu could run another action**: when the highlighted one left the list while the menu was open (a
  key search ending), Enter ran the row that took its place, with a transmitter Replay. Enter now waits until a row
  is chosen again. The rows that depend on the capture follow the menu's capture, not the list's selection.
- **A saved session none of whose captures this KAT can read** (a newer KAT's) was replaced on exit: it is kept as
  `session.json.bak`, and the status bar says so ([docs/session.md](docs/session.md)).
- **Two copies of KAT running at once** no longer write into one temp file: the session, `hitag2_keys.txt` and the
  remote tags use one per process, and `:clear` removes any a killed KAT left.
- **Crashes**: a command-line argument that is not UTF-8 (a Latin-1 file name, now taken as a path after
  `--decode`, `--keeloq-bf` or `--jlr-recover`); a key file value that starts with a multi-byte character
  (`Bit: €`), which crashed KAT at every start while the file was in the import folder; overflows in the Kia V3/V4
  and Star Line bit collectors and in very long runs of one level.
- **A key file with one byte that is not UTF-8** (a Latin-1 name) was ignored without a word: it loads.
- **`:freq 433.92 315`** was read as 433.92315 MHz, and **`:hop` with a repeated frequency** stored a plan of one
  frequency and lost the list: both are refused.
- **Settings typed with no radio** (`:freq 315`, `:lna 32`) were lost when a radio was found: the first one takes
  them, over its start settings.
- **One NaN or infinite sample in a `.cf32` file** silenced the receiver for the rest of it: such a sample is silence.
- **SoapySDR**: `:record` right after the start named the file with 2 MS/s before the radio had said its rate (it
  waits for it now), and the helper could end after a driver's message that is not UTF-8.
- **A receiver's error after a stop you asked for** (RTL-SDR, HackRF, SoapySDR) could reach the app after `:freq` had
  restarted the radio and show the new run idle: it is only logged.

## [1.34.0] - 2026-11-28

A Flipper Zero's external CC1101 module, and a probe of what a Flipper offers.

### Added

- **An external CC1101 on a Flipper Zero** (a tester's report: KAT used only the built-in antenna).
  `flipper_radio = external` in `config.ini`, the settings bar's new **CC1101** tab or `:flipper ext`
  asks for a CC1101 module on the Flipper's GPIO header, falling back to the built-in radio. Every
  firmware sends on the module; only doctor-firmware's `rx_raw` receives on it too, the others
  receive on the built-in radio only. Until now KAT always asked for the built-in radio. Before it
  asks for the module, KAT checks that the module's driver is on the SD card (without it, the
  official firmware, Momentum, FoxFW and Flipper-ARF restart when a command asks for the module)
  and that a module answers. The header shows the radio in use after the preset (`ext`, `ext TX`,
  `int (no ext)`).
- **`:flipper`**: what a Flipper's firmware and radios offer, without receiving or sending: the
  firmware (from `info device`, without the Flipper's name or hardware ID), the external driver
  and module, which commands can use the module, and the radios in use.

## [1.33.0] - 2026-11-28

FoxFW v2.1.1 (2026-11-22) compared with KAT's ports: a key-file line it added, three changed decoders, one key, and
replay senders. And Fiat V1 reads more of a remote's presses, from a tester's recordings.

### Added

- **AstroStart 2000, Audiovox PRO and Compustar remotes transmit** (fixed codes), as FoxFW v2.1.1's replay sends them:
  from a capture or a loaded key file, three copies (or the file's `Repeat`). Checked pulse for pulse against FoxFW's C.
- **FoxFW v2.1.1's `Data` key-file line** (the whole frame, which its replay sends): KAT writes it for VAG Polo, Renault
  V2 / V4, Chevrolet V0, Mitsubishi V1, Fiat Ducato V0, Audi V2 / V3, Hitag2, Honda V5 / V7 / V8 / V10, Alps FWB1U545
  and Hörmann BiSecur, so a FoxFW v2.1.1 Flipper sends KAT's files whole (before, only their first 64 bits). Checked
  against FoxFW's C on IMPORTS and synthetic frames: KAT's files are byte for byte FoxFW's own.
- **Honda V6 key files**: KAT reads and writes FoxFW's (variant 2, the pulse widths of the 313 path, whole since v2.1.1's
  `DataHi` line). On the IMPORTS OEM recordings 1051 of the 1063 files KAT writes are FoxFW's own.
- **Opel V1 and Continental-KR5V2X**: FoxFW v2.1.1's new 93-bit and 112-bit key files load (FoxFW cannot reopen them
  itself); KAT keeps writing the files every FoxFW version loads.
- **Fiat V1**: FoxFW v2.1.1's 96th built-in HITAG2 key, the one KAT lacked, so KAT now signs the next press of the remote
  in five IMPORTS Panda recordings instead of replaying it.

### Changed

- **Fiat V1 reads more presses**: a 250/500 µs frame's pulses may be 150 µs off (was 100, as in ProtoPirate,
  Flipper-ARF and FoxFW). On a tester's Flipper recordings of 300 presses, whose remote sends one full frame per press
  (so one stray pulse lost it), 185 frames instead of 132, each signed by the remote's key. The IMPORTS recordings give
  the same frames (19 of them more copies).
- **Honda V9** follows FoxFW v2.1.1's rewritten frame: 136 bits (134 to 136 accepted) checked by a CRC-8 (polynomial
  0x2F, final XOR 0x0C), the command byte as the button (0x42 Lock, 0x44 Unlock), the counter at bytes 12 and 13, key
  files with `Data`. KAT's earlier 112-bit files no longer load. No recording of the remote exists; checked against
  FoxFW's C on synthetic frames.
- The unregistered FoxFW ports follow v2.1.1: Audi V1 refuses a button byte with bit 2 or 3 set; FoxFW's Honda V6 paths
  take narrower widths, exactly 45 bits, and refuse degenerate serials; Honda V8's width tolerance is 100 µs.

### Fixed

- Pages that said FoxFW has no encoder for a protocol: v2.1.1 replays many saved frames. KAT still does not build frames
  it cannot (rolling codes, or FoxFW replays KAT's decoder cannot read), and each page says why. Code Alarm's page no
  longer says no Flipper firmware reads it, and Fiat Multi's gives its false matches when run alone.

## [1.32.0] - 2026-11-27

A BelKorn gate-remote decoder and encoder, from the newest RogueMaster and FoxFW.

### Added

- **BelKorn decoder and encoder** (gate / barrier remotes sold as Korn, BelGate, Furniteh and other
  rebrands), from RogueMaster and FoxFW v2.1.1: a 118-bit rolling code with no encryption, one bit
  per pulse (481 / 962 µs), a 36-bit serial, a one-hot button and a 16-bit press counter, the rest
  of the frame a function of the counter and a per-remote origin solved back from any frame. Send
  next code makes the remote's next press (any of its buttons); key files (`Bit: 118`, `Key`,
  `Data`) load and save as on a Flipper, and `:new` creates one (RogueMaster's Add Manually type).
  Checked against FoxFW's C compiled on a PC: 400 generated key files (fields and next-press
  transmissions identical) and 720 clean and damaged recordings (the same 5759 decodes). No
  recording of a real remote exists yet. See [BelKorn](docs/belkorn.md).

### Fixed

- [Subaru V2](docs/subaru_v2.md) said no reference reads that remote. FoxFW v2.1.1 (2026-11-22) does,
  as "Subaru Liberty GT": it reads the plain Manchester bits where KAT reads the differential ones,
  so the two show different numbers for the same key, and its encoder re-sends the stored frame. The
  page now describes it.
- Subaru V2 was described as worked out from several keys (Liberty/Legacy, Impreza/WRX/STI). The
  tester's three recordings are one key: its 32-bit ID field is known to be constant over that key's
  presses, not yet to differ between keys, and the model list was a guess from the file names.
  The pages now say so.

## [1.31.0] - 2026-11-27

A new decode-only Subaru remote decoder.

### Added

- **Subaru V2 decoder** (decode-only): the 433.92 MHz Australian/European Subaru remote-head key of
  the 2010s (Liberty/Legacy, Impreza/WRX/STI and relatives), a third Subaru format distinct from the
  PWM [Subaru](docs/subaru.md) and the US [Subaru V1](docs/subaru_v1.md). Differential Manchester,
  700 µs half-bit, 128-bit frames, worked out from a tester's recordings of several keys. The
  rolling payload is encrypted, so KAT identifies the remote and recovers its 32-bit key ID but does
  not interpret or synthesise the rolling code (a captured press is replayable). See
  [Subaru V2](docs/subaru_v2.md).

## [1.30.1] - 2026-11-27

From a tester's KAT Mobile session with a Ford ute, whose car ignored the codes KAT sent it:
captures are sent where their remote was heard, Ford V1 sends the remote's whole press, and noise
is no longer read as Siemens or Microchip remotes.

### Fixed

- **A capture is sent where its remote was heard.** A HackRF hears ±1 MHz around its frequency, and
  KAT measured where each burst sat, but it sent every capture back on the frequency the radio was
  tuned to. A remote with channels of its own, like the ute's Ford V1 remote, heard 330 kHz below
  and 480 kHz above 433.92 MHz, was sent back on 433.92 MHz. KAT now transmits on the tuned
  frequency plus the measured offset, to the nearest kHz, says so on the status line when that
  differs from the listed frequency, and writes it to the `.sub` and `.fob` exports, so a Flipper
  replaying them uses it too. A capture with nothing measured (a file, a Flipper's) is sent as
  before ([Frequency](docs/transmit.md#frequency)).
- **Ford V1 sends the remote's whole press.** ProtoPirate's encoder holds a press's flags bytes in a
  table but only ever sends its first entry, so KAT sent the frame with flags 08 three times. A
  remote sends it once with each of 00, 08 and 10 (the ute's remote sent 00 and, 0.4 s later, 10, on
  two channels); KAT now does the same, in the same airtime, and a key file's `Repeat: n` sends the
  press n times ([Ford V1](docs/ford_v1.md#encoder)). The JLR encoder set the first send's 00, but
  the burst builder overwrote it with 08; it now sends the whole press too.
- **Noise is no longer read as Siemens or Microchip remotes.** In a long row of noise the
  Siemens-5WY72XX decoder could find its sync by chance and pass its 8-bit check one time in 256,
  and the Microchip HCS361 and HCS362 decoders took a burst of short noise pulses for a frame of
  nearly all 1s (one of them even "identified" by a chance KeeLoq key). The session had eleven such
  decodes. The Siemens sync must now start the row and the payload end inside it, and an HCS361 or
  HCS362 hop must not be within 3 bits of all 1s or all 0s, nor its serial all 1s. Every rtl_433
  test recording and every press of the IMPORTS recordings still reads (one Siemens repeat of 879,
  with noise ahead of its preamble, is dropped; its press reads from its other repeats).

### Changed

- **The Flipper Zero's console session is a file of its own**, `src/radio/flipper_console.rs`: the
  session on its command line, the receive stream that cuts frames out of the noise and the RAW
  `.sub` a transmission is played from, with no serial-port code. KAT Mobile 1.30.1 uses it
  unchanged for its own Flipper Zero support, over Android's USB host API.

## [1.30.0] - 2026-11-26

Hardening from two pull requests contributed by @0magicinside (#9, #10): KAT now copes with an
unplugged Flipper, a stuck SoapySDR driver, a key file with a stray character, a failing GPU and
folders that loop, and writes the key files it saves owner-only.

### Fixed

- **A Flipper Zero reconnects after an unplug.** KAT kept a dead console session as connected, so a
  Flipper unplugged and plugged back in could not be used until KAT restarted. A closed or failing
  console is now noticed, and the next `r` or transmission reopens the port (#9).
- **A stuck SoapySDR driver can no longer freeze KAT.** The receiver read its helper process's output
  in blocking calls, so a driver that hung while opening the radio could make stopping receive, or
  quitting, wait for ever. The helper's frames are now read on their own thread under timeouts
  (15 s to open the radio, 10 s without data counts as a stalled driver, 3 s to quit cleanly), and
  the helper is always stopped and reaped. A driver that reports more samples than its buffer holds
  is refused instead of crashing KAT, sustained overflows no longer silence the helper's heartbeat,
  and SoapySDR's log callback can no longer panic across the C boundary (#10).
- **A key file with a stray character no longer crashes KAT at startup.** The key-file parsers cut
  the hex digits by byte position, so a multi-byte character such as an em-dash could panic while
  loading. They now read character by character: such a line is reported as a bad line, a leading
  byte-order mark (as Windows Notepad writes) is accepted, and a hex value with a leading `+` is now
  rejected (#10).
- **The GPU key search falls back to the CPU instead of missing a key.** When the HiTag2 search's
  survivor buffer overflowed, the GPU's out-of-order writes could hide the lowest candidate; KAT now
  runs that search on the CPU instead. A GPU error or a lost device during a search also falls back
  to the CPU. The HiTag2 GPU pipeline is built once per search rather than once per chunk (#9).
- **Folder scans survive symlink loops**: `:load`, `--decode` and the saved-fob scan remember the
  folders they have visited (#9).
- **SIGTERM and SIGHUP shut KAT down cleanly** (closing its terminal window, for instance): the
  terminal is restored, the radios stopped and the session saved (#9).

### Changed

- **Key files are owner-only.** `hitag2_keys.txt`, `keeloq_mfcodes_user` and `jlr_keys` are created
  with mode 0600 on Unix, and an existing file is tightened when KAT adds a key to it.
  `hitag2_keys.txt` is written through a fresh temporary file that a planted symlink cannot
  redirect, and saves from two searches no longer race (#9).

Thanks to @0magicinside for both contributions.

## [1.29.0] - 2026-11-26

A per-remote "Nissan" tag for Renault-Nissan Alliance keys that look like Fiat V1 on air.

### Added

- **Tag a Fiat V1 remote as Nissan (Renault-Alliance).** A 2010-era Nissan Qashqai (and its
  Renault-Nissan Alliance siblings) sends a key frame byte-for-byte like Fiat V1 on air — the same
  timing, frame and checksum — but authenticates with the Renault HITAG2 key schedule, which has no
  epoch, and a different button map (lock = `0x8`, unlock = `0x2`, which Fiat reads as unlock and
  trunk). KAT cannot tell the two apart from one capture, so the signal menu now offers **Nissan
  (Renault-Alliance)** on a Fiat V1 remote. Tagging it records that UID (remembered across sessions
  in `remote_tags.txt` beside the other key files): the remote then reads as **Nissan V1** with make
  Nissan and the right Lock/Unlock labels, and KAT signs its fresh codes with the Renault schedule.
  An untagged Fiat V1 remote is marked "(possible Nissan)" in its detail. Below a press counter of
  1024 the two schedules produce the same code, so the tag changes the make, labels and the signing
  path; a flat counter past 1024 (which Fiat tracks with an epoch and the Alliance key does not) is
  not yet handled, pending a capture that reaches it.

## [1.28.1] - 2026-11-26

A correctness fix for the PSA 2-Button rolling code, from longer recordings of the same key.

### Fixed

- **PSA 2-Button: the counter is 16-bit and the check byte rule is corrected.** Two longer recordings
  of the same Valeo key (335 + 350 presses) carried the counter across a far wider range than the
  original 96-press capture, moving what had looked like a constant plaintext byte. That byte (byte 2
  of the deciphered block) is the counter's **high** byte — the counter is 16-bit — and the two check
  bytes are a function of the eight-bit sum of the other six plaintext bytes, not of the counter's low
  byte alone. The earlier closed form was that rule with the key's byte 2 held fixed; it verified only
  about 57% of the longer captures, the new rule verifies all 543 distinct counters (and the real
  binary reads every deciphered frame of both recordings). "Send next code" now carries the increment
  into the high byte. The report (`reports/2026-psa-2button-valeo`) and page are updated.

## [1.28.0] - 2026-11-25

### Added

- **PSA 2-Button: the rolling code is deciphered, and KAT generates the next code.** The 64-bit code
  of the Valeo two-button Citroën/Peugeot flip key is the same block cipher as PSA's older code,
  under a 16-byte table recovered — from the captured presses alone, no firmware — by a differential
  attack on the cipher's popcount-driven rotation. A captured frame now shows its press counter, and
  "send next code" transmits the next valid press (counter + 1). KAT ships the table built-in
  (`PSA_2BUTTON_TABLE`), overridable by a `psa_2button_key` file like the older-code `psa_bsi_key`;
  without a table KAT replays the captured frame as before. New report
  (`reports/2026-psa-2button-valeo`). The table was recovered from one key; whether it is shared
  across the family is not yet established.

## [1.27.1] - 2026-11-25

A reliability fix for the RTL-SDR receive path, contributed by @0magicinside (#8).

### Fixed

- **RTL-SDR R820T/R828D tuner initialisation.** The vendored tuner driver wrote its register-init
  block in I2C messages one byte too long — it chunked the data by the full message length and then
  prepended the register-address byte, producing 9-byte transfers where the bus allows 8. Register
  writes are now chunked to match upstream librtlsdr (7 data bytes per message), fixing tuner setup.
- **RTL-SDR USB reads no longer hang or spin on a stall.** Synchronous bulk reads use a finite
  500 ms timeout (an infinite timeout could deadlock shutdown or a thread join); a stalled or
  unplugged dongle is retried a few times and then reported cleanly instead of spinning.
- **RTL-SDR receive robustness.** The receive thread is joined before a new one starts, lock access
  tolerates a poisoned mutex instead of panicking, a retune during shutdown stops cleanly, and the
  gain setter is guarded against integer overflow. New unit tests cover the read state machine, the
  register chunking and the finite bulk timeout.

Thanks to @0magicinside for the contribution.

## [1.27.0] - 2026-11-25

A HackRF driver reliability fix from a contributor, a run of BMW work (the CAS3 remote is now read with its check and can be verified/encoded with the fob's key; a new BMW FZV decoder; a CAS4 model), and a replay transmitter for the PSA two-button key.

### Added

- **BMW CAS4 (F-series) model and key store.** KAT now carries a model of how a BMW CAS4 body
  module computes its remotes' AES-128 rolling-code MAC (per-remote keys diversified from a
  per-vehicle master), read from one module dump, plus a `bmw_cas4_keys` file to hold a car's own
  master. It is **inert**: KAT ships no BMW keys, and the model is not yet wired to an on-air frame
  (the map from the RF frame to the module's telegram is unconfirmed, the same gap as Audi BCM2).
  Note this is a *different generation* from the CAS3 `0xCC` "BMW/Mini V3" remote, whose rolling
  code is HITAG2 (proven against the CAS3 firmware), not AES.
- **PSA 2-Button: a replay transmitter.** The two-button Citroën/Peugeot Valeo key was decode-only;
  KAT can now resend a captured frame (the rolling code's cipher is unbroken, so this is a replay —
  the exact captured code with its own button, sent three times behind a wake-up carrier — not a
  next-code encoder). Works from a live decode or a reloaded `.fob`. See
  [docs/psa_two_button.md](docs/psa_two_button.md).
- **New decoder: BMW FZV** — a BMW remote central-locking fob (AM, ~500 µs differential Manchester,
  64-bit `0x30`-sync frame with a per-car ID byte and a 48-bit encrypted rolling code), reverse-
  engineered from testers' captures. KAT had no decoder for it, and some of its frames were
  coincidentally mis-reported as "Nissan V0" (that decoder shares the same physical layer and has
  only a weak 12-bit lock). BMW FZV uses a much stronger gate — a `0x30` sync confirmed by a repeated
  copy — and is registered ahead of Nissan V0, so it now claims these frames correctly. Decode-only
  (the rolling code is encrypted). See [docs/bmw_fzv.md](docs/bmw_fzv.md).

- **BMW/Mini V3 (CAS3): verify the rolling code, recover the counter, and send the next code — with
  the fob's own key.** Like JLR, Audi BCM2 and the PSA older code, KAT ships no BMW keys; a fob's
  HITAG2 secrets (uid, 48-bit key, counter) go in a `bmw_cas3_keys` file read from the owner's own
  module. When a decoded frame's ID matches a loaded fob, KAT reproduces the CAS3's own check —
  recovering the full 32-bit counter in the module's `0x6D0` resync window, confirming the HITAG2
  authenticator against `b4..b7`, resyncing the stored counter, and marking the decode authenticated
  (a ✓ on the name). The encoder then builds the fob's next valid code. Inert without a key: the air
  frame alone stays decode-only. The secrets' layout in a CAS3 module dump is now mapped from the
  firmware's NvM table (ids/keys/counters/uids at fixed EEPROM offsets), with an extractor script.
  See [docs/bmw_v3.md](docs/bmw_v3.md).

### Changed

- **BMW/Mini V3 is now read as the BMW CAS3 remote, with its check.** The frame's layout comes from
  a CAS3 module's own firmware (a dump from a specialist): `0xCC`, 8 payload bytes and an XOR check
  byte that FoxFW's decoder never reads. KAT now checks it (all 8 bits, or the 7 that survive when
  the last bit runs into the gap after the frame), reports the counter from the right byte (the
  last payload byte, the low byte of the key's 32-bit counter, instead of bits inside the
  authenticator), and on a checked frame also decodes button 1 and the button-release telegram,
  which FoxFW's button list drops. On the 2004 E60 recording in IMPORTS all 61 frames pass the check
  (57 before, unchecked). The CAS3 checks the authenticator with HITAG2, not AES; KAT's HITAG2 code is
  proven equal to the CAS3's own routines. See [docs/bmw_v3.md](docs/bmw_v3.md).
- **CI and release workflows** are modernised (contributed in #7): a dedicated build-check workflow
  for Linux and Windows, updated action versions, clippy on the vendored HackRF driver, and build
  concurrency. Release binaries are unchanged (Linux x86-64 and aarch64, macOS and Windows).

### Fixed

- **HackRF driver: FFI lifecycle and callback safety** (thanks to @0magicinside, #7). The vendored
  `libhackrf` now owns the device handle cleanly (callback handles never close the device, so
  stopping or dropping a stream can no longer double-free or deadlock the callback context), guards
  the FFI receive/transmit callbacks against panics unwinding across the C boundary and against
  malformed transfers, and refuses to start a second stream while one is active. The HackRF
  controller joins a stopped receive thread before reopening the device and tolerates a poisoned
  lock instead of panicking.

## [1.26.0] - 2026-11-25

The PSA older-code key table now ships with KAT: because it is one table shared across the whole 2001–2012 Peugeot/Citroën platform, these remotes decipher and re-encode out of the box with no key file.

### Changed

- **PSA older two-button code: the key table now ships with KAT.** The legacy Peugeot/Citroën
  older-code key is a single table shared across the whole 2001–2012 platform (recovered from one BSI
  module's firmware, GitHub issue #6). Because it is global, not per-car, KAT now carries it built in
  (`keystore::PSA_BSI_TABLE`), so these remotes decipher and re-encode out of the box with no key file.
  A `psa_bsi_key` file in the config folder still overrides the built-in table. See
  [docs/psa.md](docs/psa.md) and `reports/2026-psa-rke-73373067`.

## [1.25.0] - 2026-11-24

Three findings held back for coordinated disclosure are published here as KAT reports, with their decoders and encoders now in KAT: Subaru V1, the Ford V1 (JLR) rolling code, and the legacy PSA two-button "older code" (GitHub issue #6). Real per-vehicle keys and VINs stay out of both the reports and the code; KAT ships no car keys.

### Added

- **Subaru V1**: the US 2012-2019 remote-head key (FCC ID CWTWB1U811, 315 MHz), which no reference reads. OOK Manchester with a 122 µs half-bit; a 56-bit frame of a 24-bit ID, a button nibble (Lock, Unlock, Trunk; Panic is Wimmenhove's code and unconfirmed on this format), a plaintext 20-bit counter and a byte-XOR check. Decodes and transmits (counter + 1, three copies like the fob). Worked out from recordings of two 2014 keys; the EU/AU "Subaru" decoder is unchanged. See [docs/subaru_v1.md](docs/subaru_v1.md).
- **Ford V1 (JLR): deciphering, encoding and key recovery** ([ford_v1_jlr.md](docs/ford_v1_jlr.md)). Jaguar Land Rover's 2015–2018 keyless fobs send Ford V1's frame with the 8 rolling bytes enciphered under the car's key — a three-round Feistel network with AES-128 round functions. With that key (read from the owner's keyless module; KAT ships none) in a `jlr_keys` file, KAT deciphers the button, counter and ID and makes the next code. The key carries only 32 bits of effective entropy (it has the form X‖~X‖~X‖X), so `kat --jlr-recover` recovers it from two captured presses of a fob in about a minute. Research report: `reports/2026-jlr-rke-bj32-15k601`.
- **PSA older two-button code (GitHub issue #6): deciphered and encodable** ([psa.md](docs/psa.md)). The legacy Peugeot/Citroën two-button remotes (roughly 2001–2012) encipher their frame with a block cipher whose 16-byte key is global to the whole platform, recovered from one BSI module's firmware. With that key table in a `psa_bsi_key` file (KAT ships none), KAT reads the remote's identity, 16-bit counter and button, and makes the next code. Research report: `reports/2026-psa-rke-73373067`.
- **Security reports** (`reports/`). A research report for each finding above, documenting the radio, the cipher, the weakness and the impact. Real per-vehicle keys, VINs and the PSA key table are withheld, the same way KAT keeps real key IDs out of its pages.

## [1.24.0] - 2026-11-24

An ECU & immobiliser reference section on the site, an encoder for the Audi V3 BCM2 frame, and the Maserati keys read with their check — plus recordings of a Maserati Levante, a 2026 VW Amarok and a 2015 Mercedes FBS3 key.

### Added

- **ECU & immobiliser reference** ([ecu.md](docs/ecu.md)). A companion to the RF protocol pages for the
  wired side of the car: how engine ECUs and body modules hold their immobiliser secret, the
  memory‑device families, how a dump is read, and family pages for PSA, Magneti Marelli IAW (TMS374),
  Mercedes Temic and BMW. The PSA page documents where the legacy Peugeot/Citroën ECUs keep the PIN,
  recovered by reverse‑engineering the trade "PSA Calculator" tool; concrete per‑vehicle codes are kept
  out, as the RF pages keep real key IDs out.
- **Recordings of a Maserati Levante key, and more of the Maserati Ghibli key**, from the key specialist
  (`IMPORTS/fiat/more/2016_2021_maserati_levante_*`, `IMPORTS/fiat/more/2016_2021_maserati_ghibli_*_2.sub`):
  32 and 30 presses, all read as Fiat V2.
- **Recordings of a 2026 VW Amarok key**, from a tester's PortaPack IQ captures, converted to Flipper files
  (`IMPORTS/vag/more/2026_vw_amarok_{lock,unlock}.sub`): the Ford-built Amarok's key sends Ford V3 at about
  434.24 MHz, 20 Lock and 20 Unlock presses, all read ([ford_v3.md](docs/ford_v3.md#validation)).
- **Recordings of the 2015 Mercedes FBS3 key that read**, from the key specialist, made at 433.95 MHz
  (`IMPORTS/mercedes/more/2015_mercedes_fbs3_{lock,unlock}_2.sub`): 4 lock and 5 unlock presses, all
  Mercedes V1. The key's first recordings, at 433.92 MHz, stay unread: the key sends about 30 kHz higher
  ([unidentified_captures.md](docs/unidentified_captures.md#mercedes-benz-2015-fbs3-key)).
- **Audi V3: an encoder for the BCM2 frame** ([audi_v3.md](docs/audi_v3.md#encoding-the-bcm2-frame)).
  With the car's secrets in an `audi_bcm2_keys` file (read from the owner's BCM2 module; KAT ships
  none), KAT makes a key's real next press — it recomputes the frame's AES-128 MAC to confirm the key
  fits a capture, then raises the counter and re-signs for "Send next code" or a chosen button. The
  MAC is read from the module's firmware and not yet confirmed against a real car's frames, so the
  encoder is experimental until recordings of a dumped car's own keys verify it. Without a matching
  key, and for the older FoxFW-style frames (encrypted hop), KAT offers Replay only.

### Changed

- **Audi V3: every key of a BCM2 car reads, named with its key** ([audi_v3.md](docs/audi_v3.md#the-modules-side-from-its-firmware)).
  The firmware of an Audi BCM2 module, read by the key specialist, shows what the frame's first byte is: which of
  the car's keys sent it (1–8), the key's status and the button; the 48 bits after it are an AES-128 MAC. KAT
  read only the first key's frames; it now reads every key, status and button, with the sum checked, and names
  them "Lock, key 2". FoxFW's Audi V3 turns out to be a second key's frames read one bit early: FoxFW's own
  decoder reads them as its two buttons, which KAT now reads whole, with their key and sum.

### Fixed

- **Fiat V2: the Maserati keys' frame and its check** ([fiat_v2.md](docs/fiat_v2.md#the-maserati-keys-hitag2-frame-kats-from-the-captures)).
  The Ghibli and Levante keys send the frame of the HiTag2 remotes in the 2016 paper "Lock It and Still Lose It",
  with an XOR check, which KAT now verifies (122 of 122 presses). KAT shows the button from the button flags the
  FCA keys also send, and the frame's 10-bit counter. Before, it showed the raw button byte, whose low bits are
  the counter's. A Maserati frame with a counter of 0x080–0x09F would have been read in the FCA keys' layout; the
  check is now tried first. KAT reads no rolling-code hop from this frame (it is 7 bits longer than the references'
  and the hop does not sit at their offset), so the frames are replayed, not forward-encoded, and "Recover key
  (HiTag2)" is not offered for them.

## [1.23.0] - 2026-11-23

Fiat V2 reads the button and counter of every FCA key, and Audi V3 reads a 2008–2015 Audi A4's key, both from a key specialist's recordings of seven keys, which are now in the library.

### Added

- **Audi V3: the 2008–2015 Audi A4's key (BCM2)** ([audi_v3.md](docs/audi_v3.md#the-bcm2-keys-frame-kats-from-the-captures)).
  The key sends Audi V3's signal at 868.35 MHz with a frame FoxFW's decoder does not read: a start bit and 12
  bytes, the last the sum of the others. KAT now reads it: the button (Lock, Unlock, Trunk), a 32-bit counter
  that goes up by 3 with every press, and the sum, which it checks. These are the first Audi V3 frames in the
  library.
- **Recordings of seven keys from a key specialist**, 20 presses of each button: an Alfa Romeo Giulia's, an
  Alfa Romeo Stelvio's, a Jeep Wrangler's and a Maserati Ghibli's (`IMPORTS/fiat/more/2016_2025_*`,
  `IMPORTS/stellantis-us/more/2019_2025_*`, `IMPORTS/fiat/more/2016_2021_*`), all read as Fiat V2, the Ghibli's in the
  references' own layout; and a 2008–2015 Audi A4's (`IMPORTS/vag/more/2008_2015_*`), read as Audi V3. With them
  came two recordings of a 2015 Mercedes FBS3 key and three of a Maserati Levante key that may be damaged. KAT
  reads nothing from those, and [Unread recordings](docs/unidentified_captures.md) says what they hold and how to
  record the keys again.

### Fixed

- **Fiat V2: the button and counter of every FCA key** ([fiat_v2.md](docs/fiat_v2.md#the-fca-fobs-layout-kats-from-the-captures)).
  KAT read the Chrysler and Jeep keys' own layout (button flags and counter) only on the top nibbles of the two
  keys it knew, so the new Stelvio's and Wrangler's presses showed the raw button byte (251, 187 or 123) and one
  counter for the whole recording. The nibble differs from key to key; the layout is now read on any frame whose
  flag word has its shape. The counter is now the top 14 bits of the word KAT showed: they go up by exactly one
  with every press on all five keys in the library, where the 16 bits went up by 1 to 7. They are also the
  counter of ProtoPirate's "FCA layout", which opens on one top nibble only.

## [1.22.4] - 2026-11-23

PSA frames show all 80 bits, and a frame of PSA's older two-button remotes (2002 to the CAN cars) names its remote and no longer passes for a decrypted one ([issue #6](https://github.com/KaraZajac/KAT/issues/6)).

### Added

- **PSA: the older two-button remotes' type** ([psa.md](docs/psa.md#a-third-kind-of-block-the-older-code)).
  The two-button remotes of about 2002 to the CAN cars (Berlingo/Partner, Xsara Picasso, 206, 307, 406,
  C2, C3) send an older code in PSA's frame, with the remote's type in its header. The detail panel now
  names the remote with its type and part number (e.g. "Citroën C3 XTR, front fog lights, 2002 to CAN",
  type 0C1A, 6554RE), from a list of ten types a reader sent ([issue #6](https://github.com/KaraZajac/KAT/issues/6)),
  and gives "older code, not decoded" as its encryption: the rest of such a frame is scrambled by a rule
  that is not known.

### Fixed

- **PSA: the whole 80-bit frame in the detail panel** ([psa.md](docs/psa.md#frame-layout)). The Key/Data
  row showed the frame's first 64 bits and said "128 bits" (the references' count); the last 16, which KAT
  always received, showed nowhere ([issue #6](https://github.com/KaraZajac/KAT/issues/6): "only capturing
  8 of the 10 bytes"). It now shows all 80, as rtl_433 does.
- **PSA: an older-code frame is no longer taken for a decrypted one.** The XOR check and the key search
  ran on these frames too, and both are short: of a 2005 Peugeot 206's 58 published frames, one passed
  the XOR checksum and the search found a key for another, each with a "serial" no other frame had, and
  KAT offered to send both. A frame whose header is a listed older-code type is now neither checked nor
  searched, and its CRC shows as `none`.

## [1.22.3] - 2026-11-22

RTL-SDR dongles open as librtlsdr opens them: a USB transfer the dongle stalls while it opens no longer stops it (a tester's dongle with an FC0013 tuner: "Pipe error"), and `kat.log` says how far the open got.

### Fixed

- **RTL-SDR dongles that stall a USB transfer while they open now open** ([radio.md](docs/radio.md#rtl-sdr-tuners)).
  A tester's dongle with an FC0013 tuner stopped with "Failed to open RTL-SDR …: Pipe error" on Linux and Windows,
  where rtl_433 works with it. Three steps of opening a dongle failed the open where librtlsdr, which rtl_433 uses,
  goes on: the dummy write at the start (librtlsdr resets the dongle when it fails), reading the EEPROM (a dongle
  without one stalls it) and the tuner's first setup. KAT now goes on as librtlsdr does and writes a warning to
  `kat.log`; an EEPROM that cannot be read no longer counts as one that turns the bias tee on. `kat.log` also has
  the RTL-SDR driver's own lines now (the tuner it found, how far the open got, the step that failed), and the
  error no longer says "Pipe error" twice.

## [1.22.2] - 2026-11-22

Ford V3 no longer cuts other remotes' frames short: its frames are held back like the rtl_433 ports', which gives the library four Honda presses more and reads the LDV T80 recordings as LDV V0, with their buttons. The Jaguar Land Rover page adds the keyless module's record of a fob's key, its transport key and a second key.

### Changed

- **Ford V1 (JLR) page** ([ford_v1_jlr.md](docs/ford_v1_jlr.md)): the record the keyless module builds for a fob
  (its ID, a 2-byte tag and the 16-byte key), the transport key in the firmware that a fob without a slot is met
  with (tried as the recorded fobs' button key: no match), a second key beside the first, and that the module
  offers no way to read its key back over diagnostics.

### Fixed

- **Ford V3 no longer cuts other remotes' frames short** ([ford_v3.md](docs/ford_v3.md#validation)). Its EU path
  takes any 104 Manchester bits at 240/480 µs behind 30 short pulses, the reference C checks nothing else, and an
  Xhorse Honda V0 remote sends that kind of signal: on the library's three recordings of one, Ford V3 read 7 frames
  of noise inside the presses (all zeros, all ones, serial 0), and each of them reset every decoder, Honda V0 in the
  middle of a press. KAT now holds Ford V3's frames back as it does the rtl_433 ports': one is listed unless another
  decoder reads the same signal, and its hit resets only the decoders held back this way (the rtl_433 ports and
  itself). The three recordings now list 4 more Honda V0 presses, one more press as Nidec RKE (the remote's serial,
  button and counter), and no Ford V3 frame. The 2022 Ford Escape's 20 frames are unchanged.
- **The LDV T80 recordings read as LDV V0** ([ldv_v0.md](docs/ldv_v0.md)), with the fob's button and a counter
  that differs in every press. Ford V3 completes the same frame 24 bits sooner and listed it with button 1 and
  counter FFFF in every press, lock and unlock alike; with Ford V3's frames held back, LDV V0's stand. A stored
  frame (a capture, a `.fob`) imports as LDV V0 too. LDV V0 names its buttons as the recordings do, 2 Lock and
  1 Unlock (FoxFW names none, and KAT's generic names had them the other way round).

## [1.22.1] - 2026-11-21

Hopping and Jaguar fixes: a note when a hop or listening frequency misses the fob frequency next to it (`433` is not 433.92), no more stall on an RTL-SDR or SoapySDR radio after the hop list changes, one serial per Jaguar Land Rover keyless fob, and a page of its own for that fob.

### Changed

- **`:hop` and `:freq` say when a fob frequency close by is not heard** ([radio.md](docs/radio.md#frequency-hopping)).
  A tester's hopping "between 315 and 433" caught nothing: `433` is 433.000 MHz, and a receiver hears from
  about 1.15 MHz below its frequency to only 0.65 MHz above it, so a fob on 433.92 MHz goes unheard, on any radio.
  `:hop 315 433` now adds "A fob on 433.92 MHz is not heard: 433.00 MHz hears 431.86–433.64 MHz (use 433.92)",
  for any frequency of the default hop list that lies within 1.5 MHz of what you gave and that none of it hears.
- **Ford V1 (JLR) has its own page** ([ford_v1_jlr.md](docs/ford_v1_jlr.md)), with a row of its own in the
  site's protocol tables, its recordings and its make (Land Rover and Jaguar); the Ford V1 page points to it. New
  from flash and EEPROM images of three cars' keyless modules, one of them before and after a fob was learned:
  a module learns a fob from its transponder ID alone (the ID, a count, a state byte and two checksums,
  CRC-16/ARC and Fletcher-16); one fob was learned into three modules; every check of the fobs uses one 16-byte
  key that sits 0x70 bytes before the EEPROM area key programmers export; the keyless-entry check is AES-128 over
  a constant, the key's slot, a random 29-bit challenge and the fob's ID; button presses are checked by the
  XGATE co-processor, whose code is in flash the usual image leaves out. This corrects the section added in
  1.20.0, which took the keyless-entry block for the button code and said the key was not in a memory dump.

### Fixed

- **Hopping on an RTL-SDR or a SoapySDR radio could stop for good on one frequency** after the hop list was
  changed while it hopped (`:hop <list>`, `:hop dwell`, the Hop setting off and on): a retune asked for under
  the old list that landed under the new one moved the hopper one place along its list, so it asked next for
  the frequency the radio was already on, a retune these radios' readers never report, and waited for it.
  The hopper now goes on from the frequency the radio is on. A HackRF only lost one dwell to it.
- **Ford V1 (JLR) shows one serial per fob**: the fob's folded ID, bytes 5–6 of the frame (`8472`, `E5AE` in the
  library). It was bytes 3–6, which hold the flags byte too, so the repeat of a press showed a second serial
  (`26088472` beside `26008472`). Key files keep the reference C's `Serial`, bytes 3–6.

## [1.22.0] - 2026-11-21

More radios: RTL-SDR dongles with the older E4000, FC0012, FC0013 and FC2580 tuners, one of which used to take KAT's terminal down, and, to receive, any radio SoapySDR drives. The tuner drivers come from librtlsdr, so the release binaries are now distributed under the GNU GPL, version 3 or later.

### Added

- **RTL-SDR dongles with an E4000, FC0012, FC0013 or FC2580 tuner** ([radio.md](docs/radio.md#rtl-sdr-tuners)).
  KAT's RTL-SDR driver, rtl-sdr-rs, knows only the R820T, R820T2 and R828D; it is now vendored
  ([vendor/rtl-sdr-rs](https://github.com/KaraZajac/kat-core/tree/main/radio/vendor/rtl-sdr-rs)) with librtlsdr's drivers for the four older tuners ported to Rust. On
  every scenario of their tests they make the C drivers' I2C transactions byte for byte (tuning across each
  tuner's bands, the gains, the filters, the frequencies they refuse); they have not been tried on a dongle yet,
  so a report from anyone who has one is welcome. A manual gain goes to the tuner's nearest step, as librtlsdr's
  tools do, and `kat.log` names the tuner of each dongle KAT opens.
- **SoapySDR radios, receiving** ([radio.md](docs/radio.md#soapysdr-radios)): an Airspy, SDRplay, LimeSDR,
  PlutoSDR, USRP, bladeRF or any radio SoapySDR has a module for, when SoapySDR is installed (`device = soapy`
  for those alone). KAT does not link SoapySDR: a helper process of its own (`kat --soapy-helper`) loads the
  system's library (ABI 0.7, 0.8 or 0.9), so the radios' libraries print to `kat.log`, not the screen, and a
  crash in one cannot take KAT down. It works as an RTL-SDR in KAT: one gain, hopping, `:record` (`.cf32`), at
  2 MS/s or the nearest rate the radio has. KAT leaves out the RTL-SDRs and HackRFs SoapySDR lists, which it
  drives itself. Checked end to end with a SoapySDR module made for the test, not yet with a real radio.

### Changed

- **The release binaries are distributed under the GNU GPL, version 3 or later** (README, License): the ported
  tuner drivers are GPL-2.0-or-later. KAT's own code stays BSD-3-Clause, `:license` says what the build
  contains, and the release archives carry the GPL as `COPYING`. `cargo build --release --no-default-features
  --features gpu` builds KAT without those drivers, under the BSD license.
- **The site and docs name the new radios**: the receive chain page has sections on RTL-SDR tuners (which tuner
  hears what, with osmocom's ranges) and SoapySDR radios; the install guide, the home page, the glossary and the
  credits (README, `:credits`, the site's footer) follow.

### Fixed

- **An RTL-SDR whose tuner KAT did not know took the terminal down** when it started receiving ("Failed to find
  tuner, aborting", from a tester's RTL-SDR with an FC0013): the driver panicked in the receive thread. A dongle
  with a tuner KAT does not know is now reported in the status line ("its tuner is not one KAT knows", and
  which tuners it reads).

## [1.21.0] - 2026-11-20

The Kia V0 family checked against its recordings and against sources outside the Flipper firmwares: Honda V0 read and sent by the remote's own frame and check (its Lock no longer goes out as a Panic), every type's press sent once as the recorded remotes send it, and "Send next code" keeping the captured button.

### Changed

- **Honda V0 is read by its own frame** ([kia_v0.md](docs/kia_v0.md)), the Nidec / Omron remote of Hondas and
  Acuras that rtl_433 decodes on its own: a 16-bit counter, the 24-bit id, a constant 5, the button and a check,
  which is a CRC-8 (polynomial 0x21) over the counter and the button (rtl_433 calls it "not a checksum"). Every
  one of the 1,360 frames KAT reads from nine remotes in the recordings passes it, and rtl_433's OEM recordings
  do too. KAT now shows the id as sent (the references show its bytes bit-reversed), the check, and rtl_433's
  button names: 3 Lock, 4 Unlock, 5 a trunk or panic press, F and 6 their long presses (the references called
  a Lock "Unlock3" and a Panic "Lock2").
- **The Kia V0 family sends the press the remotes send, once** (Kia, Suzuki, Mitsubishi and Honda V0). Re-encoded,
  every recorded press is the remote's next press, all its bits, in all 760 cases the recordings hold, and the
  upload is the recorded press pulse for pulse. The references send their upload three times; Kia's press now
  closes with 1.5 ms as the fobs do (was 1.0), Mitsubishi's repeat follows 80 short pairs (was 81), and Honda's
  preamble is the remote's 320 short pairs (was 40).
- **Mitsubishi V0 buttons are shown as numbers**, and every TX command keeps the captured button. The 2011 Pajero
  recorded sends 3, 4 and 6, which the references named with Kia's names (Trunk, Panic), and their Lock and
  Unlock sent Kia's 1 and 2, which it never sends.

### Fixed

- **Honda V0 transmit sent the wrong buttons.** Lock went out as the panic button's long press and Trunk as a
  code no remote sends, both with wrong checks, behind 40 preamble pairs where Omron's filings give 324 for the
  receiver to wake up. Lock, Unlock, Trunk (5 then F) and Panic (5 then 6) now send the remote's codes.
- **"Send next code" could send another button** for the Kia V0 family: the types' own codes overlap KAT's generic
  ones (Suzuki's 4 is Unlock, the generic 4 Trunk), so a Suzuki Panic, Trunk or Unlock capture, a Kia Panic or a
  Honda Unlock capture went out as another button. Encoders can now tell the captured button from a command
  (`encode_next`).
- **Honda V0 frames that also pass the Kia CRC** (one in 256) were lost, as in the references: the decoder waited
  for a Kia gap that never comes. The five in the recordings are read now.
- **The coverage map tied the 2005 Civic recordings to NHVWB1U521**, a Tohoku Alps remote whose filing gives
  another signal (1 kbit/s, 256 ms a press); the recordings are a 433.92 MHz remote sending the Omron frame. The tie
  is dropped (17 model-years less counted as read), and OUCG8D-387H-A, an Omron remote whose filing describes this
  signal ("324 bit codes" of wake-up), joins the list with the pictures from its filing.

## [1.20.1] - 2026-11-20

Chrysler V0 read and sent the way its fob builds its frames: the fob's own fixed code, button and 16-bit counter, checked by the frame's sum, where the references' model showed 160 serials for one fob; and transmit sends the fob's next press as the fob sends it.

### Changed

- **Chrysler V0 reads its frames by the rule they are built by** ([chrysler_v0.md](docs/chrysler_v0.md)), not by
  the references' model. The frame is a sum byte, the low byte of a 16-bit press counter and eight bytes XORed
  with it, sent backwards when the sum is odd; all 732 frames in the six recordings of the PT Cruiser's fob
  follow it. KAT now shows that fob's fixed code (`FD3BA1C3`, where the references' model gives 160 different
  serials), its button byte (`20` Lock, `10` Unlock) and its counter (`3B85`, one lower with every press, where
  theirs is the sum's low six bits). It reads a frame whose sum holds, whatever its fixed bytes (the references'
  checks hold only for this fob's), and none whose sum fails. **Transmit sends the fob's next press**, as the fob
  sends it: the counter one lower, the requested button, the frame twice behind one preamble, once. Each recorded
  press re-encoded is the fob's next press, all 80 bits, in all 721 cases the recordings hold, and a Lock after
  the last Unlock press of the open recording is the close recording's first press. Before, KAT sent the
  references' payloads A and B, twice; B is a frame no fob sends. Key files are unchanged: the references' lines,
  which their firmwares read back when they send from a file.

## [1.20.0] - 2026-11-20

Two decoders worked out from recordings in the library that nothing read (the European Lexus UX 250's smart key, with a CRC-16, and a 1999 Volvo S40's remote, which shows how Chrysler V0's frame is built), every recording KAT still cannot read gone through with what its remote sends and what to record it with, the presets that hold FSK keys, and the site set as a technical report and checked against the program page by page.

### Added

- **Volvo S40** ([volvo_s40.md](docs/volvo_s40.md)): the remote of a 1999 Volvo S40, which no reference reads. It sends Chrysler V0's signal with a 64-bit frame. The frame is not encrypted: byte 0 is the sum of seven bytes, the counter's low byte and six fixed ones, and the rest is those bytes with the counter byte XORed into each, sent backwards when the sum is odd. KAT checks the sum and shows the counter and the fixed bytes. Worked out from the one recording in `IMPORTS/VOLVO`, which holds two presses, not one: both read. Which byte is the button one button's recording cannot tell, so KAT sends nothing.
- **Lexus UX** ([lexus_ux.md](docs/lexus_ux.md)): the smart key of a 2021 Lexus UX 250 (the European model), which no reference reads as recorded. Two-tone FSK at 433.66 MHz, differential Manchester at 1435 bit/s; a 256-bit frame four times back to back a press, every byte from the second on beginning with a 1: the key's ID and the button (lock, unlock) in the clear, 128 bits that change with every press, and a CRC-16 (polynomial 0x1021) over the rest. KAT decodes it and shows the ID and the button; the cipher of the 128 bits is not known, so there is nothing to send. FoxFW's Lexus V0 reads the first 224 bits of the same frame as sent, without the differential step. Worked out from the two recordings in `IMPORTS/toyota/`, which had been unidentified: ten presses, all read.

### Changed

- **Chrysler V0: what its frame is made of.** The 732 frames KAT reads from the Chrysler PT Cruiser's fob are all built by the rule above, with eight fixed bytes behind a 16-bit counter's low byte ([chrysler_v0.md](docs/chrysler_v0.md#frame-80-bits)). The C's seed is that sum's low six bits, its payload B the frame sent backwards, and its serial changes along the count: KAT reports 160 for this one fob, whose fixed bytes are the same in every frame. KAT keeps the C's decoding; the page says what it means.
- **Unread recordings** ([unidentified_captures.md](docs/unidentified_captures.md), formerly "Unidentified captures"): every recording in `IMPORTS/` that KAT reads nothing from, 87 files, gone through one by one. 74 hold no data: the remote's carrier or noise only, because an FSK remote was recorded with an AM preset, or with an FM preset of the wrong deviation or speed, or on the wrong frequency. For each car the page gives what the remote sends according to its FCC filing (with the exhibit and page), what the recording shows, what to record it with, and which KAT decoder should read a good recording. Six hold a signal no frame has been read from (the 2008 Vauxhall Zafira and the BYD Atto 3, where the "106-bit Manchester burst" found earlier is a square wave), and seven hold nothing at all.
- **Recording a remote: which preset** ([recording.md](docs/recording.md#which-preset)). What the Flipper's receive path keeps and drops (TI's CC1101 datasheet and the firmware's RAW recorder: pulses of 50 µs or less are lost, 20 µs on doctor-firmware), why `FM476` holds nothing of the Continental keys of Kia, Hyundai and Genesis (±47.6 kHz and 4.8 kBaud against their ±15 kHz and 15.6 kBaud), how to add a custom preset to a Flipper with the register data of "F4" and "Honda1" (proven) and "FM29F" (worked out, untried), and the settings for an SDR recording.

- **The site is set like a technical report.** A serif text face on a light page (dark when the reader's system is), tables with three rules and no boxes, numbered sections on the protocol pages and the guides, one link colour, and colour kept for what it has to say: a status, or a field of a frame. The animated background, the gradients, the emoji and the pill lists are gone. The fields of an example frame are marked with a bar under or over their digits; serial, button and counter have a hue each, chosen to stay apart for colour-blind readers.
- **The landing page is less than a third of its length**: a title and an abstract, the figures the site counts itself, what KAT does in six entries, and the parts of the reference in one table. Its install steps are now a page of their own, [Install and run](https://kat.karazajac.io/install.html), with the command-line examples; its list of every protocol is the [protocol table](https://kat.karazajac.io/protocols.html), which also has the two notes on protocols that are mapped or ported but not decoded. The version on the landing page comes from the program's own data, so a release no longer edits it by hand.
- **Ford V1 (JLR): the encrypted variant documented from the firmware.** The [Ford V1 page](https://kat.karazajac.io/ford_v1.html) now sets out what reverse-engineering the Jaguar Land Rover KVM established: the rolling half is `AES-128(key, P)[0:8]` (ECB of one block, encrypt-only), the 16-bit header value is the fob's transponder ID folded (`ID_high XOR ID_low`), and the plaintext is built from a monotonic counter, a command selector and fixed constants. The per-car AES key is **not** present in a flash/EEPROM dump (no key schedule, no expansion, none found by scanning), so KAT stays decode-only for these fobs.

### Fixed

- **VAG key files saved with `Bit: 0`** (`IMPORTS/vag/more/vag_032.sub`, which has every other line of a Type 4 key) are read as 80 bits when the frame decrypts to the file's own serial, button and counter. Every reference's loader refuses such a file.
- **The site checked against the program, page by page.** 32 protocol pages written before their decoder last
  changed now describe the code as it is: how many copies a press sends and what a key file's `Repeat` line does
  (most said one copy), key files, Opel V1 reporting every button as its C does, Porsche Cayenne counting only its
  LOW sync pulses, Kia V6's sync, CRC and fields, VAG's dispatch byte, Mazda Infinity's 192-cell window, and the
  recordings KAT now reads where a page said none did (Mazda V0, Mazda Siemens, Renault V1, Renault V1 (ARF),
  Honda V2, Hitag2). The Hitag2 RKE page says what its key recovery assumes and that no real remote has confirmed
  it; the HiTag2 pages describe the key shown in both byte orders. The [Feron page](https://kat.karazajac.io/feron.html)
  says that a command's second byte is the complement of the first, which RogueMaster's C has checked since
  2026-11-19 and KAT does not yet, so the one Feron frame in the library, in a Beninca recording, is a false match.
  The transmit guide says which encoders take `Repeat: 0` as their default count.
- **Makes, remotes and references on the site.** Ten makes' summaries name the decoders added since they were
  written (VW-1, Opel Rolling, Renault 1-Button, Suzuki TS002, PSA 2-Button) and the Jaguar recordings. Seventeen
  parts installed in the car (the units of Mazda's smart keyless systems, a Hyundai/Kia body unit, a Honda
  immobilizer ring), which the FCC data had listed as remotes, are listed apart, so the site counts 173 remotes,
  not 190. 38 more remotes have pictures from their FCC filings (165 of the 173), and two lost images that were a
  test lab's letterhead or blank. The [About page](https://kat.karazajac.io/about.html) names the commit of each
  reference the ports were last compared with, and what has changed upstream since. The Analyze and install pages
  show the app's Analyze report and action menu.

## [1.19.0] - 2026-11-20

A recovered HiTag2 key is shown in both byte orders and stays in view, the encrypted Jaguar Land Rover keyless fob is recognised (decode only), every press of a long-frame remote is listed, and the list and the overlays are tidier. No protocol more.

### Added

- **Ford V1 (JLR)**: KAT now recognises the encrypted Jaguar Land Rover 2015–2018 keyless fob (part BJ32-15K601, NXP PCF7953P / Hitag-Pro, 434 MHz). It sends Ford V1's frame but fills the rolling half with an AES code KAT cannot read, so it is reported as **"Ford V1 (JLR)"**, decode-only: the fixed header is the remote's identity, and KAT no longer offers to emulate it (it had wrongly claimed "complete emulation") — the rolling code is encrypted, so only Replay works. Genuine Ford V1 remotes are unaffected. See [docs/ford_v1.md](docs/ford_v1.md).

### Changed

- **A HiTag2 key stays in view, in both byte orders.** When "Recover key (HiTag2)" finds a key, an overlay shows it in the standard order (what qDoctor has, and what doctor-firmware's key prompt and the `Hitag2 Key` line of a key file take) and, for a Fiat V1 or Fiat V2 remote, in the Fiat order too (what the remote's line in `hitag2_keys.txt` has), each with what takes it. The detail panel of every capture whose key KAT has then shows it in a **HiTag2** row, also for a key from `hitag2_keys.txt`, a loaded key file or a reference's embedded list. Until now the key stood once in the status line, in one order, and was gone with the next message; a Fiat key read out of `hitag2_keys.txt` instead is in the other order and does not work typed into qDoctor.
- **Key recovery says when it runs on the graphics card**: "(GPU)" in the progress line of the KeeLoq and HiTag2 searches.
- The captures list says how many captures are out of view ("↑ 2 · ↓ 14 more"), as the menus and the file browser do.
- The help and the radios overview are as wide and as tall as their text (they sat in a box of 80 % of the terminal), and PgUp / PgDn in the help, the reports, the license and the credits move by what the overlay shows (they moved ten lines whatever its height).
- Without a radio there is no signal meter beside the list: the list has its columns.
- The action menu keeps a space after its longest action.
- **The vulnerability panel says what protects a remote KAT can send**: "Static code, no encryption" for a fixed-code remote and "No encryption, a counter that goes up with each press" for one that sends a plain counter, where it said "Encryption is broken" of every remote.
- The list's Protocol column is as wide as its longest name, and a little more: on a wide terminal it took all the room there was, and a name stood a hundred columns from its frequency.
- A long path in the status line (an export's) wraps after a `/`, not inside a folder's name; the site's fact boxes break file paths the same way.
- The help, radios, license and credits overlays name all their keys in the help bar, as Analyze and Compare do.

### Fixed

- **Presses left out of the list.** A file of several presses of a remote with a frame longer than 64 bits (Honda V5, Ford V1, Fiat V2, the Continental Honda remotes) listed only the first press of each button: the rest were taken for repeats, because only the first 64 bits of a frame, its fixed part, were compared. The counter is compared too now, as for a burst received live. Of the 427 recordings that decode, 26 list more captures: one of 35 presses of a Continental remote listed 1 capture and lists 35, a Jeep remote's 8 presses listed 4 and list 8.
- Wording: "Found 1 file … Import it?" at startup (was "Import them?"), the `:clear` prompt's warning on a line of its own, "Btn: 0x04" for a numbered button (was "Btn: Btn 4 (0x04)"), "RF: -" for an undecoded signal like its other empty fields, "41 bits after 1 pulse" in Analyze, and `:new`'s message without "counter -" for a remote that has no counter.
- The changelog page's crumbs file it under Reference, as the site's menus do.
- The home page's two screenshots of the app were of 1.8.0, whose action menu still offered Timing analysis; they show 1.18.0 now, at the same size.
- The HiTag2 Hell page still said KAT's search stays on the CPU; the README, the KeeLoq page and the home page did not mention the graphics card that 1.18.0 uses.

## [1.18.0] - 2026-11-19

KeeLoq and HiTag2 Hell key recovery now run on a graphics card when one is present, several times faster than on the CPU, which stays the fallback. No protocol more.

### Added

- **GPU key recovery** (cargo feature `gpu`, on by default). The KeeLoq manufacturer-key search (`--keeloq-bf`) and the HiTag2 Hell key recovery run on a graphics card when one is present — Vulkan on Linux and Windows, Metal on macOS, DirectX 12 on Windows — through `wgpu`, with no driver or shader toolchain to install. The results are identical to the CPU, which stays the fallback when there is no usable GPU. On a modest laptop GPU a KeeLoq type-8 (2⁴⁰) search drops from about 21 to about 11 minutes and a full HiTag2 Hell sweep from about 20 to about 7 minutes; a desktop graphics card is several times faster again. Build with `--no-default-features` for a lean, wgpu-free KAT.

## [1.17.1] - 2026-11-19

The fixes a review of 1.16.2 and 1.17.0 found, already on `main`: VW-1 sends a new code on every press (1.17.0 sent the same one again after the first), protocols that carry no checksum no longer show "CRC FAIL", and PortaPack `.TXT` files are read more carefully. No protocol more.

### Fixed

- **VW-1 sends a new code on every press.** After a transmission KAT keeps the frame sent on its capture when it is the remote's next press, and it went by the counter, which VW-1 does not have: its rolling state is a register. So 1.17.0 sent the same next code on every press after the first, a code the car had already taken, also when Unlock followed Lock. Each protocol now says what moves (the counter, or VW-1's register). A VW-1 recording cut right after a frame's stop carrier now reads that frame too.
- **No "CRC FAIL" for protocols without a check.** VW-1, PSA 2-Button and the six KAT-own decoders of 1.15.0 (Kia Mobis, Kia Denso, Kia Forte, GM RFA, Isuzu Rolling, Isuzu Static) carry no checksum but showed a failed one in red; they now show "-", as their pages say.
- **PortaPack `.TXT` files are read more carefully.** A byte-order mark (the file saved again in an editor) no longer hides its first line, a file that is not UTF-8 is still read, a centre frequency below 24 MHz is ignored, and a sample rate above 40 MS/s is refused rather than used.
- **HiTag2 key recovery**: a `Hitag2` capture must be the 103 bits of a Hitag2 RKE frame, and a search that finds no key says that Hitag2 RKE's IV is not confirmed against a real remote.
- **Compare** no longer says that a long frame's 64 bits are its first ones: which 64 KAT keeps depends on the protocol.
- **Pages**: the VW-1 key's `1J0 959 753 A` unit is its own transmitter, made by Hella, not a receiver, and its board has a 2.00 MHz ceramic resonator, not a crystal. The home page and the README no longer say that every decoder is checked against the reference C code (KAT's own are checked against recordings), name the Flipper Zero beside the HackRF for transmitting, and list PortaPack files. The glossary explains LFSR.

## [1.17.0] - 2026-11-18

Two more remotes no reference in KAT's set reads, worked out from recordings their owners sent in: the oldest Volkswagen Group flip key (the published "VW-1" scheme, a 24-bit LFSR with no key, which KAT can also send) and a two-button Valeo key for Citroën and Peugeot. HiTag2 key recovery now also takes Hitag2 RKE captures, and FM recordings settle what the 2008 Vauxhall Zafira's remote is not.

### Added

- **HiTag2 key recovery for Hitag2 RKE remotes.** "Recover key (HiTag2)" now also accepts `Hitag2` captures (`hitag2_rke.rs`, NXP PCF7946/7947, Garcia et al. 2016): two presses of one remote recover the 48-bit key through the same HiTag2 Hell attack KAT runs for Fiat V1 / Renault V1 / Fiat V2, saved to `hitag2_keys.txt`. **Decode only** — KAT does not transmit Hitag2 RKE (no verified encoder; its timing spans several OEMs), and the recovery is **unverified against a real remote**: the IV is assumed to be Renault's (`lctr<<4 | btn`), and a wrong IV only yields "not found", never a false key.
- **VW-1** ([vw_1.md](docs/vw_1.md)): the oldest Volkswagen Group rolling-code remote (VW/Audi/Seat/Skoda, ~1998–2005), which no reference in KAT's set reads. On-off keying at 433.93 MHz, pulse-width coding at 667 bit/s, a 60-bit frame sent two or three times a press. This is the "VW-1" of Garcia, Oswald, Kasper & Pavlidès, *Lock It and Still Lose It* (USENIX Security 2016): there is no secret key, only an obfuscation of the fob's UID and a 24-bit LFSR (feedback x²⁴+x⁷+x²+x+1) clocked 23 times a press. KAT decodes it and computes the captured remote's next press (Lock or Unlock); nothing has been sent to a car. Worked out from a tester's recordings of one VW flip key (628 presses, all read). Not KAT's [VAG](docs/vag.md) (the newer 80-bit AUT64/XTEA frame).
- **PSA 2-Button** ([psa_two_button.md](docs/psa_two_button.md)): a two-button Valeo flip key for Citroën and Peugeot, which no reference reads; worked out from a tester's recordings of one Citroën key. On-off keying at 433.9 MHz, Manchester at 2415 bit/s; a press is 78 ms of carrier, a pause, and one 76-bit frame closed by 2.5 ms of carrier: the byte `CE`, a button nibble (`C` Unlock, `3` Lock) and a 64-bit code. Decode and display only: the code is a rolling code KAT cannot continue. It is a weak one, though: its bytes are XORs of the press counter's low byte, of one more changing byte and of values that stay, and the page lists what the 100 presses show. 90 of the 100 presses are read; no other file of the library changes.
- **FM recordings of the 2008 Vauxhall Zafira's remote** (`IMPORTS/opel/2008_vauxhall_zafira_sri_lock_fm476.sub` and `2008_vauxhall_zafira_sri_unlock_fm476.sub`, four and three presses, sent in by the tester), made to see what the AM recordings could not show. They show the same: a carrier with dips at the same places, and no second tone. So the 1.16.0 notes went too far in saying the remote is not on-off keyed: it does not switch between two tones on either side of its frequency, and whether it does more than switch its carrier off for a moment only IQ samples will tell. Nothing reads the recordings. [unidentified_captures.md](docs/unidentified_captures.md#vauxhall-zafira-2008) has the test and the two readings that are left.

## [1.16.2] - 2026-11-18

PortaPack IQ captures (`.C8` / `.C16`) open directly, with the capture's `.TXT` giving the frequency and sample rate, and a 2019 Honda Civic EX's remote joins the library. Both were already on `main`; this is the release that ships them.

### Added

- **PortaPack captures open as they are.** KAT reads the `.C8` (signed 8-bit) and `.C16` (signed 16-bit) IQ files a PortaPack's Capture app writes, with `--decode`, `--iq`, `:iq` and the `:load` browser, and takes the sample rate and the frequency from the `.TXT` the PortaPack saves beside the capture (`center_frequency=`, `sample_rate=`). `--freq` and `--rate` still win; without the `.TXT` the rate has to be given. ([Receive chain](docs/radio.md#iq-files))
- **A 2019 Honda Civic EX's remote** (`IMPORTS/honda/2019_honda_civic_ex_lock_x3_unlock_x2.sub`, sent in by a tester as a PortaPack capture): the first recording of Honda V5 from a known car. Three presses of Lock and two of Unlock, all read. `docs/honda_v5.md` has what the samples show of the signal (2-FSK ±16 kHz, 7873 bit/s, a wake-up burst before each frame) and why KAT has no encoder for it: the rolling word behaves as a cipher's output.

## [1.16.1] - 2026-11-18

Two corrections that follow doctor-firmware. Kia V5's Lock and Unlock were the wrong way round. And a Fiat V1 key file had its HITAG2 key in a byte order doctor-firmware does not take; KAT now writes that firmware's order, and uses the key a loaded file names.

### Changed

- **A key file's `Hitag2 Key` line is used.** Loading a Fiat V1 or Renault V1 key file whose `Hitag2 Key` line reproduces the file's frame makes that key the remote's saved key, for the run and in `hitag2_keys.txt`, as doctor-firmware does. Fiat V1 lines are read in either byte order, so files from doctor-firmware, ProtoPirate, Flipper-ARF and older KAT versions all bring their key along. KAT ignored the line before.

### Fixed

- **Kia V5: Lock and Unlock were the wrong way round.** Button `1` is Lock and `2` is Unlock, as doctor-firmware has them; KAT had Flipper-ARF's names, with the two swapped. A capture that listed "Unlock" now lists "Lock", and Send's Lock and Unlock transmit `1` and `2`. Trunk (`4`) and Horn (`8`) are unchanged. `docs/kia_v5.md` says where each name comes from.
- **Fiat V1 key files: the `Hitag2 Key` line had its bytes in an order doctor-firmware does not take.** KAT wrote the key as the Fiat cipher takes it, as ProtoPirate and Flipper-ARF do; doctor-firmware writes and expects the standard HITAG2 order, which has those bytes with the last two in front, so it showed `KEY:??` for a recovered key in a KAT file. KAT now writes doctor-firmware's order. ProtoPirate and Flipper-ARF do not take that line; no order serves all three. `hitag2_keys.txt` is unchanged: there doctor-firmware itself keeps a Fiat V1 key in the cipher's order.

## [1.16.0] - 2026-11-18

Three remotes no reference reads, worked out from recordings their owners sent in: the Suzuki TS002, an old two-button Opel key and an old one-button Renault key. KAT can send the first two as well. And kat.karazajac.io gets the hardware: a page per remote with pictures of its circuit board, the chips, and example frames with their fields marked on every protocol's page.

### Added

- **Recordings of a 2008 Vauxhall Zafira's remote** (`IMPORTS/opel/2008_vauxhall_zafira_sri_lock.sub` and `2008_vauxhall_zafira_sri_unlock.sub`, 15 presses each, sent in by a tester). Nothing reads them yet: the remote is not on-off keyed, and the AM recording holds only the instants its signal changes state. [unidentified_captures.md](docs/unidentified_captures.md#vauxhall-zafira-2008) has what can be seen: a clock of 106.7 µs, a press of two frames sent twice each, a constant start, and where lock and unlock differ. FoxFW's Opel V0 describes this signal, and takes the three short bursts between the frames for bits.
- **Suzuki TS002** ([suzuki_ts002.md](docs/suzuki_ts002.md)): the two-button remote key Calsonic Kansei made for Suzuki, which no reference reads. On-off keying at 433.92 MHz, a 72-bit frame four times a press: a button byte, a 24-bit ID and a 32-bit code. The code is not encrypted: it is the ID again, rotated by the press counter, next to the counter itself. KAT decodes it and sends the next press (Lock or Unlock). Worked out from a tester's recordings of one remote: 230 presses, all read. Nothing has been sent to a car.
- **Opel Rolling** ([opel_rolling.md](docs/opel_rolling.md)): an old two-button Opel remote key, which no reference reads. On-off keying at 433.92 MHz; a bit is a period of 600 or 900 µs. A 60-bit frame three times a press: the button, a 24-bit serial, a 12-bit counter under one of 16 masks that the remote picks for each press, and a check nibble. KAT decodes it, lists the short frame the remote repeats while a button is held, and sends the next press. Worked out from a tester's recordings of one remote (399 presses read). Whether the masks are the same in every such remote is not known, and nothing has been sent to a car.
- **Renault 1-Button** ([renault_one_button.md](docs/renault_one_button.md)): an old one-button Renault remote (its board is dated 1999), which no reference reads. On-off keying at 433.92 MHz, Manchester at 1056 bit/s; a 70-bit frame two to four times a press: 24 bits that never change, 36 that change with every press, and an XOR check byte. KAT decodes it and shows the ID. The 36 bits show no structure, so there is nothing to send. Worked out from a tester's recording of one remote: 110 presses, all read.
- **Recordings from testers**: the Suzuki, the Opel and the Renault remote above (`IMPORTS/suzuki/`, `IMPORTS/opel/`, `IMPORTS/renault/`), and about 50 presses of each of an FCA remote's six buttons at 315 MHz (`IMPORTS/stellantis-us/more/fca_siemens_5wy72xx_*.sub`), which KAT reads as [Siemens 5WY72XX](docs/siemens_5wy72xx.md): 301 presses, the sequence up by one each.
- **The site has the hardware** ([Remotes](https://kat.karazajac.io/remotes.html), [Chips](https://kat.karazajac.io/chips.html)). A page for each of 188 remotes: pictures of the remote and its circuit board (from the internal photos of 121 FCC filings, and from four remotes' owners), notes on what the filing says about the signal, the cars it is sold for, the chips on the board with their data sheets where those are public, and the protocol that reads it. Protocol and make pages show their remotes.
- **Example frames on every protocol's page**: real frames from the recordings as KAT shows them, with the digits that hold the serial, the button and the counter marked. KAT finds the fields itself: a field is marked only when the same bits give its value in every frame of the protocol in the library (`docs/data/frames.json`, written by `scripts/site_frames.py`). `docs/data/protocols.json` now carries each protocol's button names.

## [1.15.1] - 2026-11-17

PSA remotes get the right buttons: KAT numbered every PSA remote's buttons one way, and for one of the two frame types that made Unlock lock the car. Found with a tester's recordings of a three-button Delphi remote, which also showed a button KAT did not read, presses it missed, and a Chevrolet V0 frame that was another remote's preamble. Also in this release: kat.karazajac.io as a reference work.

### Added

- **kat.karazajac.io is a reference work.** Every protocol's page has a box of facts that the program itself writes out (`docs/data/protocols.json`, from the new test `site_data`), the recordings KAT reads with the protocol and the FCC IDs tied to it. New pages: [all protocols in one table](https://kat.karazajac.io/protocols.html), [a page per make](https://kat.karazajac.io/makes.html), [the recording library](https://kat.karazajac.io/captures.html) with a link to each of its 490 files and what KAT reads from it, [FCC IDs](https://kat.karazajac.io/fcc.html), [coverage by model-year](https://kat.karazajac.io/coverage.html) with the remotes a recording is wanted of, a [glossary](docs/glossary.md), [Recording a remote](docs/recording.md) (which Flipper preset holds which signal), [About this site](docs/about.md), and a search over all of it. A recording or source file named in a page's text opens in the repository. `scripts/site_data.py` writes the data; the landing page's counts come from it.
- **Recordings of a three-button Delphi remote** (`IMPORTS/psa/delphi_remote_*.sub`, ten presses of each button, sent in by its owner). [psa.md](docs/psa.md#the-delphi-remote) has what they show.

### Changed

- **Isuzu Rolling's line coding reads "Differential Manchester"** in a capture's details; it said Manchester.

### Fixed

- **PSA: Unlock locked the car** ([psa.md](docs/psa.md#buttons)). KAT numbered every PSA remote's buttons as Flipper-ARF names them: 0 Lock, 1 Unlock, 2 Trunk. A Peugeot 307 key (a TEA frame) does send those. A three-button Delphi remote (an XOR frame), recorded by its owner ten presses a button, sends 1 for Lock, 2 for Unlock and 3 for its third button: its Lock presses were listed as "Unlock", its Unlock presses as "Trunk", and KAT's Unlock sent the code that locks. KAT now numbers by frame type, on the list and when it sends: XOR frames from 1, TEA frames from 0. What that remote's third button does on its car is not known; it is listed as "Button 3" and KAT's Trunk command sends it.
- **PSA: a remote's third button was a frame without a key.** The references' rule for telling XOR frames from TEA frames lets six button codes through, and 3 is not one of them, so each press of that button went to the key search and came back `no key`. The frames pass the XOR checksum with the remote's serial and counter: KAT reads them.
- **PSA: 7 of that remote's 30 presses were not read at all.** Its half bit is 218 µs where the references expect 250, so the pause that ends its preamble is 436 µs, and a recording puts it anywhere from 392 to 459. Every reference wants 401 or more. KAT takes 351 µs up, the length the same decoders take for a long pulse inside the frame, for a frame that decrypts.
- **Chevrolet V0 listed another remote's preamble as a frame** ([chevrolet_v0.md](docs/chevrolet_v0.md)). To that decoder a long run of 218 µs pulses with a few shorter ones among them is a preamble and 96 bits: two presses of the PSA remote above were listed as Chevrolet V0 frames of alternating bits (`555555556AAB5555`), and PSA lost those presses. A frame whose bits all but alternate is no longer reported, and the reading added in 1.15.0 drops a burst whose short pulses are not half bits. No real frame changes: the 519 in the recordings stay.

## [1.15.0] - 2026-11-17

Six decoders of KAT's own, worked out from recordings no reference reads: **Kia Mobis**, **Kia Denso**, **Kia Forte**, **GM RFA**, **Isuzu Rolling** and **Isuzu Static**. Chevrolet V0 reads the whole GM 433 MHz family, also from recordings with stretched pulses, and VAG Polo reads the 2020 VW Atlas.

### Added

- **Six decoders of KAT's own, worked out from recordings** (decode and display; no reference reads these signals). None has a checksum KAT knows, so each wants a whole burst of the right shape: a lead, a sync word or a second copy, an exact length, and the frame ending where the burst ends.
  - **Kia Mobis** ([kia_mobis.md](docs/kia_mobis.md)): Kia smart keys by Hyundai Mobis (a Niro, a K7 and a Sportage QL in the recordings). 2-FSK Manchester, 104-bit bursts with the press counter and the button in the clear. FoxFW's Ford V3 took a clipped burst of two of these recordings for a frame of its own; that line is gone.
  - **Kia Denso** ([kia_denso.md](docs/kia_denso.md)): Kia smart keys by DENSO Korea (an EV6). A 112-bit frame five times back to back, a 28-bit fob ID in the clear.
  - **Kia Forte** ([kia_forte.md](docs/kia_forte.md)): a 315 MHz Kia remote. An 88-bit frame four times a press, the button in the clear.
  - **GM RFA** ([gm_rfa.md](docs/gm_rfa.md)): the 315 MHz remotes Omron built for GM (a Cadillac CTS and a 2015 GMC Acadia). An 84-bit frame behind 51 zero bits, a 16-bit fob ID in the clear. The signal is faster than the Flipper's AM650 preset filters for, and its carrier pulses come out up to 50 µs too long: the decoder takes each burst's skew out before it counts half bits.
  - **Isuzu Rolling** ([isuzu_rolling.md](docs/isuzu_rolling.md)): 105 bits of differential Manchester, eight copies at a time. A 64-bit code, a 28-bit fob ID, the button, and a frame without a button when the press ends.
  - **Isuzu Static** ([isuzu_static.md](docs/isuzu_static.md)): the remote of an Isuzu FTS truck. A fixed 64-bit frame for as long as the button is held; one bit changes from press to press.
- **The whole GM 433 MHz family** ([chevrolet_v0.md](docs/chevrolet_v0.md)). FoxFW's Chevrolet V0 reads a fob only when the nibble behind its serial is A or B ("Open", "Close"). That nibble is no button: the frame is the one Opel V1 frames as 5 bits, a 24-bit serial and a 64-bit block, and the nibble is the serial's last three bits and the block's first, so the gate lets one fob in eight through and the nibble is the same whatever is pressed. KAT has the C's own switch for "the whole GM 434 MHz remote family" on: a 2018 Malibu, a 2024 Buick Encore, a 2024 Buick Envista, a 2020 GMC Acadia and the 2016 Holden Barina decode, each with one serial. A burst the C's fixed pulse windows lose is read once more with its skew taken out (a Flipper's AM650 preset is slow for this 8.3 kBaud signal and stretches the carrier pulses by 30 to 40 µs): the Acadia capture gives 25 frames instead of 1, and a 2015 Buick LaCrosse at 315 MHz its first. That reading also wants the burst to end where a frame ends, which is what catches a slipped bit in a frame without a checksum. (The block is not Opel V1's XTEA: of 285 different frames none has its tail byte. The one Holden frame Opel V1 lists is one of 168 there, which an 8-bit check passes by chance.)
- **The 2020 VW Atlas** ([vag_polo.md](docs/vag_polo.md)): VAG Polo's frame behind another sync word (`0x3FCD`), at 315 MHz, with two more buttons (Trunk, Remote start).

## [1.14.0] - 2026-11-16

**Honda V6**, a decoder of KAT's own, and whole presses from Mitsubishi and Mazda fobs, worked out from 317 new capture files. Chrysler and Jeep fobs show their buttons and counter, Honda V1's check nibble follows the fob, the Honda OEM remote's aftermarket copies are read in full, and damaged `.sub` files load.

### Added

- **Honda V6** (decode, transmit; [honda_v6.md](docs/honda_v6.md)): KAT's own decoder, worked out from recordings of four remotes (an OEM fob at 433.92 MHz, one at 313.85 MHz, a KeyDIY clone, one more aftermarket remote). A frame is one encrypted 64-bit block sent twice, Miller-coded at 800 µs a bit behind about 200 zeros, 2-FSK; nothing in it is in the clear, so KAT lists the block and no serial, button or counter, and counts a frame when its two copies are equal. On the recordings it reads every frame: 300 each from the three 300-press sessions of the OEM fob, no two alike. The encoder sends the captured block again in the fob's frame. No reference reads this signal: FoxFW's `honda_v6.c` takes the pulse widths for "trits" and gives every frame another serial (297 frames with 297 serials on one of those sessions); its port stays in the tree, unregistered. "Miller" is a new line coding in the list.
- **Mitsubishi V1 reads every fob, and transmits** ([mitsubishi_v1.md](docs/mitsubishi_v1.md)). FoxFW's decoder searches for a 32-bit "sync word" that is one fob's ID, and is stuck behind the 248-bit wake-up a press starts with: its C reads none of the ten recordings of two fobs, its own author's included. KAT takes the 96 bits in front of a gap behind the preamble (ID starting `0001`, fix byte `0xE0`, closing 1) and reads every press of both: the ID is the serial. The encoder sends the captured frame again as the fob does (wake-up, four copies); the hop is encrypted, so there is no next code.
- **Mazda: every frame of a press** ([mazda_v2.md](docs/mazda_v2.md), [mazda_v1.md](docs/mazda_v1.md)). A fob sends each frame twice back to back and, while a button is held, a new frame every 100 ms behind a short preamble; Mazda V2's reader, like Flipper-ARF's, wants 100 preamble samples and listed the first frame of a press only. FoxFW's Mazda V1 is the same 71-bit frame read without a preamble: a frame it finds with one of Mazda V2's buttons is now listed as Mazda V2, with its fields, and transmits like any other. On 28 recordings KAT lists 5730 frames where the C KAT's Mazda V2 comes from lists 1291 (one 300-press session: 616 against 293), and as many as FoxFW's Mazda V1 in 26 of them. Mazda V1 is left with button `0x26` and gets a replay encoder; it reads FM recordings now (every real fob recorded is 2-FSK; FoxFW flags it AM).
- **Chrysler and Jeep fobs: the button and the counter** ([fiat_v2.md](docs/fiat_v2.md)). The two real FCA fobs KAT has recordings of (a 2019 Pacifica, a 2022 Renegade) fit neither of Fiat V2's layouts: read the references' way their counter never moves and Panic and Remote start show as Unlock. Inverted, their bytes 6 to 9 are a button flag word and a 16-bit counter that goes up with every press; both recordings are named after the buttons pressed, and the flags follow the names press for press. KAT now shows Lock, Unlock, Trunk, Panic, Remote start and the two sliding doors, and the 16-bit counter. Such a frame is replayed as captured, as before.
- **Damaged `.sub` files load.** A RAW file with something other than numbers in its data (text of another program in the middle of a line, a line cut off at a minus sign) was refused with a parse error. KAT now reads such a line up to the damage and goes on with the next, as the Flipper's own reader does, and says how many lines it cut short (the status line; `kat: <file>: damaged file: …` on stderr for `--decode`). 13 of 401 files of one collection were like that.

### Changed

- **Honda V1's check nibble is the fob's** ([honda_v1.md](docs/honda_v1.md)). A press sends the frame with two check nibbles. ProtoPirate computes them from the counter and one byte of the serial (Flipper-ARF, doctor-firmware and FoxFW carry the same code); on a real fob that holds for 803 of 3254 recorded frames, and a Flipper running that encoder sends the fob's codes with nibbles the fob never sends (one recording holds such transmissions next to the fob's own). The fob's rule, which all 3254 frames follow: with N the XOR of the key's 16 nibbles, one nibble is `N ^ 4`, the other has the opposite top bit and the low three bits one higher. KAT checks and sends those. One fob is the evidence; a key file written with a reference's nibble loads with the check failed where the two rules differ.
- **Continental KR5V2X (the Honda OEM remote) on Flipper recordings** ([continental_kr5v2x.md](docs/continental_kr5v2x.md)): button 0 is a button (the third button of two aftermarket remotes; rtl_433 drops the frame); both copies of a press are listed on every remote (aftermarket remotes leave 1.45 ms between them, under rtl_433's 1.5 ms message limit, and got one); a recording that ends with the frame still gives it. **Honda V10**, FoxFW's reading of the same bits with no check, no longer takes these frames: one remote's six presses were listed as Honda V10 with a serial of their own.
- **A frame an rtl_433 port reads is no longer dropped for another remote's frame.** KAT holds such a frame back until it is clear that no Flipper decoder reads the signal, and dropped it when one of those decoders read anything later in the recording. A held frame with a pause of 250 ms or more on both sides is now a transmission of its own and is listed (a recording with two remotes in it lost a press).
- **Mitsubishi V0's 61-bit frames show their CRC** (OK or FAIL): they are Kia V0 frames with its CRC-8. The column showed "-" for both formats of the name; the 96-bit one, which has no check, still does.
- **A key file KAT refuses says why**: `no decoder reads "X" key files`, or that the protocol's decoder does not take this key (it holds no valid frame). Both cases read "not supported" before.
- **Tests: captures outside the test corpus.** `IMPORTS/<make>/more/` holds captures the tests do not walk (308 files, 80 MB, sessions of hundreds of presses among them); their decodes are pinned by `imports_more_decode_golden`, an ignored test to run in a release build after a decoder change.

### Fixed

- **Flipper Zero as the radio**: a transmission counts as sent only once the Flipper says it started sending. KAT took any answer without a known error for a transmission, so it reported one as done when the Flipper's console had refused it: current firmwares (official 1.x, Momentum, RogueMaster) refuse `subghz` while an app is open on the Flipper, and cannot load it when the SD card's files are for another firmware version. KAT now explains those refusals, when receiving too. First tried on a real Flipper (Momentum): receiving at 433.92 and 315 MHz, retuning, a key fob's presses decoded, a replay, quitting. See [flipper_radio.md](docs/flipper_radio.md).
- **Honda Static** no longer lists frames whose checksum fails. Its bit-reversed reading checked only the button and the serial, as ProtoPirate's and Flipper-ARF's decoders do, and about a third of any 64 bits pass that: a user's captures of a 2025 Kia were listed as Honda Static with a failed CRC, and so were 27 of 120 generated files of a fob sending fast Manchester. It now checks the checksum there as doctor-firmware's decoder does; a frame with a valid checksum passes it in either bit order. See [honda_static.md](docs/honda_static.md).
- **Kia V5 and Kia V7 no longer read a square wave as a frame.** A run of 800 µs pulses is Kia V5's preamble and then, bit for bit, the key `5555555555555555` with a CRC that comes out right; a run of short pulses that ends the right way is Kia V7's all-zero frame, whose CRC is 0. Honda V6's preamble and Mitsubishi V1's wake-up are such waves, and every Flipper reference lists these frames in their recordings (nine Kia V5 frames in three sessions, one Kia V7). KAT drops the two keys on receive; in KAT's registry the false frame also cut the real one short.

## [1.13.0] - 2026-11-13

**Proteco** gate remotes, from RogueMaster. Security+ 1.0, PSA and the line between Fiat V1 and Renault V1 follow doctor-firmware's new decoders, KeeLoq Dea_Mio keeps its seed as RogueMaster now does, and Feron and Revers RB2 read frames the Flipper firmwares' decoders lose.

### Added

- **Proteco, a gate remote from RogueMaster** (decode, transmit, key files, `:new`; [proteco.md](docs/proteco.md)): the 24-bit fixed code of Proteco MOVER remotes, a 22-bit serial and a 2-bit button (A, B, C of a TX3 remote), AM at 433.92 MHz in CAME's line coding at a Te of 440 µs. A frame counts when the gap before it fits the frame's own clock (18.5 to 22.5 Te), as in the C. KAT sends RogueMaster's ten copies per press, **Send button…** takes its four button codes, key files are `Protocol: Proteco` / `Bit: 24`, and **Add Manually** gains RogueMaster's "Proteco 433MHz" type (113 types, 87 of them available). Against a host build of RogueMaster's C: its three captures decode alike (buttons A, B and C of one remote), 243 RAW files give the same decodes in the same order (262 in 48 files), and 64 key files the same upload.

### Changed

- **Security+ 1.0 follows doctor-firmware's new decoder.** A symbol is read by its period (LOW + HIGH within 2000 ± 300 µs, each part at least 250 µs, the HIGH saying which of the three it is) where each part had its own window, and after a frame both packets are forgotten: the next frame needs a packet 1 and a packet 2 of its own. The older decoder (every other reference's, and KAT's up to 1.12.0) kept both and paired every further packet with the one before it, whichever press that one came from. Flipper's `security_pls_1_0_raw.sub` reads as 20 frames of 10 codes where it read as 25 of 8, and a three-copy transmission as 2 or 3 decodes where it gave 5. On 1200 distorted recordings KAT and doctor-firmware's C give the same 262 decodes (the older decoder: 179). See [secplus_v1.md](docs/secplus_v1.md).
- **PSA: doctor-firmware's rewritten decoder runs beside the other three** ([psa.md](docs/psa.md)). It wants 16 preamble LOWs where ProtoPirate wants 71, measures the half-bit on them, and takes any end HIGH of 3.2 half-bits or more. A frame only it reads must decrypt, like an AM-path frame. `IMPORTS/psa/peugeot_307_open.sub` now lists its sixth press, recorded with 61 of its preamble's LOWs: the same TEA fob, the counter two on from the fifth press's, its key found by `autobf`. That machine alone gives the frames of doctor-firmware's C on 862 RAW files (170 frames in 127 files), and doctor-firmware's `Bit: 80` key files load.
- **KeeLoq Dea_Mio keeps its discriminator**, as RogueMaster now does: the low 8 bits must be the serial's, and the whole 12-bit field, whose top two bits are the HCS300's overflow flags, is kept as the seed, sent back as received and written to the key file's `Seed` line. Up to 1.12.0 KAT sent every Dea_Mio remote with both flags set, the other firmwares' fixed form (still sent for a key file without a `Seed`). A remote made with `:new` → **DEA Mio** gets its seed the way RogueMaster's does, and RogueMaster's, Flipper-ARF's, doctor-firmware's and Momentum's builds load its key file and send the same next code. See [keeloq.md](docs/keeloq.md).
- **Feron reads a frame whose end marker measures short.** The marker's LOW is nominally 500 µs, the upper edge of the window of a 1 bit's LOW: when it measures a little under and the last bit is 1, the C takes it for that bit's LOW and loses the frame, and the copy after it. With 32 whole cells read, KAT takes a HIGH of 500 ± 150 µs before the gap as the marker. rtl_433's three recordings of Feron remotes all decode (the references read one: the other two codes end in a 1 bit), and `feron_raw.sub` gives 103 frames instead of 102. On 400 distorted recordings KAT reads the 435 frames the five references read and 141 more, each a code sent in that file. See [feron.md](docs/feron.md).

### Fixed

- **A Fiat V1 press listed as Renault V1.** The two share frame and cipher, and a Fiat V1 type-B frame comes behind a header Renault V1's reader also takes; KAT relied on Fiat V1's cells, earlier in the registry, to name such a frame first, so one the cells missed (a pulse of 251 µs is no cell) came out as Renault V1: one press of six in `IMPORTS/opel/2008_opel_vectra.sub`. The rule of doctor-firmware's merged HITAG2 decoder now decides: behind a header whose HIGH is at most 949 µs, and not Renault's narrow one, a frame that passes Fiat V1's checks is Fiat V1's, read by Renault V1's reader when the cells fail. All six presses are Fiat V1, as in doctor-firmware's C. See [fiat_v1.md](docs/fiat_v1.md), [renault_v1.md](docs/renault_v1.md).
- **A Revers RB2 gate remote listed as Ford V3.** The remote sends its 64-bit message over and over without a gap (32 ones, a 22-bit id, a stop code), which Ford V3's European path takes for its preamble and 104 bits: rtl_433's two recordings of such a remote came out as Ford V3, three frames each, in KAT as in ProtoPirate's and doctor-firmware's C. Ford V3 now drops a frame that is this stream, and Revers RB2 has a second reader that follows the stream without the C's header (rtl_433's rule: a message counts behind the stop code of the one before it). The two recordings give 7 of their 8 messages each with rtl_433's ids, Flipper's capture `revers_rb2_raw.sub` 51 frames instead of 13, and of KAT's own three-copy transmission, which the C's decoder does not read at all, the second and third copies are read back. See [revers_rb2.md](docs/revers_rb2.md), [ford_v3.md](docs/ford_v3.md).

## [1.12.0] - 2026-11-10

**Compare** lines up the presses of one remote and says what each bit does: fixed, part of a counter, following the button, or changing with no pattern. And the captures list can be filtered and sorted.

### Added

- **Compare** ([compare.md](docs/compare.md)): `c` on a capture or `:compare [IDs]` lines up the frames of one remote's presses, bit under bit, and says what each bit does from press to press: it stays fixed, it is part of a counter (up or down, its step, the presses it skipped), it follows the button, it changes rarely or with every frame, or it changes with no pattern, as encrypted bits and checksums do. So a few presses of each button show where the serial, the counter and the button of a signal are, also of one no decoder knows. `c` takes the captures of the selected capture's remote that the list shows (a decoded capture's protocol and serial; for an unknown one, the unknown captures on its frequency); `:compare 3 1 2` takes any captures in the order named, and `:compare 1-5 / 6-10` compares groups in place of buttons. The report has a summary, the frame cut into fields with their values, and every frame's bits with a letter under each column. `Tab` changes between the decoded data and the bits as sent: the rows of Analyze's trial decode, which is all an unknown capture has, lined up where the receiver caught them a few bits apart. A button's name is the capture's Command (`i`) or what the decoder read. Each claim is weighed against what random bits would do in as many frames: the report says "counts" and "follow the button" with enough of them, "may count" and "may follow" below that, and what to record next. Its tests compare recordings of Kia V1, Kia V3 and Suzuki V0 and check the counter and the button's bits against what the decoders read.

- **Filter the captures list** ([README](README.md#filter-and-sort)): `/` narrows the list, while you type, to the captures every word fits. A plain word is looked for in the protocol, frequency, radio, serial, button, status, make and model; `serial:1a2b` looks in one column, `!word` leaves captures out, `#7` and `id:3-9` pick by ID. `Enter` keeps the filter and `Esc` goes back to the one before; `:filter <words>` sets one, and `:filter` alone or `Esc` in the list clears it (`Esc` clears a message first, then the filter). The list's title says how many captures are shown and by which filter ("Captures · 5 of 25 · filter: kia unlock"), and the position in the status bar counts the rows shown. The keys work on what is shown: the selection is always a shown capture, Analyze's `←` / `→` go through the shown ones, and `c` compares them. A loaded file or a `:new` remote that the filter would hide clears it.

- **Sort the captures list**: `s` sorts by the next column of the list (ID, Protocol, MHz, Radio, Serial, Btn, Cnt, Mod, CRC, Status, then the order of arrival again) and `S` reverses the order; `:sort serial`, `:sort cnt desc` sort by a column by name. Captures with nothing in the column come last either way, equal ones stay in the order they arrived, and the title names the sort ("sort: Serial ▲"). A capture that arrives in a list sorted by a column goes to its place without taking the selection.

## [1.11.0] - 2026-11-10

KAT uses every radio it finds, each on its own frequency. **Analyze** says what a signal is, also one no decoder knows. And a pass over the interface: the settings of each kind of radio, commands, typing keys, key hints, messages and small terminals.

### Added

- **Several radios at once** ([radio.md](docs/radio.md#several-radios)): KAT uses every HackRF, RTL-SDR and Flipper Zero it finds, each tuned on its own (frequency, gains, hop list, recording, receiving on or off), so it can listen on 315 and 433.92 MHz at the same time, or transmit with one radio while another listens. Each radio is found by what tells it from another of its kind (a HackRF's serial number, an RTL-SDR's EEPROM serial or USB order, a Flipper's port) and opened by it for every receive run and transmission. The header has a line per radio (▸ the selected one, `TX` the transmitter), the RX meter a column per radio, the captures list a Radio column and the detail panel the radio that heard the capture. `r`, `:freq`, `:lna`, `:vga`, `:amp`, `:hop`, `:record` and the `Tab` settings act on the selected radio, chosen with `1`–`9`, `:radio <n|name>` or the settings' new Radio tab; `R` starts or stops every radio. One radio transmits (the first HackRF, else a Flipper; `:txradio`, config `tx_radio`), and only it pauses receiving to do so. A capture another radio hears while it transmits nearby is marked **Own TX** (no key search runs on it) and the status line says which radio heard the transmission. `:radios` lists the radios (state, serial or port, settings, frequency coverage, why a kind is not in use) and adds radios plugged in since KAT started. Config: `device` takes a list of kinds, and `[radio.<kind>]` / `[radio.<kind>.<serial>]` sections set how single radios or kinds start (`frequency`, `lna_gain`, `vga_gain`, `amp`). With one radio KAT looks and works as before. Not yet tried on hardware, with one radio or several.

- **Analyze** ([analyze.md](docs/analyze.md)): `a` on a capture, **Analyze** in its menu or `:analyze [ID]` says what the signal is, for a decoded capture and for one no decoder knows. The report gives the keying (on a HackRF or RTL-SDR it is measured from the burst: 2-FSK with its two tones and deviation, or OOK, with the carrier's offset from the tuned frequency and the level over the noise; for a `.sub` recording it is the preset's, for a Flipper the receive path's), the pulse widths of HIGH and LOW with their counts and ranges, the base TE and how far the receiver skews the two levels, the symbol rate, the line coding (PWM, PWM with equal-length pairs or with a fixed gap, PPM, Manchester, NRZ), the rows between pauses and how they repeat ("4 frames of 29 bits, all identical, every 71.1 ms"), a trial decode of the bits in hex and binary, a drawn waveform and the raw durations. A decoded capture is compared with its protocol's timing; an unknown one gets the protocols KAT knows with similar widths, as a place to start. `←` / `→` in the report show the captures next to this one; the list selects the capture shown, so closing the report leaves it there. An unknown capture's detail panel says how to get there ("Not decoded. Press a to analyze it.").

- **Command history**: `↑` / `↓` on the command line bring back the commands run before (the last 50 of this run of KAT), and back to what was being typed. `Backspace` on the empty line closes it, as in vi.

- **Line editing keys**: `Ctrl-U` clears what is typed and `Ctrl-W` (or `Alt-Backspace`) deletes its last word, in the command line, the export and vehicle forms, the filter and fields of `:new` and the code of **Send button…**. They had `Backspace` only.

### Changed

- **`device = auto` (the default) uses every radio found**, not only the first of HackRF, RTL-SDR, Flipper; `device = hackrf, rtlsdr` limits it to those kinds.
- **Starting KAT opens no radio.** A Flipper's console is opened the first time it receives or transmits in KAT (then kept until KAT quits); KAT 1.10 connected at startup when the Flipper was its only radio, which would end what another program (qFlipper, a terminal) was running on it. A Flipper that cannot be used says why when it is used and in `:radios`, and is tried again on the next use.
- **"Timing analysis" is part of Analyze.** The Signal menu's entry is **Analyze**, and `:timing [ID]` still works as another name of `:analyze`. The comparison with the protocol's definition (ProtoPirate's Timing Tuner) is the report's **Protocol timing** section ([timing_analysis.md](docs/timing_analysis.md)).
- **A protocol sent with two timings is compared with the one the capture fits**: VAG's Type 1/2 (300/600 µs) beside its Type 3/4 (500/1000 µs), and Fiat V1's variant B (100/200 µs) beside variant A (250/500 µs). Against the other one a capture has no "long" durations at all, so half of the VAG decodes in IMPORTS and most of the Fiat V1 ones read INCOMPLETE. The report says when there was a choice.
- **The TE and line-coding estimate**, checked on the 1170 decodes of IMPORTS (it agrees with KAT's own encoding label for 1162 of them). NRZ is recognised from the durations themselves, where clusters could not tell (runs of four and five TEs share one, and its mean is no multiple of the TE). A stretch with data in it is preferred over one that is all preamble, which is as regular as pulses get and says nothing of the coding. A constant skew between HIGH and LOW (an FSK slicer off the centre of the two tones) is fitted together with the TE, instead of a TE per level that fits neither. A width the recorder's timer steps split in two (100 and 133 µs for a TE of 104 µs) counts once. Manchester is told from other codings of the same widths by its 1 TE pulses coming in twos.
- **Times are on this computer's clock**: the list's Time column, the detail panel and the Analyze report ("2026-11-04 10:31:07 UTC+01:00", with the clock's offset from UTC) and the restore prompt. They were UTC. `.fob` files and the saved session keep UTC.
- **Small terminals.** The overlays (help, License, Credits, radios, Analyze) take all of an 80×24 terminal but its edge (78×22 where it was 64×20), so the help and the reports no longer wrap there; the help fits the smallest terminal KAT runs in (60×16) without a wrapped line, and an overlay's title is cut with "…" where it is longer than the border. The help bar shows the fullest text that fits in every mode, as the list's did: the export form and the new-remote forms cut their last keys off in a narrow window. The new-remote picker has shorter lines for a narrow window, and its "more" hint counts the remote types out of view, not the headings between them.
- **The detail panel is as tall as what it shows**, up to the height it had, and leaves the other rows to the list. The captures of one remote take the same height, so the list does not move while the selection goes through them. A recording shows the preset it was made with, and an unknown capture says how to analyze it.
- **An unknown capture's menu and forms** name it by what it has (`#07 Unknown | 433.92 MHz`, where it read `#07 Unknown | 433.92 MHz | Unknown | 0x-`), and its export form says "none decoded (the recorded pulses are saved)" where a decoded capture has its key.
- **The suggested `.fob` file name follows the export form**: `Year_Make_Model_Region_Command_8HEX` is built again from the vehicle details as they are typed (it kept the "Unknown" parts it opened with), until the name itself is edited.
- **Without a radio**, the startup warning says that `:radios` finds one connected later, with no restart, and what KAT does until then (load, decode, analyze, export). It names the kinds of radio KAT looks for: with `device = hackrf, rtlsdr` it no longer reports a missing Flipper Zero or suggests connecting one. Receiving, transmitting, `:hop` and `:record` point to `:radios` as well ("No radio connected (:radios looks for one)").
- **Messages count in plain words**: "Restored 1 capture from the last session", where it read "1 capture(s)"; the same for the messages of `:clear`, an IQ file, the key files and the key searches, and for the startup import prompt. The Status and Command boxes have their titles spaced like every other box.
- **A radio has the settings of its kind.** The `Tab` settings show LNA, VGA and AMP for a HackRF, one **Gain** for an RTL-SDR and the frequency alone for a Flipper Zero, with TX power when the radio that transmits is a HackRF. They offered a HackRF's settings for every radio, and setting one the radio does not have said it was set. `:lna` and `:amp` on an RTL-SDR, and `:lna`, `:vga` and `:amp` on a Flipper, say why they do not apply ("RTL-SDR has one gain: :vga <0-62> sets it"). `Shift-Tab` goes back through the settings.
- **An RTL-SDR's gain is the VGA value**: `:vga`, the Gain setting, `default_vga_gain`, and `vga_gain` in a `[radio.rtlsdr]` section; the header shows it as "Gain:20". The LNA and the VGA value both set its one tuner gain before, so the one set last won (at startup the VGA default: an RTL-SDR still starts at 20 dB). `:lna` and `default_lna_gain` no longer reach an RTL-SDR.
- **`:lna` and `:vga` say what the radio takes**: `:lna 20` answers "LNA gain set to 16 dB (8 dB steps)". A HackRF's LNA goes in 8 dB steps and its VGA in 2 dB steps, and the answer gave the fitted value without saying why. `:lna 16dB` works, and a value that is no number gives the usage with the range and the steps, where it read "Invalid LNA gain value".
- **Commands**: the command word works in any case (`:FREQ 315` was an unknown command) and with a second `:` typed after the prompt's. `:x`, `:exit` and `:wq` quit as `:q` does, `:q!` quits without asking, `:?` opens the help and `:del` is `:delete`.
- **Messages name a capture as the list does**, "#07": "Capture #99 not found", "Replayed #03 (…)", "Recovering PSA key for #12…", where they read "Capture 99" and "capture 3". `:klbf #3` takes the number with its `#`, like the other commands, and the error of a transmission the protocol cannot encode names the protocol in every case (one read "Protocol does not support encoding").
- **A long message wraps in the status bar**, which grows to three lines for it: an error with a file's path and the reason after it was cut in the middle. In a terminal too short to spare the rows the bar keeps its one line, as before.
- **Key hints.** The list's help bar names `Tab: Settings` at 80 columns (it read "Tab: Radio" there), the command line's names `Ctrl-U`, and the prompts' say that `Esc` answers no ("y: Quit | n/Esc: Back"). Hints are written one way: "Key: Action" in the help bar, lower case inside a box.
- **An empty list says what to do while a radio receives**: "No captures yet — receiving: press a button on the remote". It went on with "press r to receive", and `r` stops the radio.
- **The Signal menu says why it has no transmit actions** when no radio transmits ("TX: needs a HackRF or a Flipper" on its border), and a title wider than the terminal ends with "…".
- **`:new` shows the whole reason a type cannot be created**, on the two lines under the list: one line cut "no usable Erreka key in the keystore (add one to ~/.config/KAT/keeloq_mfcodes_user)" off at the file's name.
- **A gate remote's button** reads "Btn: 0x09" in the detail panel, where it read "Btn: Btn 0x9".

### Fixed

- **With `ignore_duplicates = false`, two receive sessions running at once reset each other's 500 ms repeat check** (an IQ file decoded while receiving live), so one press could be listed twice: each session now keeps its own.
- **`Enter`, `i` and `d` with no capture selected** (an empty list) say "No capture selected"; they did nothing. `:delete all` with one capture says "Deleted the only capture", where it read "Deleted all 1 captures".

## [1.10.0] - 2026-11-08

A Flipper Zero plugged in over USB can be KAT's radio: it receives and transmits through its console, with no app to install.

### Added

- **A Flipper Zero as the radio** ([flipper_radio.md](docs/flipper_radio.md)): plugged in over USB, it receives and transmits for KAT through its console, with no app to install (config `device = flipper`, or found when no HackRF or RTL-SDR is; `flipper_port` when its name is unusual). Receive: `subghz rx_raw` streams the CC1101's pulses, noise included between transmissions; KAT's decoders read the stream as it comes (`StreamLocator`: each pulse once, as a burst's), cut every frame they read out of the noise (the shortest stretch its decoder still reads, plus the rest of a regular preamble) and hand it to the app as a burst, so it is decoded, listed and de-duplicated like an SDR's. Streamed this way, the 127 AM Flipper recordings in IMPORTS give exactly the 329 frames KAT decodes from the files. FM reception needs doctor-firmware, whose `rx_raw` takes a preset (`flipper_preset = FM476`; KAT checks the firmware's usage text first). Transmit: KAT's own transmission (encoders, copies, rolling-code advance) is written as a RAW `.sub` to the SD card and played with `subghz tx_from_file`, with AM650 for OOK and, for 2-FSK, the preset of its deviation (FM238 / FM476 by name, others as a register image); receiving pauses meanwhile, and a refusal (region lock, frequency) shows the Flipper's words. There is no signal meter, `:record` or hopping with a Flipper. Tested on a simulated Flipper console (pseudo-terminal) and the IMPORTS recordings.

### Fixed

- **Changing the frequency while receiving, to one the radio refuses, left the header on RX** with nothing received (a Flipper's CC1101 has gaps between 300 and 928 MHz): the receiver goes back to idle and the status line gives the radio's reason.

## [1.9.0] - 2026-11-08

42 more remotes: 27 car remotes, most of them ported from FoxFW, and 15 gate, home, sensor and key-finder remotes from the Flipper firmwares and rtl_433. Car remotes now send as many copies per press as their reference firmware, and a key file's `Repeat` line sets the count.

### Added

- **Toyota (FoxFW): the two Prius 2006 captures decode** (decode only). FoxFW's "Toyota" is not KAT's Toyota (Flipper-ARF's and doctor-firmware's 96-bit Estima decoder): it is Flipper-ARF's retired KeeLoq-layout Toyota decoder (`toyota-old.c.bak`) plus a variant C, registered under the same name, which is how the FoxFW review missed it. Variant C (Prius / Corolla Verso: 400/800 µs PWM on the HIGH behind ≥ 6 preamble pairs and a 1050-1500 µs sync, 66..68 bits) and variant B (Tundra: NRZ behind a 1.7-2.2 ms sync, 67 bits) are ported, gated on the C's plausibility check (hop and serial neither all zeros nor all ones, a per-variant button list); its variant A cannot be reached from the C's reset state and is not. `IMPORTS/toyota/2006_toyota_prius_lock.sub` and `_unlock.sub`, which no KAT decoder read, now give FoxFW's 8 frames each (serial 0x7231804, buttons 0xB Lock / 0xE Unlock, 68 bits); nothing else in the corpus changes. FoxFW's `Toyota` key files (Bit 66..68) load through KAT's Toyota, which hands them over. On KAT's own AM receive path an OOK Kia V3 fob (same air format, buttons on Toyota's list) still decodes as Kia V3: a burst only Toyota (FoxFW) reads in the modulation-gated pass also gets the ungated one, where Kia V3/V4 comes first. Checked against FoxFW's C: identical on 28 made-up frames (variants, buttons, lengths, 8 the C refuses) and on 416 distorted versions of them. Page: [toyota_foxfw.md](docs/toyota_foxfw.md).
- **KeeLoq keystore learning types 16-19** from doctor-firmware: JCM Gen2 (16, the learning byte searched on decode and kept as the seed), Stagnoli (17) and the table-driven Telcoma pair (18 high half, 19 low half), for decoding and transmitting keystore entries of those types. Type 20 is unchanged (Star Line). See [docs/keeloq.md](docs/keeloq.md).
- **VAG Polo and Chevrolet V0, two decode-only car remotes ported from FoxFW.** Both read frames KAT could not: the eight `VW Polo 5 2017` lock and unlock captures (48 frames, serial and Lock / Unlock; OOK Manchester at 300/590 µs, 32+ preamble ones, sync `0x3F91`, 80 bits, no checksum) and the Chevrolet Trail Blazer capture (21 frames, serial `0xB809C5`, Open / Close; OOK Manchester at 120/240 µs behind the exact preamble `0xAAAAAAAB`, 96 bits, encrypted hop). Every frame matches a host build of FoxFW's C. The hop and the rolling part are encrypted, so there is no transmit (as in FoxFW; Replay still sends the recorded pulses). Neither decoder has a checksum, so both are registered after every decoder that has one, before the rtl_433 ports; no other capture in `IMPORTS/` or Flipper's unit tests changes except that `VW Polo 5 2017 unlock2.sub` no longer shows a junk all-ones PSA frame next to its Polo frames. Pages: [vag_polo.md](docs/vag_polo.md), [chevrolet_v0.md](docs/chevrolet_v0.md).
- **Honda V5** (FoxFW `honda_v5.c`, decode only): 135-bit Manchester frames (63/126 µs) with a CRC-8, reporting serial, button, a 16-bit counter and the rolling word; the 168-bit alternate frame is read too. `IMPORTS/honda/lock_honda.sub` and `Unlock_honda.sub` decode as Honda V5 now: CRC valid on all 40 frames, one serial (0xB53EFF72), button 0x21 (Lock) / 0x22 (Unlock), and a counter that rises with every press. The registry tries it before Honda Static.
- **Faac TM and Freezer, two gate remotes from RogueMaster** (decode and transmit). Faac TM: the 12 DIP-switch code of FAAC TM remotes, AM at 433.92 / 868 MHz, CAME's short/long grammar at a Te measured per frame (nominally 400 µs) behind a 35-Te header; key files carry the Te (`TE`), and "Add Manually" gains RogueMaster's FAAC TM 433MHz / 868MHz types. Freezer: a 24-bit code (20-bit serial, 4-bit button), AM at 433.92 MHz, reported only when a frame repeats. Both match a host build of RogueMaster's C: identical uploads for 120 key files, identical decodes of 300 perturbed recordings, and RogueMaster's `freezer_raw.sub` gives the same five frames. Pages: [faac_tm.md](docs/faac_tm.md), [freezer.md](docs/freezer.md).
- **Twelve home, sensor and key-finder remotes the Flipper firmwares register** (decode, transmit, key files): Honeywell Sec (security sensors, CRC-16), Magellan (Paradox security sensors, CRC-8), X10, Honeywell (doorbells / PIR), Legrand, Doorbell32, Intertechno V3, KeyFinder (with Flipper-ARF's four colour buttons), Treadmill37, Nord ICE, Feron and KeyFinder2. Flipper-ARF's garage app registers X10, Doorbell32, KeyFinder, KeyFinder2 and Nord ICE; doctor-firmware, Momentum, RogueMaster and FoxFW the stock ones too. Each matches the reference C: every Flipper unit-test capture (Honeywell, Magellan, Legrand ×2, Intertechno V3, Feron) and key file decodes and transmits as the C does, 60–96 random key files per protocol give the same upload, and 200–1200 perturbed recordings per protocol give the same decodes; nothing else in the corpus changes. Where the copies differ, KAT reads what either reads: Honeywell Sec runs doctor-firmware's and FoxFW's Manchester state side by side (FoxFW re-arms it on every reset and reads every repeat), and Nord ICE takes the union of the garage app's and doctor-firmware's timing windows and sends doctor-firmware's two-frame upload with any button. RogueMaster's "Nord ICE 433MHz" Add Manually type now works (86 types available). Pages: [honeywell.md](docs/honeywell.md), [magellan.md](docs/magellan.md), [x10.md](docs/x10.md), [honeywell_wdb.md](docs/honeywell_wdb.md), [legrand.md](docs/legrand.md), [doorbell32.md](docs/doorbell32.md), [intertechno_v3.md](docs/intertechno_v3.md), [keyfinder.md](docs/keyfinder.md), [treadmill37.md](docs/treadmill37.md), [nord_ice.md](docs/nord_ice.md), [feron.md](docs/feron.md), [keyfinder2.md](docs/keyfinder2.md).
- **Urmet transmits and saves key files**, as doctor-firmware and FoxFW do. Its frame (up to 40 bytes and 192 gaps) does not fit a decode, so KAT keeps it in the capture's recording: a loaded Urmet key file becomes a capture whose Replay sends exactly the reference encoder's transmission (gaps rebuilt from `Raw` when the file has none), and a received frame saves with `Raw` and `Gaps`. On 120 recordings and 339 key files KAT and doctor-firmware's C agree line for line and pulse for pulse.
- **Cardin S466-TX2** (rtl_433 `cardin.c`, receive only): the 27.195 MHz fixed-code garage remote with nine tri-state DIP switches; on 400 synthetic messages KAT and rtl_433 (`-s 1M`) give the same 172 decodes. Page: [cardin_s466.md](docs/cardin_s466.md).
- **KeeLoq at half rate** (from RogueMaster): HCS200/HCS300/HCS301 remotes set to Te 200 µs decode (the sync gap locks the rate at the measured Te), are sent back at that rate, and their key files carry RogueMaster's `TE: 200`. On 160 synthetic recordings at Te 180–420 µs KAT and RogueMaster's C read the same 305 frames.
- **KeeLoq manufacturer rules from doctor-firmware and RogueMaster**: KEY (discriminator 0x2FF), Monarch's two discriminators (0x100 and Dorcas' 0x280, kept as the seed) and RogueMaster's new Phantom/Hiland (HCS300: the serial's low 10 bits, the top 2 kept as the seed; the key goes in `keeloq_mfcodes_user`). They are identified, re-sent with their discriminator and written with a `Seed` line, as both firmwares do; given KAT's keystore order, RogueMaster's C names the same manufacturer and counter on 72 test files. "Add Manually" can now create doctor's KEY and Dorcas remotes, and lists RogueMaster's KL: Phantom/Hiland and FoxFW's plain KeeLoq "KL: Erreka 433/868MHz" (112 types; 86 available without user files, with Nord ICE below).
- **KeeLoq Erreka programming mode**, as FoxFW has it: button 0xF on an Erreka remote sends its seed as the hop (like BFT's), for captured remotes and new ones.
- **23 more decode-only car remotes ported from FoxFW:** Tesla Charge, Hyundai/Kia RIO, SantaFe 13-16, Hitag2 (PCF7946/7947 RKE frame), Nidec RKE, Renault/xHorse V4, Fiat Ducato V0, Renault V2, Opel V0, Honda V4, V7, V9, V2&V3 and V10, Mitsubishi V1, LDV V0, Lexus V0, Mazda V1, Nissan V0, BMW V2, BMW/Mini V3, Audi V3 and BMW CAS3. No capture in the test corpus contains these remotes, so each decoder was checked on made-up frames decoded by both FoxFW's C and KAT (identical fields; corrupted frames rejected by both), and none changes any decode of the 241 corpus captures. Six further FoxFW decoders are ported but not registered because they claimed other protocols' frames: Honda V6, Honda V8, Renault V3, Fiat Multi, Audi V1 and Audi V2 (each module's docs give the evidence). FoxFW's Mercedes fob is disabled in FoxFW itself and was not ported; GM ABO1502T, Porsche Touareg, Mitsubishi V0-a, Toyota V0, Peugeot V0 and Jeep V0 duplicate decoders KAT already has.

- **MARELLI key files from Flipper-ARF** (load, save, transmit): Flipper-ARF still registers ProtoPirate's Fiat V1 decoder from before its rewrite as "MARELLI" (`fiat_marelli.c`), and its users' saved MARELLI files now open in KAT, show Flipper-ARF's fields (serial, button, 5-bit counter) and replay as its encoder sends them: three copies of 100 preamble pairs, a 13-TE gap, an 8-TE sync and the Manchester frame at the file's TE. KAT has no MARELLI decoder, as FoxFW, which dropped its Decodable flag because there is no separate Marelli format on the air: run alone over KAT's 256 test captures, Flipper-ARF's decoder reads 6 frames, all of them Fiat V1 or Ford V3 frames read two bits early (on the Opel Vectra 2008 its serial is Fiat V1's UID shifted left by two). On 150 generated key files KAT's transmission equals Flipper-ARF's encoder (host oracle) pulse for pulse, except that frames longer than 96 bits are rebuilt as a Flipper's Cortex-M4 rebuilds them: the C's shift by 32 or more, undefined in C, is 0 there and something else on the x86 host. Page: [fiat_marelli.md](docs/fiat_marelli.md).

- **Tesla Charge, Hyundai/Kia RIO and SantaFe 13-16 transmit**, ported from FoxFW's encoder plugins (`applications/main/subghz/protocols_ext/enc_*.c`) and identical to them pulse for pulse on 314 made-up key files (checked on a host build of FoxFW with its plugin encoders compiled in). Tesla Charge sends the saved code 5 times at the key's TE; Hyundai/Kia RIO sends its serial with the button mask (`button << 8`) and a fresh checksum; SantaFe 13-16 sends the captured rolling word, serial and counter with the chosen button and a fresh CRC (3 copies each). TX Lock / Unlock / Trunk / Panic are buttons 1 / 2 / 4 / 8, Flipper-ARF's names for both remotes. Their key files load as FoxFW's encoder reads them (SantaFe's Rolling / Serial / Cnt / Btn lines, RIO's rebuilt frame). Nidec RKE stays receive only: FoxFW's encoder plugin for it refuses every key.

- **BMW CAS3 transmits with FoxFW's encoder**: a replay of the saved frame (3 copies, any button), identical to FoxFW's `enc_bmw_cas3.c` on 114 made-up key files. Its decoder now keeps the C's resync after a report (in the C the receiver's reset runs inside the callback, before it), so back-to-back frames all read back; before, every second copy was lost. Hitag2 and Opel V0 stay receive only: FoxFW has no Hitag2 encoder and its Opel V0 plugin refuses every key. FoxFW's Ford V3 encoder is not used: on 147 key files, the real Escape and LDV frames included, it overflows its 1400-pulse upload (a crash on a Flipper) on every real frame, and the frames that fit are read as other frames, by FoxFW's own decoder too (see [ford_v3.md](docs/ford_v3.md)).

- **FoxFW key files for five rtl_433 remotes**: Compustar-1WG3R, Astrostart-2000, Audiovox-PROOE3B, Alps-FWB1U545 and Continental-KR5V2X save and load the files FoxFW writes for its own ports of them (`Compustar`, `AstroStart 2000`, `Audiovox PRO`, `Alps FWB1U545`, `Continental RKE`). They stay receive only: FoxFW's encoder plugins for all five refuse every key file. On 760 made-up frames FoxFW's C writes KAT's lines, except 4 Alps frames its own decoder reads 2–4 bits late. FoxFW's Alps files drop 4 unknown bits and its Continental files keep only bytes 0–7 (losing the sequence's low byte, the rolling code and the checksum), so KAT adds a `Raw` line with the whole frame: KAT's files reload exactly, and FoxFW, which reads only `Bit` and `Key`, opens them and shows the same as for its own (checked on FoxFW's C with its SD info plugins). FoxFW's own files load with what they hold.

### Changed

- **Car remotes send the references' copies per press.** KAT sent one upload where the references send several: 1 of ProtoPirate's 3 for Kia V0 (and its Suzuki, Honda and Mitsubishi types), Honda Static and Kia V7, 1 of 6 for Kia V5, 1 of 2 for Chrysler V0, 1 of Flipper-ARF's 4 for Mazda Siemens and 5 for GM, and 1 of 10 for Fiat V0, Ford V0 / V1 / V2, Honda V2, Kia V1 / V2 / V6, Mazda V0, Subaru and VAG. It now sends the references' counts, except 3 instead of 10 for that last group: ten copies last up to 12 s (a Kia V1 upload takes 1.2 s), ProtoPirate's own emulate screen stops at the button's release once 666 ms have passed, and doctor-firmware's copies of these encoders send 3. Measured on the references' C for 268 key files of 99 encoders: KAT's transmissions now have the references' airtime; gate, home and the other encoders already did. See "Copies per press" in [transmit.md](docs/transmit.md).
- **A key file's `Repeat` line sets the copies**, as on a Flipper: the count of every encoder whose reference reads it (all but KeeLoq, PSA, VAG, Porsche Cayenne, Telcoma/Cardin EDGE, Doorbell32, MARELLI, Renault V1 (ARF) and Kia V3/V4), matching the references' C at `Repeat` 1, 2, 3 and 5. The line stays with the capture and is written back when it is saved as a key file; `Repeat: 0` sends nothing, and a count past the 60 s transmit limit is refused.
- **Kia V1 and Kia V2 use doctor-firmware's timing windows**: ±300 µs instead of ProtoPirate's ±200 for Kia V1 (with doctor-firmware's rule that only CRC-valid frames are reported), ±200 instead of ±150 for Kia V2. Tested on KAT's simulated radio against both settings: Kia V1 decodes 87 % instead of 29 % of frames with SNR 4 dB, 60 µs jitter and a ±10 % fob clock, and fob clocks 10–15 % off that the narrow window never read; Kia V2 98 % instead of 54–62 % with 50 µs jitter. Neither loses a frame the narrow window read, and no capture in the corpus changes. Ford V0's wider gap window in doctor-firmware was tested the same way and not taken: every real gap is well inside ProtoPirate's, and the wide one admitted an all-ones false frame. Pages: [kia_v1.md](docs/kia_v1.md), [kia_v2.md](docs/kia_v2.md).
- **Numbers in key files read as on a Flipper**: every firmware reads `TE`, `Cnt`, `Bit`, `Frequency` … with `strint_to_uint32(…, 10)`, which skips a `0x` prefix and reads the digits in decimal, so `TE: 0x190` is 190 µs there; KAT read it as hex (400). Checked by sending such a file through Flipper-ARF's, FoxFW's and Momentum's encoders. No firmware writes a prefix; this only changes hand-edited files, which now behave in KAT as on a Flipper.
- **CAME leaves slow 12-bit frames with a Faac TM gap alone** (RogueMaster's rule): a 12-bit frame at a mean Te of 340 µs or more is CAME's only when the gap after it is CAME's 47-Te repeat (42–52 Te), so fast FAAC TM remotes are read as Faac TM. Frames at CAME's own timing are unaffected; on 72 synthetic files KAT's CAME gives the same 82 frames as RogueMaster's.
- **Hörmann HSM accepts remotes whose 8th preamble bit is 0**: RogueMaster's mask `0xFE000000003` instead of `0xFF000000003`, a superset of what Flipper-ARF and doctor-firmware read.
- **Subaru is flagged AM + FM** as in Flipper-ARF and FoxFW (ProtoPirate: AM), so an FM-preset recording reaches its decoder; transmission stays AM650 unless the capture has its own preset. **Fiat Ducato V0 also listens on 315 MHz**, as FoxFW flags it.

### Fixed

- **Renault V0 lost every other frame of bursts sent close together.** A burst's sync (a HIGH of 800 µs or more) ends the previous frame and opens the next; KAT's registry reset after the report wiped that restart, so of three bursts 200 µs apart KAT listed 2 where ProtoPirate, Flipper-ARF and doctor-firmware list 3 (in the C the receiver's reset runs inside the callback, before the restart). Found by distorting car frames against the C decoders (about 720,000 runs over 40 car decoders); BMW CAS3 and Toyota (FoxFW) needed the same fix.
- **Fiat V2 lost a frame the recording ended right after.** KAT reports a Fiat V2 frame when its burst ends (its documented gate); without a pulse after the frame, it never did, where every C copy reports it. The end of the input now ends the burst. Same sweep.
- **Opel V0 overflowed on extreme pulse widths** (a panic in a debug build, a silent wrap in release): its burst sums now wrap like the C's `uint32_t`.
- **A capture or key file with a corrupt timing could crash KAT when sent.** KAT builds a transmission's samples before keying the radio (2 per µs), with no limit: a key file whose TE reads 10^9 µs (MARELLI, Tesla Charge and other encoders take the file's TE, as the references do), or a RAW file of million-µs pulses, asked for gigabytes, and a failed allocation ends the program. A transmission longer than 60 s on air is now refused with a message before any sample exists; KAT's longest protocol transmissions last a few seconds. (Found by fuzzing every encoder with random key files.)
- **With `autobf` on (the default), a PSA frame waiting for its key search could cost another remote its frame.** A PSA frame that counts only if the search finds its key (`PSA [unchecked]`) was a registry hit like any decode: it reset every other decoder and, when no key fitted, was dropped, so the frame another decoder was reading at that moment was lost and nothing was listed instead. PSA's doctor-firmware path reads such frames inside VW Polo 5 bursts: one damaged pulse in `VW Polo 5 2017 unlock2.sub` made KAT list 1 of its VAG Polo frames with `autobf` on and 2 with it off. An unchecked frame also counted as a decode when KAT decided whether to try the inverted polarity, or every protocol after those flagged for the receive path, so those passes could be skipped. An unchecked frame now resets no decoder, takes no pulses from the frames around it and decides no pass: every other protocol's decodes, and their stored pulses, are the same with `autobf` on or off (tested on every IMPORTS capture that has unchecked frames, on the file and receiver paths). Live receive, IQ files and imports all went through this.
- **Frames KAT holds back for one more pulse were lost when a recording ended first.** Mazda V1 (held until its burst ends, so Mazda V2 keeps its frames), Mercedes V1 (until a pulse that is not a chip shows the frame is not longer), Renault V1 (one pulse, so Fiat V1 keeps its frames) and PSA's doctor-firmware path (waiting for ProtoPirate's end pulse) report later than their reference, which reports on the frame's last bit. When the input ended before that pulse, for example a recording cut while the button was held, the frame was never reported. The end of the input now releases it. No capture in `IMPORTS` or the firmwares' unit tests changes; FoxFW's C and KAT now agree on Mazda V1 recordings cut inside a burst.
- **"FIAT SPA" key files load**: Flipper-ARF and FoxFW register that name for their older copy of Fiat V0; KAT reads it as Fiat V0.
- **KeeLoq Erreka key files with a seed** (doctor-firmware's / RogueMaster's "Add Manually" draws one) now load with that seed: the frame decrypts and is transmitted with it.
- **Honda keyfob presses read as Honda Static with the wrong fields.** Honda Static's bit-reversed fallback (the one path ProtoPirate's C does not checksum) misread those V5 frames: button 1 in both the Lock and the Unlock capture, a counter that never moved, and a "serial" that changed within one press (the V5 frame's retransmit byte). Honda Static still decodes its own checksum-verified fixed-code frames. Honda-KR5V2X1X frames (rtl_433's port of the same remotes) are reported as Honda V5 too, since a Flipper decoder reads them.

## [1.8.7] - 2026-11-05

A review of every protocol module against its reference C (ProtoPirate, Flipper-ARF, doctor-firmware, Momentum, RogueMaster, rtl_433), with each reference's decoders and encoders run on the real captures, the Flipper unit-test files and KAT's own transmissions. What it found and changed:

### Fixed

- **Imported captures lost their frame's last half-bit, so replaying them worked on no Flipper.** A capture from a `.sub` file keeps the pulses up to the one on which its decoder reported the frame; Manchester decoders built on the Flipper table report at the middle of the last bit, so when that middle is a LOW the stored pulses ended there, without the last bit's HIGH half. Replay sent them that way, and no reference (nor KAT) read a replayed Ford V3 EU or Ford V0 frame of that kind (2 of the 4 frames of `IMPORTS/ldv/ldv_t80_lock.sub`, about half of all Ford V0 frames); the other half, ending on a HIGH, was never affected. The stored pulses now extend over the frame's last half-bit (the pulses must decode again when sent as Replay sends them, with silence after).
- **A decoder reporting a frame now resets the others before they see the same pulse, as a Flipper does.** KAT fed every decoder the pulse first and reset afterwards, so a decoder placed after the reporting one never saw a frame-ending gap in its reset state — its next frame's header. Of a 42-bit CAME / Prastel press every other frame was lost and the Prastel fields never shown.
- **rtl_433 ports no longer hide the Flipper decoders' frames.** The receive-only Audiovox-PROOE3B port reads GateTX and Princeton frames (its checks are weak) and its hit reset every decoder on the pulse GateTX and Princeton needed, so such remotes were listed as "Audiovox-PROOE3B" and never as GateTX / Princeton. A frame an rtl_433 port reads is now held back and reported only if no Flipper decoder reads the signal; an rtl_433 hit resets the rtl_433 ports only.
- **Mazda V2: the first copy of the upload decoded by luck.** The upload (as the ARF encoder's) began with the preamble's LOW, which merges into whatever precedes the transmission: behind silence the receiver's sampler armed on the first HIGH and read the sync behind a preamble of ones (KAT's own receiver never read the first copy), behind a Flipper's receiver noise it depended on the noise's parity. Each copy now starts with a 3000 µs HIGH, which the sampler takes for a gap in every state, like the gap between the copies (after which the second and third copies always decoded). On a receiver whose gain settles during the first copy's preamble — the test rig's Flipper drops the first ~40 ms of every transmission — the first copy stays a matter of luck with any lead-in.
- **Scher-Khan captures never advanced after "send".** The upload (as the C's) carries the start bit plus every key bit and decodes back as a frame one bit longer without fields, so the frame sent could not be matched to the capture; every press re-sent counter + 1. The encoder now reports the key it sent, as the C's emulate scene writes it back into its file.
- **Flipper-ARF's VAG key files of Type 1 fobs loaded as another, undecryptable frame.** ARF writes a Type 1 button as its high nibble (`Btn: 2` for 0x20); KAT compared it with the whole byte and rebuilt the frame around plaintext 0x02.
- **KeeLoq key files with a manufacturer name KAT's keystore lacks (doctor-firmware's own brand names, its "Star" …), or whose key does not validate the frame, were refused.** They load like a frame on air now, as the references load them.
- **Marantec24:** the decoder's gap window sat 12 µs above the real remote's longest gap and under every firmware's own transmission (KAT's included, so the capture never recorded what was sent); RogueMaster's window, centred on that gap, is used.
- **Nero Radio:** the first frame of every press in the Flipper unit-test capture ends in a 1.0–1.2 ms LOW and was dropped (frame end at 1250 µs); RogueMaster's 900 µs bound reads it, and no data LOW is longer than 480 µs.
- **LinearDelta3:** a 3–4 frame tap never decoded and a held button gave every third frame; RogueMaster's decoder fix (clear the bits after each 8-bit frame) decodes every frame after the first.
- **Fiat V0** is fed captures at 315 MHz again (every reference flags 315 | 433); **Fiat V1** is AM/FM as Flipper-ARF and doctor-firmware flag it (a 2-FSK `.sub` of one now decodes).
- **Kia V3/V4:** a capture stored before the version was kept re-encoded as V4 whatever its name; the name decides now.
- The detail panel's **Key/Data** showed frames longer than 64 bits zero-padded (`0x000000F339…` for an 88-bit Datsun Lada frame: the zeros were made up and the last 24 bits are in `extra`); it shows the first 64 bits, like the references' `Key` line. Saved `.fob` files written with the padding still match.
- **CRC column:** "OK" was shown for protocols that verify nothing (Fiat V0, Fiat V2, Ford V2, Ford V3, Mercedes V0, Mitsubishi V0, Subaru) and "FAIL" for frames no check applies to (Nice FloR-S 52-bit frames, Scher-Khan's non-PRO variants, Kia V5 frames cut at 64 bits, KeeLoq frames no key identifies, Faac SLH without its seed, RojaFlex bridge commands, which carry no CRC but are checked by their token sum). All of these show "none" now (the bridge command "OK"); their decodes report `crc_valid` false in `--decode` and `.fob` files.
- **Kia V7:** button 8 is labelled "Trunk", as every reference names it (KAT said "Panic", the ProtoPirate emulate key that sends it; KAT's Panic command still sends 8).
- **Ford V3:** its EU path, which has no check at all, is left out of the inverted-polarity pass (no reference has one): a 240/480 µs Manchester frame cut short read inverted was a "Ford V3" frame with nonsense fields.
- The generic KeeLoq fallback's "Keeloq (<key>)" decodes no longer claim to be re-encodable (no encoder takes them).

### Known, not changed

- `counter` is 16 bits: VAG (24), Security+ 1.0/2.0 (32), Opel V1, Fiat V0's hop, Honda Static, BMW, PSA and Kia V6 counters show their low 16 bits.
- KAT writes key files with ProtoPirate's protocol names (`PSA`, `VAG`, `Chrysler V0`, `Kia Vn`…), which a Flipper-ARF build does not load (it matches names exactly; doctor-firmware has aliases).
- Fiat V1 does not read a key file's `Hitag2 Key` / `Hitag2 Epoch` lines (the references verify that key and send fresh frames); the saved-keys file does the same job after one "Recover key (HiTag2)".
- A Fiat-family remote at a ~125 µs half-bit (an Opel Vectra 2008 in `IMPORTS`: two of its thirteen frames) decodes as "Renault V1" rather than Fiat V1, in every reference too; a third Fiat V1 timing variant would take them.

## [1.8.6] - 2026-11-05

Volunteers' recordings: KAT now reads every code doctor-firmware and Flipper-ARF read from a Mercedes, an Alfa Romeo Giulia and a Lada.

### Fixed

- **Mercedes V1 frames that a fob ends without a long gap were dropped.** A volunteer's 2015 Mercedes (FSB4 system), recorded with a Flipper Zero: doctor-firmware and Flipper-ARF read 9 codes from its lock and unlock files, KAT 1.8.5 only 3. KAT reports a Mercedes V1 frame only if no further chip follows its 122nd bit, so that BMW's longer frames are not cut short, and it waited for a gap of 280 µs or more. This fob ends most frames with a 190–330 µs LOW and then noise. Any pulse that is not a chip now ends the frame: all 9 codes, with the references' frame counts ([docs/mercedes_v1.md](docs/mercedes_v1.md)).
- **Fiat V2 frames could be listed as Ford V3.** A volunteer's Alfa Romeo Giulia sends Fiat V2 frames. Read inverted, the first 13 bytes of its unlock frames are also a valid Ford V3 US frame, and Ford V3, earlier in KAT's registry, took 28 of the 30 unlock frames (3 of the 5 codes lost). A genuine Ford V3 US burst is a single 104-bit frame (`IMPORTS/ford/2022_ford_escape…`), so Ford V3 now rejects a frame that further bits follow. The Giulia decodes as Fiat V2 only: 5 lock and 5 unlock codes ([docs/ford_v3.md](docs/ford_v3.md)). Over the air, Flipper Zero → HackRF, with a made-up remote of the same layout: 1.8.5 listed every unlock transmission as Ford V3, now Fiat V2.
- **Datsun Lada frames behind a preamble cut short by noise were dropped.** To keep Fiat Panda frames out, KAT required 64 short pulses before a Datsun Lada frame. In a real Lada recording (posted by a doctor-firmware user), noise had cut the preamble of two first frames to 25 and 59, and doctor-firmware reads them. A frame with a shorter preamble is now accepted when it passes Datsun Lada's cipher check, which the Fiat frame does not: 19 of 19 frames, as in doctor-firmware (1.8.5: 17). Over the air, with a made-up remote, a press whose two frames both had cut preambles was listed as Fiat V1 by 1.8.5 and is now Datsun Lada ([docs/datsun_lada.md](docs/datsun_lada.md)).

## [1.8.5] - 2026-11-05

PSA as doctor-firmware reads it: KAT now decodes every PSA frame doctor-firmware decodes, including frames a fob ends without the end pulse ProtoPirate's decoder waits for.

### Fixed

- **PSA frames without the expected end pulse were not decoded.** A tester's PSA remotes work with doctor-firmware but not all of them with KAT. KAT took its PSA decoder from ProtoPirate, which finishes a frame only on an end pulse of about 1000 µs after its 80th bit (KAT: 801–1449 µs). doctor-firmware finishes the frame as its 80th bit arrives, whatever follows. A frame that ends without that pulse, or with one of another length, was listed by doctor-firmware and was an Unknown signal in KAT. Over the air, made-up frames sent from a Flipper Zero with the carrier switched off after the last bit, as a fob does, were 0 of 8 in KAT 1.8.4. doctor-firmware's own decoder (its C code, on the pulses KAT received) read 8 of 8. KAT now runs doctor-firmware's decoder beside ProtoPirate's and Flipper-ARF's, including its 125 µs path, which completes frames the same way ([docs/psa.md](docs/psa.md)):
  - a frame ProtoPirate's end-pulse rule takes is reported as before;
  - a frame only doctor-firmware's rule reads must decrypt, like the fast-timing paths' frames: an XOR frame at once, a TEA frame once `autobf` finds its key. That covers no end pulse or one of another length, a 70-pulse preamble, and the 125 µs path. On its own, the rule also reads the first 80 bits of longer frames (a VW Polo 5 remote in `IMPORTS`), which never decrypt.
  - Compared with doctor-firmware's C on 184 variations of made-up frames (end pulses, preamble lengths, timings, duty-cycle skew), KAT now reads every frame doctor-firmware reads. 1.8.4 missed 19 of its 68.
  - Checked over the air, Flipper Zero → HackRF, with made-up remotes. They used the tester's four FSK settings, OOK and stock FSK: 212 of 212 transmissions decoded, 1.8.4's own checks included, and frames without an end pulse 8 of 8 (1.8.4: 0 of 8). The four real PSA recordings in `IMPORTS`, replayed over the air, give every frame with its key; the Honda and VW Polo recordings give no PSA frame. The tester's ten key files in the receiver simulator: 2880 of 2880 presses, in every style. Sent at 250 µs without an end pulse, 1.8.4 decoded 0 of their 360 presses, 1.8.5 all 360.
- With `autobf`, two all-ones frames that 1.8.4 listed with no key (in `Peugeot 307 open.sub` and `VW Polo 5 2017 unlock2.sub`) are no longer listed.

## [1.8.4] - 2026-11-05

PSA between KAT and Flipper Zeros: KAT now receives the PSA frames a Flipper sends from saved files, and Flipper firmwares can read KAT's PSA transmissions, whatever a frame's last bit.

### Fixed

- **PSA frames a Flipper sends from a saved file were lost when their last bit was 0.** Flipper firmwares (doctor-firmware, Flipper-ARF, ProtoPirate) end each PSA frame they transmit with a 1000 µs pulse; after a final 0 bit it runs into the bit's last half, 1250 µs on the air, past the end window KAT took from those firmwares (801–1199 µs; they cannot read such a frame from each other either). So half of all PSA frames played from a Flipper's saved files never appeared, though the same frames from the fobs themselves (which end at about 900 µs) did. KAT now also accepts that merged end. Checked over the air, Flipper Zero → HackRF, with a made-up remote: KAT 1.8.3 received none of the frames ending in a 0 bit, on AM or FM, and now receives every copy; frames sent with a fob's timing decode in both. The tester's ten PSA key files sent through the receiver simulator the way a Flipper sends them: 5 of 10 before, 10 of 10 now ([docs/psa.md](docs/psa.md)).
- **KAT's PSA transmissions ending in a 0 bit could not be read by Flipper firmwares.** KAT's PSA encoder used the same 1000 µs end; it now ends frames as the genuine fobs do, with 900 µs (measured on both PSA fobs in `IMPORTS`). Checked over the air, HackRF → Flipper Zero (its raw recording decoded with the firmwares' end window): such a frame from KAT 1.8.3 was unreadable, the new one is read (9 of 10 copies, as with frames ending in a 1 bit).

## [1.8.3] - 2026-11-05

Key recovery for the testers: PSA keys are now found on their own (`autobf`), and Fiat V1, Renault V1 and Fiat V2 remotes get **Recover key (HiTag2)**, the HiTag2 Hell attack, with the recovered keys saved per remote.

### Added

- **`autobf`: PSA keys recovered without being asked** (`config.ini`, `[general]`, default `true`). Every undecrypted PSA (TEA) frame — received live, from an IQ recording, a `.sub` or key file, or a restored session — gets ProtoPirate's BF1/BF2 key search in the background, one at a time (well under a second each on a 16-core PC), also while a long KeeLoq or HiTag2 key search runs, as qDoctor's `doctor_subghz` library gives its users. A found key fills in the serial, button and counter and makes the capture encoder-capable, so it counts as vulnerable and can be exported (`.sub`, `.fob`, Flipper key) and sent; a full miss marks it "no key". The detail panel's new **Recovery** row and the vulnerability panel say which (KeeLoq keys found by **Recover key** are marked the same way), and the session keeps it. `kat --decode` runs the search in line and ends the frame's line with `key=BF1` / `key=BF2` / `key=none`. Ten doctor-firmware PSA key files a tester sorted as crackable with qDoctor's library all give the serial qDoctor found, in 0.02–0.5 s each. `false` leaves the search to the **Recover key** action.
- **Recover key (HiTag2)** for Fiat V1, Renault V1 and Fiat V2 remotes KAT has no key for (until now it could only replay them): the HiTag2 Hell attack (Verstegen, Verdult and Bokslag, 2018), ported from qDoctor's `doctor_subghz` library and checked against its C on the same inputs. KAT pairs the capture with another press of the same remote from the list (same UID, another hop): one frame fits about 65,000 keys, the second singles out the remote's. On a 16-thread laptop CPU with AVX2 the search covers its 2^19 candidates in at most 20 minutes (qDoctor's C on the same CPU: 57) and stops at the key, about halfway on average; the status bar shows its progress and the time left, and the signal menu cancels it. It runs only when asked, never through `autobf`. qDoctor's own sample capture gives qDoctor's key in 17.5 minutes (its key is 91 % into the search), and the real Opel Vectra 2008 remote in `IMPORTS` gives, from its first two presses, the key that signs all six, in 17.3 minutes ([docs/hitag2_hell.md](docs/hitag2_hell.md)).
- **HiTag2 keys per remote** (`hitag2_keys.txt` in KAT's config folder): Flipper-ARF's and doctor-firmware's key database, same format and byte order, so the file can be copied to and from a Flipper. **Recover key (HiTag2)** saves the keys it finds there, and KAT reads it at startup. A Fiat V1, Renault V1 or Fiat V2 remote whose key is in it transmits fresh codes with the requested button and counter + 1 instead of replaying the captured frame; its Flipper key files carry the key on the firmwares' `Hitag2 Key` / `Hitag2 Epoch` lines, and the detail panel's Recovery row says the key was recovered (or that none fits the two captures).

### Fixed

- **PSA fobs on the adaptive AM path showed no TEA frames.** A PSA frame that only Flipper-ARF's adaptive AM path reads (half-bits of 60–200 µs) was dropped unless it decrypted at once, so a TEA fob of that kind never appeared (that check keeps out a false PSA decode in a Honda capture). With `autobf` such a frame waits outside the list while the brute force runs, and is listed with its fields if the key is found; the Honda window never decrypts and stays out.

## [1.8.2] - 2026-11-05

Two settings asked for by the first Windows tester: list every press of a remote, and hide the signals no protocol decodes.

### Added

- **`ignore_duplicates`** (`config.ini`, `[general]`, default `true`). With `false`, every press of a remote is listed, as a Flipper's receive history lists it (Flipper-ARF, Momentum): a decoded signal is only merged with the same one (protocol, data, serial, button) that was on the air less than 500 ms before it — the same press still going, the AM and FM paths both reporting it, or both sides of a long transmission's 3-second cut. By default, as before, a signal already in the list is not added again. To tell a held button from a second press, received captures now carry when their pulses were on the air, counted in the receiver's samples. With duplicates kept, importing a file again adds its captures again. Checked over the air with a Flipper Zero and a HackRF: three presses of a Princeton remote give three captures (one by default), and a 6-second replay of a four-button remote, cut twice by the receiver, gives each of its twelve presses once, in order.
- **`show_unknown_signals`** (default `true`): the setting that lists unknown signals, under a name that says what it does. `false` lists only the signals a protocol decodes, live, from IQ files and from imports. It was called `research_mode`, which is still read when the new key is absent ([README](README.md#configuration)).

## [1.8.1] - 2026-11-05

KAT for Windows: releases now include a Windows x64 build. Also in this release: the website's move to [kat.karazajac.io](https://kat.karazajac.io), and no more "FAIL" in the CRC column for protocols that have no checksum.

### Added

- **Windows.** Releases include `kat-<version>-x86_64-windows.zip`: `kat.exe` with the three DLLs it loads next to it (`libhackrf.dll`, `libusb-1.0.dll` and MinGW's `libwinpthread-1.dll`), built in MSYS2's UCRT64 environment with its HackRF library 2026.01.3. CI builds KAT and runs the whole test suite on Windows for every push, and uploads that build as a test artifact. The radio needs a WinUSB driver, installed once with Zadig; the startup warning says so on Windows instead of naming udev rules and the DVB-T driver ([README](README.md#radio-hardware)). Settings and captures are in `C:\Users\<you>\.config\KAT`. New remotes (`:new`) take their random serial from the system's randomness on every platform (it was `/dev/urandom`). This is the first Windows release; please report what doesn't work.

### Changed

- **KAT's website moved to [kat.karazajac.io](https://kat.karazajac.io)**, rebuilt in the style of the other karazajac.io project pages, with the protocol list linking every protocol's page. The pages keep their names (`radio.html`, `kia_v0.html` …), and the old `karazajac.github.io/KAT/` addresses forward to the same page there. The site is built from `docs/` (`docs/build.mjs`); GitHub Pages now only serves the forwarding pages.
- **No "FAIL" for protocols without a checksum.** The CRC column and the detail panel said FAIL for every frame of a protocol that has no checksum to check — fixed-code gate remotes such as Princeton and CAME, Security+ 1.0, CAME Atomo, and the Alps, Audiovox, Code Alarm and Opel Mokka ports — as if the decode were wrong. They now show "-" (detail panel: "none"); OK and FAIL remain for protocols with a check. `--decode` output and `.fob` files are unchanged.

### Fixed

- The receiver page (`docs/radio.md`) was cut short on the website: a `<reason>` placeholder was read as an HTML tag and hid the rest of the page, the over-the-air results included.

## [1.8.0] - 2026-11-05

Two more Flipper firmwares, Momentum and RogueMaster, join the references for the protocols KAT lacked, and rtl_433 for receive-only decoders of remotes no Flipper firmware reads. KAT's receiver was also tested over the air for the first time, with a Flipper Zero replaying 67 `.sub` files to a HackRF: KAT 1.7 received 138 of their 250 frames, this release 239 ([docs/radio.md](docs/radio.md)). What that turned up is fixed below.

### Added

- **Gate and alarm remotes from the Flipper firmwares:** GangQi and Hollarm (doctor-firmware / Flipper-ARF: decode, Send next code, any button), Hörmann BiSecur (868 MHz FSK, Momentum / RogueMaster: decode, and re-send the stored frame as the C does) and Cardin S508 (868 MHz FSK, RogueMaster: decode only, as in the C).
- **Add Manually has 107 types** (was 101): GangQi 433MHz and Hollarm 433MHz now create remotes, and RogueMaster's six types are listed — Prastel 433MHz creates remotes; Erreka 868MHz, the three Nice O-Code types and Nord ICE say why KAT can't make them. The picker marks RogueMaster-only types "RM" and names the menus that list the selected type.
- **Receive-only decoders ported from rtl_433:** Alps FWB1U545, Continental KR5V2X and Honda KR5V2X/1X (Honda OEM remotes), Siemens 5WY72XX, Chrysler 315 MHz remotes, Opel Mokka, MIC 6SC2, Code Alarm FRDPC2002, Compustar 1WG3R, Astrostart 2000, Audiovox PRO-OE3B, the Microchip HCS361 and HCS362 KeeLoq encoders, and the Elero, Somfy io-homecontrol and RojaFlex blind and shutter remotes. They are exact models of rtl_433's pulse slicers and bit buffer, give rtl_433's fields on its test recordings where there are any, and match its C code on fuzzed pulse trains. They come last in the registry, so a frame a Flipper reference reads keeps that decoder; the capture can be replayed and exported. HCS361 and HCS362 frames go through KeeLoq identification and key recovery like an HCS200's. Markisol is ported too but, as in rtl_433, not enabled (false positives).
- rtl_433's Ford, GM, Honda, Nidec and Akhan decoders read the same frames as Ford V0, GM, Honda V0 and Princeton, so they are not duplicated; the field mappings are documented ([docs/ford_car_remote.md](docs/ford_car_remote.md), [docs/nidec_oucg8d.md](docs/nidec_oucg8d.md), [docs/akhan_100f14.md](docs/akhan_100f14.md), [docs/gm.md](docs/gm.md)).

### Changed

- **Live receive lists every frame.** A burst that holds several different frames (presses in quick succession with new counters, a fob alternating two frames, a Flipper replaying a recording) now gives one capture per frame, as a `.sub` import and ProtoPirate's receive history do; before, only the burst's first frame was kept. Each capture holds its frame's pulses and repeats, so a press that repeats one frame is still one capture of the whole burst. Found by transmitting `.sub` files from a Flipper Zero to KAT's HackRF receiver.
- **Compustar remotes are no longer reported as Scher-Khan.** Compustar 1WG3R remotes send the 35-bit frame the Flipper references read as Scher-Khan "MAGIC CODE, Static" (no fields) with every bit inverted. A frame that passes Compustar's checks now decodes as Compustar, with its ID and button; other 35-bit frames are still Scher-Khan's ([docs/compustar_1wg3r.md](docs/compustar_1wg3r.md)).

### Fixed

- **Remotes whose carrier drifts.** A cheap OOK remote whose oscillator drifts during a press, or is pulled off frequency each time it keys on, lost its first pulses and the ends of its long pulses in KAT's receiver. On rtl_433's Audiovox PRO-OE3B recordings (the carrier moves from −63 to −101 kHz within one frame) KAT decoded 1 of 3, 1 of 10 and 0 of 13 frames, plus one corrupt frame. The receiver now follows the carrier's frequency within a frame when it moves, and decodes all of them; a steady carrier gives the same pulses as before. In simulation, a Kia V1 fob that is pulled at key-on now decodes at a signal about 10 dB weaker.
- **Transmissions longer than 3 seconds.** When a burst reached the 3-second limit with the carrier still on (an FSK fob held down, a Flipper replaying a long recording), the receiver took the carrier for the new noise floor and lost the rest. The burst now continues as a new one from its last frame gap: a simulated 10-second FSK transmission decodes 99–100 of 100 frames (was 9). A fob held down that sends its frames back to back, with no gap (a Kia V1 sends a new code every ~380 ms), lost the frame across each cut; the next part now starts 500 ms back, so that frame is whole in it.
- **Recordings that start with silence.** Dead (all-zero) samples or a receiver still settling at the start of a file no longer hide the bursts after them: rtl_433's HCS361 `04/unlock` recording now decodes (all three frames), and GM, Nutek and PT2262 recordings that start the same way get proper bursts.
- **Fast FSK.** An FSK burst whose bits are too short for the normal FM path is sliced again without smoothing, so Elero's 13 µs bits come through: KAT decodes rtl_433's three Elero recordings with rtl_433's ID, command and counter. So do Somfy io-homecontrol's 26 µs bits, which the normal path showed as FSK but merged (no recording exists; checked in simulation).
- **Short pulses far apart.** The receiver's second pass estimated each frame's element length from the time its levels take, so a frame of short pulses between long gaps got the gap as its element and lost every pulse. A Chrysler V0 remote's preamble (320 µs pulses 3.7 ms apart) vanished this way: 3 of the 10 frames of `IMPORTS/stellantis-us/2006_chrysler_pt_cruiser_close.sub` never decoded, over the air and in simulation. When the estimate would erase a frame's pulses (or its gaps), the element length now comes from those alone.

### Known issues

- A FAAC SLH `.sub` replayed by a Flipper Zero doesn't decode in KAT: the Flipper's CC1101 puts every edge it sends on a 33 µs grid (8× the preset's data rate), which stretches some gaps past FAAC SLH's tolerance. The file itself decodes.

## [1.7.0] - 2026-11-04

A sweep through the interface for bugs and usability: KAT now fits an 80×24 terminal, no longer ends on a failed export or a radio error, never overwrites a file, and has help built in.

### Added

- **Help** (`?`, `F1` or `:help`): the keys and commands, in the app; an unknown command points to it.
- **Undo** (`u`) for the last delete (`d`, `:delete`, `:delete all`). `:delete` takes ID lists, and `:delete all` asks first.
- **ID lists** in every command: commas or spaces, `#4`, ranges either way (`1-5`, `5-1`). A command given several ends with a summary ("Replayed 3 of 5 (#04, #05 not found)").
- **Moving around**: PgUp/PgDn, Home/End and g/G in the captures list; Tab/Shift-Tab and ↑/↓ between form fields; ←/Backspace to the parent folder in the `:load` browser, which now always offers `..` (an empty import folder used to be a dead end).
- **Ctrl-C** quits (in menus and forms it works as Esc). **Quitting asks first** while a key search, an IQ file, a recording or a transmission is running.
- **Progress without hiding messages**: queued transmissions count up ("Transmitting 3/20…", Esc cancels the rest), and key searches and IQ files show their progress in the status bar's title. Before, `:replay 1-20` froze the screen, and a key search rewrote the status line every 100 ms.
- The no-device warning says why each radio couldn't be opened (permissions, busy, the DVB-T driver).

### Changed

- **The layout fits 80×24.** The header, status line, command line and key hints always keep their rows; under about 33 rows they used to disappear, so `:` commands were typed blind. The captures table drops low-priority columns when narrow instead of cutting every column, so protocol names and button codes stay whole; the detail panel shrinks or hides; below 60×16 KAT says the terminal is too small.
- **Sending a rolling code advances it.** After Send next code, Send button… or TX Lock … Panic, the capture keeps the code it sent, so the next press sends the one after, as Flipper-ARF, doctor-firmware and ProtoPirate do ([docs/transmit.md](docs/transmit.md#after-a-transmission)). Before, every press repeated the same code, so a remote made with `:new` worked only once after pairing.
- **Messages**: each action clears the last message, so an old error no longer hides later results; long messages keep both ends; the status bar always shows the selected capture's position ("#07 · 3/15").
- **Frequencies** are read the same way everywhere (`433.92`, `433.92M`, `433.92 MHz`, `433920000`): `:freq`, `:hop`, `:iq`, `--freq` and config.ini; they're shown in full (303.875 MHz, not 303.88).
- **config.ini**: switches accept yes/no/on/off/1/0, `default_frequency` takes MHz or Hz, gains are fitted to the radio's steps, and typos or bad values are reported at startup instead of being ignored silently.
- **Exports never overwrite** (`_2`, `_3`, … are added); Flipper key files default to `<name>_key.sub`; names are safe for a Flipper's SD card; the message gives the full path. `:record` never overwrites either and always uses the device's file extension, and transmitting while recording is refused instead of ending the recording.
- **Imports say what they did** ("Imported 15 captures from Kia3.sub", "Nothing imported from x.fob: …"); `.SUB` and `.FOB` files load; re-importing a file no longer adds an "Unknown" copy of it; the first imported capture is selected.
- Light terminal themes: normal text uses the terminal's own colour, and every list uses the same selection style.
- Command line: `kat rec.cu8` and `--iq x.sub` suggest the right option, `--decode` on a folder with nothing to decode says so, `--rate` is checked up front, and `--help` lists the exit codes.

### Fixed

- **Crashes**: a failed export (unplugged SD card, full or read-only disk) ended KAT, and so did a radio that failed to start or retune; two panics in the `:load` browser (non-ASCII folder names, an unreadable folder); a huge ID range (`:replay 1-4000000000`) aborted; a startup error left the terminal in raw mode.
- **The action menu could act on the wrong capture**: a capture received while the menu was open became the selection, so Enter replayed, exported or deleted it — "Delete Signal" when its menu was shorter. The menu now stays on its capture, and a new capture is selected only when the selection is on the last row.
- **The settings dropdown changed the value it showed**: when the current value wasn't a preset (after `:freq 433.42`, `:vga 30`, `:txpower 35`), the first entry was highlighted and Enter applied it — 300 MHz, 0 dB, or full TX power. The current value is now listed first.
- `:license` and `:credits` couldn't scroll to the end; the no-device warning hid "Press any key"; the `i` form said "Step 5/4"; the export file name hid its end and the cursor; the recording indicator was the first thing cut from a narrow header; the RSSI bar froze after receiving stopped, and the header kept "● RX" after the receiver failed.
- `kat --iq FILE` without a radio skipped the session-restore prompt and turned autosave off for the whole run.
- The session-restore prompt took Esc as "No", which moves the session to `session.json.bak`; only `n` declines now.
- The vulnerability panel lists each CVE once and says "+N more" when they don't fit.

## [1.6.0] - 2026-11-04

KeeLoq key recovery for "magic serial" remotes, prebuilt binaries for every release, the plain BSD 3-Clause license and a reorganised README.

### Added

- **KeeLoq key recovery** (Flipper-ARF's KeeLoq Decrypt, "BF2"): for a KeeLoq remote whose "magic serial" manufacturer key KAT doesn't have, **Recover key (KeeLoq magic serial)** in the signal menu, `:klbf` and `kat --keeloq-bf` search the unknown part of the key from two or more captures. The search tests 256 keys per pass with bitsliced AVX2 code on every core: types 6 and 7 (2^32 keys each, the Auto search) take about 5 s each on an 8-core laptop, and type 8 (2^40, opt-in, three captures) about 20 minutes. ARF's companion app, which does the search for the Flipper, isn't published, so KAT's search is its own. As ARF does, the key is saved to the user keystore as `BF_<serial>`, and the remote's captures then decode and transmit. The complete type 8 search over rtl_433's 12 real HCS200 recordings finds exactly that remote's real key (the keystore's Magic_3) and nothing else; types 6 and 7 were checked on synthetic remotes. See [docs/keeloq.md](docs/keeloq.md).
- **Prebuilt binaries** for Linux x86_64 and arm64 (glibc 2.35 or newer) and macOS on Apple Silicon, built by GitHub Actions for every release (`.github/workflows/release.yml`); v1.5.0's were added afterwards. See *Installation* in the README.

### Changed

- **License**: KAT is now under the plain BSD 3-Clause License; the extra clause about military and government use is removed.
- **README** reorganised: features grouped by task, a quick start, installation and building in one place, and the keys, signal actions, commands and config checked against the app. Newly documented: `d` (delete), `i` (capture metadata), `:lna`, `:vga`, `:amp`, `:license`, `:credits` and `:delete all`. Corrected: building needs Rust 1.88 or newer (it said 1.75); without a HackRF the transmit actions are hidden (not marked "(no TX)"); the example config shows research mode on, its default.

### Fixed

- `:load <file>` imports that file, as the README always said; it opened the file browser and ignored the argument. `:load <dir>` opens the browser in that directory.

## [1.5.0] - 2026-11-04

A new receive chain (FM fobs now decode live, OOK is far more sensitive, and fobs are found up to ±325 kHz off frequency), FSK transmit at each protocol's reference deviation, **47 garage door / gate / barrier / shutter remote protocols** with Add Manually, Flipper key files, headless decoding, IQ recordings, frequency hopping, session autosave, saved-fob matching and ProtoPirate's timing analysis. Every new protocol was checked against the reference C compiled on a PC (host builds of doctor-firmware, Flipper-ARF, its garage app and ProtoPirate), on Flipper's own unit-test captures and on real recordings from the rtl_433 test suite. Radio performance is measured on synthetic and recorded signals; none of it has been checked on KAT's hardware yet.

### Added

- **Garage door, gate, barrier and shutter remotes** — 47 protocols from Flipper-ARF's garage app (`applications/system/subghz_garage`, its newest copies) and doctor-firmware, each with decoder, encoder (where the references have one) and Flipper key files. Decodes match the reference C field for field on Flipper's unit-test captures, real recordings and fuzzed streams; uploads match pulse for pulse. They run on any frequency and are registered after every car protocol.
  - **Rolling codes:** Security+ 1.0 and 2.0 (Chamberlain/LiftMaster, incl. doctor's 2.0 keypad frames), Somfy Telis (RTS) and Keytis, FAAC SLH (seed, programming frames), KingGates Stylo4k, Jarolift, Beninca ARC (AES-128), Nice FloR-S / Nice One (+ doctor's Nice O-Code keys), CAME Atomo, Alutech AT-4N, Ditec GOL4, Phoenix V2, Hay21, Prastel, iDo 117/111 (decode only, as in the C) — "Send next code" sends counter + 1. Nice FloR-S and Alutech AT-4N need their 32-byte tables, which the Flipper ships encrypted: put a plaintext copy in `~/.config/KAT/nice_flor_s.bin` / `alutech_at_4n.bin`; without it KAT decodes what a Flipper without the file decodes.
  - **Fixed codes:** Princeton (PT2262/EV1527), CAME (12/18/24/25/42-bit), CAME TWEE, Nice FLO, GateTX, Linear, Linear Delta3, MegaCode, Holtek, Holtek HT12X, Chamberlain Code, SMC5326, Marantec (CRC-8 checked), Marantec24, BETT, Doitrand, Clemsa, Ansonic, Mastercode, Dickert MAHS, Nero Sketch, Nero Radio, Hörmann HSM, Elplast, Roger, Revers RB2, Telcoma/Cardin EDGE, Allstar Firefly, Power Smart, Dooya, Urmet (replay only).
  - Gate captures get **Replay**, **Send next code** and **Send button…** in the signal menu instead of the car commands. Send button… sends any of the remote's native buttons (the references' names, or "Btn 0xN" where they name none) or a typed code.
  - Where Flipper-ARF's garage-app transmit plugins are built without their counter/button helpers (they send button 0 or jump the counter to 0xFFFE), KAT follows the source's intended behaviour, as doctor-firmware does.
  - Real recordings that now decode: rtl_433's Security+ 1.0, Somfy Situo, Dickert MAHS, PT2262 and EV1527 remotes (fields agree with rtl_433), the UberGuidoZ Security+ 2.0 garage and LiftMaster MegaCode parking-gate captures.
- **Add Manually** (`:new`): Flipper-ARF's and doctor-firmware's 101 remote types, 78 of them available in KAT (the rest are listed with the reason: no protocol, no manufacturer key, or a table file needed). Each new remote gets a fresh serial, the manufacturer key and a first code computed as the references do. 231 of 234 generated key files are byte-identical to the references' own generation code; the other 3 are Beninca ARC, which matches doctor-firmware but not Flipper-ARF's hardware-AES copy. Remotes can be edited before creating and are transmitted like captures. See [docs/add_manually.md](docs/add_manually.md).
- **KeeLoq**: frames from manufacturers KAT has no key for are listed as **KeeLoq (Unknown)** (serial and button; replay), as Flipper-ARF does — before they were dropped. KeeLoq decodes on every band (300–318, 390 MHz gates), with the ±180 µs timing tolerance of Flipper-ARF's garage app (±140 µs in its library copy). Checked on real HCS200 recordings from rtl_433 (`KeeLoq (Magic_3)` with consecutive counters; an unknown remote with rtl_433's serial).
- **Your own KeeLoq keys**: a Flipper-format plaintext user keystore `~/.config/KAT/keeloq_mfcodes_user` (`KEY:TYPE:NAME` lines) is added to the built-in keys for identification, the Star Line / Sheriff / generic fallbacks and the encoder.
- **Flipper key files**: `.sub` files holding a decoded key (how ProtoPirate and Flipper-ARF save every decode) load like RAW captures (`:load`, the import folder, `kat --decode`) for all 40 car protocols and the gate protocols, with each reference's checks (bit count, CRC, KeeLoq / AUT64 / AES / TEA) and the names ProtoPirate, Flipper-ARF (`KIA/HYU V5`, `VAG GROUP` …) and doctor-firmware write; the 12 key files in `IMPORTS/` load (the Audi A3 2012 one only in KAT: its writer spells `Key2` as `Key_2`, which ProtoPirate and doctor-firmware don't read). Loaded keys have no pulses (Replay / RAW export / timing hidden); TX re-encodes from the fields. **Export Flipper key** writes a decode as its reference's `serialize` does. See [docs/flipper_key_files.md](docs/flipper_key_files.md).
- **BinRAW `.sub` files** (signals the Flipper saved as bit blocks) load as pulses, built the way Flipper-ARF's encoder sends them.
- **Headless decoding**: `kat --decode <files|folders> [--freq] [--rate] [--all] [--verbose]` decodes `.sub` files (RAW, BinRAW, key) and IQ recordings without the TUI and prints one line per distinct decode; `--verbose` dumps each IQ burst and its pulses.
- **New real captures in `IMPORTS/`** (from the owner's key-captures collection): Subaru Forester 2012 and WRX 2018 (AU), Holden Barina 2016 (Opel V1), Toyota Estima 2000 (ACR30, three captures), Peugeot 307 (PSA TEA — **Recover key** decrypts them in ~30 ms: serial 02F0AB), Opel Vectra 2008 (Fiat V1 / Marelli), Chrysler PT Cruiser 2006 (Chrysler V0, open and close) and an Audi A3 2012 VAG key file (serial 3BF8E083, as the sender's screenshot shows). Not decodable yet, see [docs/unidentified_captures.md](docs/unidentified_captures.md): VW Polo 5 2017 (a 96-bit Manchester format no reference implements), Lexus UX 250 2021 (256-bit FSK frames, differentially encoded), Volvo S40 1999 (64-bit frames in Chrysler V0 timing), Renault Megane Scenic 2005, BYD Sealion, BYD Seal 2025 and a BYD "apertura" capture (FSK fobs recorded with an AM preset), and Mercedes W220 1999 and BYD Atto 3 (no signal in the file).
- **New receive pipeline** shared by the HackRF, the RTL-SDR and IQ files: offset tuning (LO fs/8 below the target, away from the DC spike); a wide-band FFT detector with a noise floor per bin that finds fobs anywhere in the band (at 2 MS/s from 1.15 MHz below to 0.65 MHz above the target — a Flipper's ±325 kHz OOK window included — with each signal its own burst, so two fobs at once are two captures, and I/Q images and spurs dropped); then per burst the carrier mixed to 0 Hz, a ±100 kHz channel filter and slicing: OOK between noise and carrier level, FSK with both tones found per burst (automatic frequency correction), then each frame re-sliced with smoothing matched to its element length. Fobs decode equally well up to ±325 kHz off the target (synthetic sweeps); in rtl_433's test recordings six HCS200 presses ~120 kHz off frequency now decode. The HackRF's samples are processed on their own thread, as the RTL-SDR's already were. See [docs/radio.md](docs/radio.md).
  - **FM/2-FSK receive works**: KAT 1.4's FM demodulator never closed a capture once there was noise. Now half the presses of ±20 and ±47.6 kHz FSK decode at about −6 dB SNR (2 MHz bandwidth), at any fob offset up to ±325 kHz.
  - **OOK is far more sensitive**: half the presses decode at about −8.5 dB, at any offset up to ±325 kHz, where 1.4 needed 12–18 dB.
  - Noise alone produces no captures, and one burst no longer yields both an AM and an FM capture.
- **IQ recordings**: decode `.cs8` (hackrf_transfer), `.cu8` (rtl_sdr) and `.cf32` recordings in the background, with or without a radio (`:iq <file> [MHz] [rate]`, `kat --iq <file> --freq … --rate …`, or the `:load` browser); `:record [file]` writes the raw IQ while receiving, named so `:iq` and `hackrf_transfer -t` replay it at the right frequency.
- **Frequency hopping** (`:hop on|off`, `:hop <MHz> …`, `:hop dwell <ms>`, a **Hop** setting): Flipper-ARF's hopper list (315.00, 390.00, 430.50, 433.92, 434.25, 434.42, 868.35 MHz) with ProtoPirate's behaviour (stay on a frequency while a signal is on air, then pause after a decode); the header shows the frequency being heard.
- **Command line**: `--iq`, `--freq`, `--rate`, `--help`, `--version`.
- **FSK transmit**: FM protocols now go out as continuous-phase 2-FSK at the deviation the references use for them (FM476 ±47.6 kHz for the Kia family, F4 ±14.3 kHz for Ford V1–V3 and Honda V2, Honda1 ±15.9 kHz for Honda Static, F3 ±31.7 kHz for PSA's FM variant, F2 ±19.0 kHz for Mazda V0, doctor-firmware's FM20K ±12.7 kHz for Mercedes, FM476 where a reference names none). KAT 1.4 sent every protocol as OOK. The modulation comes from the capture's own preset (`.sub` imports), else the path it was received on, else the protocol's primary preset; see [docs/transmit.md](docs/transmit.md).
- **TX power settings**: `tx_vga_gain` (0–47 dB) and `tx_amp` in `config.ini`, a **TX** tab in the radio settings and `:txpower <0-47> [amp on|off]`. Defaults keep 1.4's full power (47 dB + amp).
- **Session autosave and restore**: all captures are saved to `~/.config/KAT/session.json` (atomic writes, owner-only permissions, at most once a second and on exit) and offered for restore at the next start; declining keeps a `.bak`. `:clear` empties the list and deletes the saved session. `[session] session_autosave` turns it off; `max_captures` caps the saved session. See [docs/session.md](docs/session.md).
- **Saved-fob matching** (ProtoPirate's "check saved" rules: same protocol, same serial or key, counter within ±50): decoded captures that match a `.fob` in the export or import folder get a ★ in the list and the saved vehicle details in the detail panel; a live match shows a status message.
- **Timing analysis** (ProtoPirate's Timing Tuner): for any capture, from the signal menu or `:timing [ID]`, compares the measured short/long pulses with the protocol's definition and gives ProtoPirate's verdict; unknown signals get pulse clusters, a base-TE estimate and a line-coding guess. See [docs/timing_analysis.md](docs/timing_analysis.md).
- `.sub` import keeps the file's preset (stock and custom CC1101 presets), `.sub` export writes the capture's preset back (KAT 1.4 always wrote `Ook270`), and `.fob` stores the receive path and preset.

### Changed

- **Modulation gate** (Flipper-ARF's receiver filter, after ProtoPirate's per-preset registry): decoders only see captures of their modulation — a `.sub` file's preset decides; KAT's receiver tries the protocols of the burst's AM or FM path first and every protocol only when none decodes (protocol flags are approximate: real OOK Hyundai fobs send Kia V3 frames, flagged FM). No IMPORTS decode changed.
- The inverted-polarity retry (for captures recorded with carrier-on as LOW) is kept for the car protocols; the gate protocols take part only on FSK input, where either tone can be "on" (the Flipper has no such pass).
- **Kia V2** reports only CRC-valid frames (the C displays "CRC BAD" and emits them): both real Kia V2 keys in IMPORTS carry a valid CRC, while real EV1527 garage remotes and a Hyundai fob recorded by rtl_433 produced CRC-invalid "Kia V2" frames.
- **Mitsubishi V0** (ARF 96-bit, no checksum) drops 96 identical symbols: a real GM fob's preamble decoded as an all-ones Mitsubishi frame.
- **Opel V1** reports every button whose XTEA block validates, like the C: KAT's Trunk/Lock/Unlock whitelist dropped a real 2016 Holden Barina fob (button 0x73), which Flipper-ARF and doctor-firmware decode.
- **KingGates Stylo4k**'s keystore entry is typed 10 (`SIMPLE_KINGGATES`) as the references expect (the dump said 1); the real `kinggates_stylo4k_raw.sub` remote decodes only that way.
- Prastel is registered after CAME (both references do), so 42-bit frames both accept are CAME's, as on a Flipper.
- **KeeLoq transmits with the manufacturer the capture or key file names**, as Flipper-ARF's encoder does with `Manufacture`, instead of re-identifying it from the frame. About 10 % of new KeeLoq remotes would otherwise have gone out with another manufacturer whose key also matches. Named key files and BFT keys with their own seed are now transmittable.
- **Chrysler V0 transmits the fob's next press** (deviation, from real captures): the counter is seed − 1, made even, so the payload of the captured type is the next one the fob would send. The real Chrysler PT Cruiser 2006 fob in `IMPORTS/chrysler` counts its seed **down** by one per press, alternating payloads A and B, and re-encoding each of its presses reproduces its press two later bit for bit (16 of 16). The references count up: ProtoPirate and doctor-firmware add 1, which re-sends the captured press; Flipper-ARF adds 2, which KAT followed and which sends an earlier press. A real fob has already sent both. See [docs/chrysler_v0.md](docs/chrysler_v0.md).
- The RTL-SDR reads on its own thread (it retunes between reads when hopping).
- **Protocol metadata in one place**: each protocol module declares its line coding, RF, encryption label, make, native buttons and TX presets (`protocols::info`), replacing name-matched tables in `capture.rs`, `app.rs` and `protocols/mod.rs`. A test pins every value to KAT 1.4's except the intended fixes below.
- **Offset transmit**: the HackRF LO is tuned 500 kHz below the carrier and the signal is shifted digitally, so LO leakage no longer sits on the carrier during OOK "off" time. A transmission now ends when the last sample has left the device instead of after a fixed sleep.
- **Kia V2** is tagged AM/FM and transmits FM476 by default: ProtoPirate's help text, its README and both real Kia V2 captures in `IMPORTS/` use FM476 (its catalog flag says AM).
- **Honda V1** is labelled "Rolling Code" (it carries a 16-bit counter; ProtoPirate's label) instead of "Fixed Code".
- Queued transmissions (`:replay 1-5`, …) go out in order; they were sent last-first.

### Fixed

- Exporting a capture whose make contains a slash (Kia/Hyundai, Honda/Acura …) ended KAT with "No such file or directory".
- Gate and garage protocols without button names show "Btn 0xN" instead of Lock/Unlock/Trunk/Panic. The KeeLoq barrier list had a typo (`faacrctx` → `faacrcxt`, so FAAC RC,XT remotes missed the gate menu) and lacked 9 brands, which now get the gate menu too.
- `.sub` files with commas between RAW values (some Flipper unit-test captures) failed to load; IQ file names with `-` separators (rtl_433's `…-868.3M_1000k.cu8`) lost their frequency.
- **HackRF stop race**: the vendored libhackrf wrapper freed its callback context before stopping the stream (and freed it as the wrong type), so a late callback could touch freed memory. It now stops first and frees the context properly, for RX and TX.
- A failed transmission shows "Transmit failed: …" and RX resumes, instead of ending KAT.
- Stale metadata for the retired BMW CAS4; legacy names such as "PSA OLD", "Mitsu V0" and "KIA/HYU V4" now get their protocol's full details.

### Maintenance

- **Flipper's own Sub-GHz unit test** runs in KAT's suite (when `REFERENCES/` is present): every decoder case decodes its capture and every encoder case's key file encodes and decodes back (three encoder cases that fail in the reference C itself are left out, see the test).
- **CI**: a GitHub Actions workflow builds KAT and runs the full test suite on every push and pull request.
- **Decode regression test**: `imports_decode_golden` decodes every `IMPORTS/*.sub` capture and compares every field of every decode (1,086 decodes from 157 files) with `testdata/imports_decodes.txt`; regenerate it with `KAT_UPDATE_GOLDEN=1 cargo test imports_decode_golden` after an intended change.
- **Dependencies**: removed the unused `tokio`, `bitvec`, `thiserror` and `toml` crates, and replaced the unmaintained `atty` with the standard library's `IsTerminal` (Cargo.lock: 185 → 154 packages).
- **Line endings**: all text files are LF, enforced by `.gitattributes` (`.sub`/`.fob` captures are kept byte-for-byte). Removed the tracked macOS `.DS_Store` files.

## [1.4.0] - 2026-11-03

Capability parity with the references in `REFERENCES/` — [ProtoPirate](https://protopirate.net/ProtoPirate/ProtoPirate) (primary), [Flipper-ARF](https://github.com/D4C1-Labs/Flipper-ARF) and [doctor-firmware](https://github.com/thedoctorz/doctor-firmware): KAT decodes and transmits what they do, mirrors their retirements, and every protocol was checked against the reference C compiled on a PC (decoders field-for-field, encoders pulse-for-pulse) and against the `IMPORTS/` captures. 40 protocol decoders are registered.

### Added

- **New protocols:**
  - **From ProtoPirate:** **Renault V0** (type-13 frames; encoder with counter + 1); **Renault V1** (HITAG2; the 2^18 serial-derived seed search runs automatically, ~10 ms, so KAT transmits fresh frames; replay otherwise); **Fiat V2** (FCA). Fiat V2 decodes the real **2019 Chrysler Pacifica** and **2022 Jeep Renegade** captures; it forward-encodes when one of ARF's HITAG2 keys verifies, else replays.
  - **From Flipper-ARF / doctor-firmware:**
    - **BMW** (62 µs Manchester, 128-bit; ARF's replacement for BMW CAS4).
    - **Mazda V2** (table-driven next code).
    - **Mercedes V0** and **Mercedes V1**.
    - **Opel V1** (XTEA, decode-only like ARF).
    - **GM** (Chevrolet/Buick/GMC/Cadillac, rtl_433 format; replay).
    - **Datsun Lada**.
    - **Sheriff CFM** (ZX-750/930 alarm, KeeLoq).
    - **Renault V1 (ARF)** (ARF's 82-bit type-table frames 0x04/0x0C/0x1A/0x3B/0x3F + Dynamic; replay).
- **Transmit where KAT could only receive:** Kia V5, Mitsubishi V0 (ARF 96-bit; replay), Scher-Khan (ARF Magic Code PRO1/PRO2), Toyota, Renault V1, Fiat V1 (ProtoPirate's 9 keys plus ARF's key dictionary and heuristics; replay otherwise) and Porsche Cayenne.
- **Counter + 1 on every re-encode** where the references bump it before sending (ProtoPirate's emulate scene; ARF/doctor encoders): Ford V0/V1/V2, Honda Static/V1/V2, Kia V0–V7, VAG (24-bit), Subaru, Chrysler V0 (seed + 2), Mazda V0/V2, Renault V0/V1, PSA, Star Line, KeeLoq. Re-encoding a real Ford V0 press reproduces the fob's real next press bit for bit (7 pairs).
- **Kia V0** decodes ProtoPirate's four frame types: Kia V0, **Suzuki V0**, **Honda V0** and **Mitsubishi V0**, with their display names and encoders.
- **PSA "Recover key" action**: ProtoPirate's TEA key brute force, offered as an on-demand signal-menu action like the references do. It runs on a background thread (two 2^24 ranges, multithreaded, ≈0.5 s worst case on a 16-core PC) with progress in the status line and a cancel action. The Groupe PSA captures hold two fobs: serial 0x99EB25 (XOR, decoded directly) and 0x014590 (TEA, via Recover key).
- **Star Line** searches the whole keystore like the C ("Star Line [manufacturer]").
- **KeeLoq** (gates/garage doors/alarms):
  - Flipper-ARF's per-key learning types, AN-Motors, HCS101, Superrollo and the special manufacturers.
  - The full ARF encoder.
  - DoorHan's learning type is corrected from three real remotes.
- **Real-capture decodes** that were previously empty: 2022 Ford Escape (Ford V3 US), Fiat Bravo (Fiat V0), VW Passat 2015 and Passat B7 (VAG Type 1), VAG_2 and the Suran capture (VAG Type 2), Chrysler Pacifica and Jeep Renegade (Fiat V2).
- **Shared HITAG2 module** (`hitag2.rs`) for Fiat V1, Fiat V2 and Renault V1.
- **Native button names** for protocols that report their own button codes.
- **`.fob` keeps encoder state** (`signal.data_extra`). Imported `.fob` captures with raw pairs are re-decoded with the current decoders, so old exports pick up renames and new encoders.
- **Tests and diagnostics:**
  - A keystore regression test pins the reference keystore dump (Kia V3–V6, Star Line / alarm KeeLoq keys, Sheriff ZX, VAG AUT64).
  - The `detail_decodes` diagnostic prints decoded fields per capture.
  - Cross-protocol guard tests check that every encoder's output is claimed only by its own decoder.

### Changed

- **Re-synced with the current references** (most older ports predated later reference fixes):
  - **Kia V1, V2, V5 and V6** previously decoded garbage and now match the C.
  - **Kia V3/V4** now requires the KIA KeeLoq check, as both references do, and reports "Kia V3" / "Kia V4".
  - **VAG** is an exact port of ProtoPirate's state machine (all four types decode and transmit; ARF's 315 MHz). Its Type 1 frames stay Type 1 because the real Passat captures prove it.
  - **Subaru:** ProtoPirate's reader with ARF's as a fallback. The encoder's counter rule is taken from the real Impreza capture (9/9 frames reproduced).
  - **Chrysler V0:** counter = seed.
  - **Ford V1:** `try_last_byte_variants`; the encoder sends burst 0 like the C.
  - **Ford V2:** ARF's encoder.
  - **Ford V3** gains ProtoPirate's US variant. KAT relaxes its flag/button gate because the real 2022 Escape carries flag 0x08 and Trunk/Panic codes 0x07/0x06.
  - **Fiat V1:** ProtoPirate's HITAG2 re-port.
  - **Mazda V0:** ProtoPirate's current Manchester decoder, plus an encoder.
  - **Mazda Siemens:** completes at 79 bits (ARF's C never completes its own 80-bit frames); the encoder's button-byte bug is fixed.
  - **Renault V0:** ARF's alternate frame reading.
  - **Toyota:** ARF's current Toyota/Lexus protocol, with its encoder.
  - **Porsche Cayenne:** synced with ARF (every frame transmittable, 315 MHz).
- **Mirrored retirements, renames and disables** (legacy names still resolve, so old captures and `.fob` files keep working):
  - **Land Rover V0 → Honda V2** (ProtoPirate rename).
  - **BMW CAS4** retired; ARF replaced it with **BMW**.
  - **Porsche Touareg** retired; ProtoPirate removed it, and it was the same frame as Porsche Cayenne.
  - **Suzuki** retired; ProtoPirate folded it into Kia V0.
  - **PSA2** retired; ARF never registers it, and PSA now decodes those captures with the same fields.
  - The **KeeLoq Toyota** was retired; ARF replaced it with the current Toyota.
  - **Audi**, **Mazda Infinity** and **Hyundai** (ARF's Pandora reverse-engineering, shipped disabled) and **Land Rover RKE** (an ARF helper that ARF never registers) are kept as code and docs but not registered, as in ARF.
- **Registry order:** Sheriff CFM sits before the KeeLoq decoder; Renault V1 (ARF) sits right after Renault V0.

### Fixed

- **Manchester decoding.** Several modules carried a hand-written table that is not Flipper's `manchester_decoder.c` and decoded nothing. Ford V0 previously "decoded" the real Ford captures with failing CRCs and changing serials. `common.rs` now holds one exact port.
  - All 7 real Ford V0 captures decode with valid CRCs (7-bit, as the C), one serial per fob, buttons matching the file names and counters rising per press.
- **Bogus decodes removed:**
  - Isuzu and Prius 2006 frames were claimed by Kia V3/V4 without its KeeLoq check.
  - A VAG capture decoded as Fiat V1.
  - A Camry noise burst decoded as the old Toyota.
- **Scher-Khan 51-bit encoder** (documented deviation from Flipper-ARF): ARF masks the key with `0x7FFFFFFF0000`, which drops serial bits 47–50 (its own sample frame `0E8C1619E830C` would go out as `068C…`, a different remote). KAT keeps bits 16–50 and updates the inverted-button nibble together with the button.
- **Mercedes V1 vs BMW:** Mercedes V1 now requires an exact 122-bit frame, so it no longer cuts BMW's 128-bit frames.
- **Panics in debug builds:** Fiat V0 on a 799 µs gap, and Subaru's rotation count.
- **TX lookup** of display names with a variant suffix (e.g. "Porsche Cayenne [First]", "Star Line [Cenmax]").
- **Labels:**
  - Ford V0/V1/V2, Fiat V0, Kia V0–V2/V5/V7 and Toyota are rolling codes, not fixed codes.
  - Ford V0 and Fiat V0 are AM.
  - PSA is TEA/XOR, AM/FM.

## [1.3.0] - 2026-06-23

### Added

- **14 new protocol decoders** (total now 32), ported from the [ProtoPirate](https://protopirate.net/ProtoPirate/ProtoPirate) reference and the [Flipper-ARF](https://github.com/D4C1-Labs/Flipper-ARF) firmware:
  - **ProtoPirate (8):** **Kia V7** (Manchester 250/500, header 0x4C + CRC8), **Ford V1** (Manchester 65/130, descramble + CRC16/CCITT), **Ford V2** (Manchester 200/400, 0x7FA7 sync), **Ford V3** (Manchester 240/480, plaintext, decode-only), **Chrysler V0** (PWM, seed-XOR transform; Dodge/Jeep), **Honda Static** (FM, XOR checksum), **Honda V1** (PWM/PPM, CRC-fold), **Land Rover V0** (differential Manchester, 3-bit check polynomial).
  - **Flipper-ARF (6):** **Toyota** (dual PWM + NRZ variants, KeeLoq, decode-only; Lexus), **Land Rover RKE** (PWM, KeeLoq), **Mazda Siemens** (Siemens XOR/interleave), **BMW CAS4** (Manchester, 0x30/0xC5 markers, decode-only), **Porsche Cayenne** (PWM, VAG rolling-register cipher; adds an encoder to the shared Touareg air protocol), **PSA2 / "PSA OLD"** (Manchester, TEA with bounded brute-force gated behind a structural/checksum check).
- **Real-capture validation** — decoders verified against `IMPORTS/` samples where they exist: **Ford V3** (LDV T80), **Honda Static** (Honda), **Toyota** (Camry NRZ variant), **PSA2** (Groupe PSA, recovered serial 0x99EB25 + rolling counter). The rest are validated by in-module encode→decode round-trip and synthetic-frame unit tests.
- **Metadata, make-suggestion, and docs** — each new protocol is tagged with Encoding / RF (AM/FM) / Encryption in the signal detail panel, mapped to a Make suggestion (Honda/Acura, Chrysler/Dodge/Jeep, Toyota/Lexus, Land Rover, BMW, Porsche, Mazda, Peugeot/Citroën), and documented under `docs/`.

### Fixed

- **KeeLoq decrypt debug-panic** — `keeloq_common::keeloq_decrypt` computed `15 - r` (with `r` up to 527), underflowing and panicking in debug builds / `cargo test`; now uses `wrapping_sub` to match the reference's unsigned wraparound (release behavior, which silently wrapped, is unchanged).

### Notes

- All new decoders are gated (CRC / checksum / fixed markers / frame structure) so they do not false-match existing protocols — every previously-decoding `IMPORTS/*.sub` capture decodes unchanged. Where two decoders share a wire protocol (Porsche Cayenne ↔ Touareg; Mazda Siemens ↔ Mazda V0; Toyota variant-A ↔ Kia V3/V4 KeeLoq), the pre-existing decoder keeps first-match priority.

## [1.1.3] - 2026-02-20

### Added

- **Command field** — Capture metadata (press **i**) and .fob export now include **Command** (e.g. Unlock, Lock, Trunk, Panic). Export filename for unknown protocol uses Year_Make_Model_Region_Command; 8-hex suffix is shown in the filename field and saved in uppercase (e.g. `…_A1B2C3D4.fob`). .fob vehicle info and import support optional `command`.

### Changed

- **Unknown signals** — Shown by default (`research_mode` default is now `true`). Config comment and storage docs clarify that no keystore directory is used or created (keys are embedded).
- **Signal separation** — End-of-signal gap increased from 20 ms to **80 ms** so one button press (multiple bursts with 25–50 ms gaps) produces a single capture instead of 3–4.
- **Short signals** — Demodulator now emits captures with **5+** level-duration pairs (was 10), so short or weak unknown keyfob bursts are no longer dropped (RSSI spike but no capture).

### Fixed

- **Export filename** — Unknown-protocol .fob exports always get the 8-hex suffix (including when filename ends with `Unknown`); suffix is uppercase.

---

## [1.1.2] - 2026-02-20

### Added

- **Vulnerability database (CVE)** — Expanded CVE coverage: unique `id` per vuln row; year range (year_start/year_end) and arrays for makes/models; source URL per CVE. New/updated CVEs: **CVE-2022-38766** (Renault ZOE), **CVE-2022-27254** (Honda Civic), **CVE-2022-37418** (RollBack, Honda/Hyundai/Kia/Nissan — per-model year ranges), **CVE-2022-36945** (RollBack, Mazda, three consecutive signals through 2020), **CVE-2019-20626** (Honda/Acura static-code replay; confirmed vehicles per Unoriginal-Rice-Patty). Vulnerability panel shows NVD source link for each match. README table of CVEs with NVD links.

### Changed

- **Commands** — `:replay`, `:lock`, `:unlock`, `:trunk` (and `:panic`) accept multiple IDs: single (`1`), comma list (`1, 3, 5`), range (`1-5`), executed in order.
- **RSSI bar** — Shows **TX** with red bar and border while transmitting; draw-before-transmit so TX state is visible.

---

## [1.1.1] - 2026-02-13

### Changed

- **UI updates** — Vulnerability panel (green border when vuln found, green “encryption broken” text); signal action menu shows TX Lock/Unlock/Trunk/Panic only for encoder-capable captures (unknown/decoded get Replay only).

---

## [1.1.0] - 2026-02-13

### Added

- **RSSI Bar** — Live received signal strength indicator in the UI.
- **KeeLoq Decodes** — KeeLoq generic fallback and keystore-based decoding (see 1.0.1); listed here for 1.1.0 release.
- **Vulnerability Database** — Built-in CVE database (Year/Make/Model/Region). New **Vuln Found** column (Yes/No). Press **i** on a capture to set Year/Make/Model/Region; matching CVEs appear in the detail panel. Same metadata used for .fob export.

### Updated

- **Keystore** — Keystore improvements and additional keys.

### Fixed

- **VAG decoding** — Fixes and improvements for VAG protocol decoding.

---

## [1.0.2] - 2026-02-13

### Added

- **RTL-SDR support (receive-only)** — KAT can use an RTL-SDR (e.g. RTL433-style dongles) when no HackRF is present. Device selection: HackRF first, then RTL-SDR. With RTL-SDR, capture and decode work as normal; transmit (Lock/Unlock/Trunk/Panic, Replay) is disabled with a clear message. Header shows **RTL-SDR (RX only)**; signal menu shows **(no TX)** on transmit actions when using RTL-SDR. Dependency: `rtl-sdr-rs`. README updated with supported hardware and Linux DVB-T note.

### Fixed

- **:q / :quit terminal state** — `:q` and `:quit` now request quit via the main loop instead of `std::process::exit(0)`, so the terminal is properly restored (raw mode off, alternate screen left, cursor shown), matching behavior of pressing `q`.

### Changed

- **UI** — DISCONNECTED status in the header is now shown in red. Startup no-device warning text updated to "or continue without TX/RX support" (was "or continue in demo mode"). Header displays the active device name (HackRF, RTL-SDR (RX only), or No device).

---

## [1.0.1] - 2026-02-13

### Fixed

- **Ford V0** — Decoder fix for Ford keyfob signals (BinRAW/RAW .sub handling and decode alignment).

### Added

- **KeeLoq generic fallback** — When a capture does not decode as any known protocol, KAT now tries to decode it as KeeLoq using every manufacturer key in the embedded keystore (Kia V3/V4 and Star Line air formats). Successful decodes appear in the capture list as **Keeloq (*keystore name*)** (e.g. Keeloq (Alligator), Keeloq (Pandora_PRO)). Implemented in `keeloq_generic.rs` using the `keeloq_common` helper only.

### Changed

- **Embedded keystore** — Updated with additional manufacturer keys (including Pandora and other entries). KeeLoq generic fallback uses all KeeLoq MF keys (types 0, 1, 2, 10, 20) from the keystore.

---

## [1.0.0] - 2025

Initial release. Multi-protocol decoding (Kia V0–V6, Ford V0, Fiat V0, Subaru, Suzuki, VAG, PSA, Scher-Khan, Star Line), HackRF capture and transmit, .fob and Flipper .sub export, embedded keystore, research mode, TUI.
