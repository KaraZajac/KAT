---
layout: default
---

# About KAT

The people who make KAT, KAT-GUI and KAT Mobile, and the people who make them better.

## The team

### Kara Zajac — KAT

KAT, the Keyfob Analysis Toolkit, is written and maintained by Kara Zajac: the terminal program, its decoders
and encoders, the library of recordings its tests read, and this site.
[karazajac.io](https://karazajac.io) · [GitHub](https://github.com/KaraZajac)

### AcidCooKie — KAT Mobile

[KAT Mobile](https://github.com/KaraZajac/KAT-Mobile), the official Android edition of KAT, is the work of
[AcidCooKie](https://github.com/viruskrew). It runs KAT's own receive core on a phone: a HackRF, an RTL-SDR or a
Flipper Zero over USB, or a Flipper over Bluetooth, receiving, recording and identifying signals without a
computer, and transmitting through a HackRF or a Flipper Zero.

### Tomasz Drewczynski — our specialist

Tomasz Drewczynski is KAT's research partner and car-key specialist. Module reads, recordings and remotes from
Tomasz are behind much of KAT's key and immobiliser work — the Jaguar Land Rover body-module firmware on the
[Firmware](firmware.html) page among them.

## Thanks

### Contributors

- [@0magicinside](https://github.com/0magicinside) — hardening across KAT: a safer HackRF driver lifecycle, a
  more reliable RTL-SDR receive path, and recovery from unplugged radios, stuck drivers and bad files (pull
  requests #7 to #10); and RTL-SDR support in KAT Mobile.
- [ash](https://github.com/whatthefxck) — an early decoder of the 2023 Land Rover Defender key frame in a
  doctor-firmware fork, which KAT's own [JLR V2](jlr_v2.html) decoder takes its name from; and a library of
  key-programmer tool firmware (Autel and Keydiy reference images) now hosted on the [Firmware](firmware.html) page.

### Testers

To everyone who has recorded their own car keys and remotes and sent the files in: thank you. Every recording in
the [library](captures.html) is read by KAT's tests, so a change that would stop KAT reading a real remote is
caught before a release, and a few of KAT's decoders were worked out from recordings alone, where no reference
read the signal. [Recording](recording.html) explains how to make one.

### The projects KAT builds on

KAT's decoders follow the Flipper Zero firmware community and rtl_433 — ProtoPirate, Flipper-ARF,
doctor-firmware, Momentum, RogueMaster, FoxFW and rtl_433 — and each port is checked against the original code.
[About this site](about.html#the-references) lists what came from each.
