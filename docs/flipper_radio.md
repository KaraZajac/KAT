---
layout: default
---

# A Flipper Zero as KAT's radio

**Rust modules:** `kat-core/radio/src/flipper.rs` (the serial port, the worker thread, the controller),
`kat-core/src/radio/flipper_console.rs` (the console session, the receive stream and the file a transmission
is played from, with no serial-port code: [KAT Mobile](https://github.com/KaraZajac/KAT-Mobile) uses
it unchanged over Android's USB host API) and `kat-core/src/protocols/stream_locator.rs`

KAT can use a Flipper Zero plugged in over USB as its radio, for receiving and transmitting. It
works through the Flipper's command line, the USB serial console that qFlipper also uses, so there
is no Flipper app to install.

## Setting it up

- Plug the Flipper in with a data cable. Only one program at a time can use its console: close
  qFlipper and any terminal open on it before you receive or transmit with it in KAT. Starting KAT
  does not open it; KAT connects the first time you press `r` (or `R`) or transmit with the
  Flipper, and keeps the console until it quits. If the Flipper is unplugged, plug it back in: the
  next `r` or transmission opens the console again, with no restart.
- On Linux, your user needs access to the serial port: `sudo usermod -aG dialout $USER`, then log
  in again.
- The Flipper needs an SD card: KAT writes each transmission to it before playing it.
- KAT uses every radio it finds (`[radio] device` in `config.ini`; `auto`, the default, takes all
  of them), so a Flipper works beside a HackRF or an RTL-SDR, each on its own frequency: select it
  with its number key (`1`–`9`) or `:radio flipper`, and make it the transmitter with
  `:txradio flipper` or `tx_radio = flipper` ([several radios](radio.md#several-radios)). Without a
  HackRF, a Flipper is the transmitter. `device = flipper` uses only Flippers.
- KAT finds the Flipper by its USB name ("Flipper Devices Inc."; on Linux
  `/dev/serial/by-id/usb-Flipper_Devices_Inc._*`) or its USB serial (`flip_<name>`, where Windows gives
  other names). The USB id alone (0483:5740, ST's virtual serial port) is not enough: a NanoVNA and a
  tinySA have it too. If KAT does not find yours, give the port:
  `flipper_port = /dev/ttyACM0` (macOS `/dev/cu.usbmodemflip_<name>1`, Windows `COM5`).

The header shows "Flipper Zero" as the device and the receive preset in place of the SDR gains.
The `Tab` settings have its frequency only, and `:lna`, `:vga` and `:amp` answer "Flipper has no
gain settings (its receive preset sets them)".

## What works on which firmware

KAT uses two console commands, `subghz rx_raw` and `subghz tx_from_file`. Every firmware among
KAT's references has both:

| Firmware | Receive | FM receive | Transmit | External CC1101 ([below](#an-external-cc1101-module)) |
| --- | --- | --- | --- | --- |
| Official, Unleashed, Momentum, RogueMaster | OOK, 270 kHz filter | no | OOK and 2-FSK | sends on it; receives on the built-in radio only |
| Flipper-ARF, FoxFW | OOK, 650 kHz filter | no | OOK and 2-FSK | sends on it; receives on the built-in radio only |
| doctor-firmware | the preset you choose (`flipper_preset`) | yes | OOK and 2-FSK | sends and receives on it |

The official firmware and Unleashed are not among KAT's references; their two commands were read
in their console source (`applications/main/subghz/subghz_cli.c`, dev branches, 2026-11-28), and
Momentum's come from the official firmware. A firmware with a region lock refuses to transmit
outside its bands, and KAT shows its message.

`rx_raw` receives with the firmware's own AM preset. Only doctor-firmware's takes a preset
(`subghz rx_raw <Hz> <device> <preset>`), so FM (2-FSK) remotes can only be received there. A
remote is read only with a preset near its own modulation: Ford and Jaguar Land Rover keys need
F4 (2-FSK ±14.3 kHz), Kia keys FM476, PSA keys F3. Choose the preset with the settings bar's
**Preset** tab (Tab, with the Flipper selected) or `:flipper preset F4` while KAT runs: a running
`rx_raw` starts again with it. `flipper_preset = F4` in config.ini sets it at every start; the
tab and the command last for the session. doctor-firmware 006 knows AM270, AM650, AM101, FM238,
FM12K, FM20K, FM20KR, FM14K, FM476 and F4, and the names in `subghz/assets/setting_user` on its SD
card: F3, F2 and Honda1 are in the `setting_user.example` it ships, once copied to
`setting_user`. KAT tries a preset before it takes it (`rx_raw` started and stopped at once when
the Flipper is not receiving): a name the Flipper does not know is refused, saying where F3, F2 and
Honda1 come from, and the preset before stays. A preset from `setting_user` is AM or FM as its
registers say, which KAT reads from the SD card. `flipper_preset = off` is the firmware's own AM.
With another firmware KAT receives with the firmware's own AM and says why the preset is not in
use (sending works the same). KAT Mobile receives with any of these presets over Bluetooth, on
Unleashed too, through KAT Pocket Remote 0.14.

## Receiving

`subghz rx_raw <Hz>` streams the CC1101's demodulated output: `+350 -700 …` (HIGH and LOW
durations in µs; `.` where the Flipper's buffer overran) until Ctrl+C. Unlike an SDR's, this stream
never goes quiet: between transmissions the receiver's AGC turns up the noise, tens to thousands of
pulses a second (a Flipper with Momentum gave roughly 60 a second at 433.92 MHz and 650 at 315 MHz;
the Flipper recordings in `IMPORTS` made without a threshold show 3,000–7,000 a second).
There are no bursts to cut it into, so KAT reads it the way a Flipper's own Sub-GHz "Read" does:

1. **The decoders read the stream as it comes.** Every pulse goes once to the decoders flagged for
   the receive modulation that support the frequency, in registry order; the first to complete a
   frame wins and the decoders are reset, exactly as for a burst
   ([ProtocolRegistry::process_signal_stream](radio.md)).
2. **The frame is cut out of the noise.** The decoders read from their last reset, through the
   noise before the frame, so KAT looks for the shortest stretch of pulses ending at the frame that
   the decoder alone still reads (a binary search), then adds the regular pulses right before it:
   the rest of a preamble the decoder did not need (a pulse as long as the one two later, within
   20 %, which noise rarely is twice in a row).
3. **The app gets it as a burst**, with two more pulses, the frequency, AM (or FM) and its on-air
   time, and decodes, lists and de-duplicates it like an SDR's burst.

What this means in use:

- Only signals a protocol decodes are listed. With no carrier to cut bursts by, there are no
  "unknown" signals from a Flipper.
- A capture's pulses start where its frame (and its preamble) does, so Replay sends the frame and
  not the noise before it. A remote whose first frame cannot be read on its own (Princeton's
  first copy has no sync before it) starts at the first copy that can.
- There is no signal meter (the Flipper gives no level), no `:record` (it gives pulses, not IQ)
  and no hopping. Changing the frequency restarts `rx_raw`.
- With an FM preset, the stream is read in both polarities, as KAT reads FSK from an SDR.

## An external CC1101 module

A CC1101 board on the Flipper's GPIO header, with its own antenna, reaches further than the
built-in radio. KAT uses one when asked to: `flipper_radio = external` in `config.ini`, or, while
KAT runs, the settings bar's **CC1101** tab (Tab, with the Flipper selected) or `:flipper ext`
(`:flipper int` goes back). It falls back to the built-in radio when the Flipper has no module, or
for what its firmware cannot do on one, and says which in the status line; the header shows it
after the receive preset (`ext`, `ext TX` when only sending uses it, `int (no ext)` when it was not
found).

Each console command takes its own radio number (0 the built-in radio, 1 the external one): the
radio chosen in the Flipper's Sub-GHz app does not apply to the console, so setting "External"
there changes nothing in KAT. Before it asks for radio 1, KAT probes the Flipper, without
receiving or sending:

1. `info device`: the firmware's name, version, branch and commit. Its other lines (the
   Flipper's name, its hardware ID) are not kept.
2. `subghz`: the command list, which says which commands take a radio. Every firmware's
   `tx_from_file` does, so every firmware sends on the module; only doctor-firmware's `rx_raw` does,
   so only doctor-firmware receives on it. KAT never runs `tx_from_file` to find out: without a
   file, Momentum and others play a default one (`/ext/subghz/test.sub`).
3. `storage list /ext/apps_data/subghz/plugins`: the module's driver,
   `radio_device_cc1101_ext.fal`, is part of the firmware's SD card files. Without it, a command
   that asks for radio 1 makes the official firmware, Momentum, FoxFW and Flipper-ARF stop on a
   failed check, and the Flipper restarts (Unleashed, RogueMaster and doctor-firmware fall back to
   the built-in radio). KAT asks for radio 1 only when the driver is there.
4. `subghz rx 433920000 1`, stopped at once: every firmware listens on the module when one answers
   and on the built-in radio when none does, and says which (`device: 1` or `device: 0`). The
   firmware switches the module's 5 V supply on itself.

`:flipper` runs the probe on demand and shows what it found: the firmware, the driver, the module,
what each command can do on it, and the radios in use. KAT Mobile has the same choice and probe
in its settings (FLIPPER ZERO).

## Transmitting

KAT builds the transmission exactly as it does for a HackRF (its own encoders, copies per press
and rolling-code advance), writes it as a RAW `.sub` to `/ext/apps_data/kat/tx.sub` (with
`storage write_chunk`, out of the Sub-GHz app's list of saved signals) and plays it once with
`subghz tx_from_file /ext/apps_data/kat/tx.sub 1 0` (the last number is the radio: `1` for an
external module, below). Receiving pauses for it and resumes. It counts
as sent once the Flipper prints the line every firmware starts sending with ("Listening at …" and
"Press CTRL+C to stop"); without it KAT reports what the Flipper said instead. (Up to 1.13.0 any
answer without a known error counted as sent.)

The file's preset sets the modulation:

| Transmission | Preset in the file |
| --- | --- |
| OOK | `FuriHalSubGhzPresetOok650Async` (AM650) |
| 2-FSK at ±2.38 kHz or ±47.6 kHz | `FuriHalSubGhzPreset2FSKDev238Async` / `…Dev476Async` |
| 2-FSK at another preset's deviation (FM12K, FM20K, HONDA1, …) | that preset's register image |
| 2-FSK at any other deviation | FM476's register image with the nearest DEVIATN |

The transmit power is the Flipper's (its preset's PA table); `:txpower` does not apply. When the
Flipper refuses ("Frequency not supported", a region lock, no SD card), the status line shows its
words. The command line of current firmwares (official 1.x, Momentum, RogueMaster) also refuses
`subghz` while an app is open on the Flipper, and when it cannot load that command from the SD card;
KAT says so in words (see Troubleshooting).

## Troubleshooting

| Message | Meaning |
| --- | --- |
| `Flipper Zero: not found` | No Flipper on USB (or a charge-only cable). Set `flipper_port` if it has an unusual name. |
| `… is busy: qFlipper or another program has the Flipper's console` | Close qFlipper, a terminal or `scripts/flipper_replay.py`. |
| `… is not accessible` | Linux: the `dialout` group (above). |
| `no answer from its console` | Not a Flipper's console, or it hangs: unplug it and plug it in again. |
| `Flipper: receiving with the firmware's own AM, not …: its rx_raw takes no preset` | FM over USB needs doctor-firmware. KAT Mobile with KAT Pocket Remote 0.14 receives every preset over Bluetooth on Unleashed too. |
| `the Flipper refused subghz rx_raw … F3: it has no receive preset F3. …` | doctor-firmware knows F3, F2 and Honda1 only from `subghz/assets/setting_user` on its SD card: copy `setting_user.example` there to `setting_user`, or choose a preset it has built in (F4, FM476, …). |
| `the Flipper did not transmit: …` | The Flipper's own reason (region, frequency, SD card, one of the two below), or `it did not start sending` when it gave no sign of sending. |
| `… an app is open on the Flipper; close it …` | Leave the app on the Flipper's screen: its console runs no Sub-GHz command while an app is open. |
| `… its subghz command did not load from the SD card …` | Current firmwares load `subghz` from `/ext/apps_data/cli/plugins` on the SD card, and refuse files built for another firmware version (after flashing the firmware alone, for instance). Install the firmware together with its SD card files: qFlipper, the firmware's web updater or its update package. |
| `Receiver stopped: Flipper: … (r restarts)` | The console closed (unplugged). Plug the Flipper back in and press `r`: KAT opens the console again. |
| `could not connect: …` in `:radios` | The last try to open the console failed (the reason follows); the next `r` or transmission tries again. |
| `Flipper: built-in radio: the external CC1101's driver is not on the SD card` | The firmware's SD card files lack `radio_device_cc1101_ext.fal` in `/ext/apps_data/subghz/plugins`: install the firmware with its SD card files (qFlipper or its updater). KAT does not ask for the module without it (see [An external CC1101 module](#an-external-cc1101-module)). |
| `Flipper: built-in radio: no external CC1101 answered` | The driver is there but no module answered: check that it is seated on the GPIO header (and switched on, if it has a switch). |
| `Flipper: external CC1101 for sending; receiving stays on the built-in radio …` | The firmware's `rx_raw` receives on the built-in radio only; doctor-firmware's receives on the module too. |

## How it is tested

- On a real Flipper Zero (Momentum dev `d3f89dfe`, US region, 2026-11-13): KAT opens it on the first
  `r`, receives at 433.92 MHz and at 315 MHz (retuned while receiving), cuts a car key fob's presses
  out of the stream as whole frames (decoded, CRC valid; repeats inside a press are recognized),
  replays one (the file read back off the SD card decodes as the captured frame) and resumes
  receiving, and on quitting leaves the console free at once. Before that the same Flipper ran an
  Unleashed build whose SD card held console commands for another firmware version: `subghz` did
  not load, receiving failed with the console's words, and a transmission would have counted as
  sent (fixed: see Transmitting).

- A simulated Flipper on a pseudo-terminal pair answers KAT's commands as the firmwares do: a
  Princeton press in noise reaches the app, a transmission is written and played and receiving
  resumes, a region refusal comes back as the error, a receive preset goes to doctor-firmware
  only, and nothing is sent to the console before the Flipper is first used.
- The AM Flipper recordings in `IMPORTS`, streamed pulse by pulse through the receive path, against
  the frames KAT decodes from the files themselves
  (in kat-core `cargo test --release -p kat-radio --all-features imports_through_the_stream -- --ignored
  --nocapture`, which fails on any difference). With 127 recordings it was exactly the 329 frames. With 309 (KAT 1.30.1) it is 6,652
  of the 6,656 frames: the stream misses one Security+ 2.0 frame of a gate recording, an HCS361
  misread of a Beninca remote and an LDV T80's two presses, which it reads as Ford V3; it adds those
  two, four Compustar-1WG3R misreads of an old VW remote and two HCS361 frames out of a Renault
  recording's noise.
- Frames in synthetic noise come out where the transmission starts; Subaru's whole preamble is
  kept.
- The external radio (1.34.0), on the simulated console as Momentum's and doctor-firmware's answer:
  with a module, sending moves to it on both and receiving on doctor-firmware only; without its
  driver no command asks for radio 1 (the simulated Flipper "restarts" if one does, and none did);
  with the driver and no module KAT stays on the built-in radio; the probe keeps neither the
  Flipper's name nor its hardware ID and runs no `tx_from_file`. Not yet tried with a real module.
