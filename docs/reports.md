---
layout: default
---

# Research reports

KAT's decoders come from reading real signals and, where it helps, the firmware of the module that
receives them. When KAT turns out to be the first to document how a system works — or finds that it
is weak — the finding is written up as a report. Each one describes the radio, the frame, the cipher
and what the weakness means, and names the decoder and encoder in KAT that implement it.

Real per‑vehicle keys, VINs and manufacturer key material are kept **out** of these reports and out
of KAT, the same way the protocol pages keep real key IDs out. KAT ships no car keys: the decoders
that need one read it from a file the owner supplies.

| Report | Vehicles | What it finds | Protocol |
|---|---|---|---|
| [Ford V1 (JLR): a 32‑bit key](reports/jlr.pdf) | Jaguar / Land Rover keyless fobs, ~2015–2018 | The remote rolling code is enciphered under a 16‑byte key that carries only **32 bits** of entropy (it has the form X‖~X‖~X‖X). Two captured button presses recover the car's key in about a minute, after which any future code can be generated. | [Ford V1 (JLR)](ford_v1_jlr.md) |
| [PSA legacy two‑button remotes: a global key](reports/psa-older-code.pdf) | Peugeot / Citroën, ~2001–2012 | The remote's frame is enciphered with a block cipher whose 16‑byte key is **global to the whole platform** — no per‑vehicle secret. A single captured press is enough to read the remote's identity and counter and generate its next valid code. | [PSA](psa.md) |
| [Subaru V1: a plaintext rolling code](reports/subaru-v1.pdf) | Subaru US 2012–2019 remote‑head key | The 56‑bit frame carries the identity, a **plaintext** 20‑bit counter and a byte‑XOR check, with no cryptography. A captured press is replayable with the counter advanced. | [Subaru V1](subaru_v1.md) |
| [PSA 2‑Button: a cipher recovered from captures](reports/psa-2button-valeo.pdf) | Two‑button Valeo flip key, Citroën / Peugeot, 433.92 MHz | The 64‑bit rolling code is PSA's older‑code block cipher under its own 16‑byte table, recovered **from captured presses alone** (no firmware) by a differential attack on the cipher's popcount rotation. Deciphered, a press reveals its counter; the next code can be generated. Recovered from **one** key — whether the table is shared across the family is not yet established. | [PSA 2‑Button](psa_two_button.md) |
| [Land Rover Defender (2023): an unauthenticated rolling code](reports/jlr-defender.pdf) | 2023 Land Rover Defender (L663) keyless fob, 433.92 MHz | The RKE button message carries the button, a **plaintext** counter and the fob's full identity, with **no cryptographic authentication** — the button and counter are only XORed with the fob's identity, which travels in the clear in the same frame, under an unkeyed CRC‑16. **One** captured press is enough to read the identity and counter and generate every future code — a clone — with no key, no firmware and no VIN. Weaker than the enciphered 2015–2018 JLR fob; there is no cipher here. Drawn from one fob; not tested on a vehicle. **Updated 16 Dec 2026:** on a working assumption from co‑author Tomasz Drewczynski, that fob was an *open* key (unlocked or aftermarket); a genuine *locked* key of the same family (a 2021 Range Rover Velar) sends the frame encrypted — see the report's addendum. | [JLR V2](jlr_v2.md) |
| [Hardened HiTag2 RKE (FCA): a per‑session key](reports/fca-hardened-hitag2.pdf) | Stellantis/FCA — Chrysler 300, Dodge Durango, Ram 1500 (and the Maserati keys), 433.92 MHz | The HiTag2 rolling code is **hardened** with a random 18‑bit mask the vehicle re‑randomises, which defeats the standard HiTag2 key‑recovery attack (it finds no key at all). But HiTag2's **equivalent‑key** property means two presses of one button that share the mask — captured in one burst — recover a **per‑session equivalent key** that forges every further code of that session, with no real key, firmware or VIN. The mask rotation is watched directly in the capture data. Builds on Garcia et al. (2016) and Benadjila et al. (2017); confirmed on three US fobs, with co‑author Tomasz Drewczynski. | [Fiat V2](fiat_v2.md) |

Each report is a PDF, linked above. The same finding, with the frame layout and KAT's handling, is on
the protocol's own page. The proof of concept is the open‑source KAT decoder and encoder for each
protocol — there is nothing to download separately.

## How KAT handles what it finds

A finding like these is a double‑edged thing: documenting it helps owners, locksmiths and researchers
understand a real exposure, and it also describes an attack. KAT's line is the same one it draws for
every protocol it reads:

- The **method** is published — the radio, the frame, the cipher, the weakness.
- The **secrets are not** — real keys, VINs and manufacturer key tables stay out of the report and out
  of the tool. KAT ships none; a decoder that needs a key reads it from a file the owner provides, from
  their own vehicle's module.

This is a research reference, not a procedure for defeating a vehicle's security.
