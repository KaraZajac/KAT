---
layout: default
---

# PSA 2-Button Protocol

**Rust module:** `kat-core/src/protocols/psa_two_button.rs` (KAT's own decoder, decipher and encoder)
**Reference:** none reads this signal. The name is KAT's.
**Report:** [PSA 2-Button: a cipher recovered from captures](reports/psa-2button-valeo.pdf)

## Overview

A two-button flip key for Citroën and Peugeot, made by Valeo: lock and unlock on the key head, a blade in
front. The case is moulded for both makes (`73841867 LION` and `CHEVRONS 73842087` inside the back half, `738
10594` inside the front half, `Valeo` in both). The board carries a 20-pin NXP chip with a customer's marking
(`22A1509`, `AZS5702`, `TnD3011`, `9221509`, read from a picture), a 13.560 MHz crystal (times 32 is
433.92 MHz) and two switches. 433.9 MHz, on-off keying.

Worked out from two recordings of one Citroën key that a tester sent in, 50 presses of unlock and then 50 of
lock (`IMPORTS/psa/citroen_two_button_valeo_key_unlock_x50.sub` and `..._lock_x50.sub`). Which
Citroën, and of which year, is not known; the NXP logo on the chip puts the key at 2006 or later.

The frame is 76 bits: a byte that never changes, a button nibble, and a 64-bit code that changes with every
press. **The code is the [PSA older code's](psa.md#a-third-kind-of-block-the-older-code) block cipher under a
16-byte table of its own** ([the cipher](#the-cipher-recovered), recovered from these recordings). With the
table, KAT reads the press counter from a captured frame and generates the next valid code; without it, it
reports and replays the raw code. A 2005 Peugeot 206 remote sends
[the same kind of code](#the-same-code-in-a-peugeot-206s-frames) in PSA's 80-bit frame.

Not the frame of [PSA](psa.md): that one is 80 bits behind a preamble, at 250 µs (or 125 µs) per half bit.

## The cipher (recovered)

The 64-bit code is the same block cipher as PSA's [older code](psa.md#a-third-kind-of-block-the-older-code):
four rounds of a byte mix and a rotation whose amount is the Hamming weight (popcount) of the eight bytes,
under a 16-byte key table — here a table of this key family's own, not the older code's.

Deciphered, the eight bytes are a per-remote constant (four bytes), the **press counter** — 16-bit, byte 2
the high byte and byte 3 the low — and two equal check bytes (bytes 6 and 7) that are a fixed function of the
eight-bit sum of the other six bytes and the counter's low byte. The counter steps by one per press and runs
as one sequence across both buttons; the button is the clear nibble in the header.

**How the table was recovered — from the recordings alone, no firmware.** The rotation is what makes the
cipher breakable: for any fixed set of the three rotation amounts the decipher is linear over GF(2), so the
key cancels out of the difference between two presses (`pt₁ ^ pt₂ = M(ct₁ ^ ct₂)`). Testing all 7³ rotation
schedules against the differences of the captured codes shows which byte order and which schedule each press
used (a random byte order fits far fewer pairs — the control). The popcount that drives the rotation then
pins the key: each round's rotation amount constrains that round's four key bytes, and a meet-in-the-middle
over the popcount recovers them one round at a time. The result is checked end to end: deciphered byte 3
equals the press counter in **96 of 96** presses, and re-enciphering an incremented counter reproduces each
next captured code. Two later recordings of the same key (335 + 350 presses) carried the counter across a
much wider range — 0xB314 to 0xB6E2, so byte 2 stepped from B3 to B6 as the low byte wrapped — and every one
of the **543 distinct counters** deciphers to the right value with its check byte: this is what showed byte 2
to be the counter's high byte and pinned the check byte to the byte-sum rule (the earlier 96-press capture
never moved byte 2, so that closed form had read as a function of the low byte alone).

**The table in KAT.** KAT ships the recovered table (`crate::keystore::PSA_2BUTTON_TABLE`, loaded at startup);
a `psa_2button_key` file in the config dir overrides it, the same way `psa_bsi_key` overrides the older-code
table. A captured frame then shows its counter, and “send next code” transmits the next press.

**One caveat.** The table was recovered from **one** remote. Whether a single table serves the whole family of
these keys — as the older-code table does for its generation — is **not established**; a recording of a second
key of the kind would settle it (if it deciphers under the same table, the key is shared). Until then the
table is proven on one key, and KAT carries it as a replaceable constant. See the
[report](reports/psa-2button-valeo.pdf).

The sections below are the record of how the code was read before the cipher was pinned down.

## Timing / modulation

| Parameter | Value | Notes |
|-----------|-------|-------|
| Half bit | 207 µs | 2415 bit/s; a carrier pulse and the pause behind it are 414 µs together. A Flipper's receiver gave 120 to 240 µs of carrier and 200 to 320 µs of pause for one half bit each |
| Line code | Manchester | carrier then pause is a 1 |
| Before the frame | about 78 ms of carrier, 6.9 ms of pause | the Flipper recorded the carrier as pulses of about 195 µs with gaps of 60 to 100 µs: its receiver does not hold a long carrier as one pulse |
| Frame | half a bit of carrier, 76 bits, 2.5 ms of carrier | 31.7 ms of bits; the closing carrier is twelve half bits |
| Press | once | 120 ms; the tester's presses were 0.23 s apart. What a held button sends is not known |

The tester's analyzer showed 207 and 414 µs, a 2523 µs carrier pulse and 433.909 MHz.

## Frame (76 bits)

| Bits | Field |
|------|-------|
| 8 | `CE` in all 100 presses |
| 4 | button: `C` (`1100`) Unlock, `3` (`0011`) Lock |
| 64 | the code |

No part of the frame is a remote's ID in the clear. The code has no check over its bytes as they stand: the
sum and the XOR of its bytes and of its nibbles, and a CRC-8 of every polynomial over it, come out alike in
no more frames than chance gives. (Three bits inside it are a check on the counter: [the code](#the-code).)

## The code

Eight bytes, `c0` to `c7`. No two presses share them. They are not a linear function of anything that counts:
the 96 codes read span all 64 dimensions, and no bit of a code follows from the code before it. But the
bytes are built from few parts, with XOR only: the press counter's low byte, a second byte that changes
with the press (`y` below), bytes that change with the press and cancel each other, and values that stay.

**The press counter is in the code.** 30 pairs of frames differ by just two byte values, each of them in
several of the eight bytes (and their XOR where both meet): for instance

```
1C 20 05 98 F1 A6 50 87
2A 8C 05 34 5D 0A 50 87      XOR:  36 AC .. AC AC AC .. ..
```

In every one of the 30 pairs, one of the two values is the XOR of two numbers that are as far apart as the
two presses: the unlock recording counts from `14` to `45`, the lock recording from `46` to `77` (the tester
pressed unlock 50 times, then lock 50 times). Above, the two presses are the 9th and the 23rd of the unlock
recording, counters `1C` and `2A`, and `1C` XOR `2A` is `36`. So a frame holds the low byte of a press
counter, XORed into one or more of its bytes; in 27 of the 96 frames one byte is the counter itself (as `c0`
above; 3 would be chance). The other value of a pair is the difference of `y`.

**Where the two sit.** The 30 pairs fall into 19 groups of frames built alike (43 frames; a group's frames
are any number of presses apart, and 18 of the pairs have one frame in each recording, so the button does
not decide the group). In every group the counter and `y` stand opposite each other, four bytes apart; the
bytes two further on hold nothing more, or the counter and `y` again, or the XOR of the two; and of the four
bytes in between, one to three in a row (counted in steps of two) hold `y`. Where the counter stands differs
from group to group: the whole code is turned by a number of bytes that changes with the press.

**Left half XOR right half.** `D` = `c0^c4`, `c1^c5`, `c2^c6`, `c3^c7` (`D0` to `D3`). What else changes with
the press drops out of these four bytes: they hold the counter, `y` and values that stay, and nothing more. 89 of the
96 frames fall into 24 arrangements, each seen two to nine times with the same constants. In an arrangement

- one byte of `D` is the counter XOR `y` XOR a constant,
- a neighbour of it is `y` XOR a constant,
- and each of the other two is a constant, or has a constant XOR with the byte opposite it.

So **the counter is the XOR of two bytes of `D` and a constant.** The 23 frames whose `D` ends `63 ED` are
the largest family: there the counter is `c0^c4^c1^c5` XOR `1A` (9 frames), `A5` (5), `8E` (5) or `31` (4);
in the five with `8E`, `c0` or `c4` is the counter itself. The constants of the arrangements are XORs of
one another (`1A`, `31`, `A5`, `8E` differ by `2B` and `BF`; `63 ED` and `48 C6` by `2B 2B`; `86 4F` and
`24 DB` by `A2 94`, as do `86 55` and `24 C1`): a handful of bytes that stay, most likely the key's own.
The seven frames outside the 24 arrangements each stand alone with their constants.

| `D`, with `.` for a byte that changes | Frames of 96 |
|---|---|
| `.. .. 63 ED` | 23 |
| `.. .. 48 C6` | 5 |
| `86 .. .. 4F` | 9 |
| `.. 86 55 ..` | 6 |
| `.. 24 C1 ..` | 5 |
| `.. .. C1 ..` with `D1^D3` = `F4` | 10 |
| `24 .. .. DB`, `0F .. .. F0`, `AD .. .. 64`, `.. AD 7E ..` | 2 each |

**One formula reads the counter.** With `A` the byte of `D` that holds the counter and `y`, `Y` the byte
that holds `y`, and bit 7 the highest:

```
counter = A ^ Y ^ (94 if a) ^ (2B if b) ^ k
      a = A7 ^ Y7
      b = A6 ^ A5 ^ A3 ^ A1 ^ A0 ^ Y6 ^ Y4 ^ Y1
```

`k` is one constant for an arrangement with its constants (18 of them: the four constants of the `63 ED`
family above are one `k`, `31`, with `94` and `2B` switched in by `a` and `b`). The formula gives one `k` per
arrangement in all 89 frames. Fitted without it, as one unknown mask per counter bit on the 16 bits of `A`
and `Y` and one unknown constant per arrangement, the 89 frames leave 57 equations to spare for each of the
seven counter bits and contradict none; with each frame left out in turn and read from the fit of the
others, 89 of 89 counters come out right; with the counters shuffled, no bit fits. Two parities of the two
bytes are fixed per arrangement as well (`A7^A4^A3^Y6^Y4^Y3` and `A6^A5^A2^A0^Y4^Y3^Y2^Y0`).

So the code is linear over single bits, not only over whole bytes: within an arrangement each bit of `D` is
an XOR of counter bits and of bits that change with the press (the 23 frames of the `63 ED` family span 11
dimensions of the 32 bits of `D`, and each counter bit is an affine function of `D` with 11 equations to
spare). `94` and `2B` are two of this key's constants: `2B` is also what separates `63 ED` from `48 C6`, and
`94` what separates `4F` from `DB` and `55` from `C1` in the table above. What is not linear is the
placement: which bytes of `D` are `A` and `Y`.

**How `D` is made up.** `D0` and `D2` are one lane, `D1` and `D3` the other. In a lane one byte is a
constant and the other changes, or both change and their XOR is a constant. Seven bytes of the key give all
those constants: a base for each place (`86` for `D0` and for `D1`, `55` for `D2`, `4F` for `D3`), `9F` for
a lane whose two bytes both change (the XOR of the two, with their two bases taken out), and three switched
values, `A2`, `94` and `2B`, XORed into the constants of some frames. With them every one of the 96 frames
reads lane by lane (in two of them one lane reads two ways); nothing else occurs.

**A switch moves the counter.** Of two frames that differ in a switch, one has the counter in the even
lane's changing byte and the other in the odd lane's: so it is for `2B` in the six pairs of forms that show
it, and for `A2` with `94` in the three that show it. A switch XORs its value into the lanes' constants and
makes `A` and `Y` change places.

**One frame read by itself.** A table from the lane form (which byte of each lane is the constant, and which
values are switched into it) to the places of `A` and `Y` and the constant `k`, made from the 89 frames, and
the formula above read a frame's counter from the frame alone: 88 of the 96 come out right. Three read
wrong or two ways (their lane form occurs with the counter in either lane), and five have a form the table
lacks. Two of the frames read right, counters `45` and `4F`, had no part in the table: their arrangements
stood alone among the 96. This reads one key, whose seven bytes and table were worked out with the counters
known; what the table's `k` are made of is still open.

**Three bits of `y` are a check on the counter.** With `y7` the highest bit of `y` and `n6` to `n0` the
low seven bits of the counter (the eighth never changed in the recordings):

```
y7 ^ y6           = n4 ^ n3
y7 ^ y0           = n4 ^ n2 ^ n1
y7 ^ y5 ^ y4 ^ y3 = n6 ^ n5 ^ n4 ^ n3 ^ n2 ^ n0
```

each up to a constant of the arrangement. The three hold in all 30 pairs they were found from, and then in
every frame of all 24 arrangements (the `y` byte of `D` taken as it stands; the 15 arrangements with three
or more frames hold 71 of the 89). The other five bits of `y` follow no rule KAT found: they are no linear
function of the counter and the button.

**What picks the arrangement, and its `k`,** is not known. All 23 frames with `63 ED` have a counter with an even number
of 1 bits; all 15 with `D2` = `C1` an odd number, and so have the 5 with `48 C6`; but no other linear function
of the counter's bits, no polynomial of them up to degree 3, and no field of up to three bits of a byte of
the code (or of the XOR of two of its bytes) sorts the frames. Nor is it known where the bytes that drop out
of `D` come from: they differ from one group of frames to the next.

**A relative.** The XOR frame of [PSA](psa.md) (mode 0x23) is built the same way: serial and counter bytes
XORed into each other in a fixed chain, and one byte that changes with the press XORed into all of them (the
byte the references call a CRC; in a Delphi remote's 30 frames it is no linear function of the counter
either). Read like that, this older code is the same idea with the layout changing from press to press: an
obfuscation with check bits, not a cipher under a secret key. If that is right, the constants above are the
key's serial, and a remote that knows the layout rule could be continued from one capture. The rule is what
is missing.

**What would tell more.** The recordings cover 100 counts of one byte, without a carry out of it: a
recording of some 300 presses in a row would show whether the code holds a higher byte of the counter (one
of the constants would change at the carry).

## The same code in a Peugeot 206's frames

A write-up of 2011 ("RKE Analysis", burningimage.net, Andy Carvell) published 58 frames of a 2005 Peugeot 206
remote, 27 of unlock and 31 of lock, with the source of the decoder that read them. By that source the signal
is the frame of [PSA](psa.md): Manchester at about 250 µs per half bit behind a preamble. The 88 bits the
decoder prints are the end of the preamble (`FD`), the frame's first two bytes (`1C AA` in all 58; the write-up
takes the three bytes for a serial) and a 64-bit block. The block is neither of PSA's two kinds: KAT's XOR
check and key search open none of the 58 (one passes the XOR check by chance, one gets a chance hit from the
search). `1C AA` is the remote's type, 01CA: by the list a reader sent ([GitHub issue #6](https://github.com/KaraZajac/KAT/issues/6)),
a 206 of 2002–2005 without front fog lights. Since then KAT reads such a frame as the older code, with no XOR
check or key search ([PSA: the older code](psa.md#a-third-kind-of-block-the-older-code)), and the reader's
C3 XTR key shows the same structure in `D`.

**Since 1.25.0 the 206's frames are deciphered.** The firmware of a Peugeot 307's body module showed the
older code to be a block cipher under a 16-byte key table that is the same in every BSI of the generation,
with a byte rotation that depends on the data ([PSA: the older code](psa.md#a-third-kind-of-block-the-older-code)).
That rotation may be what picks a press's arrangement on this page, and the constants would then come from
the table and the remote's own bytes, so the reading above of this code as "an obfuscation with check bits,
not a cipher under a secret key" does not hold for the 206. For this page's Citroën key it was tried: with
the generation's key table none of the 86 codes deciphers, in any of the 40,320 orders of the code's eight
bytes, nor with the block taken at any of the 13 bit offsets the 76-bit frame allows (no constant ID, the
checks at chance). If this key uses the same construction, it is under a key table of its own.

It is the code of this page. `D`, the left half XOR the right half, shows the same families of constants,
with this remote's values in them:

| `D`, with `.` for a byte that changes | Citroën key | Peugeot 206 |
|---|---|---|
| `.. .. a b` | `63 ED` (23 of 96 frames) | `7E 9E` (12 of 58) |
| `.. k1 kc ..` | `86 55` (6) | `B7 4B` (8) |
| `k1 .. .. kb` | `86 4F` (9) | `B7 55` (7) |
| `k2 .. .. kb'` | `24 DB` (2) | `7C AB` (7) |
| `.. k2 kc' ..` | `24 C1` (5) | `7C B5` (5) |

and in both remotes `kb ^ kb'` = `kc ^ kc'` (`94`; `FE`), `a` = `k1 ^ k2 ^ kc'` and `b` = `k1 ^ k2 ^ kb`. So
the constants are each remote's own, five bytes of them in these families, and how they are combined is
common: one construction, in a 76-bit frame on the Citroën key and in PSA's 80-bit frame on the
206.

The 206's frames add two facts and differ in two.

- **The counter in the clear.** 16 of the 58 frames hold a byte `4B` with the press counter opposite it, four
  bytes away: `12` to `1F` in unlock frames, `20` to `2F` in lock frames. (So the write-up's lists are not in
  the order of the presses; 27 presses of unlock and then 31 of lock, counters `05` to `1F` and `20` to `3E`,
  would fit.) In 14 of the 16 the counter is `D0 ^ 4B`: no `y` and no switched constants in it, where the
  Citroën key needs the formula above.
- **The button must be in the code**: the frames of both lists start with the same two bytes, and frames of
  the two lists are built alike (same constants, same places).
- In the Citroën key the byte opposite the counter is `y`, which changes; in the 206's frames it is the
  constant `4B`.
- Frames built alike differ in three byte values, not two: 20 pairs do, none differs in two. Besides the
  counter, two more values change with the press. Where the counter is `D0 ^ 4B`, they stand opposite each
  other and their XOR is the one more byte of `D` that changes. That byte is no linear function of the
  counter (between the frames of counters `19` and `1B` it changes by `DF`, between those of `20` and `22` by
  `A8`), and the three check relations of the Citroën key's `y` do not hold for it.

The 206's `D` reads lane by lane like the Citroën key's, all 58 frames of it, with its own bytes: bases `B7`
(`D0`, `D1`), `4B` (`D2`) and `55` (`D3`), `C6` for a lane of two changing bytes, and the switched values
`CB` and `FE` (a third is not seen).

**More than one frame a press.** The counter is certain in 21 frames (the 16 with `4B` beside it, and five of
one lane form where it is `D2 ^ 4B`, which two pairs of frames built alike confirm). Three counters stand in
two frames each (`1F`, `25`, `2D`), frames that are otherwise unlike: the remote sends a press more than once
and arranges each frame anew. The 27 and 31 frames are then some 14 presses of unlock (`12` to `1F`) and 16
of lock (`20` to `2F`). For the other frames the lane form gives the byte that holds the counter (pairs of
frames built alike confirm it for seven forms), but not that form's constant; if no press was caught more than
twice the constants follow for 28 more frames, which is an assumption.

What picks the arrangement of a press is as open for the 206 as for the Citroën key.

## Decoder

A burst (`kat-core/src/protocols/burst.rs`) is a run of pulses of one or two half bits, counted with the receiver's
skew taken out. It is a frame when it begins behind a pause with the half bit of carrier, holds exactly 76
Manchester bits without a violation, and is ended by a carrier pulse of 2.0 to 3.3 ms (2.5 ms, and 2.7 ms
when the frame's last bit is a 0, whose second half is carrier too). There is no checksum to test, and the
`CE` is not tested: one key cannot tell whether every key sends it.

## Field mapping

`data` = the code, `extra` = the 12 bits before it (`CEC` or `CE3`), `data_count_bit` = 76. `button` = the
nibble. `serial` None, `counter` None, `crc_valid` false, `encoder_capable` true.

## Transmit (replay)

The encoder rebuilds the frame's pulses from the decoded `extra` ‖ `code` — the half bit of carrier, the 76
Manchester bits (carrier-then-pause is a 1) and the 2.5 ms closing carrier — and sends the press three times
as a held button repeats it: the 78 ms wake-up carrier, the 6.9 ms pause and the frame each time, one every
240 ms (the key repeats every 239 to 242 ms in `citroen_two_button_valeo_key_lock_x50.sub`; KAT 1.38.1 and
earlier sent the three frames 7 ms apart behind one wake-up). With the cipher table loaded and the frame
deciphered it sends the **next code** (see above); otherwise it is a **replay** of the captured code with its
own button (the requested button is ignored, since the code is bound to it). It works from a
live decode or a reloaded `.fob` (both keep `extra`); there is no Flipper key-file form, as the 76-bit frame
does not fit the generic `Key`.

What the cryptanalysis above called a press's "arrangement" is the cipher's rotation schedule, and the
changing byte `y` is the counter's check byte — both now accounted for by [the cipher](#the-cipher-recovered).
Still open:

- **Whether the key table is shared across the family or is this one remote's** — the central question, which a
  second key's recording would answer.
- ~~Whether the counter holds more than its low byte.~~ **Resolved:** two later recordings of the same key
  (335 + 350 presses) moved byte 2, which is the counter's **high** byte — the counter is 16-bit, and the
  check byte is a function of the plaintext byte-sum, not of the low byte alone (see [the cipher](#the-cipher-recovered)).
- The car and its year; whether `CE` is the same on every key of the kind; what a held button sends.
- The chip's type. It is probably of NXP's PCF7961 family (20 pins, a 13.56 MHz crystal multiplied by 32 for
  the carrier, as in the [chip's](chip-nxp-22a1509.html) relatives). A dump of its firmware would show the
  key-provisioning scheme directly (KAT can disassemble and run such firmware — [MRK II](mrk2.md)), but none
  exists for this key.

## Validation

- `citroen_two_button_valeo_key_unlock_x50.sub`: 41 of 50 presses read; `..._lock_x50.sub`: 49 of 50. Every
  frame has the head `CE`, the button of its recording and a code of its own. The presses not read lost bits
  to the receiver in the recording (most of them among the first of the unlock recording, where the pauses
  inside the frame came out up to 1.4 ms long).
- No other file in IMPORTS changes, and no other decoder reads these two.
- Two longer recordings of the same key (335 presses locking, 350 unlocking) were deciphered with the shipped
  table: 543 distinct counters over 0xB314–0xB6E2, every one with its check byte, no conflict. These are what
  confirmed the 16-bit counter and the byte-sum check rule; they are the same key as the `x50` captures (same
  constant bytes), at a later, higher counter.
- Unit tests: a press; a frame that ends with a 0 bit; carrier pulses 70 µs short and pauses 70 µs long; the
  16-bit counter carrying from 0x00FF into byte 2; the gate (the closing carrier's length, a bit more or less,
  a pulse of another length, no closing carrier, another speed); the recordings.
