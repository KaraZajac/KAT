---
layout: default
---

# PSA (Peugeot/Citroën) Protocol

> **Research report:** [PSA legacy two‑button remotes: a global key](reports/psa-older-code.pdf) — the older two‑button "code" finding, written up as a PDF, with the rest of KAT's [research reports](reports.md).

**Rust module:** `kat-core/src/protocols/psa.rs`
**References:** `REFERENCES/ProtoPirate/protocols/psa.c` + `psa_crypto.c` + `psa_crypto_bf.c` (primary),
`REFERENCES/Flipper-ARF/lib/subghz/protocols/psa.c` ("PSA GROUP"), `REFERENCES/doctor-firmware/lib/subghz/protocols/psa.c`
(two versions, both ported: the first one, e7e788a, and the decoder as rewritten in 98d1fc1, November 2026)

## Overview

(A two-button Valeo key with a 76-bit frame and no preamble is another protocol: [PSA 2-Button](psa_two_button.md).)

Groupe PSA keyfobs send an 80-bit Manchester frame (the references call it "128 bit": a 64-bit
key1 plus a 64-bit `Key_2` of which 16 bits are used). Two crypto families share the frame:

- **mode 0x23 (XOR):** a byte-shuffle/XOR stage with a 4-bit nibble checksum. Decrypts instantly.
- **mode 0x36 (TEA):** a TEA variant whose key is derived from the fob's serial (BF1: key counter
  `0x23000000 | serial`, two TEA encryptions of constants; BF2: `0xF3000000 | serial` XORed into a
  fixed schedule). The serial is unknown until a 2 × 2^24 brute force finds it.

The two-button remotes of about 2002 to the CAN cars send an older code in the same frame, with the
remote's type in the header and a block enciphered under a 16-byte key table that is the same in
every body module (BSI) of that generation. KAT ships that table, so it deciphers the block (ID,
counter, button) and sends the next press, as well as showing the frame whole with the remote its
type names ([the older code](#a-third-kind-of-block-the-older-code)).

ProtoPirate decodes 0x23 frames and marks the rest "Type 0x36 — brute force deferred" for a manual
"Brute force" action; Flipper-ARF (`decrypt_file`) and doctor-firmware (in-app helper) do the same.
KAT does the same: a TEA frame is reported undecrypted (no serial, not encoder-capable), and the signal
menu's **Recover key (PSA brute force)** action runs the brute force on a background thread (progress in
the status line, **Cancel key recovery** to stop it; ≤ ~0.5 s on a 16-core PC). On a hit the capture gets
its serial, button and counter and the TX actions appear.

**`autobf`** (`config.ini`, on by default) runs that search without being asked, as qDoctor does with
its `doctor_subghz` library: every undecrypted PSA capture, received live, from an IQ recording, a
`.sub` file or a restored session, gets it in the background, one search at a time (the **Recover key**
action goes first). A hit fills in the fields as above; a full miss marks the capture "no key (PSA
BF1/BF2 searched)". The detail panel's **Recovery** row and the vulnerability panel say which: a
recovered key makes the capture encoder-capable, so it counts as vulnerable and can be exported and
sent. `kat --decode` runs the same search in line and ends the frame's line with `key=BF1`, `key=BF2`
or `key=none`. Ten doctor-firmware key files a tester sorted as crackable with qDoctor's library all
give the serial qDoctor found, in 0.02–0.5 s each.

`IMPORTS/GROUPE PSA` holds four genuine remotes: an XOR fob (serial 0x99EB25, counters 0x39B/0x39C)
and a TEA fob (serial 0x014590 recovered by the BF1 brute force, counters 0x9158E53/0x9158E55) in
`psa_523_536.sub` / `psa_536_523.sub`; a Peugeot 307 key (TEA, serial 0x02F0AB) in `Peugeot 307
close.sub` / `open.sub`; and a three-button Delphi remote (XOR, serial 0x725335), ten presses of each
button in `delphi_remote_lock_x10.sub`, `_unlock_x10.sub` and `_button3_x10.sub`
([The Delphi remote](#the-delphi-remote)).

## Timing

| Parameter        | Value            | Notes                                           |
|------------------|------------------|-------------------------------------------------|
| Short            | 250 µs           | 151..349 µs (State2 also takes 350 µs)           |
| Long             | 500 µs           | 351..599 µs                                      |
| Preamble         | > 0x46 short LOWs | then a 401..599 µs LOW (the sync); KAT also takes 351..400 µs, for a frame that decrypts |
| End marker       | 1000 µs HIGH     | 801..1199 µs, and (KAT) 1051..1449 µs: a Flipper's 1000 µs end after a final 0 bit; only at exactly 80 bits. doctor-firmware's first file needs none (frame complete at the 80th bit); its current one takes any HIGH of 3.2 half-bits or more |
| 125 µs path (doctor's first file) | 125 / 250 µs | ≥ 0x45 short pulses, then a 250 µs one; complete at the 80th bit (or on a 500 ± 99 µs end) |
| Adaptive path (doctor's current file) | the half-bit the preamble has | first HIGH 250 ± 99 µs or 125 ± 49 µs; more than 15 preamble LOWs in that window, the first 32 averaged into te; data at te ± 40 % and 2·te ± 40 % of te; end HIGH ≥ 3.2·te |
| AM path (ARF)    | 60..200 µs half-bit | adaptive te, ≥ 8 preamble cells               |
| Encoder          | 250 / 500 µs, end HIGH 900 µs | 80 preamble pairs, 10 repeats (references: end HIGH 1000 µs) |

## Frame Layout

Byte buffer (`psa_setup_byte_buffer`): `b0..b7` = key1 MSB first, `b8..b9` = key2. `b0..b1` are not
encrypted; the low nibble of `b1` is the **0xA sync** every genuine frame carries.

- **mode 0x23:** checksum = (sum of the nibbles of `b2..b7`) × 16 must equal `b8`'s high nibble; the
  XOR stage then gives serial = `b2..b4`, counter = `b5..b6` (16 bit), CRC byte = `b7`, button =
  `b8 & 0xF`. The fast path runs only when `b8`'s low nibble is in {0,1,2,4,5,6}
  (`psa_direct_xor_allowed_by_key2`); any other frame is a TEA frame.
- **mode 0x36:** `b2..b9` = TEA(v0, v1). Under the first key range (BF1): v0 = serial << 8 |
  button << 4 | counter >> 24, v1 = counter << 8 | byte-sum CRC (28-bit counter). Under the second
  (BF2) the plaintext is laid out differently: v0 = serial << 8 | counter >> 8, v1 = (counter & 0xFF)
  << 24 | button << 16 | CRC-16 (poly 0x8005) — a 16-bit counter and a whole button byte.
- **the older code:** `b0` and `b1`'s high nibble are the remote's type, so `b1` is `0xAA`; `b2..b9`
  are an 8-byte block enciphered with the BSI's key table, holding the ID, a 16-bit counter and the
  button flags ([the older code](#a-third-kind-of-block-the-older-code)).

`DecodedSignal`: `data` = key1, `extra` = key2 (the 64-bit `Key_2`, 16 bits used),
`data_count_bit` = 128, `serial`/`button`/`counter` (low 16 bits of the 28-bit TEA counter) when
decrypted. The detail panel's **Key/Data** row shows the whole frame, key1 and the 16 bits of key2,
as 80 bits; up to 1.22.3 it showed key1 alone, "128 bits".

## Buttons

The two frame types number their buttons differently, so KAT names a button, and picks the code
it sends, by the type of the frame.

| Code | mode 0x23 (XOR) | mode 0x36 (TEA) |
|---|---|---|
| 0 | not known (the code of the XOR fob in `psa_523_536.sub`, pressed twice) | Lock |
| 1 | Lock | Unlock |
| 2 | Unlock | Trunk |
| 3 | the third button ("Button 3") | – |

What each column rests on:

- **mode 0x36:** Flipper-ARF's names. A Peugeot 307 key sends 0 to close and 1 to open (five and six
  presses in `peugeot_307_close.sub` / `open.sub`); no recording has a 2.
- **mode 0x23:** the Delphi remote's 30 presses, ten of each button, in files its owner named
  after the button. The owner also reported what the old numbering did on the car: KAT's Unlock,
  which sent 1, locked it. What the third button does on that car is not known, so KAT calls
  it "Button 3"; KAT's **Trunk** command sends it.

Both columns rest on one remote each. A mode 0x23 remote that numbers from 0, or a TEA remote that
numbers from 1, would be named wrongly: a recording of one, with the buttons named, would show it.

A TEA remote of the second key range (BF2, like the 2016 Peugeot 208's) sends a whole button byte,
and KAT names it so once the key search has found the remote's serial and range:

| Button byte | BF2 remote |
|---|---|
| `0x00` | Lock |
| `0x08` | Unlock |
| `0x10` | Trunk |
| `+0x20`, `+0x60` | the same button, held |

Bits 3–4 are the button, and bits 5–6 count how long it is held. Within one press (one counter) the
208's frames go `0x08` → `0x28` → `0x68`, and likewise from `0x10` and `0x00`. Which button is which
follows doctor-firmware's commit b30540ab2 (`0x08` "Unlock3", `0x10` "Trunk3") and TEA's order
(0, 1, 2 = Lock, Unlock, Trunk). The 208's recordings do not say which button was pressed. Up to
1.42.2 KAT named this byte with BF1's numbers, so a Citroën key's Unlock showed as "Other (0x08)".
KAT's Lock, Unlock and Trunk also sent BF1's 0, 1 and 2, codes a BF2 remote never sends. KAT now
sends `0x00`, `0x08` and `0x10` (a press's first frame, not held), and "Send next code" from a held
frame (`0x28`, `0x68`, …) sends that button as a new press does, without the held bits.

The older code's button byte is a set of flags, not a number: `0x20` is Lock and `0x10` Unlock (by
50 lock and 50 unlock presses of the C3 XTR key from [issue #6](https://github.com/KaraZajac/KAT/issues/6)),
`0x40` is another flag, and the low nibble changes from press to press. KAT names such a frame Lock or
Unlock by those two bits (Other for anything else); its Lock and Unlock set one and clear the other,
and the rest of the byte is kept ([the older code](#a-third-kind-of-block-the-older-code)).

### The CRC byte and the button

The XOR stage's sixth byte, which the references call the CRC, is `b7 ^ b8 ^ b9`. In the 32
genuine mode 0x23 frames (30 of the Delphi remote, 2 of the other fob) its last bit is the parity
of the button code's two low bits: set for Lock (1) and Unlock (2), clear for the third button (3)
and for code 0. Its other seven bits follow no rule KAT knows: in the Delphi remote's frames they
change from press to press and are no linear function of the counter and the button (and `b9` is
0xF7 in every frame); in the other fob's two frames the byte is 0x40 and `b9` changes.

## RF

- **Encoding:** Manchester (Flipper `manchester_advance`, `level ? ShortLow : ShortHigh`)
- **RF modulation:** AM and FM (all three references)
- **Encryption:** XOR + nibble checksum (0x23) / TEA with serial-derived keys (0x36)
- **Frequencies:** 315 MHz, 433.92 MHz
- **Receive settings on a Flipper:** a key specialist's Citroën key files show the setting matters. Saved with
  doctor-firmware's custom preset F4 (2-FSK, ±14.3 kHz deviation, 271 kHz filter), a press decrypts as BF2
  (`psa/more/citroen_key_unlock_preset_f4.sub`); saved with F3 (±31.7 kHz, 102 kHz filter, DC filter off), it
  decrypts under no mode (`citroen_key_preset_f3.sub`), and he reports F3 never reads that car's key. Only key
  files were sent, so whether F3 got bits wrong is not shown.

## Decoder

KAT runs five state machines side by side on every pulse, four of them exactly as in their C file:

1. **ProtoPirate machine** — State0 picks the path from the first HIGH (151..349 µs → State1,
   85..150 µs → State3). State1 counts 250 µs LOWs; a 500 µs LOW after more than 0x46 of them
   enters State2, which Manchester-decodes 64 key1 + 16 key2 bits and reports the frame on a
   1000 µs end HIGH if the 0xA sync is present. Its States 3/4 (125/250 µs) feed only LOW pulses to
   the Manchester decoder, which then only emits 0 bits, so that path never reports a frame; it is
   ported because it holds the machine like the C does. **Every frame this machine reports is
   reported by KAT.**
2. **doctor-firmware's first machine** (e7e788a; since 1.8.5) — the same States 0..2 with a `>=` 0x46 preamble
   threshold, and the frame complete as its 80th bit arrives (`psa_try_complete_at_key2`), whatever
   follows: no end pulse, or one of any length. Its States 3/4 are a working 125/250 µs path (State0
   takes a 76..150 µs first HIGH; at least 0x45 short pulses, then a 250 µs one; Manchester on both
   levels; complete at the 80th bit). A 250 µs frame of this machine waits for ProtoPirate's end
   pulse: a HIGH longer than two half-bits, or a LOW over 1200 µs. A HIGH of a half-bit or two (the
   80th bit's last half, or the frame going on) waits for the LOW behind it, and when that is a
   half-bit or two as well, Manchester goes on: the bits were not 80, and the frame is dropped
   (since 2.2.0, see Deviations). If the ProtoPirate machine takes the frame, it is reported as
   before; otherwise only the 80th-bit rule read it, and it **must decrypt** like an AM-path frame. So do the 125 µs path's frames. A recording that ends before
   that pulse ends the wait: the frame is then the 80th-bit rule's alone (doctor-firmware has reported
   it on that bit).
3. **Flipper-ARF machine** — the same States 0..2, plus ARF's adaptive AM States 3/4 (ported from
   ARF's `psa.js`): te measured from ≥ 8 preamble cells, Manchester at the measured te, and on a
   terminator an 80- or 88-bit window realigned to the offset with the 0xA nibble, ≥ 4 distinct key1
   bytes and the most leading 1s. **Only these AM-path frames are taken from this machine**, and
   only when they decrypt.
4. **doctor-firmware's current machine** (98d1fc1, a rewritten decoder) — one machine for both
   clocks. The first HIGH picks the nominal half-bit (250 ± 99 µs or 125 ± 49 µs); the preamble's LOWs
   within that window are counted and the first 32 averaged into te; a LOW of two half-bits ends the
   preamble, and after more than 15 preamble LOWs (ProtoPirate: 71) the data follows, Manchester on
   both levels at te ± 40 %. Two pulses outside both windows are let through, the third starts over.
   A HIGH of 3.2 te or more, with no upper limit, ends the frame, which counts when it has exactly 80
   bits and the 0xA sync. It completes on the end HIGH as ProtoPirate's machine does: a frame both
   read is ProtoPirate's; one only this machine reads (a preamble of 16 to 70 LOWs, a clock away
   from 250 µs, a long end HIGH) **must decrypt**. Against ProtoPirate's machine its windows are
   tighter where the fob's clock is fast (at 220 µs a 310 µs pulse is neither a half-bit nor a full
   bit), and it wants the end HIGH the first doctor-firmware machine does without, so it replaces
   neither.

5. **KAT's wide-sync machine** — ProtoPirate's machine once more, with one window wider: the sync
   LOW behind the preamble may be 351..599 µs instead of 401..599 µs, which is what State2 takes
   for a long pulse anyway. A remote whose half bit is 218 µs has its sync at 436 µs, and a
   recording puts it anywhere from 392 to 459 µs ([The Delphi remote](#the-delphi-remote)). It
   completes on the end HIGH as ProtoPirate's machine does: a frame both read is ProtoPirate's;
   one only this machine reads **must decrypt**.

"Must decrypt": an XOR frame is reported when the fast path decrypts it; a TEA frame, with `autobf`,
as `PSA [unchecked]`, kept out of the list until the key search finds its key (dropped if none
fits); without `autobf` it is dropped. After a reported frame all five machines start again, as
the registry restarts every decoder, so a frame is reported once.

Separate machines matter: once ARF's AM State4 overruns to 121 bits with a non-80/88 window its C
never leaves State4 (`new_state = State0` is not stored), which in one shared machine would also
stop the 250/500 µs path. On a stream of interleaved AM and 250/500 µs frames a single ARF-shaped
machine reports 15 of the 1943 frames ProtoPirate decodes; KAT reports all 1943.

Every reported frame goes through ProtoPirate's routing: the XOR fast path when key2 allows it,
otherwise the brute force. KAT's routing lets one more button code into the fast path, 3 (see
Deviations).

## Brute Force (key recovery)

`psa_brute_force_run`: BF1 tries key counters 0x23000000..0x23FFFFFF (working key = two TEA
encryptions under the BF1 schedule; accept when the decrypted serial echoes the counter and the
byte-sum CRC matches), then BF2 0xF3000000..0xF3FFFFFF (schedule XOR counter; serial echo + CRC-16 of
the plaintext's first six bytes, in order).
KAT splits each range into 32768-candidate units over all cores and returns the lowest hit, i.e. the
same result as the C's sequential loop; `brute_force()` takes a cancel flag and a progress counter.

Cost on a 16-core machine: full miss ≈ 0.46 s release (up to ~1.3 s while other builds load the
machine; 3.7 s in a debug build); BF1 hits ≤ 0.33 s (the cost grows with the serial: the genuine TEA
fob, serial 0x014590, is found after 83 344 candidates); the C references take 4.6 s
single-threaded for a full miss. The search runs off the UI thread, on demand ("Recover key") or with
`autobf`; a frame it cannot decrypt stays undecrypted (no serial, not encoder-capable), as in the
references.

Once the serial is known, decryption is O(1) (`tea_decrypt_with_serial`), so `encode()` needs only
`data`, `extra` and `serial`.

## Encoder

ProtoPirate `psa_encoder_build_upload` (identical in ARF and doctor-firmware): the plaintext fields
are re-derived from the captured key1/key2 (+ the brute-forced serial for TEA frames), then sent with
counter + 1 (PP emulate plugin `current_counter++`, ARF/doctor `+ mult`) and the requested button:
KAT Lock/Unlock/Trunk → 1/2/3 in mode 0x23, 0/1/2 in mode 0x36 (BF1), `0x00`/`0x08`/`0x10` in mode
0x36 for a BF2 remote, and Lock/Unlock → the flag `0x20`
/ `0x10` in the older code ([Buttons](#buttons)); Panic and others (and Trunk in the older code) keep
the captured button. In mode 0x23 a frame for another button than the captured one also
gets the CRC byte's last bit as a remote sends it with that button; the rest of that byte is the
captured frame's, as in the references.

- **mode 0x23:** XOR-encrypt `b2..b7`, keeping the captured `b9` (if key2 ≠ 0) and searching `b8`'s
  high nibble (and `b9` when there is no key2) for a checksum fixed point; fallback `b9` = 0x23.
- **mode 0x36:** TEA-encrypt in the captured frame's key range: under the BF1 key of
  `0x23000000 | serial` for a BF1 remote, and with BF2's key (`0xF3000000 | serial`) and plaintext
  layout for a BF2 remote, as doctor-firmware does since its commit b30540ab2 (2026-12-03).
  ProtoPirate and Flipper-ARF use the BF1 key for both, so their next frame for a BF2 remote is not
  one the car knows. For the one BF2 remote KAT has recordings of, KAT's next code is, bit for bit,
  the frame the remote sends next.
- **the older code (KAT's own; needs the key table):** decipher the captured block, write the new
  counter into bytes 2–3 and the button flags into byte 6, set byte 7's low nibble so the check holds,
  and encipher again. The remote's constant (byte 1) and the bytes that change from press to press are
  the captured frame's: the BSI does not check them.
- `b0..b1` (the sync) are kept from the captured key1.
- Upload (325 entries): 80 × (HIGH 250, LOW 250), LOW 250 + HIGH 500 + LOW 250, 64 + 16 bits
  MSB first (1 = HIGH/LOW, 0 = LOW/HIGH, 250 µs halves), HIGH 900 + LOW 1000 (the references: HIGH
  1000, see Deviations); **10 copies** (PP/ARF; doctor sends 3). On transmit it is re-timed to the
  remote's clock, measured off the frame's preamble ([The bit clock](transmit.md#the-bit-clock)).
- **A fast remote** — a half bit of 76–174 µs, the ~125 µs family, such as the 2016 Peugeot 208 at
  110 µs (FSK) — is sent at its own half bit `te`, framed as that remote sends each code: the frame
  after 54 preamble pairs and again after 14, back to back. Each frame: (HIGH te, LOW te) × the
  pairs, LOW te + HIGH 2·te + LOW te, the 80 bits, HIGH 4·te + LOW 4·te (the 208's IQ recording:
  all 48 long frames 54 pairs, 46 of 47 repeats 14). doctor-firmware sends 80 and 14 since
  b30540ab2; ProtoPirate and Flipper-ARF send every remote at 250 µs. `kat --emit-next` writes this
  transmission for such a remote's recording.
- **Send next code keeps the captured button.** PSA's own button codes (mode 0x36: 0 Lock,
  1 Unlock, 2 Trunk) overlap KAT's generic commands (Lock 0x01, Unlock 0x02), so KAT's next code of
  a captured button does not go through the command mapping: until 1.42.2 a captured Unlock went out
  as Lock, and a third button as Unlock.

Re-encoding the TEA fob's first frame with counter 0x9158E55 reproduces its later genuine frame bit
for bit, and the XOR fob's 0x39C frame is reproduced from its 0x39B frame with `b9` = 0x23.

The references' 1000 µs end HIGH merges with a trailing 0 bit's 250 µs HIGH half into 1250 µs, outside
their decoders' 801..1199 µs window: no reference decodes such an upload of its own encoder, or a
Flipper sending a saved file of such a frame. Genuine fobs end at ~900 µs (both IMPORTS fobs: medians
893–909 µs after a final 1 bit, ~1140 µs merged with a final 0 bit). KAT fixes both sides (see
Deviations).

## Deviations from the References (with evidence)

- **ARF's 250/500 µs acceptance and routing not used.** ARF also accepts frames without the 0xA sync
  when the XOR checksum passes and runs the XOR path without ProtoPirate's key2 filter. It
  misdecodes the genuine TEA frame `F47A2EA11A4C7CAF/2927` as serial E3ED81, button 9 (ProtoPirate's
  brute force finds the fob's serial 0x014590), and accepts 7 frames of
  `vag/test_55_unlock_and_55_lock_suran.sub` / `vag/vw_pasat_b7.sub` (no 0xA sync).
- **The publish gate of doctor-firmware's first file not used.** It reports an undecrypted frame only
  when key2 fails the XOR filter, which drops the genuine TEA frame `F47A25DEC980F0DE/1621` (and would
  hide 2 of the 10 key files a tester's doctor-firmware build saved). Its current file has dropped the
  gate and routes frames as ProtoPirate does.
- **Frames only doctor-firmware's 80th-bit rule reads must decrypt (KAT gate).** The rule alone
  also reads the first 80 bits of longer Manchester frames at similar timing whose bits 12–15
  happen to be 0xA: on `vag/2017_vw_polo_5_lock_x5.sub` it reports `FCFA7B0B8272C8FF/9020`, which
  decrypts neither by XOR nor by BF1/BF2 (the publish gate of doctor-firmware's first file hides that
  one; KAT does not use the gate, above). A frame ProtoPirate's end-pulse rule also takes is reported as
  before; the others are checked like AM-path frames. The IMPORTS decodes are unchanged without
  `autobf`; with it, two all-ones frames 1.8.4 listed with no key (`peugeot_307_open.sub`
  `FF5A7C3F9F960FFF/FFFF`, `2017_vw_polo_5_unlock2.sub` `737AD61FFFFFFFFF/FFFF`, an end pulse after
  a long gap) are no longer listed.
- **A frame whose Manchester goes on past its 80th bit is none (KAT, since 2.2.0).** doctor-firmware's
  first machine completes a frame at that bit whatever follows. Behind a HIGH of a half-bit or two KAT
  waits for one more pulse: a LOW of a half-bit or two there is Manchester going on, and the frame is
  dropped. ProtoPirate's machines, which hold the same bits waiting for their end pulse, start again,
  or they would take the next press's end pulse for theirs. Kia V0's pulses are 250 and 500 µs too:
  up to 2.1.0, 6 of 400 made-up Kia V0 presses were also read as PSA frames that passed the four-bit
  XOR checksum, with a serial, a button and a counter (kat-core's `kia_v0_is_read_as_nothing_else`
  sends 800 made-up Kia, Suzuki, Honda and Mitsubishi V0 presses through every decoder). In the
  library the damaged press of `peugeot_307_open.sub` (`FF5A7C3F9F960FFF/FFFF`, cut off by the next
  press's preamble, which its last 28 bits are) is listed no more. A frame that ends, with an end
  pulse of any length or none, is read as before.
- **Frames only doctor-firmware's current machine reads must decrypt (KAT gate).** Sixteen preamble
  LOWs and a clock taken from them are a weaker entry than ProtoPirate's 71 LOWs at 250 µs, and
  KAT's registry restarts the machine after every frame any decoder reports, so such a frame is
  checked like an AM-path frame: an XOR frame at once, a TEA frame through the key search
  (`autobf`; without it the frame is dropped). The real one found so far passes: the sixth press of
  `peugeot_307_open.sub`, recorded with 61 of its preamble's LOWs (`FF5A2D9518BC2522/F28A`, the
  file's TEA fob, serial 0x02F0AB by BF1, its counter two on from the fifth press's). Up to 1.12.0
  KAT listed five of that file's presses.
- **AM-path frames must decrypt (KAT gate).** ARF's AM completion is weak (8 preamble cells, then any
  80/88-bit window with the 0xA nibble at one of up to 9 offsets) and KAT's registry resets re-arm
  it: on `honda/lock_honda.sub` it accepts Honda Static chips plus inter-frame noise as
  `4CDA57A60039A20E/4FF4` (the unmodified ARF psa.c, replayed with the registry's reset points,
  reports the same window), which decrypts neither by XOR nor by BF1/BF2. Without `autobf` an AM-path
  frame the fast (XOR) path cannot decrypt is dropped, so a TEA fob whose half-bits only ARF's
  adaptive path takes (60–200 µs) showed none of its frames. With `autobf` it is reported as `PSA
  [unchecked]`, which KAT keeps out of the list while the brute force runs: listed with its fields if
  the key is found (the TEA fob's frame at 70/100/160 µs half-bits: serial 0x014590, BF1), dropped if
  not (the Honda window).
- **The end marker of a frame a Flipper sends (receiver).** Flipper firmwares (doctor-firmware,
  Flipper-ARF, ProtoPirate) transmit a saved PSA file with the encoder above: a frame whose last bit
  is 0 ends in a 1250 µs HIGH, which their decoders and KAT ≤ 1.8.3 reject, so half of all frames a
  Flipper replays from a saved file never appeared. KAT also accepts 1051..1449 µs at the 80th bit.
  Checked over the air (Flipper Zero → HackRF, a made-up TEA remote, the Flipper's upload replayed as
  RAW): KAT 1.8.3 received none of the frames ending in a 0 bit, on AM and FM; with the wider window,
  every copy; frames with the genuine fobs' end decoded in both. The tester's ten PSA key files sent
  through the receive pipeline the same way (`kat-core/radio/src/sim.rs` `sweep_psa_key_files`): 5 of 10 → 10 of 10.
- **The end marker KAT sends (transmitter).** KAT's encoder ends a frame with the genuine fobs'
  900 µs HIGH instead of the references' 1000 µs, so a frame whose last bit is 0 ends in ~1150 µs,
  inside every reference decoder's window. Checked over the air (HackRF → Flipper Zero `subghz rx_raw`,
  the recording decoded with the references' window, i.e. KAT 1.8.3's decoder): a 1.8.3 transmission
  of such a frame was not readable, the new one is (9 of 10 copies; frames ending in a 1 bit: both).
- **Buttons by frame type.** No reference has the buttons of both frame types right. ProtoPirate's
  emulate plugin maps Lock/Unlock/Trunk/Panic to 0x1/0x2/0x4/0x8 (its generic template, shared
  verbatim with Ford V1; doctor-firmware's custom buttons send the same four). Flipper-ARF names
  0 Lock, 1 Unlock, 2 Trunk, and KAT used those for every frame up to 1.15.0. A Peugeot 307 key
  (TEA) does send 0 and 1. A Delphi remote (mode 0x23) sends 1 for Lock, 2 for Unlock and 3 for
  its third button: with ARF's codes its Unlock presses were listed as "Trunk", its Lock presses as
  "Unlock", and KAT's Unlock locked the car, as the remote's owner reported. KAT now numbers
  mode 0x23 from 1 and mode 0x36 from 0 ([Buttons](#buttons)).
- **The button code 3 is a mode 0x23 frame (KAT's routing).** The references' filter
  (`psa_direct_xor_allowed_by_key2`) lets the XOR fast path run for the codes 0, 1, 2, 4, 5 and 6
  only, so they take the Delphi remote's third button for a TEA frame, and their brute force finds
  it no key (KAT 1.15.0: `key=none` for each of the ten presses). All 20 of those frames pass the
  XOR checksum, give the remote's serial and carry on its counter. KAT runs the fast path for 3 as
  well. (The filter is 6 codes of 16, the checksum 4 bits: about 1 TEA frame in 43 passes both and
  is read as an XOR frame, in the references as in KAT. With 3 it is 1 in 37.)
- **A sync LOW of 351 to 400 µs (KAT's wide-sync machine).** Every reference wants the LOW behind
  the preamble to be 401..599 µs: 500 µs to within 99. The Delphi remote's half bit is 218 µs in all
  30 presses, so its sync is 436 µs, and in the recordings, whose carrier pulses are up to 34 µs too
  long and whose pauses as much too short, it is 392 to 459 µs. In 7 of the 30 presses it is 400 µs
  or less, and ProtoPirate's, Flipper-ARF's and both of doctor-firmware's decoders drop the press
  (doctor-firmware's current one measures the half bit on the preamble, but still wants the sync
  within 99 µs of 500). 351 µs up is what the same C takes for a long pulse inside the frame. Such a
  frame must decrypt.
- **The CRC byte's last bit follows the button (encoder).** The references send the captured CRC
  byte with whatever button is asked for. A genuine remote's byte has the parity of the button code
  in its last bit ([Buttons](#the-crc-byte-and-the-button)), so a third-button frame built from a
  Lock capture would differ from the remote's own in that bit. KAT sets it. Whether a car checks
  the bit is not known: for Lock and Unlock it is the same, and those are what has been tried on
  a car.
- **BF2's CRC: the bytes in order, either comparison.** The references disagree twice. ProtoPirate
  (and Flipper-ARF's copy of it) takes the CRC-16 over `b2, b4, b3, b5, b6, b7`, doctor-firmware and
  FoxFW over `b2, b3, b4, b5, b6, b7`; PP and doctor compare it with `b8:b9`, ARF and FoxFW with
  `b7:b9`. A genuine BF2 remote settles the order: every frame of a 2016 Peugeot 208's (serial
  AE74FA; five recordings and an IQ capture in the library) passes doctor's order with doctor's
  comparison, and none passes ProtoPirate's order. KAT takes the bytes in order and accepts either
  comparison (a spurious hit would need a ~2^-40 coincidence). Until 1.42.1 KAT took ProtoPirate's
  order and so recovered no BF2 frame; it also read a BF2 frame with BF1's layout.
- **A frame of the older code gets neither the XOR check nor the key search.** A frame whose
  header is a listed type of the older code ([below](#a-third-kind-of-block-the-older-code)) is
  deciphered with the BSI's key table when one is loaded, and is otherwise left undecoded. The
  references treat it like any frame, and each of their checks gave one false result on the Peugeot
  206's 58 frames, which was then counted as decrypted and offered for sending. None of the five XOR and TEA remotes KAT has frames of has such a header
  (`6EDA`, `B6DA`, `F47A`, `FF5A`, `F1BA`).

## The Delphi remote

Recorded by its owner in November 2026: a black oval remote with three buttons, "DELPHI" moulded
into the case. On the board: pads for four buttons, a 16-pin transmitter IC marked `5100 B2 0122`
(Infineon's TDA5100 by its marking), a 13.560 MHz crystal (× 32 = 433.92 MHz), an 8-pin Microchip
IC and a 3 V coin cell. The car it belongs to is not known to KAT.

| | |
|---|---|
| Frame type | mode 0x23, serial 0x725335, header `B6DA`, `b9` = 0xF7 in every frame |
| Half bit | 218 µs in all 30 presses (the references' nominal: 250 µs) |
| A press | two copies of one frame: about 173 preamble pulses, the frame, a HIGH of about 880 µs and a LOW of about 860 µs; then 11 preamble pulses and the frame again |
| Counter | up by one with every press: 0x68DA to 0x68F7 over the three files, no gap |
| Buttons | 1 Lock, 2 Unlock, 3 the third button |

What KAT 1.15.0 made of the three files, and what it reads now:

| File | 1.15.0 | now |
|---|---|---|
| `delphi_remote_lock_x10.sub` | 9 presses, named "Unlock" | 10, "Lock" |
| `delphi_remote_unlock_x10.sub` | 5 presses, named "Trunk", and 2 Chevrolet V0 frames | 10, "Unlock" |
| `delphi_remote_button3_x10.sub` | 7 frames without a key | 10, "Button 3" |

The presses 1.15.0 missed had a sync LOW of 400 µs or less (7), or were taken by Chevrolet V0, to
which a run of 218 µs pulses is a preamble and 96 bits ([Chevrolet V0](chevrolet_v0.md), 2).

## A third kind of block: the older code

Not every PSA frame is one of the two kinds above. The two-button remotes of about 2002 to the CAN cars
(Berlingo and Partner, Xsara Picasso, 206, 307, 406, C2, C3; a PCF7936 transponder in the key) send an
older code in the same 80-bit frame. What KAT knows of the frame comes from three remotes: the 58 frames
of a 2005 Peugeot 206 that a write-up of 2011 published ("RKE Analysis", burningimage.net), and two keys
of a reader who wrote about them in [GitHub issue #6](https://github.com/KaraZajac/KAT/issues/6), a
Citroën Xsara Picasso key and a C3 XTR key. The cipher came from the receiver: the firmware of a
Peugeot 307's body module (BSI), read in November 2026. The finding is written up as a
[research report](reports/psa-older-code.pdf).

**The header is the remote's type.** `b0` and the high nibble of `b1` hold the remote's type, a 16-bit
value `0x0XYA` that the remote's transponder also holds (page 6). Every type ends in `A`, and the sync
nibble follows it, so the header of such a frame is `XY AA`. Key programmers keep a list of the types;
the reader sent this one, which KAT uses:

| Type | Header | Remote | Part no. |
|---|---|---|---|
| 069A | `69 AA` | Citroën Berlingo 2002–2008, Peugeot Partner | 6554RH, 6554RG |
| 07CA | `7C AA` | Citroën Xsara Picasso | 6554RF |
| 0A5A | `A5 AA` | Peugeot 307 | 6554RC |
| 0C1A | `C1 AA` | Citroën C3 XTR with front fog lights, 2002 to the CAN cars | 6554RE |
| 04DA | `4D AA` | Peugeot 406 phase 2 | 6554RA |
| 096A | `96 AA` | Citroën C2/C3 Pluriel, 2003 to the CAN cars (flip key) | 6554RJ |
| 01CA | `1C AA` | Peugeot 206 without front fog lights, 2002–2005 | 6554YL |
| 0B8A | `B8 AA` | Peugeot 206 without front fog lights, 2005–2007 | 6554YQ |
| 0C7A | `C7 AA` | Peugeot 206 with front fog lights, from 2002 (the end year is not on the list) | 6554YR |
| 0DBA | `DB AA` | Peugeot 206+, 2009–2012 | 6554YV |

All three remotes agree with it: the reader's Xsara Picasso key sends `7C AA`, their C3 XTR key
`C1 AA`, and the 2005 Peugeot 206's 58 frames all start `1C AA`. The write-up's "serial 0xFD1CAA" is
the end of the preamble and this header, not a serial; KAT read it so in November 2026, and the
reader came to the same conclusion.

**The cipher.** `b2..b9` are an 8-byte block that the body module (BSI: a Valeo unit on a Motorola
MC68HC912DG128) deciphers with a 16-byte key table held in its flash. The table is the same in every
BSI of this generation: there is no key per remote or per car. The BSI deciphers in four rounds. Each
round makes

```
t = (b0^b2^k[a], b1^b3^k[b], b0, b1, b4^b6^k[c], b5^b7^k[d], b4, b5)
```

with `a..d` = 12..15 in the first round, then 8..11, 4..7 and 0..3, and rotates `t` left by as many
bytes as it has 1 bits (modulo 8; 0 counts as 1) to give the next round's block. The last round does
not rotate. A rotation does not change the number of 1 bits, so each round can be undone, and the same
table enciphers.

**The plaintext.**

| Byte | Holds |
|---|---|
| 0,&nbsp;4,&nbsp;5 | the remote's 24-bit ID |
| 1 | a constant of the remote |
| 2, 3 | the press counter, 16 bits |
| 6 | the button flags: `0x20` Lock, `0x10` Unlock, `0x40` another flag; the low nibble changes from press to press |
| 7 | changes from press to press |

The check is that the eight bytes XOR to a byte whose two nibbles are equal (the sixteen nibbles XOR
to zero). The reader had one frame together with its deciphered form, from a key programmer, and read
its last byte as the XOR of the seven before it; the firmware checks only the nibbles. A spare key
needs the ID: the transponder's page 4 holds `55` and the ID, page 5 the same word
inverted, page 6 the type and `FFFF`, and a new transponder is set up with the remote's ID and type.
The ID the block gives is the one key tools read from page 4.

**What KAT does with it.** The table is global — the same in every BSI of this generation — so the one
copy recovered from a 307 BSI firmware deciphers every affected car. **KAT ships it** (built in since
1.26.0), so a frame whose header is a listed type is deciphered out of the box: the detail panel shows
`Enc: older code`, the ID as the serial, the counter, the button (Lock, Unlock, or Other for other
flags), and the remote with its type and part number (`Remote: Citroën C3 XTR, front fog lights, 2002
to CAN`, `Type: 0C1A  Part no.: 6554RE`), and the capture can be sent: KAT makes the next press
([Encoder](#encoder)). A frame that fails the check is left undecoded. A `psa_bsi_key` file in the
config folder (`~/.config/KAT/`, on Windows `C:\Users\<you>\.config\KAT\`; 32 hex digits on one line,
spaces/dashes/`#` comments ignored) overrides the built-in table. Either way the CRC row shows `none`,
as the check is inside the block.

A frame whose header is a listed type is not given to the XOR check and gets no key search. Both
checks are short, and on the 206's 58 frames each gave one false result, which KAT then counted as
decrypted and offered to send: one frame passed the XOR checksum with "serial" 0xBFC300, and the key
search found "serial" 0xD2C31E for another. A frame with an `XY AA` header whose type is not on the
list is read as before, XOR check and key search included, as a TEA remote may have such a header;
the panel shows its type all the same. A listed type's frame that only one of the added machines read
(those whose frames must decrypt) is kept when it deciphers and dropped otherwise, as no search can
confirm it.

**Checked against.** The cipher was read from the firmware, not fitted to frames. On the frames of
56 remotes posted to a locksmiths' forum, each with the ID a key tool read from it, 52 remotes (380 of
423 frames) decipher to that ID; the rest are explained by a mis-posted frame, capture errors or an
example that is not a press. The reader's 50 lock and 50 unlock presses of the C3 XTR key fix which
flag is which button. No press KAT made has been tried on a car.

## Retired: PSA2 ("PSA OLD")

Flipper-ARF's `psa2.c` ("PSA OLD") was registered on 2026-04-16 and reverted the next day; the file
is in ARF's tree but not in its registry. PSA decodes the two `IMPORTS/GROUPE PSA` captures PSA2
decoded, with the same serial/button/counter, and additionally reports the TEA fob's frames, whose
key the "Recover key" action finds (serial 0x014590).
`get()` resolves "PSA2", "PSA OLD" (and ARF's "PSA GROUP") to PSA; a PSA2 capture (key1 + fields,
no key2) still encodes in mode 0x23 from its decoded fields.

## Verification

C oracles: the unmodified ProtoPirate, Flipper-ARF and doctor-firmware `psa.c` compiled on the host
with stub SDK headers, compared with KAT through kat-core's `oracle_dump` in `psa.rs`
(`KAT_PSA_ORACLE=<file> cargo test oracle_dump -- --ignored --nocapture`; `P`/`U`/`E`/`B` lines
for decoder pulses, uploads, `encode()` calls and brute forces, KAT additions switched off for `P`).

- **Decoder:** identical frame for frame (pulse index, key1, key2, decrypted fields) to ProtoPirate's
  frames ∪ the ARF machine's AM frames on 11.4 M pulses of randomized streams (encoder frames with
  jitter, dropped/split/stretched pulses and broken end markers; adaptive-AM frames at te 65..190 µs
  with and without resets; interleaved AM/250 µs frames; random noise; 8 071 frames in the final
  run, repeated with other seeds) and on every IMPORTS capture in both polarities.
- **Encoder:** 6000 random uploads identical pulse for pulse to ProtoPirate's encoder before the end
  HIGH changed to 900 µs (both modes,
  key2 = 0 / low byte 0xFF / key1 = 0 edge cases); 3000 full `encode()` calls (field re-derivation,
  button map, counter + 1) identical to the C encoder fed with the fields the C decrypts. (That
  comparison was made with Flipper-ARF's button codes. Since KAT numbers a mode 0x23 frame's buttons
  from 1 and sets the CRC byte's last bit for another button, such an upload differs from the C's in
  the button code and that bit, as meant; TEA uploads are unchanged.)
- **Brute force:** 2 × 38 frames (each: 24 BF1 from the C encoder, 5 + 5 BF2 in the PP and ARF CRC
  variants, 4 misses) give the C's result (ARF's `decrypt_file` for the ARF variant). Those BF2
  frames were built in ProtoPirate's byte order, which no genuine BF2 frame passes (see
  [Deviations](#deviations-from-the-references-with-evidence)); the genuine remote below replaced
  them.
- **Real captures:** both GROUPE PSA files decode to exactly ProtoPirate's key1/key2/fields and
  brute-force results; the encoder reproduces the fobs' genuine frames.
- **A genuine BF2 remote:** the 2016 Peugeot 208 (Silca HU83R21 key, serial AE74FA, about 110 µs a
  half bit, FSK): every frame of `psa/more/2016_peugeot_208_*.sub` and of
  `psa/iq/2016_peugeot_208_silca_hu83r21.zip` recovers under BF2, with the counters of one remote
  in order across the files, as doctor-firmware's own decoder and key search (compiled from its
  source) recover them. For each of four pairs of consecutive presses, KAT's next code from the first
  is the second, bit for bit.
- **The older code (1.25.0):** what the cipher was checked against is
  [above](#a-third-kind-of-block-the-older-code). Its tests (`older_cipher_matches_the_reference`,
  `older_cipher_inverts`, `older_decodes_and_encodes_the_next_press`,
  `older_decode_is_inert_without_the_key_table` and others) run with a made-up table, never the real
  one KAT ships; no test carries the real table.
- **The Delphi remote (after 1.15.0):** the three files give 10 presses each, one serial, the
  counter 0x68DA to 0x68F7 in order, the buttons 1, 2 and 3, and no frame of another protocol
  (`delphi_remote_numbers_its_buttons_from_one`). With KAT's additions off, the references' rules
  give 9, 7 and 7 frames, the last 7 undecrypted (`delphi_remote_as_the_references_read_it`). An
  own reader, written apart from the decoder (preamble, then 80 Manchester bits with the 0xA
  nibble), finds the same 30 frames, each twice. Built from a Lock capture, KAT's Lock, Unlock and
  Trunk decode as the remote's 1, 2 and 3 with the counter one on; on a car only the old map has
  been tried (its Unlock locked the car).
- **doctor-firmware's rule (1.8.5):** 184 variations of four made-up TEA frames (end pulse none or
  250–5000 µs at 250 µs, none or 125–2500 µs at 125 µs; preambles of 40–72 pairs; ±10–60 µs duty
  skew; half-bits of 100–300 µs) through the unmodified doctor-firmware, ProtoPirate and Flipper-ARF
  `psa.c` (host C harness) and KAT: KAT reads every frame doctor-firmware reads (1.8.4 missed 19 of
  its 68; doctor-firmware's publish gate drops half the frames, KAT reads 144).
- **Over the air (1.8.5):** a Flipper Zero (Momentum, RAW files) sending made-up TEA remotes to KAT
  on a HackRF, live, with `autobf`:
  - the tester's four FSK settings (`UFM` ×3, `F3_31`) × a Flipper's upload, a 250 µs fob, doctor's
    125 µs format, a 125 µs fob and ARF's fast format: 80/80 (1.8.4 the same);
  - the carrier keyed only for the frame, as a fob does (`UFM`, `F3_31`): end pulse 900 µs, none,
    three copies, 125 µs with and without an end: 40/40. 1.8.4 listed the 8 frames without an end
    pulse as Unknown signals; doctor-firmware's C reads all 8 from the pulses KAT received;
  - OOK, stock 2-FSK ±47.6 kHz and `UFM`: no end pulse, 500 / 2000 µs ends, a 71-pair preamble,
    125 µs with a 125 µs end or none: 84/84 (1.8.4 decodes 12 of these files, those with a 900 µs end);
  - 1.8.4's own check files (stock OOK / 2-FSK, Flipper and fob ends, last bit 0 / 1): 8/8;
  - `IMPORTS` replays: every frame of the four GROUPE PSA recordings, with its key (as from the
    files); `honda/lock_honda.sub` and two VW Polo 5 files give no PSA frame and the same Honda
    Static frames as from the file.
- **doctor-firmware's current machine:** that machine alone
  (in kat-core, `F_FILES=<list> cargo test adaptive_machine_dump -- --ignored --nocapture`) against the host build
  of doctor-firmware 98d1fc1 (`subghz_oracle_doctor decode --protocol PSA`) on 862 RAW files: 600
  generated ones (half-bits of 76–349 µs, preambles of 6–80 pairs, end HIGHs from none to 5 ms and
  around 3.2 half-bits, frames of 64–130 bits among the 80-bit ones, jitter, clock drift, dropped,
  split and stretched pulses) and 262 real recordings (`IMPORTS`, the
  references' unit-test captures, rtl_433's test recordings). The same frames in every file: 170 in
  127 files. Through the whole registry the 262 real recordings give 15 PSA frames in KAT and 14 in
  doctor-firmware's build: KAT also lists `FF5AA7401F1A5EF2` of `peugeot_307_close.sub`, which the
  rewritten decoder does not read. Key files both ways: doctor-firmware's `Bit: 80` files (an XOR
  and a TEA frame; `Seed` holds key2's low 12 bits for mode 0x23) load in KAT with the same fields,
  and KAT's `Bit: 128` files (XOR, TEA, TEA with a recovered key) load in doctor-firmware's and
  ProtoPirate's builds.
- **Simulator (1.8.5):** the tester's ten key files through the receive pipeline (`kat-core/radio/src/sim.rs`
  `sweep_psa_key_files`), now also sent without an end pulse at 250 and 125 µs: 2880/2880. Without
  an end pulse at 250 µs, 1.8.4 decodes 0 of those 360 presses (OOK and both FSK deviations).
