---
layout: default
---

# VAG (VW/Audi/Seat/Skoda) Protocol

**Rust module:** `kat-core/src/protocols/vag.rs` (+ `kat-core/src/protocols/aut64.rs`)
**Reference:** `REFERENCES/ProtoPirate/protocols/vag.c`, `aut64.c` (primary); `REFERENCES/Flipper-ARF/lib/subghz/protocols/vag.c` (same state machine; adds 315 MHz and Lock/Unlock/Trunk remapping)

## Overview

VAG keyfobs send an 80-bit Manchester frame: Key1 (64 bits) + Key2 (16 bits). Key1 byte 0 is a
vehicle/type byte (0x00 "VW Passat", 0xC0 VW, 0xC1 Audi, 0xC2 Seat, 0xC3 Skoda); Key1 bytes 1–7 plus
Key2's high byte are an 8-byte encrypted block; Key2's low byte is the dispatch byte. There are four
types in two air formats:

| Type | Air format | Cipher | Dispatch (Lock / Unlock / Boot) |
|------|------------|--------|---------------------------------|
| 1 | 300/600 µs, prefix 0xAF3F, Key1/Key2 inverted | AUT64 (keys 1–3) | 0x2A / 0x1C / 0x46 |
| 2 | 300/600 µs, prefix 0xAF1C, Key1/Key2 inverted | XTEA (fixed key) | 0x2A / 0x1C / 0x46 |
| 3/4 | 500/1000 µs, sync 1000+500 + 3×750 µs, not inverted | AUT64 (key 3 → Type 4, else keys 2, 1) | 0x2B / 0x1D / 0x47 |

Every 80-bit frame is reported, as in ProtoPirate; frames that do not decrypt carry no
serial/button/counter (`crc_valid = false`) and cannot be re-encoded. Flipper-ARF and doctor-firmware
report decrypted frames only.

## Timing

| Parameter | Type 1/2 | Type 3/4 |
|-----------|----------|----------|
| Short | 300 µs (\|d−300\| < 100) | 500 µs (\|d−500\| < 100) |
| Long | 600 µs (d > 400 and \|d−600\| < 200) | 1000 µs (\|d−1000\| < 200) |
| Preamble | ≥151 LOW halves of 300 µs | ≥31 LOW halves of 500 µs |
| Sync | 600 µs LOW (\|d−600\| < 200) | HIGH 1000 (±200) + LOW 500 (±100), then 3 × 750 µs pairs (±150) |
| End | LOW ≥ 4001 µs with exactly 80 bits | the 80th bit |

Inside the data states a pulse that is neither short nor long is ignored (not a reset), like the C.

## Frame Layout (80 bits)

- **Key1[63:56]:** vehicle/type byte (sent in clear)
- **Key1[55:0] + Key2[15:8]:** encrypted block → serial (bytes 0–3, big-endian), counter (bytes 4–6, little-endian, 24 bits), button byte (byte 7)
- **Key2[7:0]:** dispatch byte (Types 1/2: one of 0x2A/0x1C/0x46, Types 3/4: 0x2B/0x1D/0x47). Its high
  nibble is the button, sent in clear: KAT accepts a key only when the decrypted button byte is exactly that
  nibble with a zero low nibble (see Parse)

Button: Type 1 reports the whole byte (0x10 Unlock, 0x20 Lock, 0x40 Boot — ProtoPirate; ARF keeps the
nibble), Types 2/3/4 the high nibble (1 Unlock, 2 Lock, 4 Boot). The KAT UI labels both forms
(`native_button_name`, "Boot" shown as "Trunk").

## KAT fields

`data` = Key1, `data_count_bit` = 80, `counter` = low 16 bits of the counter. `extra` (saved in `.fob`
as `data_extra`): bits 0–15 Key2, bits 16–23 type, bits 24–31 AUT64 key index (0xFF = none/XTEA), bits
32–39 counter bits 16–23, bit 63 set. `.fob` files from KAT ≤ v1.3.0 (`type | key_idx << 8`) still
encode.

## Decoder Steps

1. **Reset** — HIGH 300 µs → Preamble1; HIGH 500 µs → Preamble2.
2. **Preamble1 → Data1** — count 300 µs halves; a 600 µs LOW after ≥151 enters Data1. Manchester (ProtoPirate's `level ? ShortLow : ShortHigh` on Flipper's machine); at 15 bits a 0x2F3F/0x2F1C prefix sets Type 1/2 and restarts the count; at 64 bits Key1 = ~data; on the ≥4001 µs gap with 80 bits Key2 = ~data → parse.
3. **Preamble2 → Sync2A/B/C → Data2** — count 500 µs halves (≥31), sync 1000/500, three 750 µs pairs; Data2 starts with one implied 1 bit; at 64 bits Key1; at 80 bits Key2 → Type 3 → parse.
4. **Parse** (`vag_parse_data`) — Type 1: AUT64 keys 1, 2, 3; Type 2: XTEA; Type 3: AUT64 key 3 (→ Type 4), then 2, then 1; Type 4: key 3. The references accept a key on `vag_button_valid` (Types 1 and 3: byte 7's high nibble 1, 2 or 4, or byte 7 = 0) or `vag_button_matches` (Types 2 and 4: the high nibble is the dispatch byte's). KAT accepts it only when byte 7 is exactly the dispatch byte's button in the high nibble with a zero low nibble (0x00 also counts as Lock) — see the deviation below.

## Encoder

Supported. From the capture's type, key index (recovered by re-parsing Key1/Key2 when missing, like the
C), serial, button and counter + one press (24-bit; see Counter step): builds the plaintext block,
encrypts (AUT64 / XTEA), recomputes the dispatch byte and emits the upload — Type 1/2: ProtoPirate's
220 × (HIGH 300, LOW 300), LOW 300, HIGH 300, prefix + ~Key1 + ~Key2 Manchester at 300 µs, LOW 6000 (635
entries); Type 3/4: two copies of N × (HIGH 500, LOW 500), HIGH 1000, LOW 500, 3 × (HIGH 750, LOW 750),
Key1 + Key2 at 500 µs, LOW 1000, with N = 126 for an A3-family Type 3 fob (842 entries) and 46 for a Type 4
fob (522) — the real fobs' envelopes, where ProtoPirate sends 45 pairs for both and a 10 ms gap (deviation
below). ProtoPirate's encoder sends the upload 10 times,
doctor-firmware's 3 and Flipper-ARF's once; KAT sends it 3 times per press, and `kat --emit-next` writes
those 3 copies. None of them reads a key file's `Repeat` line, and KAT ignores it too.

The real remotes' own envelopes, for comparison: a 2018 Audi Q3 (Type 2) sends 5 frames per Lock or
Unlock press and 2–3 per Trunk press, each with a 214-pair 300 µs preamble and about 7 ms between frames;
the A3-family Type 3 fobs send 2–4 frames per press, each behind 126 pairs of 500 µs, about 1 ms apart; the
Type 4 fobs (`golf4.sub`, `2008_vw_skoda_seat.sub`, `more/lock_vw.sub`, `more/unlock_vw.sub`) put 46 pairs
ahead of every frame, the first of a press included, with the same ~1 ms between frames.

### Counter step

One press moves the 24-bit counter by **3** on an Audi A3-family **Type 3** fob (500 µs frames under
AUT64 key 2, or key 1) and by **1** on every other type. Measured press by press on every recording in
`IMPORTS/vag` (each press cut out at the pause before the next and decoded on its own):

| Type | Recordings | Step per press |
|------|------------|----------------|
| 1 (AUT64, 300 µs) | `2015_passat.sub`, `vw_pasat_b7.sub`, `more/vag.sub` | 1 |
| 2 (XTEA, 300 µs) | `more/2018_audi_q3_*_x10.sub` (30 presses), `test_55_unlock_and_55_lock_suran.sub`, `more/passatb6.sub`, `more/skoda_*.sub` | 1 |
| 3 (AUT64 key 2, 500 µs) | `more/audi_a3_p8*.sub`, `more/a120*.sub`, `more/a220*.sub`, `more/a1/a2/a3_5l_5t_5u.sub`, `more/am650_*.sub`, `more/2012_audi_a3_unlock_5times.sub` (five remotes, about 450 presses) | 3 |
| 4 (AUT64 key 3, 500 µs) | `golf4.sub`, `2008_vw_skoda_seat.sub`, `2007_skoda_fabia_raw.sub`, `vw_passat_b5_3bg.sub`, `more/lock_vw.sub` | 1 |

The counter is shared by the buttons (the Q3's Lock presses ran 0x05–0x0E, then Unlock 0x0F–0x18, then
Trunk 0x19–0x22). `more/vag_v4.sub` steps 1 with an A3's serial, but it is not the remote: its frames at
counters 0xAD9, 0xADC and 0xAE2 are, bit for bit, the frames of `more/audi_a3_p8.sub`'s remote, and the
codes between them were made at +1 by a replay tool. KAT's next code after a press is the remote's own
next press, bit for bit, on all four types (unit test `next_code_is_the_remotes_next_press`). KAT 1.37.0
to 1.38.0 advanced every VAG type by 3 (earlier versions every type by 1): a car still accepts such a code
(it is ahead), but the fob then needs extra presses to catch up, and two codes written for a resync were
not consecutive.

Buttons (ProtoPirate's emulate mapping): Lock → 0x20 / 2, Unlock → 0x10 / 1, Trunk → 0x40 / 4 (full
byte for Type 1, nibble otherwise), Panic → 8 (nibble types only); other commands keep the captured
button.

**Deviation:** ProtoPirate and ARF convert a Type 1 frame with type byte 0x00 into Type 2 (XTEA, prefix
0xAF1C) before sending. The real Type 1 captures `IMPORTS/vag/2015_passat.sub` and `vw_pasat_b7.sub`
carry type byte 0x00 and decrypt as Type 1 with AUT64 key 1 (consistent serial, consecutive counters),
so KAT keeps Type 1.

**Deviation (Type 3/4 preamble):** ProtoPirate's Type 3/4 upload has a 45-pair (~45 ms) preamble and a
10 ms gap between its two frames. A Flipper decodes that, but an A3's receiver stays asleep: every real
A3-family (Type 3) remote sends 126 pairs and repeats about 1 ms apart, and KAT sends that (since 1.37.3).
The Type 4 remotes send 46 pairs (ProtoPirate's 45 was theirs) with the same ~1 ms repeat; from 1.37.3 to
1.38.1 KAT sent them the A3's 126, and now sends each family its own.

**Deviation (key check):** the references' checks let a wrong key through: `vag_button_valid` passes 49
random plaintexts in 256, and for a 500 µs frame AUT64 key 3 is tried first. About one A3 frame in five
was read under key 3 as a Type 4 frame of a "remote" with a random serial — 211 such decodes in the
library, in every A3 recording, each one a real press gone missing. In every genuine frame of every
type (636 distinct frames, each under its own key) the plaintext's byte 7 is exactly the dispatch byte's
button in the high nibble with a zero low nibble, so that is KAT's check: a wrong key now passes 1 time
in 256. Every frame a reference decrypts correctly still decrypts; the A3 frames it misread now decrypt
under their own key (unit test `a3_frames_decrypt_under_their_own_key`). Two corrupted
`golf4.sub` frames (dispatch bytes 0xF8 and 0x56) that the loose check had "decrypted" no longer do.

## RF

- **Encoding:** Manchester
- **RF modulation:** AM (OOK)
- **Encryption:** AUT64 (3 keys from the embedded keystore, index 1–3) / XTEA
- **Frequencies:** 433.92 / 434.42 MHz (ProtoPirate), 315 MHz (ARF)

## Validation

Compared with the compiled ProtoPirate `vag.c` + `aut64.c` (host harness; before KAT's key check, which
departs from it only where the C reads a frame under the wrong key): decoder output identical on
every IMPORTS capture of the time (v1.4.0; the recordings added since are listed under Recordings) in both
polarities (198 frames: Golf4 38, Test_55 69, VW_Skoda_Seat_2008 31, Vw_passat_b5_3bg 27, Vw pasat B7 12,
Passat_2015 8, VAG_2 8, Skoda Fabia 5) and on 4508 frames from 3000 C-encoded uploads (plain, ±70/±115 µs
jitter, glitched); encoder upload identical pulse-for-pulse on 3000 random vectors (all types, key indices,
buttons, counter wrap). `IMPORTS/vag/passat_b5_3bg.sub` (a decoded key file) is one of the
`vw_passat_b5_3bg.sub` frames. The VW Atlas captures decode in no reference (KAT reads the 2020 one as
[VAG Polo](vag_polo.md)). Unit tests cover the captures, every type's encode→decode round trip, the legacy
`extra` layout and AUT64 golden vectors.

## Key files

ProtoPirate's lines: `Key` (Key1), `Key2`, `Type` (after parsing: 3 → 4 for key 3) and, for a decrypted frame,
`Serial`, `Btn`, `Cnt` and `KeyIdx`. KAT loads `Type: 4` as the decoder parses every 500 µs frame (as Type 3,
key 3 first); ProtoPirate's loader parses it strictly as Type 4 (dispatch 0x2B/0x1D/0x47 matching the button)
and loses the frames that fail that. `Key_2` is read for `Key2` (`IMPORTS/vag/passat_b5_3bg.sub`). A Type 2 frame,
which XTEA decrypts, has no AUT64 key, so its file says `KeyIdx: 255`: a key specialist's VW Transporter T5 key
(`IMPORTS/vag/more/vw_transporter_t5_unlock.sub`) loads so with the check passing.
A file with `Bit: 0` (`IMPORTS/vag/more/vag_032.sub`, written by a tool that left the count at zero but
kept every other line) is read as 80 bits when its frame decrypts to the file's own `Serial`, `Btn` and `Cnt`;
every reference's loader refuses it, as it wants exactly 80 bits. Serial, Btn
or Cnt that differ from the decrypted fields rebuild the frame, as ProtoPirate's encoder transmits from them.
Flipper-ARF's "VAG GROUP" files carry the same lines (plus `BtnFlags`) but write a Type 1 button as its high
nibble (`Btn: 2` for 0x20); KAT reads that form as the byte it means. Until v1.8.7 it compared ARF's nibble
with the whole byte, rebuilt the frame around plaintext 0x02, and loaded every ARF-saved Type 1 fob as another,
undecryptable frame.
