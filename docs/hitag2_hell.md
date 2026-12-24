---
layout: default
---

# HiTag2 key recovery (HiTag2 Hell)

**Rust modules:** `kat-core/src/protocols/hitag2_hell.rs` (the attack), `kat-core/src/protocols/hitag2_keys.rs` (the
key file), `src/app/hitag2_bf.rs` (the signal menu's action)
**References:** qDoctor (`github.com/thedoctorz/qDoctor`, main 7a69dec)
`lib/modules/cpp/doctor_subghz/`: `hitag2_bridge.c` `doctor_hitag2hell_recover`, `hitag2hell_common.c`,
`hitag2hell_kernel.inc`, `hitag2hell_f.inc`, `hitag2hell_cpu_kernel.c` (the CPU path KAT ports), and
the Dart workflow that turns a capture into a request (`hitag2_sub.dart`); Flipper-ARF's "Hitag2 BF"
L5 (`subghz_hitag2_hell.c`, the same attack) and its UID key database `hitag2_key_db.c` (from
doctor-firmware); the paper the attack is named after: Verstegen, Verdult and Bokslag, *Hitag 2
Hell — Brutally Optimizing Guess-and-Determine Attacks* (USENIX WOOT 2018,
[hitag2hell.com](http://www.hitag2hell.com/)), which builds on the Hitag-2 brute force of Immler
(2012) and the bit-sliced GPU search of Benadjila et al. (2017).

## Overview

Fiat V1, Renault V1 and Fiat V2 remotes sign each press with HITAG2, a 48-bit stream cipher, keyed per
car. KAT transmits fresh codes for a remote whose key it knows: one of the references' embedded keys,
the key derived from a Renault remote's serial, or a key saved for the remote. For any other remote it
can only replay the captured frame, as the references do. [Hitag2 RKE](hitag2_rke.md) remotes (NXP
PCF7946/7947) sign theirs the same way: KAT recovers their key too, but only decodes them and does not
transmit them, and takes their IV to be Renault V1's (counter and button), which is not confirmed
against a real remote.

**Recover key (HiTag2)** finds that key from two captures of the remote. One frame's 32-bit hop fits
about 2^16 keys; a second press (another counter, any button) leaves only the remote's. KAT saves the
key for the remote in `hitag2_keys.txt`, and from then on the remote's captures transmit fresh codes
with the requested button and the next counter.

## Using it

1. Capture two presses of the remote (any buttons; two presses of the same button work too), or load
   them from files.
2. Select one and press `Enter`: the signal menu offers **Recover key (HiTag2)** for a Fiat V1,
   Renault V1, Fiat V2 or Hitag2 RKE frame whose key KAT does not know. KAT pairs it with another capture of the
   same remote (same UID, another hop): one with another button first, then the newest. With no second
   press in the list, it says so. Until the key is known, the menu offers such a remote Replay but not
   TX Lock / Unlock / Trunk / Panic, which would send the captured press whatever button they name.
3. The search runs in the background on every core. The status bar's title shows its progress and the
   longest it can still take; **Cancel key recovery** in either capture's menu stops it, and quitting
   asks first. PSA key searches (`autobf`) keep running beside it, so PSA frames keep showing up.
4. On success an overlay shows the key in the standard byte order and, for a Fiat V1 or Fiat V2
   remote, in the Fiat order too, with what takes each ([which order is where](#the-key-file)) and
   where it was saved. It opens once the list has the keys again, not over a menu or a form. The
   status line names the key as well, and every capture of the remote gets **Recovery: key
   recovered (HiTag2 Hell)** in its detail panel. TX Lock / Unlock / Trunk / Panic then send fresh
   codes, and the remote's Flipper key files carry the key on the firmwares' `Hitag2 Key` /
   `Hitag2 Epoch` lines. If no key fits the two captures, both say **no key (HiTag2 Hell
   searched)**.

The key stays in view after the overlay is closed: the detail panel of every capture whose key KAT
has shows it in a **HiTag2** row, the standard order first, then **Fiat order** for a Fiat remote.
That goes for a key from `hitag2_keys.txt`, from a loaded key file and for the references' embedded
keys as well, not only for one a search found.

It runs only when asked, never through `autobf`: a search takes minutes of every core.

## Which captures

The attack needs a frame's UID, counter, button and 32-bit hop, as qDoctor reads them from a key file
(`Hitag2Sub.parse`):

| Protocol | UID | Counter, button (the cipher's IV) | Hop | Notes |
|---|---|---|---|---|
| [Fiat V1](fiat_v1.md) | frame bytes 2–5 | 10-bit counter, 4-bit button | 32 bits | exactly qDoctor's fields |
| [Renault V1](renault_v1.md) | same 13-byte frame | same | same | a frame whose serial-derived seed KAT recovers is not offered: KAT already transmits it |
| [Fiat V2](fiat_v2.md) | frame bytes 2–5 | Flipper-ARF's 10-bit counter, with both of ARF's button readings in one search | 32 bits | no reference has confirmed this IV against a real key; a wrong one finds nothing. Not the newer FCA fobs' frames (below) |
| Fiat V2 (hardened) | frame bytes 2–5 | 10-bit counter; IV button 0 (the one-hot button folds into the key) | inverted bits 69–100, MSB-first | the longer, XOR-checked HiTag2 frame (Maserati, and the FCA cars — Chrysler, Dodge, Ram); **a per-session equivalent key**, see [Hardened RKE](#hardened-rke-fca--maserati) |
| [Hitag2](hitag2_rke.md) (Hitag2 RKE) | the frame's 32-bit UID | `lctr` (the counter's low 10 bits) and the 4-bit button, as Renault V1's IV | the 32-bit keystream | since 1.17.0; the IV is assumed and no recording holds two presses of one remote, so it is not verified on a real key |

Fiat V1 and Renault V1 share frame and cipher, so their captures pair: the header alone decides which
name a frame gets ([Renault V1](renault_v1.md)), and one remote can come out under both. Not offered: [Renault V1
(ARF)](renault_v1_arf.md) (Flipper-ARF's type-table frames have no fixed 32-bit hop and a 24-bit serial
instead of a UID), [Datsun Lada](datsun_lada.md), whose key is fixed (`0x4606` and the serial), and the newer FCA
fobs' Fiat V2 frames (Jeep Renegade and Wrangler, Alfa Romeo Giulia and Stelvio, Chrysler Pacifica): those fobs
are Hitag AES, not HiTag2, so no search can find their key ([Fiat V2](fiat_v2.md#the-fca-fobs-layout-kats-from-the-captures)).

## How it works

With the UID and the counter known, every 48-bit register state after the cipher's initialisation
corresponds to exactly one key, so the search looks for the states whose first 32 keystream bits are
the hop. HiTag2 Hell guesses the register bits in the order the cipher's filter needs them, one
keystream bit per layer, and drops a branch as soon as a filter output disagrees:

- layer 0: the 20 bits the first filter output depends on, the 2^19 patterns that give the hop's first
  bit (the *candidates*, the search's progress counter);
- per candidate, 1024 kernel calls guess 15 more bits, and the bitsliced kernel completes the register
  over the next keystream bits, 32 or 256 guesses per machine word; the remaining hop bits only check.

About 2^16 states survive per hop. Each gives a key, which must also produce the second press's hop: a
wrong key survives that with probability about 2^-15. qDoctor's CPU path sweeps every candidate and
then checks the states it collected; KAT checks each state as it is found, as qDoctor's GPU drivers do,
and stops at the key, but keeps the C's order (the lowest candidate wins), so the result is the C's.

The key found is the one that works with the counter's upper bits (Fiat V1's "epoch", counter bits 10
and up) at zero: the remote's key when its epoch is 0, otherwise an equivalent key that works while the
epoch stays the same. The attack's counter must fit in 10 bits; Fiat V1 and Renault V1 frames carry
exactly that.

The real key never changes — only the rolling code (the hop and counter) does, once per press, and
starting the car does not touch it. So a remote keeps one key within an epoch; KAT re-fits that key as
the epoch advances (every 1024 presses, `saved_key_any_epoch`), so a remote captured at two epochs is
still recognised as one even though its epoch-0 key *bytes* differ. Two saved keys that differ only in
the 18-bit epoch<<14 region are therefore the same key at two epochs, not two keys — one remote, not
two.

## Hardened RKE (FCA / Maserati)

The longer HiTag2 frame that [Fiat V2](fiat_v2.md) reads from the Maserati keys and the US FCA cars
(Chrysler 300, Dodge Durango, Ram 1500) is *hardened*: a random 18-bit mask sits in the cipher's IV
where Fiat V1's epoch would be, and the vehicle re-randomises it on resynchronisation (and once per 1024
presses as the counter wraps). Fed to the plain attack it yields no key — the search's assumption that
the IV's high bits are a small, guessable number is void. This is the hardening Benadjila et al.
documented (WOOT 2017); KAT's [report](reports/fca-hardened-hitag2.pdf) confirms it on US vehicles.

HiTag2's equivalent-key property defeats the mask anyway: zeroing the unknown mask turns it into the
same epoch-0 search above, over an *equivalent* key that reproduces the keystream for as long as the
mask is unchanged. So two presses of the **same button** that share the mask — captured in one burst,
before the vehicle next resynchronises — recover a **per-session equivalent key**. The frame maps in as
the keystream at the inverted bits 69–100 (MSB-first; the counter, the inverted bits 59–68 read the same
way, calibrates the ordering), the IV `counter<<4 | 0` (the one-hot button folds into the key, so a key
is recovered per button), and the mask folded from the high IV bits by the same step Fiat V1 uses for
its epoch. The recovered key signs every code of that mask session and no others; "Recover key (HiTag2)"
offers it and the overlay names it a per-session key, since it stops working once the vehicle
re-randomises the mask.

## How long it takes

A search covers at most the 2^19 candidates; it stops at the remote's, on average halfway. Measured on
an Intel i9-9980HK (8 cores, 16 threads, fixed 2.4 GHz), release build, the same candidates for every
row:

| Kernel | one thread | full search, one thread | 16 threads | full search, 16 threads |
|---|---|---|---|---|
| qDoctor's C, gcc -O2 (32 lanes, OpenMP) | 61.6 ms per candidate | 9.0 h | 152 candidates/s | 57 min |
| KAT, 32-lane word (the C's) | 54.4 ms | 7.9 h | 167/s | 52 min |
| KAT, 64-lane word | 53.9 ms | 7.9 h | 172/s | 51 min |
| KAT, 256 lanes, SSE2 | 48.8 ms | 7.1 h | 171/s | 51 min |
| **KAT, 256 lanes, AVX2 (what KAT runs)** | **23.0 ms** | **3.4 h** | **429/s** | **20 min** |

Wider words pay less than their width: after a few keystream bits most lanes of a word are dead, and
the deep levels, which dominate, cost one pass per surviving guess whatever the width; only AVX2's
single-instruction 256-bit operations win (2.8× the C). KAT picks AVX2 when the CPU has it. On a CPU
without it a full search takes about an hour on 16 threads.

Full recoveries on the same machine:

- qDoctor's own sample ("Load Hell sample", two presses of one remote): qDoctor's key `E99BDE9C2813`, in
  17.5 minutes; its candidate lies 91 % into the search.
- `IMPORTS/opel/2008_opel_vectra.sub`, a real remote (six presses, all Fiat V1; one of them was listed
  as Renault V1 up to 1.12.0): the key found from its first two presses signs all six, in 17.3 minutes
  (81 % into the search).

## On a graphics card

qDoctor runs the same kernel on a GPU (Vulkan on Android and Windows, Metal on Apple), with its CPU path
as the fallback. Since 1.18.0 KAT does too: when the machine has a graphics card that is faster than its
CPU, the search runs on it (Vulkan on Linux and Windows, Metal on macOS, DirectX 12 on Windows, through
`wgpu`; there is no driver or shader toolchain to install). The candidate the card reports is then worked
out and checked on the CPU exactly as in the CPU search, so the key is the same.

Measured on the same laptop's graphics card (AMD Navi 14, a Radeon Pro 5300M / 5500M): about 1200
candidates/s, a full search in about 7 minutes, against 429/s and 20 minutes on its CPU.

While the card comes up (its driver, the compile of the search's kernel, the first dispatch) the progress
line says "(starting the GPU)", then "(GPU)". KAT falls back to the CPU search above when there is no usable
card (none, or only a software renderer) and in a build made with `--no-default-features`, which leaves the
graphics code out.

The card's work runs on a thread of its own that the search watches. A card that finishes no dispatch within
60 s of the start (a driver or shader compile that never returns) or within 15 s of the last one, whose
device is lost, or that does not stop within 2 s of a Cancel, is set aside until KAT exits, for KeeLoq
searches too. Each dispatch is sized to take about 150 ms, far below the 2 s after which Windows resets a
busy card, and is read back before the next one.

When the card stops answering or fails partway, the CPU goes on from where the card got to, not from 0 %. A
dispatch the card reported counts once the card has answered the next one (a card that Windows resets can
report the dispatch it was running as done, with a stale result), so the CPU searches at most one dispatch
again. The progress line then says "(CPU from 37%: the GPU stopped responding)" or "(CPU from 37%: the GPU
failed)". It says "from the start" when the card got through less than 1 % of the search, and when the
card reported a candidate that the CPU did not confirm: the CPU then searches the whole range itself.

When KAT sets a card aside, the log says what the card was doing: the step it never finished ("compiling
the kernel for 60.0 s", "running dispatch 37 (128 candidates) for 15.0 s"), how its dispatches went before
that (", after 36 dispatches of 180 ms–920 ms"), and what the driver reported, such as a lost device. KAT
Mobile shows the same line under the search's progress, since a phone has no log to read.

### The faster of the two

A graphics card is not always faster than the CPU. The candidates tried in a second, and the time that makes
for a whole search:

| Machine | On its CPU | On its graphics card |
|---|---|---|
| 8-core i9 laptop with an AMD Navi 14 | 429/s, 20 min | 1200–1700/s, 5–7 min |
| The same laptop with the Intel UHD 630 built into the i9 | 429/s, 20 min | 90–180/s, 50–90 min |
| Snapdragon 8 Gen 3 phone, its Adreno 750 on OpenCL ([#15](https://github.com/KaraZajac/KAT-Mobile/issues/15)) | 171/s, 51 min | 50/s, 2 h 54 min |

So a search times both, since 2.0.1. The CPU takes the first candidates for 5 seconds; the card goes on from
there, and once its dispatches have grown to their size it is timed for 5 seconds as well. If the CPU is
more than a quarter faster, the card stops and the CPU does the rest. Otherwise the search stays on the card:
the CPU's first seconds are its best, since a laptop or phone slows down as it gets warm, and a search on the
card leaves the CPU to everything else. Both search while they are timed, so no candidate is tried twice. The
progress line says "(timing the CPU, then the GPU)", then "(GPU)", and "(CPU, faster here than the GPU)" when
the CPU has taken over. Up to 2.0.0 a search always ran on the card; with `KAT_GPU_BACKEND=vulkan` (`wgpu`,
so Metal and DirectX 12 too) or `opencl` it still does.

### OpenCL

The search also runs on OpenCL, with the same kernel written in OpenCL C (`kat-core/src/gpu/hitag2.cl`), checked
against the same known keys as the Vulkan one. KAT loads the system's OpenCL library when a search starts,
so there is nothing to install, and a machine without one is unaffected. The desktop keeps `wgpu` unless
`KAT_GPU_BACKEND=opencl` is set (the other values are `vulkan`, and `auto`, which times the card against the
CPU). KAT Mobile tries OpenCL first on a phone whose GPU is a Qualcomm Adreno: on an Adreno 750 the Vulkan
path stopped answering partway through a search
([KAT Mobile #15](https://github.com/KaraZajac/KAT-Mobile/issues/15)), and on those phones OpenCL is a
separate driver, the compute API Qualcomm tunes its GPUs for. Each backend is set aside on its own, so a
search can still use the other one. The KeeLoq search has no OpenCL kernel and keeps `wgpu`.

## The key file

`hitag2_keys.txt` in KAT's config folder (`~/.config/KAT/`, on Windows
`C:\Users\<you>\.config\KAT\`) is Flipper-ARF's and doctor-firmware's UID key database, which they keep
in `subghz/assets/hitag2_keys.txt` on the SD card: same format and byte order, so it can be copied to
and from a Flipper running either.

```
# Flipper Hitag2 UID keys
# UID KEY EPOCH SEED
12345678 0123456789AB 0 -
```

One line per remote: the UID (8 hex digits), the key (12 hex digits, or `-`), the epoch (decimal, or
`-` without a key) and doctor-firmware's Renault seed (8 hex digits, or `-`; KAT keeps it but recovers
seeds from the frame itself). The first line of a UID counts. The key is stored as each firmware's
protocol stores it in this file: Fiat V1 (and Fiat V2) in the order the Fiat cipher takes it, the standard
HITAG2 order rotated by two bytes; Renault V1 in the standard order. KAT tries a key in both orders, so a
key found from Fiat V1 captures serves the same remote decoded as Renault V1. Every use checks the key
against the captured hop first; a line that does not verify is ignored, as in the firmwares.

**Which order is where.** The status line after a search and the `Hitag2 Key` line of a key file have the
standard order, for both protocols, as qDoctor, doctor-firmware's files and its key prompt do. Only this
file has a Fiat V1 key in the cipher's order. The overlay after a search and the detail panel's **HiTag2**
row show a Fiat key both ways:

| | Fiat V1 key `4B 41 54 31 2E 38` | Renault V1 key |
|---|---|---|
| Status line, `Hitag2 Key` line of a key file, qDoctor, doctor-firmware's prompt; "Standard order" in the overlay, the first key of the **HiTag2** row | `4B4154312E38` | as it is |
| `hitag2_keys.txt` (KAT's and doctor-firmware's); **Fiat order** in the overlay and the **HiTag2** row | `54312E384B41` | as it is |

So the key to type into qDoctor or doctor-firmware is the first one of the **HiTag2** row. Taken from
this file instead, a Fiat V1 key needs its last two bytes moved to the front; or send the capture's key
file, which has the key in the order the firmware wants.
(ProtoPirate and Flipper-ARF want the cipher's order on that line and do not take KAT's;
[Fiat V1](fiat_v1.md) has the comparison.)

KAT reads the file at startup. It writes it when **Recover key (HiTag2)** finds a key, and when a loaded
key file has a `Hitag2 Key` line that reproduces the file's frame: the remote's line is replaced (its seed
kept), or appended; other lines and comments stay. A key can also be added by hand, in either order.

**With the key**, the encoders build a fresh frame (otherwise they replay the captured one):

- **Fiat V1:** after its embedded keys, the saved key with its epoch, for the frame's button or any
  button (as doctor-firmware checks), then Flipper-ARF's dictionary and heuristics. The fresh frame:
  requested button, counter + 1, hop signed with the key ([Fiat V1](fiat_v1.md)).
- **Renault V1:** with no serial-derived seed, the saved key with the epoch that reproduces the
  captured hop (doctor-firmware's search over the saved epoch and the next seven), then doctor-firmware's
  fresh frame: requested button, counter + 1 (carrying into the epoch), its hop, the captured tail bits
  ([Renault V1](renault_v1.md)).
- **Fiat V2:** after Flipper-ARF's known keys, the saved key with the first of ARF's four IV readings
  that reproduces the hop ([Fiat V2](fiat_v2.md)).

## Validation

Against qDoctor's unmodified C (main 7a69dec) built with gcc -O2, with and without OpenMP, plus a
harness that includes `hitag2hell_common.c` for its static helpers:

- The kernel's schedule (every sub-filter, register bit and guess, in order and at the same loop
  level, 227 steps) was compared mechanically with `hitag2hell_kernel.inc`.
- Unit tests: the cipher (`hitag2hell_authenticator` / `_init` vectors from the C, and equality with
  KAT's Fiat and Renault authenticators), the filter's sub-functions, layer 0 (count, first, last and
  1000th candidate, and a hash over all 524,288 for a hop of each first bit), state finishing and the
  key formula, the kernel's matches in the C's order for chosen candidates and every word width, and
  end-to-end recovery on the true candidate of known keys, also through the protocol mapping.
- Long runs (release, `#[ignore]`): 7680 candidates of two hops give exactly the C's matches, in the
  C's order; a full sweep over one hop finds 70,473 states, exactly the C's count; full recoveries of
  qDoctor's sample (the C's key, state and UID), of a key generated from KAT's HITAG2 test vectors (the
  C recovers all three such keys), and of the Opel Vectra capture.
- The key file's lines are written and read as `hitag2_key_db.c` writes and reads them; saved keys make
  the three encoders send fresh frames signed with the key.
