# KAT scripts

## site_data.py

Writes the data kat.karazajac.io's pages are built from, into `docs/data/`:

- `protocols.json`: KAT's own facts about every protocol (name, make, line coding, RF, pulse widths, frame length,
  encoder), the page of each, and which entry reads each display name and key-file name. A cargo test of
  [kat-core](https://github.com/KaraZajac/kat-core) writes it from the decoders (`src/protocols/site_data.rs`), so
  the site cannot say something else than KAT does.
- `captures.json`: every recording in `IMPORTS` (the KAT-Recordings submodule: type, frequency, preset, length) and
  what KAT reads from it, from the files' headers and the pinned lists in kat-core's `testdata/`.

```bash
python3 scripts/site_data.py              # both files (runs the cargo test)
python3 scripts/site_data.py --captures   # captures.json only
```

It needs a checkout of kat-core beside this one (or where `KAT_CORE` says), at the version `Cargo.toml` names. Run
it from the repository root on the tree that is published, after the pinned lists were regenerated, and
commit the result: `docs/build.mjs` reads only `docs/`, so the site builds without the rest of the repository.
`docs/data/fcc.json`, `coverage.json` and `taxonomy.json` are not written by this script.

## ecu_library.py

Writes `docs/data/ecu_files.json`, the ECU tuning-file library's pages on the site, from a clone of
[KAT-Dumps](https://github.com/KaraZajac/KAT-Dumps): one row per car or ECU as the collections had it (a folder of
many files is shown folder by folder), its files, and the engine-ECU families they belong to, from their names or
from the family string the ECU writes into its own software (never from a size).

```bash
python3 -I scripts/ecu_library.py ../KAT-Dumps
```

## demod_sub_to_bits.py

Demodulate Flipper SubGhz RAW `.sub` files into a stream of `1` and `0` bits using duration-based on-off keying (OOK). The script parses level+duration pulses, classifies each as **short** or **long** against configurable timing, then outputs bits according to the chosen encoding.

### Input format

The script reads Flipper-style `.sub` files:

- **RAW_Data:** space-separated signed integers (one per pulse).
- **Positive value** = HIGH level, **negative** = LOW; **magnitude** = duration in microseconds.
- Optional **Frequency:** line (Hz). If missing, 433 920 000 is assumed.

Same convention as KAT’s `.sub` import and ProtoPirate’s raw file reader.

### Encoding modes

| Mode         | Description |
|-------------|-------------|
| **pwm**     | One bit per pulse: short duration → `0`, long duration → `1`. Unmatched durations are skipped. Default. |
| **manchester** | Short/long pulses fed into a Manchester state machine (Ford V0–style). Outputs decoded data bits. Long gaps reset state. |
| **raw**     | No duration decoding: one character per pulse, `1` = HIGH, `0` = LOW. |

### Timing parameters

Pulses are classified using nominal short/long durations and a tolerance:

- **--te-short** — Nominal short duration (µs). Default: 250.
- **--te-long**  — Nominal long duration (µs). Default: 500.
- **--te-delta** — Tolerance (µs): a pulse is “short” if `|duration - te_short| ≤ te_delta`, “long” if `|duration - te_long| ≤ te_delta`. Default: 100.

Examples:

- Ford V0–style: `--te-short 250 --te-long 500 --te-delta 100`
- VAG/VW 500 µs: `--te-short 500 --te-long 1000 --te-delta 120`

### Usage

```bash
# PWM decode (short→0, long→1), default 250/500 µs
python3 scripts/demod_sub_to_bits.py path/to/file.sub

# PWM with VAG-like timing
python3 scripts/demod_sub_to_bits.py path/to/file.sub --te-short 500 --te-long 1000 --te-delta 120

# Manchester decode (e.g. Ford)
python3 scripts/demod_sub_to_bits.py path/to/file.sub --encoding manchester --te-short 250 --te-long 500

# Wrap output to 80 characters per line
python3 scripts/demod_sub_to_bits.py path/to/file.sub --encoding pwm --wrap 80

# Only decode HIGH pulses (or --pulse-level low)
python3 scripts/demod_sub_to_bits.py path/to/file.sub --encoding pwm --pulse-level high

# Raw level stream (no duration decoding)
python3 scripts/demod_sub_to_bits.py path/to/file.sub --encoding raw

# Print level:duration for each pulse (no bits)
python3 scripts/demod_sub_to_bits.py path/to/file.sub --with-durations
```

### Options summary

| Option | Default | Description |
|--------|---------|-------------|
| `--encoding` | pwm | `raw`, `pwm`, or `manchester` |
| `--te-short` | 250 | Nominal short pulse (µs) |
| `--te-long` | 500 | Nominal long pulse (µs) |
| `--te-delta` | 100 | Timing tolerance (µs) |
| `--pulse-level` | both | For PWM: `high`, `low`, or `both` |
| `--gap-us` | 10000 | Manchester: gap (µs) that resets state |
| `--wrap` | 0 | Wrap bit string every N characters (0 = no wrap) |
| `--with-durations` | off | Print `level:duration` instead of bits |

### Output

- Decoded bit string is printed to **stdout** (e.g. `1011001...` or wrapped lines).
- A single comment line (pulse count, frequency, encoding, timing) is printed to **stderr**.

### Requirements

- Python 3.9+ (for `list[tuple[...]]` type hints; can be relaxed if needed).
- No extra dependencies; uses only the standard library.

### Inspecting raw pulses (e.g. for VAG)

To see the first pulses of a `.sub` file (level and duration in µs) without decoding:

```bash
python3 scripts/demod_sub_to_bits.py path/to/file.sub --encoding raw --with-durations
```

VAG Type 3/4 expects: first pulse **HIGH** ~500 µs, then LOW ~500 µs, repeated (preamble); after ≥41 such pairs, HIGH ~1000 µs then LOW ~500 µs (sync), then 3×750 µs, then data. If the first pulse is LOW or durations are outside 500±79/80, the decoder will not lock.

## flipper_replay.py

Replay test signals from a Flipper Zero one file at a time, to watch them arrive in KAT: each `.sub`
file is uploaded over the Flipper's USB CLI, announced with what KAT should decode from it, sent once
(`subghz tx_from_file`), then the script pauses (`--pause`, default 3 s) or waits for Enter (`--step`).

```bash
scripts/flipper_replay.py                    # every test file KAT hears when tuned to 433.92 MHz
scripts/flipper_replay.py --freq 315         # the 315 MHz ones
scripts/flipper_replay.py --step             # wait for Enter after each file
scripts/flipper_replay.py --only princeton   # files whose path contains "princeton"
scripts/flipper_replay.py --start 42         # resume at file 42 (the numbering of --list)
scripts/flipper_replay.py --list             # print the sequence and exit
scripts/flipper_replay.py IMPORTS/KIA        # a folder or file of your own
```

Defaults: `IMPORTS/` and the Flipper unit-test corpus under `REFERENCES/`, limited to the band KAT's
receiver covers at `--freq` (1.15 MHz below to 0.65 MHz above it): RAW recordings plus key files of
protocols the Flipper firmware encodes itself. Key files of ProtoPirate-only protocols (`Fiat type 0`,
`KIA/HYU V5`, `VAG`…) crash Momentum's `tx_from_file`, so they are skipped unless `--keys all`. Uploads go
to `/ext/subghz/kat_replay` and stay there for `--no-upload` reruns; `--clean` removes them at the end.
Standard library only; the user must be allowed to open the serial port (group `dialout`). Frames that
repeat across files (the unit-test `test_random_raw.sub` replays the others') show in KAT as duplicates,
not as new captures, unless `ignore_duplicates = false` in its config.
