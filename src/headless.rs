//! Headless decoding (`kat --decode <file|dir>...`): run Flipper `.sub` captures and IQ recordings
//! through the protocol registry without the TUI and print what decodes, one line per distinct
//! decode. Meant for scripting, for checking a capture collection, and as the input/output harness
//! for decoder work (the same paths the app uses: `.sub` RAW pairs → `process_signal_stream`, IQ →
//! [`RxPipeline`] → AM and FM pairs of every burst → `process_signal_stream`).
//!
//! Output (stable, `|`-separated, easy to grep or diff):
//!
//! ```text
//! <file> | <freq Hz> | <source> | <protocol> | x<count> | data=<hex>/<bits> sn= btn= cnt= crc= tx=
//! <file> | <freq Hz> | <source> | (none)
//! <file> | error: <message>
//! ```
//!
//! `<source>` is `raw` for a RAW (or BinRAW) `.sub`, `key` for a Flipper key file (Protocol/Key, no
//! RAW_Data), and `am`/`fm` for IQ recordings (which demodulated path decoded).
//!
//! A RAW file with damaged `RAW_Data` lines (`export::flipper::RawDamage`) is decoded as far as the
//! Flipper reads it; `kat: <file>: damaged file: …` on stderr says what was skipped.
//!
//! With `autobf` (config, on by default) an undecrypted PSA frame gets its key search here, in line:
//! the line ends ` key=BF1` / ` key=BF2` with the fields the key decrypts, or ` key=none` when no
//! key fits; a `PSA [unchecked]` frame (PSA's adaptive AM path) is printed only if its key is found.

use std::collections::BTreeMap;
use std::io::Read;
use std::path::{Path, PathBuf};

use crate::capture::RfModulation;
use crate::protocols::{DecodedSignal, FlipperKey, ProtocolRegistry};
use crate::radio::dsp::IqFormat;
use crate::radio::iq_file::IqFileSpec;
use crate::radio::pipeline::RxPipeline;
use crate::radio::preset::RfPreset;
use crate::radio::LevelDuration;
use crate::plural;

/// Options for `--decode`.
#[derive(Debug, Default, PartialEq)]
pub struct DecodeOptions {
    pub paths: Vec<PathBuf>,
    /// Centre frequency for IQ files (overrides the file name).
    pub freq: Option<u32>,
    /// Sample rate for IQ files (overrides the file name).
    pub rate: Option<u32>,
    /// Print every decode in stream order instead of one line per distinct decode.
    pub all: bool,
    /// Also print each IQ burst (time, length, SNR, carrier offset and frequency, deviation) and its
    /// pulses (stderr).
    pub verbose: bool,
}

/// One decode as printed.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct DecodeLine {
    pub source: &'static str,
    pub protocol: String,
    pub fields: String,
    /// The decode's frame (`DecodedSignal::data`).
    pub data: u64,
    /// The decode's `DecodedSignal::extra` (e.g. the Ford V1 (JLR) 8-byte enciphered payload).
    pub extra: Option<u64>,
}

/// Result of one file.
#[derive(Debug)]
pub struct FileResult {
    pub frequency: u32,
    /// Decodes in stream order.
    pub decodes: Vec<DecodeLine>,
}

/// The fields every decode line carries (same layout as the IMPORTS golden test).
pub fn fields(d: &DecodedSignal) -> String {
    let hex = |v: Option<u64>| v.map(|v| format!("{v:X}")).unwrap_or_else(|| "-".to_string());
    format!(
        "data={:X}/{}{} sn={} btn={} cnt={} crc={} tx={}",
        d.data,
        d.data_count_bit,
        d.extra.map(|e| format!(" extra={e:X}")).unwrap_or_default(),
        hex(d.serial.map(u64::from)),
        hex(d.button.map(u64::from)),
        hex(d.counter.map(u64::from)),
        u8::from(d.crc_valid),
        u8::from(d.encoder_capable),
    )
}

/// Maximum directory depth for `--decode` / CLI recursive file discovery.
const MAX_SCAN_DEPTH: usize = 32;

/// Files under `path` that `--decode` understands (.sub and IQ recordings), sorted; `path` itself
/// when it is a file.
pub fn collect_files(path: &Path) -> Vec<PathBuf> {
    collect_files_checked(path).0
}

/// [`collect_files`], and the folders under `path` it could not read (no permission, …): they
/// were skipped without a word, and `--decode` exited 0 on the files it never saw.
pub fn collect_files_checked(path: &Path) -> (Vec<PathBuf>, Vec<PathBuf>) {
    if path.is_file() {
        return (vec![path.to_path_buf()], Vec::new());
    }
    let mut unreadable = Vec::new();
    let mut out = Vec::new();
    let mut visited = std::collections::HashSet::new();
    let mut stack = vec![(path.to_path_buf(), 0usize)];
    while let Some((dir, depth)) = stack.pop() {
        if depth > MAX_SCAN_DEPTH {
            continue;
        }
        let canon = std::fs::canonicalize(&dir).unwrap_or_else(|_| dir.clone());
        if !visited.insert(canon) {
            continue;
        }
        let Ok(rd) = std::fs::read_dir(&dir) else {
            unreadable.push(dir);
            continue;
        };
        for entry in rd.flatten() {
            let p = entry.path();
            if p.is_dir() {
                stack.push((p, depth + 1));
            } else if is_decodable(&p) {
                out.push(p);
            }
        }
    }
    out.sort();
    unreadable.sort();
    (out, unreadable)
}

fn is_decodable(p: &Path) -> bool {
    let ext = p.extension().and_then(|e| e.to_str()).map(|e| e.to_ascii_lowercase());
    ext.as_deref() == Some("sub") || IqFormat::from_path(p).is_some()
}

/// IQ bursts: the receive path's protocols first, then all (`process_signal_stream_path`).
fn push_stream(reg: &mut ProtocolRegistry, pairs: &[LevelDuration], freq: u32, source: &'static str, out: &mut Vec<DecodeLine>) {
    let path = match source {
        "am" => Some(RfModulation::AM),
        "fm" => Some(RfModulation::FM),
        _ => None,
    };
    let auto = reg.auto_key_search();
    for (name, d, _) in reg.process_signal_stream_path(pairs, freq, path) {
        out.extend(line(auto, source, name, &d));
    }
}

/// A decode as printed; with `autobf`, after its key search ([crate::protocols::psa_auto_key_search]):
/// a recovered key gives the fields it decrypts and ` key=BF1`/` key=BF2`, a full miss ` key=none`,
/// and an unchecked frame without a key is left out. A frame met again reuses its result.
fn line(auto: bool, source: &'static str, name: String, d: &DecodedSignal) -> Option<DecodeLine> {
    use crate::protocols::PsaAutoKeySearch as Search;
    /// Searches already run, by (protocol, data, extra).
    type Done = std::collections::HashMap<(String, u64, Option<u64>), Search>;
    thread_local! {
        static DONE: std::cell::RefCell<Done> = Default::default();
    }
    let plain = |name: String, d: &DecodedSignal, note: &str| DecodeLine { source, protocol: name, fields: fields(d) + note, data: d.data, extra: d.extra };
    if !auto {
        return Some(plain(name, d, ""));
    }
    let key = (name.clone(), d.data, d.extra);
    let search = DONE.with(|done| done.borrow().get(&key).cloned()).unwrap_or_else(|| {
        let s = crate::protocols::psa_auto_key_search(&name, d);
        DONE.with(|done| done.borrow_mut().insert(key, s.clone()));
        s
    });
    match search {
        Search::NotNeeded => Some(plain(name, d, "")),
        Search::Recovered(found, label) => {
            Some(plain("PSA".to_string(), &found, &format!(" key={}", label.trim_start_matches("PSA "))))
        }
        Search::NotFound(_) => Some(plain(name, d, " key=none")),
        Search::Dropped => None,
    }
}

/// `.sub` files: Flipper-ARF's strict gate by the file's preset modulation.
fn push_stream_rf(
    reg: &mut ProtocolRegistry,
    pairs: &[LevelDuration],
    freq: u32,
    source: &'static str,
    rf: Option<RfModulation>,
    out: &mut Vec<DecodeLine>,
) {
    let auto = reg.auto_key_search();
    for (name, d, _) in reg.process_signal_stream_rf(pairs, freq, rf) {
        out.extend(line(auto, source, name, &d));
    }
}

/// Decode one `.sub` file (RAW pairs, or a key file's Protocol/Key through the protocol's own
/// waveform when KAT can rebuild it).
pub fn decode_sub(reg: &mut ProtocolRegistry, path: &Path) -> Result<FileResult, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let key: FlipperKey = match crate::export::flipper::parse_sub_content(&text).map_err(|e| format!("{e:#}"))? {
        crate::export::flipper::SubContent::Raw(sub) => {
            // A damaged file is still decoded (what the Flipper reads of it); the note goes to
            // stderr, so the decode lines keep their format.
            if let Some(damage) = &sub.damage {
                eprintln!("kat: {}: {damage}", path.display());
            }
            let pairs: Vec<LevelDuration> = sub.pairs.iter().map(|p| LevelDuration::new(p.level, p.duration_us)).collect();
            let mut decodes = Vec::new();
            let rf = sub.preset.as_ref().and_then(|p| p.rf());
            push_stream_rf(reg, &pairs, sub.frequency, "raw", rf, &mut decodes);
            return Ok(FileResult { frequency: sub.frequency, decodes });
        }
        crate::export::flipper::SubContent::Key(key) => key,
    };
    let mut decodes = Vec::new();
    let auto = reg.auto_key_search();
    match reg.decode_key(&key) {
        Some((name, d)) => decodes.extend(line(auto, "key", name, &d)),
        None => return Err(reg.key_refusal(&key)),
    }
    Ok(FileResult { frequency: key.frequency, decodes })
}

/// `--verbose` pulse dump: signed durations (µs), HIGH positive, like a Flipper RAW_Data line.
fn pulses(p: &[LevelDuration]) -> String {
    let v: Vec<String> = p
        .iter()
        .map(|x| if x.level { format!("{}", x.duration_us) } else { format!("-{}", x.duration_us) })
        .collect();
    v.join(" ")
}

/// Decode one IQ recording: every burst's AM and FM pairs (`verbose`: dump bursts to stderr).
pub fn decode_iq(
    reg: &mut ProtocolRegistry,
    path: &Path,
    freq: Option<u32>,
    rate: Option<u32>,
    verbose: bool,
) -> Result<FileResult, String> {
    let spec = IqFileSpec::resolve(path.to_path_buf(), freq, rate, 433_920_000)?;
    let offset = spec.target_hz as f64 - spec.centre_hz as f64;
    let mut pipeline = RxPipeline::new(spec.sample_rate, offset, spec.target_hz);
    let mut file = std::fs::File::open(path).map_err(|e| e.to_string())?;
    let mut buf = vec![0u8; 1 << 20];
    let mut decodes = Vec::new();
    let fs = spec.sample_rate as f64;
    let handle = |reg: &mut ProtocolRegistry, bursts: Vec<crate::radio::pipeline::Burst>, decodes: &mut Vec<DecodeLine>| {
        for b in bursts {
            if verbose {
                eprintln!(
                    "burst @{:.3}s {:.1} ms SNR {:.1} dB offset {:.1} kHz ({:.4} MHz) dev {} am={} fm={}",
                    b.start_sample as f64 / fs,
                    b.duration_us as f64 / 1e3,
                    b.snr_db,
                    b.offset_hz / 1e3,
                    (b.frequency as f64 + b.offset_hz as f64) / 1e6,
                    b.deviation_hz.map_or("-".to_string(), |d| format!("{:.1} kHz", d / 1e3)),
                    b.am.as_ref().map_or(0, Vec::len),
                    b.fm.as_ref().map_or(0, Vec::len),
                );
                for (tag, p) in [("am", &b.am), ("fm", &b.fm)] {
                    if let Some(p) = p {
                        eprintln!("  {tag}: {}", pulses(p));
                    }
                }
            }
            if let Some(p) = &b.am {
                push_stream(reg, p, b.frequency, "am", decodes);
            }
            if let Some(p) = &b.fm {
                push_stream(reg, p, b.frequency, "fm", decodes);
            }
        }
    };
    loop {
        let n = file.read(&mut buf).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        let bursts = pipeline.process(&buf[..n], spec.format);
        handle(reg, bursts, &mut decodes);
    }
    let bursts = pipeline.flush();
    handle(reg, bursts, &mut decodes);
    Ok(FileResult { frequency: spec.target_hz, decodes })
}

/// Decode any supported file.
pub fn decode_file(
    reg: &mut ProtocolRegistry,
    path: &Path,
    freq: Option<u32>,
    rate: Option<u32>,
    verbose: bool,
) -> Result<FileResult, String> {
    if IqFormat::from_path(path).is_some() {
        decode_iq(reg, path, freq, rate, verbose)
    } else if crate::export::has_extension(path, "fob") {
        Err(NO_FOB.to_string())
    } else {
        decode_sub(reg, path)
    }
}

/// Why `--decode` skips `.fob` files (they hold KAT's own decode, which the app re-runs on load).
const NO_FOB: &str = ".fob files are not decoded here; open them in the app with :load";

/// What `--decode` says about a folder without a file it reads.
fn nothing_to_decode(path: &Path) -> String {
    format!(
        "kat: {}: nothing to decode (--decode reads Flipper .sub files and .cs8 / .cu8 / .cf32 / .C8 / .C16 recordings; {NO_FOB})",
        path.display()
    )
}

/// Lines `--decode` prints for one file.
pub fn format_result(r: &Result<FileResult, String>, path: &Path, all: bool) -> Vec<String> {
    let shown = path.display();
    match r {
        Err(e) => vec![format!("{shown} | error: {e}")],
        Ok(r) if r.decodes.is_empty() => vec![format!("{shown} | {} | - | (none)", r.frequency)],
        Ok(r) if all => r
            .decodes
            .iter()
            .map(|d| format!("{shown} | {} | {} | {} | {}", r.frequency, d.source, d.protocol, d.fields))
            .collect(),
        Ok(r) => {
            // One line per distinct decode, in order of first appearance.
            let mut order: Vec<&DecodeLine> = Vec::new();
            let mut counts: BTreeMap<&DecodeLine, usize> = BTreeMap::new();
            for d in &r.decodes {
                let c = counts.entry(d).or_insert(0);
                if *c == 0 {
                    order.push(d);
                }
                *c += 1;
            }
            order
                .into_iter()
                .map(|d| format!("{shown} | {} | {} | {} | x{} | {}", r.frequency, d.source, d.protocol, counts[d], d.fields))
                .collect()
        }
    }
}

/// `kat --decode`: print the decodes of every file; returns the process exit code (0 when every
/// file was read, 1 when any failed or a folder held nothing to decode).
pub fn run(opts: &DecodeOptions) -> i32 {
    load_keystores();
    let mut reg = ProtocolRegistry::new();
    reg.set_auto_key_search(crate::storage::autobf_setting());
    decode_paths(&mut reg, opts)
}

/// [`run`] after the user's configuration is read (the keystore, the `autobf` setting). The tests
/// call this one: they share a process and with it the keystore, and the user's own keys in it
/// change what the keystore-dependent tests decode.
fn decode_paths(reg: &mut ProtocolRegistry, opts: &DecodeOptions) -> i32 {
    let mut failed = false;
    // A missing path is a bad argument (exit 2, as --help says and --keeloq-bf / --iq do); the
    // other paths are still decoded.
    let mut missing = false;
    for root in &opts.paths {
        if !root.exists() {
            println!("{} | error: no such file or directory", root.display());
            missing = true;
            continue;
        }
        let (files, unreadable) = collect_files_checked(root);
        for dir in &unreadable {
            println!("{} | error: cannot read the folder", dir.display());
            failed = true;
        }
        if files.is_empty() {
            // An empty folder (or one of .fob files) used to print nothing and exit 0.
            eprintln!("{}", nothing_to_decode(root));
            failed = true;
        }
        for path in files {
            let r = decode_file(reg, &path, opts.freq, opts.rate, opts.verbose);
            failed |= r.is_err();
            for line in format_result(&r, &path, opts.all) {
                println!("{line}");
            }
        }
    }
    if missing {
        2
    } else {
        i32::from(failed)
    }
}

/// The embedded keys and the user's saved keys (`keeloq_mfcodes_user`, `hitag2_keys.txt`, the FAAC
/// seeds, JLR, Audi, BMW and PSA keys) and remote tags, before any decode. Never from a test
/// (see [`decode_paths`]).
fn load_keystores() {
    crate::protocols::keys::load_keystore_from_embedded();
    if let Some(dir) = crate::storage::resolve_config_dir() {
        for msg in [
            crate::keystore::load_user_keystore(&dir),
            // The HiTag2 keys "Recover key (HiTag2)" saved (the TUI loads them at startup too):
            // without them `--decode` / `--emit-next` replayed a recovered remote's captures.
            crate::protocols::hitag2_keys::load(&dir),
            // The remotes tagged in the app: a Nissan tag changes the button codes and the key
            // schedule `--emit-next` signs a Fiat V1 frame with.
            crate::protocols::remote_tags::load(&dir),
            crate::keystore::load_faac_slh_seeds(&dir),
            crate::keystore::load_jlr_keys(&dir),
            crate::keystore::load_audi_bcm2_keys(&dir),
            crate::keystore::load_bmw_cas3_keys(&dir),
            crate::keystore::load_bmw_cas4_keys(&dir),
            crate::keystore::load_psa_bsi_key(&dir),
            crate::keystore::load_psa_2button_key(&dir),
        ]
        .into_iter()
        .flatten()
        {
            eprintln!("{msg}");
        }
    }
}

/// `kat --keeloq-bf`: recover a magic-serial KeeLoq manufacturer key from captures of one remote.
#[derive(Debug, Default, PartialEq)]
pub struct KeeloqBfOptions {
    pub paths: Vec<PathBuf>,
    /// Centre frequency / sample rate for IQ files (override the file name).
    pub freq: Option<u32>,
    pub rate: Option<u32>,
    /// Learning types to search, in order (Auto: 6, 7).
    pub types: Vec<u32>,
    /// Append the best key to the user keystore (`keeloq_mfcodes_user`).
    pub save: bool,
}

/// Parse `--type`: `auto`, or learning types 6, 7, 8 (comma separated).
pub fn parse_bf_types(v: &str) -> Result<Vec<u32>, String> {
    if v.eq_ignore_ascii_case("auto") {
        return Ok(crate::protocols::keeloq_bf::AUTO_TYPES.to_vec());
    }
    v.split(',')
        .map(|t| match t.trim() {
            "6" | "7" | "8" => Ok(t.trim().parse().unwrap()),
            _ => Err(format!("invalid --type {v}: auto, 6, 7 or 8 (magic serial 1, 2, 3)")),
        })
        .collect()
}

/// The KeeLoq frames of the files (one per hop code, in file order), with where each came from.
fn keeloq_frames(opts: &KeeloqBfOptions) -> Vec<(crate::protocols::keeloq_bf::Frame, String)> {
    let mut reg = ProtocolRegistry::new();
    let mut frames: Vec<(crate::protocols::keeloq_bf::Frame, String)> = Vec::new();
    for root in &opts.paths {
        for path in collect_files(root) {
            match decode_file(&mut reg, &path, opts.freq, opts.rate, false) {
                Ok(r) => {
                    // KeeLoq frames, and HCS361 / HCS362 frames (the same code word in their first 64 bits).
                    for d in r.decodes.iter().filter(|d| d.protocol.starts_with("KeeLoq") || crate::protocols::is_keeloq_chip(&d.protocol)) {
                        let f = crate::protocols::keeloq_bf::Frame::from_data(d.data);
                        if !frames.iter().any(|(g, _)| g.hop == f.hop) {
                            frames.push((f, format!("{} ({})", path.display(), d.protocol)));
                        }
                    }
                }
                Err(e) => eprintln!("{}: {e}", path.display()),
            }
        }
    }
    frames
}

/// The line `kat --keeloq-bf` prints when its search changes engine: the GPU's name once it runs
/// (the search brings it up on a watched thread of its own), and why the CPU took over and from
/// where (`cpu_from_pct` % of the search), or how fast the two are when it took over for that.
fn engine_line(engine: u8, cpu_from_pct: u64, rates: crate::protocols::key_search::Rates) -> Option<String> {
    use crate::protocols::key_search::{ENGINE_CPU_FASTER, ENGINE_CPU_GPU_FAILED, ENGINE_CPU_GPU_STALLED, ENGINE_GPU};
    let from = match cpu_from_pct {
        0 => "from the start".to_string(),
        pct => format!("from {pct}%"),
    };
    match engine {
        ENGINE_GPU => {
            #[cfg(feature = "gpu")]
            let name = crate::gpu::description_if_up();
            #[cfg(not(feature = "gpu"))]
            let name: Option<String> = None;
            Some(format!("GPU: {}", name.unwrap_or_else(|| "running".to_string())))
        }
        ENGINE_CPU_GPU_STALLED => Some(format!("The GPU stopped responding: the CPU goes on {from}")),
        ENGINE_CPU_GPU_FAILED => Some(format!("The GPU failed: the CPU goes on {from}")),
        ENGINE_CPU_FASTER => {
            let (cpu, gpu) = (rates.cpu.unwrap_or_default() / 1e6, rates.gpu.unwrap_or_default() / 1e6);
            Some(format!("The CPU is faster here ({cpu:.0} M keys/s, the GPU {gpu:.0}): it does the rest"))
        }
        _ => None,
    }
}

/// Run `kat --keeloq-bf`; the exit status is 0 when a key was found.
pub fn keeloq_bf(opts: &KeeloqBfOptions) -> i32 {
    use crate::protocols::keeloq_bf::{self as bf, Control, Outcome};
    use std::sync::atomic::Ordering;
    load_keystores();
    let frames = keeloq_frames(opts);
    let Some(serial) = frames.iter().map(|(f, _)| f.serial()).max_by_key(|&s| frames.iter().filter(|(f, _)| f.serial() == s).count()) else {
        eprintln!("No KeeLoq frames in the given files");
        return 1;
    };
    let group: Vec<bf::Frame> = frames.iter().filter(|(f, _)| f.serial() == serial).map(|(f, _)| *f).collect();
    println!("Remote {serial:07X}: {} capture{}", group.len(), plural(group.len()));
    for (f, from) in frames.iter().filter(|(f, _)| f.serial() == serial) {
        println!("  btn {:X} hop {:08X}  {from}", f.fix >> 28, f.hop);
    }
    let others = frames.len() - group.len();
    if others > 0 {
        println!("  ({others} frame{} of other remotes left out)", plural(others));
    }
    if let Err(e) = bf::check_input(&group, &opts.types) {
        eprintln!("Cannot search: {e}");
        return 1;
    }
    let presses = group.len();
    let ctl = std::sync::Arc::new(Control::default());
    let worker = std::sync::Arc::clone(&ctl);
    let types = opts.types.clone();
    let job = std::thread::spawn(move || bf::search(&group, &types, &worker));
    let start = std::time::Instant::now();
    eprintln!("Searching type{} {:?} on {} threads…", plural(opts.types.len()), opts.types, std::thread::available_parallelism().map_or(1, |n| n.get()));
    // The `\r` progress line only on a terminal: in a log file or a pipe it piles up as one
    // endless line.
    let progress = std::io::IsTerminal::is_terminal(&std::io::stderr());
    // The engine the search runs on, and when and where its phase began: the rate is measured
    // within it (a CPU that took over from a GPU is not credited with the GPU's speed).
    let mut phase = (crate::protocols::key_search::ENGINE_CPU, start, 0u64);
    while !job.is_finished() {
        std::thread::sleep(std::time::Duration::from_millis(500));
        let (tested, total) = (ctl.tested.load(Ordering::Relaxed), ctl.total.load(Ordering::Relaxed).max(1));
        let engine = ctl.engine.load(Ordering::Relaxed);
        if engine != phase.0 {
            phase = (engine, std::time::Instant::now(), tested);
            let rates = *ctl.rates();
            if let Some(line) = engine_line(engine, ctl.cpu_from.load(Ordering::Relaxed) * 100 / total, rates) {
                if progress {
                    eprintln!();
                }
                eprintln!("{line}");
            }
        }
        if !progress {
            continue;
        }
        let secs = phase.1.elapsed().as_secs_f64().max(0.001);
        let rate = tested.saturating_sub(phase.2) as f64 / secs;
        let eta = if rate > 0.0 { (total - tested.min(total)) as f64 / rate } else { 0.0 };
        eprint!("\r  {:5.1}%  {:6.0} M keys/s  ETA {:>5.0} s ", tested as f64 * 100.0 / total as f64, rate / 1e6, eta);
    }
    if progress {
        eprintln!();
    }
    match job.join() {
        Ok(Outcome::Found(found)) => {
            for (i, c) in found.iter().enumerate() {
                let counters: Vec<String> = c.counters.iter().map(|n| format!("{n:04X}")).collect();
                println!("{} type {} key {:016X}  counters {}", if i == 0 { "Found" } else { "  also" }, c.learning, c.man_key, counters.join(" "));
            }
            if found.len() > 1 {
                println!("{} keys decrypt every capture; the first has the closest counters. A further capture would tell them apart.", found.len());
            }
            if found.len() == 1 && !bf::confirmed(&found, presses) {
                println!("Two presses can fit a wrong key too: a third press of the remote tells whether this is its key.");
            }
            if opts.save && !bf::confirmed(&found, presses) {
                // Two captures can match a wrong key as well as the real one: none is saved until
                // another press tells.
                let why = if found.len() > 1 { "more than one key fits" } else { "two presses are not enough to be sure of a key" };
                println!("Not saved: {why}. Capture another press of the remote and search again.");
                return 1;
            }
            if opts.save {
                let best = &found[0];
                let name = format!("BF_{serial:07X}");
                match crate::storage::resolve_config_dir()
                    .ok_or_else(|| "no config directory".to_string())
                    .and_then(|d| crate::keystore::append_user_key(&d, &name, best.learning, best.man_key).map_err(|e| e.to_string()))
                {
                    Ok(path) => println!("Saved as {name} in {}", path.display()),
                    Err(e) => {
                        eprintln!("Could not save the key: {e}");
                        return 1;
                    }
                }
            }
            0
        }
        Ok(Outcome::NotFound) => {
            println!("No key found ({} keys tried in {:.0} s)", ctl.tested.load(Ordering::Relaxed), start.elapsed().as_secs_f64());
            1
        }
        Ok(Outcome::Cancelled) => {
            eprintln!("Search cancelled");
            1
        }
        Err(panic) => {
            // A worker panic used to end with exit status 1 and no word.
            let why = panic
                .downcast_ref::<&str>()
                .map(|s| s.to_string())
                .or_else(|| panic.downcast_ref::<String>().cloned())
                .unwrap_or_else(|| "no message".to_string());
            eprintln!("kat: the key search failed ({why}); please report this with the captures used");
            1
        }
    }
}

/// `kat --jlr-recover`: recover the car key of a Ford V1 (JLR) keyless fob from captured button presses
/// (the key is only 32-bit effective; see `docs/ford_v1_jlr.md`).
#[derive(Debug, Default, PartialEq)]
pub struct JlrRecoverOptions {
    pub paths: Vec<PathBuf>,
    pub freq: Option<u32>,
    pub rate: Option<u32>,
    /// Append the recovered key to `jlr_keys` so KAT can then decode/send for this fob.
    pub save: bool,
    /// Print the recovered key bytes (off by default: the key is a vehicle secret).
    pub show: bool,
}

/// The distinct Ford V1 (JLR) presses in the files: (folded ID, 8-byte payload), with where each came
/// from. `data` low 16 bits are the folded ID; `extra` is the enciphered payload.
fn jlr_presses(opts: &JlrRecoverOptions) -> Vec<((u16, [u8; 8]), String)> {
    let mut reg = ProtocolRegistry::new();
    let mut out: Vec<((u16, [u8; 8]), String)> = Vec::new();
    for root in &opts.paths {
        for path in collect_files(root) {
            match decode_file(&mut reg, &path, opts.freq, opts.rate, false) {
                Ok(r) => {
                    for d in r.decodes.iter().filter(|d| d.protocol == crate::protocols::ford_v1_jlr_name()) {
                        let Some(extra) = d.extra else { continue };
                        let press = (d.data as u16, extra.to_be_bytes());
                        if !out.iter().any(|(p, _)| *p == press) {
                            out.push((press, path.display().to_string()));
                        }
                    }
                }
                Err(e) => eprintln!("{}: {e}", path.display()),
            }
        }
    }
    out
}

/// Run `kat --jlr-recover`; exit status 0 when a unique key was recovered.
pub fn jlr_recover(opts: &JlrRecoverOptions) -> i32 {
    use crate::protocols::jlr;
    load_keystores();
    let all = jlr_presses(opts);
    if all.is_empty() {
        eprintln!("No Ford V1 (JLR) frames in the given files");
        return 1;
    }
    // The fob with the most distinct presses (frames of other fobs are left out).
    let folded = all
        .iter()
        .map(|((f, _), _)| *f)
        .max_by_key(|&f| all.iter().filter(|((g, _), _)| *g == f).count())
        .unwrap();
    let group: Vec<((u16, [u8; 8]), &str)> = all.iter().filter(|((f, _), _)| *f == folded).map(|(p, s)| (*p, s.as_str())).collect();
    let presses: Vec<(u16, [u8; 8])> = group.iter().map(|(p, _)| *p).collect();
    println!("Fob (folded ID {folded:04X}): {} distinct press{}", presses.len(), if presses.len() == 1 { "" } else { "es" });
    for (_, from) in &group {
        println!("  {from}");
    }
    let others = all.len() - group.len();
    if others > 0 {
        println!("  ({others} press{} of other fobs left out)", if others == 1 { "" } else { "es" });
    }
    if presses.len() < 2 {
        println!("Need at least two different presses of one fob to pin the key uniquely.");
        return 1;
    }
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    eprintln!("Searching 2^32 keys on {threads} thread{}…", plural(threads));
    let start = std::time::Instant::now();
    let found = jlr::recover(&presses);
    eprintln!("swept 2^32 in {:.0} s", start.elapsed().as_secs_f64());
    match found.as_slice() {
        [] => {
            println!(
                "No key found: nothing in the 32-bit key space fits fob {folded:04X}'s presses. This car most likely uses a full-entropy key (2016 and newer, Hitag-Pro / ID49), which cannot be recovered from radio captures — it lives only in the module's memory dump. (If you captured more than one remote, record a single fob and retry.)"
            );
            1
        }
        [key] => {
            let p = jlr::key_matches(&presses, key).unwrap();
            let btn = jlr::button_name(p.button).map(str::to_string).unwrap_or_else(|| format!("button 0x{:02X}", p.button));
            println!("Recovered the car key for fob {:08X} (last press: {btn}, counter {:06X}).", p.id, p.counter);
            if opts.show {
                let hex: String = key.iter().map(|b| format!("{b:02X}")).collect();
                println!("key {hex}");
            } else {
                println!("(key not shown — it is a vehicle secret; re-run with --show to print it, or --save to store it)");
            }
            if opts.save {
                let name = format!("fob {:08X}", p.id);
                match crate::storage::resolve_config_dir()
                    .ok_or_else(|| "no config directory".to_string())
                    .and_then(|d| crate::keystore::append_jlr_key(&d, &name, key).map_err(|e| e.to_string()))
                {
                    Ok(path) => println!("Saved to {}", path.display()),
                    Err(e) => {
                        eprintln!("Could not save the key: {e}");
                        return 1;
                    }
                }
            }
            0
        }
        more => {
            println!("{} candidate keys fit these presses; capture another press to disambiguate.", more.len());
            1
        }
    }
}

/// `kat --faac-seed-bf`: recover a FAAC SLH remote's 32-bit seed from captured frames, then (with
/// `--save`) write a Flipper key file carrying the seed so `--emit-next` can roll the counter.
#[derive(Debug, Default, PartialEq)]
pub struct FaacSeedOptions {
    pub paths: Vec<PathBuf>,
    pub freq: Option<u32>,
    pub rate: Option<u32>,
    /// Write a key file (with the recovered Seed) to `faac_<serial>.sub` in the current directory.
    pub save: bool,
    /// Print the recovered seed (off by default: it clones the remote).
    pub show: bool,
}

/// The distinct Faac SLH frames in the files: (64-bit data, source path).
fn faac_frames(opts: &FaacSeedOptions) -> Vec<(u64, String)> {
    let mut reg = ProtocolRegistry::new();
    let mut out: Vec<(u64, String)> = Vec::new();
    for root in &opts.paths {
        for path in collect_files(root) {
            match decode_file(&mut reg, &path, opts.freq, opts.rate, false) {
                Ok(r) => {
                    for d in r.decodes.iter().filter(|d| d.protocol == "Faac SLH") {
                        if !out.iter().any(|(x, _)| *x == d.data) {
                            out.push((d.data, path.display().to_string()));
                        }
                    }
                }
                Err(e) => eprintln!("{}: {e}", path.display()),
            }
        }
    }
    out
}

/// Run `kat --faac-seed-bf`; exit status 0 when a unique seed was recovered (or a programming
/// frame gave it outright).
pub fn faac_seed(opts: &FaacSeedOptions) -> i32 {
    use crate::protocols::faac_slh;
    load_keystores();
    let all = faac_frames(opts);
    if all.is_empty() {
        eprintln!("No Faac SLH frames in the given files");
        return 1;
    }
    // A programming frame carries the seed in the clear — no search needed.
    if let Some((data, from)) = all.iter().find(|(d, _)| faac_slh::programming_seed(*d).is_some()) {
        let (seed, m) = faac_slh::programming_seed(*data).unwrap();
        println!("Programming frame in {from}: the seed is in the clear (mCnt {m:#04X}).");
        if opts.show {
            println!("seed {seed:08X}");
        } else {
            println!("(seed not shown — it clones the remote; re-run with --show, or --save to store it)");
        }
        if !opts.save {
            return 0;
        }
        // The seed is saved for a serial, which a programming frame does not carry: the remote's
        // is the one of the frames here that the seed decrypts (--save used to be ignored).
        let normal = all.iter().map(|(d, _)| *d).filter(|&d| faac_slh::programming_seed(d).is_none() && faac_slh::frame_ok(d, seed));
        return match normal.max_by_key(|&d| faac_slh::frame_counter(d, seed).unwrap_or(0)) {
            Some(newest) => save_faac_seed(newest, seed),
            None => {
                eprintln!("Not saved: a programming frame does not carry the remote's serial. Give a capture of a normal press of the remote too.");
                1
            }
        };
    }
    // Group normal frames by serial; take the fob with the most distinct frames.
    let serial = |d: u64| ((d >> 32) as u32) >> 4;
    let target = all
        .iter()
        .map(|(d, _)| serial(*d))
        .max_by_key(|&s| all.iter().filter(|(d, _)| serial(*d) == s).count())
        .unwrap();
    let group: Vec<(u64, &str)> = all.iter().filter(|(d, _)| serial(*d) == target).map(|(d, s)| (*d, s.as_str())).collect();
    let frames: Vec<u64> = group.iter().map(|(d, _)| *d).collect();
    println!("Fob (serial {target:07X}): {} distinct frame{}", frames.len(), plural(frames.len()));
    for (_, from) in &group {
        println!("  {from}");
    }
    let others = all.len() - group.len();
    if others > 0 {
        println!("  ({others} frame{} of other fobs left out)", plural(others));
    }
    if frames.len() < 3 {
        // Two frames leave about 256 seeds that pass the 12-bit check by chance over 2^32, so a
        // two-frame search cannot pin the seed; three bring that to ~6%, four to ~1e-5.
        println!("Need at least three different frames of one fob to pin the seed (four or more to be sure).");
        return 1;
    }
    let total = frames.len();
    let min_match = ((total * 80 + 99) / 100).max(2); // threshold 80%, at least 2 frames
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    eprintln!("Searching 2^32 seeds on {threads} thread{} (need {min_match}/{total} frames)…", plural(threads));
    let start = std::time::Instant::now();
    let found = faac_slh::recover_seed(&frames, min_match);
    eprintln!("swept 2^32 in {:.0} s", start.elapsed().as_secs_f64());
    let Some((seed, matched)) = found else {
        println!("No seed found: the best candidate matched fewer than {min_match}/{total} frames. The frames may be from more than one fob, the FAAC_SLH key may not be in the keystore, or the captures are not genuine SLH frames.");
        return 1;
    };
    // Per-frame report: a 'BAD' frame is a corrupted capture (the search tolerated it).
    for (i, (d, _)) in group.iter().enumerate() {
        let cnt = faac_slh::frame_counter(*d, seed).unwrap_or(0);
        let tag = if faac_slh::frame_ok(*d, seed) { "OK " } else { "BAD" };
        println!("  frame #{i:<2} {tag}  cnt={cnt}");
    }
    // Newest *valid* frame drives the next code (never build on a corrupted one).
    let newest = group
        .iter()
        .filter(|(d, _)| faac_slh::frame_ok(*d, seed))
        .max_by_key(|(d, _)| faac_slh::frame_counter(*d, seed).unwrap_or(0))
        .map(|(d, _)| *d)
        .unwrap_or(frames[0]);
    let cnt = faac_slh::frame_counter(newest, seed).unwrap_or(0);
    println!("Recovered the seed for serial {target:07X}: {matched}/{total} frames match (newest counter {cnt:#X}).");
    if total < 4 {
        println!("  Note: with {total} frames a wrong seed can fit by chance (~6% at 3). Confirm the counters above run in sequence, or capture another press and re-run to be sure.");
    }
    if opts.show {
        println!("seed {seed:08X}");
    } else {
        println!("(seed not shown — it clones the remote; re-run with --show, or --save to store a key file)");
    }
    if opts.save {
        return save_faac_seed(newest, seed);
    }
    0
}

/// `--save`: the seed of the remote that sent `frame` (which it decrypts), in the user's seed file and
/// in a key file for `--emit-next`. The exit status.
fn save_faac_seed(frame: u64, seed: u32) -> i32 {
    use crate::protocols::faac_slh;
    let serial = ((frame >> 32) as u32) >> 4;
    // Persist the seed BY SERIAL so KAT auto-decodes and replays this remote's future presses
    // without re-running the search (loaded at startup; see keystore::load_faac_slh_seeds).
    match crate::storage::resolve_config_dir()
        .ok_or_else(|| "no config directory".to_string())
        .and_then(|d| crate::keystore::append_faac_slh_seed(&d, serial, seed, "").map_err(|e| e.to_string()))
    {
        Ok(p) => println!("Saved seed for serial {serial:07X} to {} — future presses of this remote become replayable in KAT (restart KAT to load).", p.display()),
        Err(e) => {
            eprintln!("Could not save the seed: {e}");
            return 1;
        }
    }
    // Also drop a Flipper key file for immediate use with --emit-next.
    let Some(k) = faac_slh::seeded_key(frame, seed) else {
        eprintln!("Could not build a key file for the recovered seed.");
        return 1;
    };
    let out = PathBuf::from(format!("faac_{serial:07X}.sub"));
    match std::fs::write(&out, k.to_text()) {
        Ok(()) => println!("Saved {} — roll it forward with: kat --emit-next {}", out.display(), out.display()),
        Err(e) => {
            eprintln!("Could not save the key file: {e}");
            return 1;
        }
    }
    0
}

/// `kat --emit-next`: write the next rolling code of a decoded remote as a transmittable RAW `.sub`.
/// KAT decodes the capture, advances the counter by one (per code), re-encrypts with the fob's own
/// key, then decodes the frame it built back and only writes a file whose own checksum and button
/// are right — so a captured, single-use code becomes a fresh one the receiver has not seen.
#[derive(Debug, Default, PartialEq)]
pub struct EmitNextOptions {
    pub paths: Vec<PathBuf>,
    /// Output path (one code) or base name (several): with more than one code the counter is added
    /// before the extension. Default: `<input>.next.sub` beside the input.
    pub out: Option<PathBuf>,
    /// Button to send as a generic code (1 = lock/first, 2 = unlock/second, 4 = trunk, 8 = panic);
    /// None keeps the captured button.
    pub button: Option<u8>,
    /// How many successive codes to write (each the previous + 1). Default 1.
    pub count: usize,
    pub freq: Option<u32>,
    pub rate: Option<u32>,
}

/// `--button` names → the generic button code KAT's encoders take (`map_button`). A bare number
/// (`3`, `0x0A`) is passed through unchanged for a protocol's own code.
pub fn parse_button(s: &str) -> Result<u8, String> {
    let t = s.trim().to_ascii_lowercase();
    Ok(match t.as_str() {
        "lock" => 0x01,
        "unlock" => 0x02,
        "trunk" | "boot" => 0x04,
        "panic" => 0x08,
        _ => {
            let n = t.strip_prefix("0x").map(|h| u16::from_str_radix(h, 16)).unwrap_or_else(|| t.parse::<u16>());
            let n = n.map_err(|_| format!("unknown button {s:?} (lock, unlock, trunk, panic, or a code like 3 or 0x0A)"))?;
            u8::try_from(n).map_err(|_| format!("button code {s} out of range (0-255)"))?
        }
    })
}

/// A capture decoded for `--emit-next`: the protocol, its decoded signal, the frequency it was
/// heard on, the preset it was recorded with (the output's channel, see [emit_preset]) and the
/// remote's bit clock as the protocol measures it from the recording (None for a key file), so the
/// written code goes out at the remote's own timing, as "Send next code" sends it.
struct EmitSource {
    name: String,
    decoded: DecodedSignal,
    frequency: u32,
    preset: Option<RfPreset>,
    clock: Option<f32>,
}

/// The preset the output `.sub` carries: the capture's own, as `.sub` export writes it (verbatim,
/// unless the protocol is FSK only and it was recorded with OOK), else the protocol's — never a
/// blanket OOK650, which would send an FM remote's code OOK.
fn emit_preset(src: &EmitSource) -> RfPreset {
    crate::radio::preset::choose_export_preset(
        src.preset.as_ref(),
        None,
        crate::protocols::protocol_info(&src.name).map(|i| i.presets),
    )
}

/// Decode a `.sub` (key or RAW) to the one remote whose next code we can build.
fn emit_source(reg: &mut ProtocolRegistry, path: &Path) -> Result<EmitSource, String> {
    if IqFormat::from_path(path).is_some() {
        return Err("--emit-next reads a Flipper .sub capture (decode an IQ recording first)".to_string());
    }
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    match crate::export::flipper::parse_sub_content(&text).map_err(|e| format!("{e:#}"))? {
        crate::export::flipper::SubContent::Raw(sub) => {
            if let Some(damage) = &sub.damage {
                eprintln!("kat: {}: {damage}", path.display());
            }
            let pairs: Vec<LevelDuration> = sub.pairs.iter().map(|p| LevelDuration::new(p.level, p.duration_us)).collect();
            let rf = sub.preset.as_ref().and_then(|p| p.rf());
            let decoded: Vec<(String, DecodedSignal)> = reg
                .process_signal_stream_rf(&pairs, sub.frequency, rf)
                .into_iter()
                .map(|(n, d, _)| (n, d))
                .filter(|(n, _)| reg.get(n).is_some_and(|p| p.supports_encoding()))
                .collect();
            // The first remote decoded is the one the capture is of. A capture often holds several
            // of its presses (a fob pressed ten times): build on the newest, the counter the car saw
            // last — the next code after an older press is one the remote itself has already sent.
            let (name, serial) = decoded
                .first()
                .map(|(n, d)| (n.clone(), d.serial))
                .ok_or("no remote KAT can resend decoded from this RAW capture")?;
            let own: Vec<&DecodedSignal> =
                decoded.iter().filter(|(n, d)| *n == name && d.serial == serial).map(|(_, d)| d).collect();
            // Build on the newest code the remote sent that KAT can actually resend: the newest
            // `encoder_capable` decode, else the newest of all (emit_one then reports why it can't).
            // Matters when the last decode of a remote is one KAT does not resend but an earlier one
            // is — a JLR V2 capture ends on a read-only "release" frame after the button press.
            let newest = own.iter().rev().find(|d| d.encoder_capable).or_else(|| own.last());
            let mut d = (*newest.expect("the first decode is its own")).clone();
            // A PSA TEA frame decodes undecrypted (no serial); with autobf on, recover its key in
            // line — the brute force `--decode` runs in `decode_one` — so it is encoder-capable and
            // its next code can be built. XOR/older/non-PSA come back `NotNeeded`, unchanged.
            if reg.auto_key_search() {
                if let crate::protocols::PsaAutoKeySearch::Recovered(found, _) =
                    crate::protocols::psa_auto_key_search(&name, &d)
                {
                    d = found;
                }
            }
            let mut codes: Vec<(u64, Option<u64>)> = own.iter().map(|d| (d.data, d.extra)).collect();
            codes.dedup();
            if codes.len() > 1 {
                eprintln!(
                    "kat: {}: {} codes of this remote in the capture; building on the newest{}",
                    path.display(),
                    codes.len(),
                    d.counter.map_or(String::new(), |c| format!(" (cnt={c:X})")),
                );
            }
            let clock = reg.get(&name).and_then(|p| p.tx_clock(&d, &pairs));
            Ok(EmitSource { name, decoded: d, frequency: sub.frequency, preset: sub.preset, clock })
        }
        crate::export::flipper::SubContent::Key(key) => {
            let (name, d) = reg.decode_key(&key).ok_or_else(|| reg.key_refusal(&key))?;
            Ok(EmitSource { name, decoded: d, frequency: key.frequency, preset: key.rf_preset(), clock: None })
        }
    }
}

/// Write pulses as a transmittable Flipper RAW `.sub` on the capture's channel and preset.
fn write_raw_sub(path: &Path, frequency: u32, preset: &RfPreset, pulses: &[LevelDuration]) -> Result<(), String> {
    let mut lines = vec![
        "Filetype: Flipper SubGhz RAW File".to_string(),
        "Version: 1".to_string(),
        format!("Frequency: {frequency}"),
    ];
    lines.extend(crate::export::flipper::preset_lines(preset));
    lines.push("Protocol: RAW".to_string());
    let vals: Vec<i64> = pulses.iter().map(|p| if p.level { p.duration_us as i64 } else { -(p.duration_us as i64) }).collect();
    for chunk in vals.chunks(512) {
        lines.push(format!("RAW_Data: {}", chunk.iter().map(i64::to_string).collect::<Vec<_>>().join(" ")));
    }
    std::fs::write(path, lines.join("\n") + "\n").map_err(|e| e.to_string())
}

/// Output path for code `i` of `count`: the given path (or `<input>.next.sub`), with ` (cnt N)`
/// before the extension when more than one code is written.
fn emit_out_path(input: &Path, out: &Option<PathBuf>, i: usize, count: usize) -> PathBuf {
    let base = out.clone().unwrap_or_else(|| {
        let stem = input.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "code".to_string());
        input.with_file_name(format!("{stem}.next.sub"))
    });
    if count <= 1 {
        return base;
    }
    let ext = base.extension().map(|e| e.to_string_lossy().into_owned()).unwrap_or_else(|| "sub".to_string());
    let stem = base.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "code".to_string());
    base.with_file_name(format!("{stem} (cnt {i}).{ext}"))
}

/// The remote's own name for a button code ("Lock", "Unlock", …), or a hex fallback, for the
/// human-readable `--emit-next` lines: as the frame type of the remote's capture `frame` numbers it
/// (`capture_button_name`: PSA's XOR, BF1 and BF2 frames each their own way).
fn btn_label(protocol: &str, frame: &DecodedSignal, button: Option<u8>) -> String {
    match button {
        Some(b) => crate::protocols::capture_button_name(protocol, b, frame.data, frame.extra, frame.serial)
            .map(|s| s.to_string())
            .unwrap_or_else(|| format!("button 0x{b:02X}")),
        None => "no button".to_string(),
    }
}

/// Adjacent pulses of the same level coalesced into one, as a demodulator — and the transmitting
/// hardware — sees them. KAT's encoders emit reference-faithful trains that can abut same-level
/// cells, so this is the form to decode an upload back in (mirrors `app::tx`'s on-air merge).
fn merge_levels(pulses: &[LevelDuration]) -> Vec<LevelDuration> {
    let mut out: Vec<LevelDuration> = Vec::with_capacity(pulses.len());
    for p in pulses {
        match out.last_mut() {
            Some(last) if last.level == p.level => last.duration_us = last.duration_us.saturating_add(p.duration_us),
            _ => out.push(*p),
        }
    }
    out
}

/// Whether `got` is the counter of the press after `from`, a press moving it by `step` (down when
/// negative, as Chrysler's and Toyota's): `from + step`, going round at the end of the protocol's
/// counter. That end can come before KAT's 16 bits (Hay21's counter has 4 bits, Renault V0's 8, JLR
/// V2's 15): the code after a full one was refused.
fn is_next_counter(from: u16, step: i32, got: u16) -> bool {
    let (next, got) = (i32::from(from) + step, i32::from(got));
    // Past the end, the counter is off by its size: a power of two.
    let size = (next - got).unsigned_abs();
    let past_the_end = if step < 0 { next < 0 } else { got < step };
    next == got || (past_the_end && size.is_power_of_two() && size >= 1 << 4)
}

/// Emit `count` successive codes for one input file.
fn emit_one(reg: &mut ProtocolRegistry, path: &Path, opts: &EmitNextOptions, count: usize) -> Result<(), String> {
    let src = emit_source(reg, path)?;
    // `encoder_capable` is the per-decode "can be transmitted" flag: false for a receive-only
    // decoder and for a frame KAT holds no key for (e.g. KeeLoq with an unknown manufacturer key).
    if !src.decoded.encoder_capable {
        return Err(format!("{} decoded but KAT cannot resend it (a receive-only decoder, or no key for this remote)", src.name));
    }
    if src.decoded.counter.is_none() {
        eprintln!("kat: {}: {} has no rolling counter; the \"next\" code is the same code", path.display(), src.name);
    }
    println!("{} | {} | captured {} | {}", path.display(), src.name, btn_label(&src.name, &src.decoded, src.decoded.button), fields(&src.decoded));
    // The captured button is kept unless --button overrides it; name it and point at the option, so
    // a next code built from a Lock capture isn't sent as Lock when the intent was to open the car.
    if opts.button.is_none() {
        eprintln!(
            "kat: {}: no --button given — keeping the captured button ({}); pass --button lock|unlock|trunk|panic to send a different action",
            path.display(),
            btn_label(&src.name, &src.decoded, src.decoded.button),
        );
    }
    // Whether to run the PSA key search on the decode-back (set in `emit_next` from the autobf
    // config): a TEA frame reads back undecrypted, so without it the serial check below never fires.
    let auto = reg.auto_key_search();
    let mut cur = src.decoded.clone();
    for i in 1..=count {
        // Fiat V1's code after its counter's last value (10 bits): the hop also takes the epoch, the hidden
        // part of the counter that steps there, and the car's is not on the air (`docs/fiat_v1.md`).
        if src.name == "Fiat V1" && cur.counter == Some(0x3FF) {
            let why = "Fiat V1's counter starts again after this one, and the car's next code then depends on a hidden part of it (the epoch): capture a press made after it";
            if i == 1 {
                return Err(why.to_string());
            }
            eprintln!("kat: {}: wrote {} code{}; {why}", path.display(), i - 1, plural(i - 1));
            return Ok(());
        }
        // How far one press of this remote moves the counter (an A3-family VAG fob: 3, a Chrysler:
        // -1, most others: 1); the decode-back must match it ([is_next_counter]).
        let step = reg.get(&src.name).map_or(1, |p| p.counter_step(&cur));
        // Build the candidate upload(s) first (drops the shared borrow of reg before decoding back).
        // Each candidate as a receiver (and the transmitting hardware) sees it: adjacent same-level
        // pulses coalesced. KAT's encoders emit reference-faithful trains that can abut two cells of
        // the same level (PSA's Manchester bit cells, its preamble low meeting the sync low); a
        // demodulator always merges these and `process_signal_stream` does not, so the raw upload
        // would neither verify nor decode back though the on-air frame is valid — and the written
        // `.sub` is the on-air form (what `app::tx` sends), so KAT reads its own output back.
        let candidates: Vec<Vec<LevelDuration>> = {
            let proto = reg.get(&src.name).expect("protocol present");
            // First the transmission the encoder builds at the remote's own clock, as "Send next
            // code" sends it (PSA's fast remotes); then the nominal uploads. Each must still read
            // back as the intended frame below.
            let at_clock = src.clock.and_then(|te| proto.encode_at_clock(&cur, opts.button, te));
            let nominal = match opts.button {
                Some(b) => vec![proto.encode(&cur, b)],
                // Keep the captured button: encode(…, 0) hits the "keep" arm for KAT's encoders;
                // encode_next is the fallback for a protocol whose button code is not 0-based.
                None => vec![proto.encode(&cur, 0), proto.encode_next(&cur)],
            };
            std::iter::once(at_clock).chain(nominal).flatten().map(|up| merge_levels(&up)).collect()
        };
        // The frame the encoder says it makes, when it says: a decode-back with the same bits is that
        // frame, whatever name and counter it was read with (a KeeLoq frame can fit an earlier
        // keystore entry too, which then names it on the air; PSA's TEA frames read back undecrypted).
        let reported = reg.get(&src.name).and_then(|p| match opts.button {
            Some(b) => p.sent_signal(&cur, b),
            None => p.sent_signal_next(&cur),
        });
        let decoder = reg.get(&src.name).map(|p| p.name());
        // Accept a candidate only when a decode-back is the *intended* frame: same protocol and
        // serial, checksum valid, and the counter advanced by one press (`step`). VAG (and any
        // scheme with a weak plaintext check) can decode one on-air frame under more than one key,
        // so the right reading is picked by serial + counter, not by taking the first decode.
        // Keeping the captured button also requires the button to be unchanged.
        let want_serial = cur.serial;
        let mut chosen = None;
        for up in candidates {
            let heard = reg.process_signal_stream(&up, src.frequency);
            let back = heard
                .into_iter()
                .map(|(n, d, _)| match &reported {
                    Some(r) if (r.data, r.data_count_bit) == (d.data, d.data_count_bit) && reg.get(&n).map(|p| p.name()) == decoder => {
                        (src.name.clone(), r.clone())
                    }
                    _ => (n, d),
                })
                .filter(|(n, _)| *n == src.name)
                .find_map(|(n, d)| {
                    // Recover a TEA frame's serial on the decode-back too (autobf), or it reads back
                    // undecrypted and the serial check never fires. `find_map` stops at the first
                    // match, so the search runs once, not once per repeated copy of the upload.
                    let d = if auto {
                        match crate::protocols::psa_auto_key_search(&n, &d) {
                            crate::protocols::PsaAutoKeySearch::Recovered(found, _) => found,
                            _ => d,
                        }
                    } else {
                        d
                    };
                    // A checksum-less frame (VW-1, Security+ 1.0, …) can only be confirmed by its
                    // fields, not a check: accept it when its protocol has no checksum to verify.
                    let checked = d.crc_valid || !crate::protocols::has_checksum_for(&n, d.data_count_bit, d.extra);
                    (checked
                        && d.serial == want_serial
                        && cur.counter.is_none_or(|c| d.counter.is_some_and(|got| is_next_counter(c, step, got)))
                        && (opts.button.is_some() || d.button == cur.button))
                        .then_some(d)
                });
            if let Some(back) = back {
                chosen = Some((up, back));
                break;
            }
        }
        let Some((up, back)) = chosen else {
            if i == 1 {
                return Err(format!("could not build a valid next {} code (try --button lock|unlock|trunk|panic)", src.name));
            }
            // A later code in the chain: KAT's decoder cannot confirm this one (some schemes, VAG
            // among them, read a frame back under a key tried before the fob's own). Keep the codes
            // already verified and stop rather than write one we cannot check.
            eprintln!(
                "kat: {}: wrote {} verified code{}; stopped because KAT's {} decoder cannot read the next frame back under the fob's key (a known quirk — the written codes are confirmed)",
                path.display(),
                i - 1,
                if i - 1 == 1 { "" } else { "s" },
                src.name,
            );
            return Ok(());
        };
        // A button the remote does not have: its encoder keeps the captured one, and `--button panic`
        // on a captured Unlock wrote an Unlock.
        if let Some(crate::protocols::OtherButton::Named(name)) =
            opts.button.and_then(|b| crate::protocols::other_button(&src.name, b, &cur, &back))
        {
            let asked = crate::protocols::CAR_COMMANDS.iter().find(|&&(c, _)| Some(c) == opts.button).map_or("such", |&(_, n)| n);
            return Err(format!("KAT knows no {asked} button of {} (it would send {name})", src.name));
        }
        let out = emit_out_path(path, &opts.out, i, count);
        // The file carries what "Send next code" transmits for one press: the verified upload as
        // many times as KAT (and the reference) sends it — a single VAG Type 1/2 frame went out
        // once, where the remote itself repeats it five times.
        let tx = crate::protocols::repeated(&src.name, up.clone(), None).unwrap_or(up);
        write_raw_sub(&out, src.frequency, &emit_preset(&src), &tx)?;
        println!("  -> {} | next {} | {}", out.display(), btn_label(&src.name, &src.decoded, back.button), fields(&back));
        cur = back;
    }
    Ok(())
}

/// Run `kat --emit-next`; exit status 0 when every input produced its codes.
pub fn emit_next(opts: &EmitNextOptions) -> i32 {
    load_keystores();
    let mut reg = ProtocolRegistry::new();
    // Recover a PSA TEA fob's serial in line (autobf, config, on by default), as `--decode` does: a
    // TEA frame is undecrypted until its serial is brute-forced, and only then encoder-capable.
    reg.set_auto_key_search(crate::storage::autobf_setting());
    let count = opts.count.max(1);
    let mut failed = false;
    for path in &opts.paths {
        if let Err(e) = emit_one(&mut reg, path, opts, count) {
            eprintln!("kat: {}: {e}", path.display());
            failed = true;
        }
    }
    i32::from(failed)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// With `autobf`, `--decode` runs the PSA key search in line: the TEA fob's frame gets its
    /// serial and ` key=BF1`, the XOR fob's frame (decrypted already) is left as it was.
    #[test]
    fn autobf_recovers_psa_keys_in_line() {
        let path = Path::new("IMPORTS/psa/psa_523_536.sub");
        if !path.exists() {
            eprintln!("Skip: {path:?} not found (run from crate root)");
            return;
        }
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = ProtocolRegistry::new();
        reg.set_auto_key_search(true);
        let lines = format_result(&decode_sub(&mut reg, path), path, false);
        assert_eq!(lines.len(), 2, "{lines:#?}");
        assert!(lines[0].ends_with("sn=99EB25 btn=0 cnt=39B crc=1 tx=1"), "{}", lines[0]);
        assert!(lines[1].ends_with("extra=2927 sn=14590 btn=0 cnt=8E53 crc=1 tx=1 key=BF1"), "{}", lines[1]);
        // Without it, the TEA frame stays undecrypted.
        let lines = format_result(&decode_sub(&mut ProtocolRegistry::new(), path), path, false);
        assert!(lines[1].ends_with("sn=- btn=- cnt=- crc=0 tx=0"), "{}", lines[1]);
    }

    #[test]
    fn decodes_a_raw_sub_file() {
        crate::protocols::keys::load_keystore_from_embedded();
        let path = Path::new("IMPORTS/kia-hyundai/kia3_5cl_5op_5tr.sub");
        if !path.exists() {
            return;
        }
        let mut reg = ProtocolRegistry::new();
        let r = decode_file(&mut reg, path, None, None, false).unwrap();
        assert!(r.decodes.iter().any(|d| d.protocol.starts_with("Kia")), "{:?}", r.decodes);
        let lines = format_result(&Ok(r), path, false);
        assert!(lines[0].contains(" | raw | Kia"), "{lines:?}");
    }

    /// The press after a counter's last value starts again from 0, at the protocol's own width.
    #[test]
    fn the_next_counter_wraps_at_the_protocols_width() {
        assert!(is_next_counter(5, 1, 6) && is_next_counter(5, 3, 8) && is_next_counter(5, -1, 4));
        for full in [0xFu16, 0xFF, 0x3FF, 0x3FFF, 0x7FFF, 0xFFFF] {
            assert!(is_next_counter(full, 1, 0), "{full:X}");
            assert!(is_next_counter(0, -1, full), "down to {full:X}");
        }
        assert!(is_next_counter(0xFFFE, 3, 1), "a step of three across the end");
        for (from, step, got) in [(5, 1, 5), (5, 1, 7), (5, 1, 0), (0x3FF, 1, 1), (0x3FE, 1, 0), (5, -1, 6), (5, -1, 5), (1, -1, 0xFF), (7, 1, 0)] {
            assert!(!is_next_counter(from, step, got), "{from:X} {step} {got:X}");
        }
    }

    /// `--emit-next` past the last value of a remote's counter: JLR V2's (15 bits) starts again from 0
    /// ("could not build a valid next JLR V2 code" before); Fiat V1's next code there depends on the
    /// epoch, which is not on the air, and is refused with the reason. A button the remote does not
    /// have is refused too, not written as the captured one under its name.
    #[test]
    fn emit_next_at_the_end_of_a_counter() {
        let dir = std::env::temp_dir().join(format!("kat_headless_emit_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut reg = ProtocolRegistry::new();
        let opts = |button| EmitNextOptions { out: Some(dir.join("next.sub")), button, ..Default::default() };
        // The documented example key (made up, docs/jlr_v2.md), one press before its last counter.
        let jlr = DecodedSignal {
            serial: Some(0x8A31_C6E5),
            button: Some(1),
            counter: Some(0x7FFE),
            crc_valid: true,
            data: 0x8B35_A775_8A31_C6E5,
            data_count_bit: 144,
            encoder_capable: true,
            extra: Some(0x2740_4CD4_D2E3),
            protocol_display_name: None,
        };
        let full = reg.get("JLR V2").and_then(|p| p.encode(&jlr, 0)).unwrap();
        let path = dir.join("jlr.sub");
        write_raw_sub(&path, 433_920_000, &RfPreset::from_def(&crate::radio::preset::F4), &merge_levels(&full)).unwrap();
        emit_one(&mut reg, &path, &opts(None), 1).expect("the code after a full counter");
        let next = decode_sub(&mut reg, &dir.join("next.sub")).unwrap();
        assert!(next.decodes.iter().any(|l| l.protocol == "JLR V2" && l.fields.contains("btn=1 cnt=0 ")), "{next:?}");

        let fiat = |counter| {
            let d = crate::protocols::fiat_v1_test_signal(0x5EED_0F71, 0x08, counter, true);
            let mut key = ProtocolRegistry::new().get("Fiat V1").and_then(|p| p.to_flipper_key(&d)).expect("a key file");
            key.frequency = 433_920_000;
            let path = dir.join(format!("fiat_{counter:X}.sub"));
            std::fs::write(&path, key.to_text()).unwrap();
            path
        };
        let e = emit_one(&mut reg, &fiat(0x3FF), &opts(None), 1).unwrap_err();
        assert!(e.contains("epoch") && e.contains("capture a press"), "{e}");
        // Panic: Fiat V1 has no such button, and the captured one is Unlock.
        let e = emit_one(&mut reg, &fiat(0x101), &opts(Some(0x08)), 1).unwrap_err();
        assert!(e.contains("no Panic button of Fiat V1") && e.contains("Unlock"), "{e}");
        emit_one(&mut reg, &fiat(0x101), &opts(Some(0x01)), 1).expect("Lock");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A key file decodes through its protocol's `from_flipper_key` (source `key`); a key file of a
    /// protocol KAT does not have, and a RAW header without pulses, are errors.
    #[test]
    fn decodes_a_key_file() {
        let dir = std::env::temp_dir().join(format!("kat_headless_key_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let key = dir.join("hyu_v0.sub");
        std::fs::write(
            &key,
            "Filetype: Flipper SubGhz Key File\nVersion: 1\nFrequency: 433920000\n\
             Preset: FuriHalSubGhzPreset2FSKDev476Async\nProtocol: KIA/HYU V0\nBit: 61\n\
             Key: 0F 73 91 67 BD 75 B2 BD\n",
        )
        .unwrap();
        let unknown = dir.join("unknown.sub");
        std::fs::write(&unknown, "Filetype: Flipper SubGhz Key File\nVersion: 1\nProtocol: Nope\nBit: 8\nKey: 00 00 00 00 00 00 00 01\n").unwrap();
        let empty_raw = dir.join("empty_raw.sub");
        std::fs::write(&empty_raw, "Filetype: Flipper SubGhz RAW File\nVersion: 1\nProtocol: RAW\n").unwrap();

        let mut reg = ProtocolRegistry::new();
        let r = decode_file(&mut reg, &key, None, None, false);
        let lines = format_result(&r, &key, false);
        assert_eq!(lines.len(), 1, "{lines:?}");
        assert!(
            lines[0].ends_with("| 433920000 | key | Kia V0 | x1 | data=F739167BD75B2BD/61 sn=67BD75B btn=2 cnt=7391 crc=1 tx=1"),
            "{lines:?}"
        );
        let e = decode_file(&mut reg, &unknown, None, None, false).unwrap_err();
        assert_eq!(e, "no decoder reads \"Nope\" key files (8 bits)");
        // A protocol KAT knows, with a key its decoder does not take (FoxFW's all-zero template).
        let zeros = dir.join("zeros.sub");
        std::fs::write(
            &zeros,
            "Filetype: Flipper SubGhz Key File\nVersion: 1\nFrequency: 433920000\n\
             Preset: FuriHalSubGhzPresetOok650Async\nProtocol: Audiovox PRO\nBit: 25\nKey: 00 00 00 00 00 00 00 00\n",
        )
        .unwrap();
        let e = decode_file(&mut reg, &zeros, None, None, false).unwrap_err();
        assert_eq!(
            e,
            "the Audiovox-PROOE3B decoder does not take this \"Audiovox PRO\" key file (25 bits): it holds no valid frame of the protocol"
        );
        let e = decode_file(&mut reg, &empty_raw, None, None, false).unwrap_err();
        assert!(e.contains("No RAW_Data"), "{e}");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A missing path exits 2 (a bad argument, as `--help` says) once the other paths are decoded;
    /// a folder that cannot be read is reported and counts as a failure (exit 1).
    #[test]
    fn missing_paths_and_unreadable_folders() {
        let dir = std::env::temp_dir().join(format!("kat_headless_missing_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::copy("IMPORTS/ford/3_unlock_ford.sub", dir.join("ford.sub")).unwrap();
        let opts = DecodeOptions { paths: vec![dir.join("nope.sub"), dir.clone()], ..Default::default() };
        assert_eq!(decode_paths(&mut ProtocolRegistry::new(), &opts), 2);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let locked = dir.join("locked");
            std::fs::create_dir_all(&locked).unwrap();
            std::fs::set_permissions(&locked, std::fs::Permissions::from_mode(0o000)).unwrap();
            // Root reads it anyway: the check only means something when the folder is unreadable.
            if std::fs::read_dir(&locked).is_err() {
                let (files, unreadable) = collect_files_checked(&dir);
                assert_eq!((files.len(), unreadable), (1, vec![locked.clone()]));
                let opts = DecodeOptions { paths: vec![dir.clone()], ..Default::default() };
                assert_eq!(decode_paths(&mut ProtocolRegistry::new(), &opts), 1);
            }
            std::fs::set_permissions(&locked, std::fs::Permissions::from_mode(0o755)).unwrap();
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A folder without a file `--decode` reads, and a `.fob`, are reported instead of passing
    /// silently with exit status 0.
    #[test]
    fn nothing_to_decode_is_reported() {
        let dir = std::env::temp_dir().join(format!("kat_headless_empty_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("notes.fob"), "{}").unwrap();
        let opts = DecodeOptions { paths: vec![dir.clone()], ..Default::default() };
        // Not `run`: it loads the user's own keystore into the process the tests share.
        assert_eq!(decode_paths(&mut ProtocolRegistry::new(), &opts), 1);
        assert!(nothing_to_decode(&dir).contains("nothing to decode") && nothing_to_decode(&dir).contains(":load"));
        let mut reg = ProtocolRegistry::new();
        assert_eq!(decode_file(&mut reg, &dir.join("notes.fob"), None, None, false).unwrap_err(), NO_FOB);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn collects_only_decodable_files() {
        let dir = std::env::temp_dir().join(format!("kat_headless_{}", std::process::id()));
        std::fs::create_dir_all(dir.join("sub")).unwrap();
        for f in ["a.sub", "b.cu8", "c.txt", "sub/d.cs8", "sub/e.json"] {
            std::fs::write(dir.join(f), b"").unwrap();
        }
        let files: Vec<String> = collect_files(&dir)
            .iter()
            .map(|p| p.strip_prefix(&dir).unwrap().to_string_lossy().replace('\\', "/"))
            .collect();
        assert_eq!(files, ["a.sub", "b.cu8", "sub/d.cs8"]);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn collect_files_survives_symlink_loops() {
        use std::os::unix::fs::symlink;
        let dir = std::env::temp_dir().join(format!("kat_headless_loop_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let sub = dir.join("sub");
        std::fs::create_dir_all(&sub).unwrap();
        std::fs::write(dir.join("a.sub"), b"").unwrap();
        std::fs::write(sub.join("b.cs8"), b"").unwrap();
        symlink(&dir, dir.join("loop_self")).unwrap();
        symlink(&dir, sub.join("loop_parent")).unwrap();
        let files: Vec<String> = collect_files(&dir)
            .iter()
            .map(|p| p.strip_prefix(&dir).unwrap().to_string_lossy().replace('\\', "/"))
            .collect();
        assert_eq!(files, ["a.sub", "sub/b.cs8"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// One field of a decode line's `fields` string, e.g. `cnt` from `… cnt=AEDD crc=1 …`.
    fn field_val(fields: &str, key: &str) -> String {
        let pat = format!("{key}=");
        fields.split_whitespace().find_map(|t| t.strip_prefix(&pat)).unwrap_or_default().to_string()
    }

    /// `--emit-next` builds the next rolling code: a VAG type-3 key file (AUT64) re-sent keeps the
    /// serial and advances the counter by one press (VAG steps by 3), and the written RAW `.sub`
    /// decodes back with a valid checksum. Needs the IMPORTS submodule (skips without it).
    #[test]
    fn emit_next_advances_the_counter() {
        let src = Path::new("IMPORTS/vag/more/2010_audi_a3_full.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (check out the IMPORTS submodule)");
            return;
        }
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = ProtocolRegistry::new();
        let cap = decode_sub(&mut reg, src).unwrap();
        let capd = cap.decodes.iter().find(|d| d.protocol == "VAG").expect("a VAG capture");
        let (cap_sn, cap_cnt) = (field_val(&capd.fields, "sn"), field_val(&capd.fields, "cnt"));
        assert!(capd.fields.contains("tx=1"), "the fixture must be re-sendable: {}", capd.fields);

        let dir = std::env::temp_dir().join(format!("kat_emit_next_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let out = dir.join("next.sub");
        let opts = EmitNextOptions { paths: vec![src.to_path_buf()], out: Some(out.clone()), button: None, count: 1, freq: None, rate: None };
        emit_one(&mut reg, src, &opts, 1).expect("emits the next code");

        let back = decode_sub(&mut reg, &out).unwrap();
        let backd = back.decodes.iter().find(|d| d.protocol == "VAG").expect("a VAG next code");
        assert_eq!(field_val(&backd.fields, "sn"), cap_sn, "serial preserved: {}", backd.fields);
        let (a, b) = (u32::from_str_radix(&cap_cnt, 16).unwrap(), u32::from_str_radix(&field_val(&backd.fields, "cnt"), 16).unwrap());
        assert_eq!(b, (a + 3) & 0xFFFF, "counter advanced by one press of +3 ({cap_cnt} -> {})", field_val(&backd.fields, "cnt"));
        assert!(backd.fields.contains("crc=1"), "valid checksum: {}", backd.fields);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A capture of many presses: `--emit-next` builds on the newest (the code after an older press
    /// is one the remote has already sent), at the remote's own step, and the file carries the copies
    /// "Send next code" transmits (VAG: 3 of the upload). The 2018 Audi Q3's trunk recording ends at
    /// counter 0x22 (Type 2, +1 a press; one frame an upload), `audi_a3_p8.sub` at 0xAFD (Type 3,
    /// +3; two frames an upload). Needs the IMPORTS submodule.
    #[test]
    fn emit_next_builds_on_the_newest_press() {
        crate::protocols::keys::load_keystore_from_embedded();
        let dir = std::env::temp_dir().join(format!("kat_emit_newest_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (rel, newest, step, frames_per_upload) in [
            ("IMPORTS/vag/more/2018_audi_q3_trunk_x10.sub", 0x22u32, 1u32, 1usize),
            ("IMPORTS/vag/more/audi_a3_p8.sub", 0xAFD, 3, 2),
        ] {
            let src = Path::new(rel);
            if !src.exists() {
                eprintln!("Skip: {src:?} not found (check out the IMPORTS submodule)");
                continue;
            }
            let mut reg = ProtocolRegistry::new();
            let out = dir.join("next.sub");
            let opts = EmitNextOptions { paths: vec![src.to_path_buf()], out: Some(out.clone()), button: None, count: 1, freq: None, rate: None };
            emit_one(&mut reg, src, &opts, 1).expect("emits the next code");
            let back = decode_sub(&mut reg, &out).unwrap();
            let vag: Vec<&DecodeLine> = back.decodes.iter().filter(|d| d.protocol == "VAG").collect();
            assert_eq!(vag.len(), 3 * frames_per_upload, "{rel}: three copies of the upload");
            assert!(vag.iter().all(|d| d.data == vag[0].data && d.extra == vag[0].extra), "{rel}: one code");
            let cnt = u32::from_str_radix(&field_val(&vag[0].fields, "cnt"), 16).unwrap();
            assert_eq!(cnt, (newest + step) & 0xFFFF, "{rel}: one press after the newest");
            assert!(vag[0].fields.contains("crc=1"), "{rel}: {}", vag[0].fields);
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// `--emit-next` resyncs a PSA fob: it writes the consecutive next codes a desynced receiver
    /// needs (two in a row, via `--count`), and KAT reads its own output back. Regression: PSA's
    /// encoder abuts same-level Manchester cells that a demodulator (and the transmitting hardware)
    /// merge but `process_signal_stream` does not, so verifying and writing the raw train read
    /// nothing back and every PSA `--emit-next` failed ("could not build a valid next PSA code").
    /// Needs the IMPORTS submodule.
    #[test]
    fn emit_next_resyncs_a_psa_fob() {
        crate::protocols::keys::load_keystore_from_embedded();
        let src = Path::new("IMPORTS/psa/delphi_remote_lock_x10.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (check out the IMPORTS submodule)");
            return;
        }
        let mut reg = ProtocolRegistry::new();
        let cap = decode_sub(&mut reg, src).unwrap();
        // The newest press of the fob in the capture — the counter the receiver saw last, the one
        // `--emit-next` builds the next codes on.
        let newest = cap
            .decodes
            .iter()
            .filter(|d| d.protocol == "PSA")
            .filter_map(|d| u32::from_str_radix(&field_val(&d.fields, "cnt"), 16).ok())
            .last()
            .expect("a PSA frame");
        let dir = std::env::temp_dir().join(format!("kat_emit_psa_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let out = dir.join("psa.sub");
        let opts = EmitNextOptions { paths: vec![src.to_path_buf()], out: Some(out.clone()), button: None, count: 2, freq: None, rate: None };
        emit_one(&mut reg, src, &opts, 2).expect("emits two consecutive PSA codes");
        for (i, want) in [(1u32, newest + 1), (2, newest + 2)] {
            let f = dir.join(format!("psa (cnt {i}).sub"));
            let back = decode_sub(&mut reg, &f).unwrap();
            let d = back
                .decodes
                .iter()
                .find(|d| d.protocol == "PSA")
                .unwrap_or_else(|| panic!("code {i}: KAT did not read its own PSA output back"));
            assert_eq!(u32::from_str_radix(&field_val(&d.fields, "cnt"), 16).unwrap(), want & 0xFFFF, "code {i}: one press on from the last ({newest:X})");
            assert!(d.fields.contains("crc=1") && d.fields.contains("tx=1"), "code {i} re-sendable: {}", d.fields);
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// `--emit-next` resyncs a PSA TEA fob too: its serial is not in the frame but comes from the
    /// brute force (autobf, as `--decode` runs it), so KAT recovers it on both the input decode and
    /// the verify decode-back, builds the next code, and writes consecutive codes with `--count`.
    /// The 2016 Peugeot 307 fob is a TEA frame (serial `0x2F0AB`, found early in the sweep). Needs
    /// the IMPORTS submodule.
    #[test]
    fn emit_next_resyncs_a_tea_psa_fob() {
        crate::protocols::keys::load_keystore_from_embedded();
        let src = Path::new("IMPORTS/psa/peugeot_307_open.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (check out the IMPORTS submodule)");
            return;
        }
        let mut reg = ProtocolRegistry::new();
        reg.set_auto_key_search(true); // recover the TEA serial, as `--decode`'s autobf does
        let dir = std::env::temp_dir().join(format!("kat_emit_tea_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let out = dir.join("tea.sub");
        let opts = EmitNextOptions { paths: vec![src.to_path_buf()], out: Some(out.clone()), button: None, count: 2, freq: None, rate: None };
        emit_one(&mut reg, src, &opts, 2).expect("builds two consecutive TEA codes");
        let mut counters = [0u32; 2];
        for (i, slot) in counters.iter_mut().enumerate() {
            let f = dir.join(format!("tea (cnt {}).sub", i + 1));
            let back = decode_sub(&mut reg, &f).unwrap();
            // A recovered TEA frame carries ` key=BF1`/` key=BF2` and its serial/counter.
            let d = back
                .decodes
                .iter()
                .find(|d| d.protocol == "PSA" && d.fields.contains("key=BF"))
                .unwrap_or_else(|| panic!("code {}: no recovered TEA frame read back", i + 1));
            assert!(d.fields.contains("tx=1"), "code {} re-sendable: {}", i + 1, d.fields);
            *slot = u32::from_str_radix(&field_val(&d.fields, "cnt"), 16).unwrap();
        }
        assert_eq!(counters[1], (counters[0] + 1) & 0xFFFF, "two consecutive TEA codes: {:X} then {:X}", counters[0], counters[1]);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// `--emit-next` writes a fast PSA remote's next code at the remote's own half bit, framed as the
    /// remote sends each code (54 preamble pairs, then 14): the 2016 Peugeot 208 (BF2, te ≈ 110 µs,
    /// FSK), whose Flipper recording's smallest pulses are noise (36 µs). Ignored for its two BF2
    /// key searches (source and decode-back), minutes in a debug build; run it in a release build
    /// before a release: `cargo test --release --bin kat emit_next_sends_a_fast_psa -- --ignored`.
    /// Needs the IMPORTS submodule.
    #[test]
    #[ignore]
    fn emit_next_sends_a_fast_psa_remote_at_its_own_half_bit() {
        crate::protocols::keys::load_keystore_from_embedded();
        let src = Path::new("IMPORTS/psa/more/2016_peugeot_208_silca_hu83r21_1.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (check out the IMPORTS submodule)");
            return;
        }
        let mut reg = ProtocolRegistry::new();
        reg.set_auto_key_search(true);
        let dir = std::env::temp_dir().join(format!("kat_emit_fast_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let out = dir.join("fast.sub");
        let opts = EmitNextOptions { paths: vec![src.to_path_buf()], out: Some(out.clone()), button: None, count: 1, freq: None, rate: None };
        emit_one(&mut reg, src, &opts, 1).expect("builds the next code");
        // Half bits of 110 µs (220 where two meet, 440 / 550 at a frame's end), not PSA's nominal 250.
        let text = std::fs::read_to_string(&out).unwrap();
        let widths: std::collections::BTreeSet<u64> = text
            .lines()
            .filter_map(|l| l.strip_prefix("RAW_Data:"))
            .flat_map(|l| l.split_whitespace())
            .filter_map(|t| t.parse::<i64>().ok())
            .map(i64::unsigned_abs)
            .collect();
        assert!(widths.contains(&110) && widths.iter().all(|w| [110, 220, 440, 550].contains(w)), "{widths:?}");
        // ... and it reads back as the remote's next code (its newest press in the file is 1E33).
        let back = decode_sub(&mut reg, &out).unwrap();
        let d = back
            .decodes
            .iter()
            .find(|d| d.protocol == "PSA" && d.fields.contains("key=BF2"))
            .expect("the next code read back");
        assert!(d.fields.contains("sn=AE74FA") && d.fields.contains("tx=1"), "{}", d.fields);
        assert_eq!(field_val(&d.fields, "cnt"), "1E34");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// `--emit-next` writes an FM remote's next code with an FSK preset: the capture's own, else its
    /// protocol's. An OOK preset on an FM-only protocol (Kia V6) or no `Preset:` line at all made it
    /// OOK650 — a code the car's FSK receiver never hears. Needs the IMPORTS submodule.
    #[test]
    fn emit_next_keeps_an_fm_remote_fsk() {
        let src = Path::new("IMPORTS/kia-hyundai/hyu_v6_test.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (check out the IMPORTS submodule)");
            return;
        }
        crate::protocols::keys::load_keystore_from_embedded();
        let text = std::fs::read_to_string(src).unwrap();
        const FM476: &str = "FuriHalSubGhzPreset2FSKDev476Async";
        assert!(text.contains(FM476), "the fixture is an FM476 recording");
        let ook = text.replace(FM476, "FuriHalSubGhzPresetOok650Async");
        let none: String = text.lines().filter(|l| !l.starts_with("Preset:")).map(|l| format!("{l}\n")).collect();
        let dir = std::env::temp_dir().join(format!("kat_emit_next_fm_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (name, body) in [("fm476", text.clone()), ("ook650", ook), ("no_preset", none)] {
            let input = dir.join(format!("{name}.sub"));
            std::fs::write(&input, body).unwrap();
            let out = dir.join(format!("{name}.next.sub"));
            let opts = EmitNextOptions { paths: vec![input.clone()], out: Some(out.clone()), button: None, count: 1, freq: None, rate: None };
            emit_one(&mut ProtocolRegistry::new(), &input, &opts, 1).unwrap_or_else(|e| panic!("{name}: {e}"));
            let written = std::fs::read_to_string(&out).unwrap();
            assert!(written.contains(&format!("\nPreset: {FM476}\nProtocol: RAW\n")), "{name}: {}", &written[..written.len().min(160)]);
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A decode KAT cannot transmit (a remote with no key: KeeLoq with an unknown manufacturer code)
    /// is refused, not written.
    #[test]
    fn emit_next_refuses_a_receive_only_decode() {
        crate::protocols::keys::load_keystore_from_embedded();
        let dir = std::env::temp_dir().join(format!("kat_emit_next_ro_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let key = dir.join("unknown_keeloq.sub");
        std::fs::write(
            &key,
            "Filetype: Flipper SubGhz Key File\nVersion: 1\nFrequency: 433920000\n\
             Preset: FuriHalSubGhzPresetOok650Async\nProtocol: KeeLoq\nBit: 64\n\
             Key: DF 7B FF A8 67 C1 14 04\nManufacture: Unknown\n",
        )
        .unwrap();
        let opts = EmitNextOptions { paths: vec![key.clone()], out: Some(dir.join("x.sub")), button: None, count: 1, freq: None, rate: None };
        let e = emit_one(&mut ProtocolRegistry::new(), &key, &opts, 1).unwrap_err();
        assert!(e.contains("cannot resend"), "{e}");
        assert!(!dir.join("x.sub").exists(), "nothing is written when it refuses");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Real recordings: rtl_433's public test files (`git clone https://github.com/merbanan/rtl_433_tests`;
    /// point `KAT_RTL433_TESTS` at its `tests` directory, default `rtl_433_tests/tests`). Skipped when
    /// absent. Checks the decodes KAT gets from them (HCS200 remotes 95–125 kHz off at the edge of a
    /// 250 kS/s recording among them; the Audiovox PRO-OE3B, whose carrier drifts and is pulled at
    /// every key-on, as often as rtl_433's .json lists it) and, for remotes without a KAT decoder, that
    /// the burst is found at the carrier's real offset (Chrysler up to 384 kHz off; HCS361 behind
    /// 87 ms of dead zero bytes and a settling receiver) with clean pulses, and Elero's 13 µs GFSK
    /// symbols come out on the FM path.
    #[test]
    #[ignore]
    fn rtl433_recordings_decode() {
        let root = std::path::PathBuf::from(std::env::var("KAT_RTL433_TESTS").unwrap_or_else(|_| "rtl_433_tests/tests".into()));
        if !root.join("Microchip/HCS200/01").is_dir() {
            eprintln!("Skip: rtl_433 test recordings not found at {}", root.display());
            return;
        }
        crate::protocols::keys::load_keystore_from_embedded();
        // rtl_433 recordings without a rate in the name are 250 kS/s.
        let rate_of = |f: &str| crate::radio::iq_file::parse_name_hints(f).rate.is_none().then_some(250_000);
        // (file, protocol, data): one line per expected distinct decode.
        let expected: &[(&str, &str, &str)] = &[
            ("Microchip/HCS200/01/g001-BTN1_433.92M_250k.cu8", "KeeLoq (Magic_3)", "1DB4F14A8490B004"),
            ("Microchip/HCS200/01/g002-BTN1_433.92M_250k.cu8", "KeeLoq (Magic_3)", "2F9DE53C8490B004"),
            ("Microchip/HCS200/01/g003-BTN1_433.92M_250k.cu8", "KeeLoq (Magic_3)", "CE93E10B8490B004"),
            ("Microchip/HCS200/01/g004-BTN1_433.92M_250k.cu8", "KeeLoq (Magic_3)", "2419211B8490B004"),
            ("Microchip/HCS200/01/g006-BTN2_433.92M_250k.cu8", "KeeLoq (Magic_3)", "28C983D18490B002"),
            ("Microchip/HCS200/01/g007-BTN2_433.92M_250k.cu8", "KeeLoq (Magic_3)", "26A38E018490B002"),
            ("Microchip/HCS200/01/g008-BTN2_433.92M_250k.cu8", "KeeLoq (Magic_3)", "C6779F488490B002"),
            ("Microchip/HCS200/01/g009-BTN2_433.92M_250k.cu8", "KeeLoq (Magic_3)", "E6BECB2C8490B002"),
            ("Microchip/HCS200/01/g012-BTN3_433.92M_250k.cu8", "KeeLoq (Magic_3)", "EF48E8168490B009"),
            ("Microchip/HCS200/01/g014-BTN3_433.92M_250k.cu8", "KeeLoq (Magic_3)", "2F5D55588490B009"),
            ("Microchip/HCS200/01/g019-BTN1-BOK_433.92M_250k.cu8", "KeeLoq (Magic_3)", "DA45C57F8490B004"),
            ("Microchip/HCS200/01/g020-BTN1-BOK_433.92M_250k.cu8", "KeeLoq (Magic_3)", "C37C30438490B004"),
            ("fordremote/01/ford-unlock001.cu8", "Ford V0", "55FFAFFE7FA7B763"),
            ("fordremote/01/ford-unlock002.cu8", "Ford V0", "559ECE9F1EC660D6"),
            ("fordremote/01/ford-lock003.cu8", "Ford V0", "559ECE9F1E9661D6"),
            ("fordremote/01/ford-lock004.cu8", "Ford V0", "55FAAAFB7AF2B26E"),
            ("fordremote/01/ford-boot005.cu8", "Ford V0", "5594C49514FC6FDC"),
            ("fordremote/01/ford-boot006.cu8", "Ford V0", "55FAAAFB7A92B26C"),
            ("honda_remote/01/hondacar-bootunlock.cu8", "Honda V0", "F09AF01924A5AA0D"),
            ("honda_remote/01/hondacar-lock2.cu8", "Honda V0", "F09A101924A5CA97"),
            ("honda_remote/01/hondacar-unlock.cu8", "Honda V0", "F09A701924A52AC3"),
            ("general_motors/ABO1502T/01/g001_314.9M_250k.cu8", "GM", "FF4BE2DB3B73EA00"),
            ("general_motors/ABO1502T/01/g002_314.9M_250k.cu8", "GM", "FF4BF1DB3B73EA00"),
            ("general_motors/ABO1502T/01/g006_314.9M_250k.cu8", "GM", "FF4BD3DB3B73EA00"),
            ("general_motors/ABO1502T/01/g007_314.9M_250k.cu8", "GM", "FF4BC4DB3B73EA00"),
            ("general_motors/ABO1502T/01/lock_unlock_314.9M_250k.cu8", "GM", "FF4B1FDB3B73EA6E"),
            ("hyundai_remote/01/gfile002.cu8", "Kia V3", "BCDE8BF6B1EE2006"),
            ("hyundai_remote/01/gfile004.cu8", "Kia V3", "F06A6058B1EE2006"),
            ("hyundai_remote/01/gfile007.cu8", "Kia V3", "1D6C448CB1EE2006"),
            ("hyundai_remote/01/gfile008.cu8", "Kia V3", "F382F660B1EE2006"),
            ("compustar/1wg3r/01/lock_433.92M_250k.cu8", "Compustar-1WG3R", "4F5A7F00F"),
            ("compustar/1wg3r/01/lock_start_long_press_433.92M_250k.cu8", "Compustar-1WG3R", "4F5A7E619"),
            ("compustar/1wg3r/01/secondary_mode_433.92M_250k.cu8", "Compustar-1WG3R", "4F5A77887"),
            ("compustar/1wg3r/01/secondary_mode_433.92M_250k.cu8", "Compustar-1WG3R", "4F5A77B84"),
            ("compustar/1wg3r/01/secondary_mode_433.92M_250k.cu8", "Compustar-1WG3R", "4F5A77D82"),
            ("compustar/1wg3r/01/trunk_433.92M_250k.cu8", "Compustar-1WG3R", "4F5A7FD02"),
            ("compustar/1wg3r/01/unlock_433.92M_250k.cu8", "Compustar-1WG3R", "4F5A7F807"),
            // The end marker's LOW measures 492–496 µs here: after a last bit 1 the references' C
            // reads it as that bit's LOW and loses the frame (`off`, `brighter`).
            ("feron/01/feron_1a2b_off_433.92M_250k.cu8", "Feron", "1A2B847B"),
            ("feron/01/feron_1a2b_on_433.92M_250k.cu8", "Feron", "1A2B857A"),
            ("feron/01/feron_c0de_brighter_433.92M_250k.cu8", "Feron", "C0DE8679"),
            // A stream without the C's header (the stream reader); not Ford V3, below.
            ("revers/rb2/01/revers_rb2_012345_433.92M_250k.cu8", "Revers_RB2", "FFFFFFFF048D1600"),
            ("revers/rb2/01/revers_rb2_3abcde_433.92M_250k.cu8", "Revers_RB2", "FFFFFFFFEAF37A00"),
            ("secplus/v1/g008_315.05M_250k.cu8", "Security+ 1.0", "6E1634218A51C798"),
        ];
        // (file, protocol): a name the recording must not get.
        let never: &[(&str, &str)] = &[
            ("revers/rb2/01/revers_rb2_012345_433.92M_250k.cu8", "Ford V3"),
            ("revers/rb2/01/revers_rb2_3abcde_433.92M_250k.cu8", "Ford V3"),
        ];
        // (file, protocol, decodes): as many as rtl_433's .json has.
        let counts: &[(&str, &str, usize)] = &[
            ("audiovox/PRO-OE3B/01/lock_303.3M_250k.cu8", "Audiovox-PROOE3B", 3),
            ("audiovox/PRO-OE3B/01/option_303.3M_250k.cu8", "Audiovox-PROOE3B", 10),
            ("audiovox/PRO-OE3B/01/unlock_303.3M_250k.cu8", "Audiovox-PROOE3B", 13),
        ];
        let mut reg = ProtocolRegistry::new();
        let mut missing = Vec::new();
        // The corpus may be a subset (KAT's REFERENCES copy has some of the folders): absent files
        // are skipped.
        let have = |f: &str| root.join(f).is_file();
        for &(file, proto, n) in counts.iter().filter(|c| have(c.0)) {
            let r = decode_file(&mut reg, &root.join(file), None, rate_of(file), false).expect(file);
            let got: Vec<&String> = r.decodes.iter().filter(|d| d.protocol == proto).map(|d| &d.fields).collect();
            if got.len() != n || got.iter().any(|f| *f != got[0]) {
                missing.push(format!("{file}: {n} × {proto}, got {got:?}"));
            }
        }
        for &(file, proto, data) in expected.iter().filter(|e| have(e.0)) {
            let r = decode_file(&mut reg, &root.join(file), None, rate_of(file), false).expect(file);
            if !r.decodes.iter().any(|d| d.protocol == proto && d.fields.starts_with(&format!("data={data}/"))) {
                missing.push(format!("{file}: {proto} {data} (got {:?})", r.decodes.iter().map(|d| &d.protocol).collect::<Vec<_>>()));
            }
        }
        for &(file, proto) in never.iter().filter(|e| have(e.0)) {
            let r = decode_file(&mut reg, &root.join(file), None, rate_of(file), false).expect(file);
            if r.decodes.iter().any(|d| d.protocol == proto) {
                missing.push(format!("{file}: decoded as {proto}"));
            }
        }
        // The burst at the carrier's offset, every pulse as rtl_433 measures it (`-A`): the Chrysler
        // remotes' ~7 ms lead-in carrier, their preamble of short pulses 3.7 ms apart (which pass 2
        // used to erase) and the PWM data, with at least rtl_433's pulse count less a few.
        // (file, rate, offset kHz, high pulse lengths µs, minimum number of pulses)
        let bursts: &[(&str, u32, f32, &[f32], usize)] = &[
            ("chrysler_car_remote/01/lock_315.1M_920k.cu8", 920_000, -318.0, &[323.0, 650.0, 7377.0], 118),
            ("chrysler_car_remote/02/panic_315.1M_920k.cu8", 920_000, -126.0, &[338.0, 653.0, 7097.0], 118),
            ("chrysler_car_remote/03/panic_315.1M_920k.cu8", 920_000, -93.0, &[326.0, 640.0], 53),
            ("chrysler_car_remote/04/panic_315.1M_920k.cu8", 920_000, -384.0, &[310.0, 621.0, 6950.0], 118),
            ("chrysler_car_remote/05/panic_315.1M_920k.cu8", 920_000, -74.0, &[333.0, 657.0, 7263.0], 118),
            ("Microchip/HCS361/01/lock_315.1M_250k.cu8", 250_000, -87.0, &[208.0, 412.0], 30),
            ("Microchip/HCS361/04/panic_315.1M_250k.cu8", 250_000, -90.0, &[208.0, 412.0], 30),
            ("Microchip/HCS361/04/unlock_315.1M_250k.cu8", 250_000, -98.0, &[208.0, 412.0], 30),
        ];
        for &(file, rate, off_khz, highs, min_pulses) in bursts.iter().filter(|b| have(b.0)) {
            let bytes = std::fs::read(root.join(file)).expect(file);
            let mut p = RxPipeline::new(rate, 0.0, 315_000_000);
            let mut got = p.process(&bytes, IqFormat::Cu8);
            got.extend(p.flush());
            let best = got.iter().filter(|b| b.am.is_some()).max_by_key(|b| b.am.as_ref().map_or(0, Vec::len));
            let ok = best.is_some_and(|b| {
                let pulses: Vec<f32> = b.am.as_ref().unwrap().iter().filter(|l| l.level).map(|l| l.duration_us as f32).collect();
                let clean = pulses.iter().filter(|&&d| highs.iter().any(|&h| (d - h).abs() < 0.12 * h)).count();
                (b.offset_hz / 1e3 - off_khz).abs() < 15.0 && b.snr_db > 10.0 && pulses.len() >= min_pulses && clean as f32 >= 0.9 * pulses.len() as f32
            });
            if !ok {
                missing.push(format!(
                    "{file}: no clean burst at {off_khz} kHz: {:?}",
                    got.iter().map(|b| (b.offset_hz, b.snr_db, b.am.as_ref().map(|p| p.len()))).collect::<Vec<_>>()
                ));
            }
        }
        // Elero (CC1101 GFSK, 13 µs bits): the FM pulses are whole multiples of 13 µs.
        for file in ["elero/01/g003_869.4M_2048k.cu8", "elero/02/g010_869.4M_2048k.cu8", "elero/03/g011_869.4M_2048k.cu8"].into_iter().filter(|f| have(f)) {
            let bytes = std::fs::read(root.join(file)).expect(file);
            let mut p = RxPipeline::new(2_048_000, 0.0, 869_400_000);
            let mut got = p.process(&bytes, IqFormat::Cu8);
            got.extend(p.flush());
            let fm: Vec<u32> = got.iter().filter_map(|b| b.fm.as_ref()).flatten().map(|l| l.duration_us).filter(|&d| d < 200).collect();
            let clean = fm.iter().filter(|&&d| (d as f32 / 13.0 - (d as f32 / 13.0).round()).abs() < 0.25).count();
            if fm.len() < 150 || (clean as f32) < 0.95 * fm.len() as f32 {
                missing.push(format!("{file}: {} FM pulses, {clean} on the 13 µs grid", fm.len()));
            }
        }
        assert!(missing.is_empty(), "{}", missing.join("\n"));
    }
}
