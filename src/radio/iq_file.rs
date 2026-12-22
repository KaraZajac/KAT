//! IQ file input (`:iq`, `kat --iq`, `:load` on a `.cs8`/`.cu8`): run a recording through the same
//! [`RxPipeline`] as live RX on a background thread and emit its captures through the radio event
//! channel, so decoding, de-duplication and research mode behave exactly as for live signals. Works
//! without any radio attached.
//!
//! Formats: `.cs8` (hackrf_transfer, signed 8-bit), `.cu8` (rtl_sdr / rtl_433, unsigned 8-bit),
//! `.cf32` (GNU Radio / URH float32), and a PortaPack's `.C8` (signed 8-bit) and `.C16` (signed
//! 16-bit). Centre frequency and sample rate come from the command, else from the text file a
//! PortaPack writes beside its capture ([`sidecar_hints`]), else from the file name (KAT
//! `kat_<centre>Hz_<rate>sps[_rx<target>Hz]_…`, rtl_433 `…_433.92M_250k`, gqrx-style bare
//! numbers), else the current frequency and 2 MS/s.

use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::mpsc::Sender;
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use crate::app::RadioEvent;

use super::dsp::IqFormat;
use super::pipeline::RxPipeline;
use super::rx::burst_captures;

/// Default sample rate when neither the command, a sidecar file nor the file name gives one.
pub const DEFAULT_FILE_RATE: u32 = 2_000_000;
/// The IQ file names KAT reads, for messages.
pub const IQ_EXTENSIONS: &str = ".cs8, .cu8, .cf32, .C8, .C16";
/// Lowest sample rate the pipeline decodes (`kat --rate` checks it up front).
pub const MIN_FILE_RATE: u32 = 200_000;
/// Highest sample rate KAT takes from anywhere (`--rate`, a file name, a PortaPack's `.TXT`).
pub const MAX_FILE_RATE: u32 = 40_000_000;
/// Lowest centre frequency a PortaPack `.TXT` is believed for (the file-name hints' range).
const MIN_SIDECAR_CENTRE: u32 = 24_000_000;

/// Frequency / rate hints found in a file name.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct NameHints {
    /// Centre frequency of the samples (Hz).
    pub centre: Option<u32>,
    /// Sample rate (S/s).
    pub rate: Option<u32>,
    /// Target the recording was made for, if not the centre (KAT's `rx<target>Hz`).
    pub target: Option<u32>,
    /// Where the recording was made, from a PortaPack/Mayhem sidecar's `latitude`/`longitude`.
    pub latitude: Option<f64>,
    pub longitude: Option<f64>,
}

fn parse_scaled(num: &str, scale: f64) -> Option<f64> {
    let v: f64 = num.parse().ok()?;
    (v.is_finite() && v > 0.0).then_some(v * scale)
}

/// Split a token like "433.92M" into ("433.92", "M").
fn split_number(tok: &str) -> (&str, &str) {
    let end = tok
        .char_indices()
        .find(|&(_, c)| !(c.is_ascii_digit() || c == '.'))
        .map(|(i, _)| i)
        .unwrap_or(tok.len());
    (&tok[..end], &tok[end..])
}

/// Bare 8-digit YYYYMMDD or 6-digit HHMMSS tokens (gqrx/SDR++ time stamps) are not rates.
fn looks_like_date_or_time(num: &str) -> bool {
    let d: Vec<u32> = num.bytes().map(|b| (b - b'0') as u32).collect();
    let two = |i: usize| d[i] * 10 + d[i + 1];
    match d.len() {
        8 => (19..=20).contains(&two(0)) && (1..=12).contains(&two(4)) && (1..=31).contains(&two(6)),
        6 => two(0) <= 23 && two(2) <= 59 && two(4) <= 59,
        _ => false,
    }
}

/// URH names a recording `HackRF-20231104_153000-433_92MHz-2_4MSps-2MHz.complex`: it writes the decimal
/// point of its numbers as `_`, which is a separator in the other names, so 433.92 MHz read as 92 MHz.
/// Only a whole field between dashes of that form gets its point back.
fn urh_decimals(stem: &str) -> String {
    let point = |field: &str| {
        let (whole, rest) = field.split_once('_')?;
        let (fraction, unit) = split_number(rest);
        let digits = |s: &str, max: usize| (1..=max).contains(&s.len()) && s.bytes().all(|b| b.is_ascii_digit());
        let unit = ["khz", "mhz", "ksps", "msps"].iter().any(|u| unit.eq_ignore_ascii_case(u));
        (unit && digits(whole, 4) && digits(fraction, 3)).then(|| format!("{whole}.{rest}"))
    };
    stem.split('-').map(|field| point(field).unwrap_or_else(|| field.to_string())).collect::<Vec<_>>().join("-")
}

/// Read frequency/rate hints from a file name (see the module docs for the conventions).
pub fn parse_name_hints(name: &str) -> NameHints {
    let stem = Path::new(name).file_stem().and_then(|s| s.to_str()).unwrap_or(name);
    let stem = urh_decimals(stem);
    let mut h = NameHints::default();
    let is_freq = |v: f64| (24e6..=7.25e9).contains(&v);
    let is_rate = |v: f64| (100e3..=40e6).contains(&v);
    // Bare numbers (gqrx) are deferred to a second pass: a token that carries a unit ("433.92M",
    // "250k") must win over a bare number, whichever comes first in the name (a 10-digit field like
    // Doitrand's `0001001010` otherwise read as a 1 MS/s rate and beat the real `250k`).
    let mut bare: Vec<f64> = Vec::new();
    // '-' too: rtl_433 test files are named like "hcs362-pwm-button2-868.3M_1000k".
    for tok in stem.split(['_', ' ', ',', '-']) {
        if tok.is_empty() {
            continue;
        }
        if let Some(rest) = tok.strip_prefix("rx") {
            let (num, unit) = split_number(rest);
            if unit.eq_ignore_ascii_case("hz") {
                if let Some(v) = parse_scaled(num, 1.0).filter(|&v| is_freq(v)) {
                    h.target.get_or_insert(v.round() as u32);
                }
            }
            continue;
        }
        let (num, unit) = split_number(tok);
        if num.is_empty() {
            continue;
        }
        let unit = unit.to_ascii_lowercase();
        let (freq, rate) = match unit.as_str() {
            "hz" => (parse_scaled(num, 1.0), None),
            "khz" => (parse_scaled(num, 1e3), None),
            "mhz" => (parse_scaled(num, 1e6), None),
            "sps" | "s" => (None, parse_scaled(num, 1.0)),
            "ksps" | "k" => (None, parse_scaled(num, 1e3)),
            "msps" => (None, parse_scaled(num, 1e6)),
            // "433.92M" is a frequency, "2M" / "2.4M" a sample rate.
            "m" => match parse_scaled(num, 1e6) {
                Some(v) if v >= 24e6 => (Some(v), None),
                v => (None, v),
            },
            // Bare numbers: deferred, so a unit-bearing token is read first.
            "" if !num.contains('.') && !looks_like_date_or_time(num) => {
                bare.extend(parse_scaled(num, 1.0));
                (None, None)
            }
            _ => (None, None),
        };
        if let Some(v) = freq.filter(|&v| is_freq(v)) {
            h.centre.get_or_insert(v.round() as u32);
        }
        if let Some(v) = rate.filter(|&v| is_rate(v)) {
            h.rate.get_or_insert(v.round() as u32);
        }
    }
    // The bare numbers fill only the gaps the unit-bearing tokens left (gqrx: big ones are
    // frequencies, mid-size ones rates), in name order.
    for v in bare {
        if is_freq(v) {
            h.centre.get_or_insert(v.round() as u32);
        } else if v >= 200e3 && is_rate(v) {
            h.rate.get_or_insert(v.round() as u32);
        }
    }
    h
}

/// Parse a frequency argument, the one parser of `--freq`, `:freq`, `:iq` and `:hop`: a number
/// with an optional unit in any case, spaces allowed ("433.92", "433.92M", "433.92MHz",
/// "433.92 mhz", "433920k", "433920000", "433920000Hz"). A bare number is MHz below 10 000, else
/// Hz. None outside 24 MHz–4.29 GHz (what a u32 in Hz holds).
pub fn parse_frequency_arg(s: &str) -> Option<u32> {
    // Spaces around the value and before its unit, never inside the number: removing them all
    // read `:freq 433.92 315` as 433.92315 MHz.
    let t = s.trim().to_ascii_lowercase();
    let units = [("ghz", 1e9), ("mhz", 1e6), ("khz", 1e3), ("hz", 1.0), ("g", 1e9), ("m", 1e6), ("k", 1e3)];
    let (num, scale) = units
        .iter()
        .find_map(|&(unit, scale)| t.strip_suffix(unit).map(|n| (n.trim_end(), Some(scale))))
        .unwrap_or((t.as_str(), None));
    if num.chars().any(char::is_whitespace) {
        return None;
    }
    let v: f64 = num.parse().ok()?;
    let hz = v * scale.unwrap_or(if v < 10_000.0 { 1e6 } else { 1.0 });
    (24e6..=7.25e9).contains(&hz).then(|| hz.round()).filter(|&hz| hz <= f64::from(u32::MAX)).map(|hz| hz as u32)
}

/// Parse a sample-rate argument: "2M", "2.4M", "2048k", "2000000", "2.048" (MS/s below 100).
pub fn parse_rate_arg(s: &str) -> Option<u32> {
    let s = s.trim().to_ascii_lowercase();
    let s = s.trim_end_matches("sps").trim_end_matches("s/s");
    let (num, scale) = if let Some(n) = s.strip_suffix('m') {
        (n, 1e6)
    } else if let Some(n) = s.strip_suffix('k') {
        (n, 1e3)
    } else {
        (s, 1.0)
    };
    let mut v: f64 = num.parse().ok()?;
    v *= scale;
    if scale == 1.0 && v < 100.0 {
        v *= 1e6;
    }
    (100e3..=40e6).contains(&v).then(|| v.round() as u32)
}

/// The most a sidecar text file is read: Mayhem's is under a hundred bytes.
const SIDECAR_MAX_BYTES: u64 = 4096;

/// Centre frequency and sample rate from the text of a PortaPack capture's `.TXT` (Mayhem's
/// `metadata_file.cpp`): lines `center_frequency=<Hz>` and `sample_rate=<S/s>`, decimal. Other
/// lines (its `latitude`, `longitude`, …), values that are not a number above 0 and a centre below
/// 24 MHz are ignored; a byte-order mark (the file saved again by an editor) is skipped. The rate
/// is kept as written: [IqFileSpec::resolve] refuses one the pipeline cannot use. KAT adds
/// `target_frequency=<Hz>` to the ones it writes (a user-named `:record`, `recorder::write_recording_sidecar`):
/// the channel the recording was made for, which is not the centre.
pub fn parse_sidecar(text: &str) -> NameHints {
    let mut hints = NameHints::default();
    for line in text.trim_start_matches('\u{feff}').lines() {
        let Some((key, value)) = line.split_once('=') else { continue };
        let value = value.trim();
        // Location lines are signed decimals (Mayhem writes them when a GPS module is fitted); a
        // 0/0 fix is "no fix" and is ignored. These come before the u32-only frequency parse below.
        match key.trim() {
            "latitude" => hints.latitude = value.parse::<f64>().ok().filter(|v| *v != 0.0 && v.abs() <= 90.0),
            "longitude" => hints.longitude = value.parse::<f64>().ok().filter(|v| *v != 0.0 && v.abs() <= 180.0),
            _ => {}
        }
        let Some(value) = value.parse::<u32>().ok().filter(|&v| v > 0) else { continue };
        match key.trim() {
            "center_frequency" if value >= MIN_SIDECAR_CENTRE => hints.centre = Some(value),
            "sample_rate" => hints.rate = Some(value),
            "target_frequency" if value >= MIN_SIDECAR_CENTRE => hints.target = Some(value),
            _ => {}
        }
    }
    hints
}

/// What the text file beside a recording says: `<name>.TXT` (or `.txt`) next to `<name>.C16`, as
/// a PortaPack's Capture app writes it. Nothing when there is no such file.
pub fn sidecar_hints(path: &Path) -> NameHints {
    for ext in ["TXT", "txt"] {
        let Ok(file) = std::fs::File::open(path.with_extension(ext)) else { continue };
        let mut bytes = Vec::new();
        // Lossily: a file that is not UTF-8, or whose cut falls inside a character, still reads.
        if file.take(SIDECAR_MAX_BYTES).read_to_end(&mut bytes).is_ok() {
            let hints = parse_sidecar(&String::from_utf8_lossy(&bytes));
            if hints != NameHints::default() {
                return hints;
            }
        }
    }
    NameHints::default()
}

/// What to process.
#[derive(Debug, Clone)]
pub struct IqFileSpec {
    pub path: PathBuf,
    pub format: IqFormat,
    /// Centre frequency of the samples.
    pub centre_hz: u32,
    /// Channel to decode (tag for the captures); equals the centre unless the name says otherwise.
    pub target_hz: u32,
    pub sample_rate: u32,
    /// Where the recording was made, from its sidecar's `latitude`/`longitude`; stamped on every
    /// capture the file produces.
    pub location: Option<crate::capture::GpsFix>,
}

impl IqFileSpec {
    /// Build a spec: explicit arguments win, then the capture's sidecar text file, then
    /// file-name hints, then the defaults.
    pub fn resolve(path: PathBuf, freq: Option<u32>, rate: Option<u32>, default_freq: u32) -> Result<Self, String> {
        let format = IqFormat::from_path(&path)
            .ok_or_else(|| format!("{}: not an IQ file ({IQ_EXTENSIONS})", path.display()))?;
        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
        let side = sidecar_hints(&path);
        let hints = parse_name_hints(name);
        let centre = freq.or(side.centre).or(hints.centre).unwrap_or(default_freq);
        // A KAT recording names its target relative to its centre (in its name, or in the
        // sidecar of a recording the user named); keep that offset.
        let target = match (side.centre, side.target, hints.centre, hints.target) {
            (Some(c), Some(t), _, _) | (_, _, Some(c), Some(t)) => {
                (centre as i64 + t as i64 - c as i64).clamp(1, u32::MAX as i64) as u32
            }
            _ => centre,
        };
        let sample_rate = rate.or(side.rate).or(hints.rate).unwrap_or(DEFAULT_FILE_RATE);
        if sample_rate < MIN_FILE_RATE {
            return Err(format!("Sample rate {sample_rate} S/s is too low (need ≥ 200 kS/s)"));
        }
        if sample_rate > MAX_FILE_RATE {
            return Err(format!("Sample rate {sample_rate} S/s is too high (KAT takes up to 40 MS/s)"));
        }
        let location = side.latitude.zip(side.longitude).map(|(lat, lon)| crate::capture::GpsFix {
            latitude: lat,
            longitude: lon,
            altitude_m: None,
            accuracy_m: None,
            fix_time: None,
            source: "sidecar".to_string(),
        });
        Ok(Self { path, format, centre_hz: centre, target_hz: target, sample_rate, location })
    }

    /// Seconds of IQ in `bytes` bytes.
    pub fn seconds(&self, bytes: u64) -> f64 {
        bytes as f64 / self.format.bytes_per_sample() as f64 / self.sample_rate as f64
    }
}

/// Result of a finished file.
#[derive(Debug, Clone)]
pub struct IqFileSummary {
    pub bursts: u32,
    pub captures: u32,
    pub seconds: f64,
    pub elapsed: Duration,
    pub cancelled: bool,
}

/// A file being processed in the background.
pub struct IqFileJob {
    pub spec: IqFileSpec,
    progress: Arc<AtomicU32>,
    bursts: Arc<AtomicU32>,
    cancel: Arc<AtomicBool>,
    handle: Option<JoinHandle<Result<IqFileSummary, String>>>,
}

impl IqFileJob {
    /// Start processing `spec`; captures go to `events` as `RadioEvent::SignalCaptured`.
    pub fn spawn(spec: IqFileSpec, events: Sender<RadioEvent>) -> Result<Self, String> {
        let file = std::fs::File::open(&spec.path).map_err(|e| format!("{}: {e}", spec.path.display()))?;
        let total = file.metadata().map(|m| m.len()).unwrap_or(0);
        let progress = Arc::new(AtomicU32::new(0));
        let bursts = Arc::new(AtomicU32::new(0));
        let cancel = Arc::new(AtomicBool::new(false));
        let (p, b, c, s) = (progress.clone(), bursts.clone(), cancel.clone(), spec.clone());
        let handle = std::thread::Builder::new()
            .name("kat-iq-file".to_string())
            .spawn(move || run(file, total, &s, &p, &b, &c, &events))
            .map_err(|e| e.to_string())?;
        Ok(Self { spec, progress, bursts, cancel, handle: Some(handle) })
    }

    /// Fraction done (0..=1).
    pub fn progress(&self) -> f32 {
        self.progress.load(Ordering::Relaxed) as f32 / 1000.0
    }

    /// Bursts found so far.
    pub fn bursts(&self) -> u32 {
        self.bursts.load(Ordering::Relaxed)
    }

    pub fn is_finished(&self) -> bool {
        match &self.handle {
            Some(h) => h.is_finished(),
            None => true,
        }
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    /// Wait for the thread and return its result.
    pub fn join(mut self) -> Result<IqFileSummary, String> {
        match self.handle.take().map(|h| h.join()) {
            Some(Ok(r)) => r,
            Some(Err(_)) => Err("IQ file thread panicked".to_string()),
            None => Err("IQ file job already joined".to_string()),
        }
    }
}

impl Drop for IqFileJob {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

fn run(
    mut file: std::fs::File,
    total: u64,
    spec: &IqFileSpec,
    progress: &AtomicU32,
    bursts_found: &AtomicU32,
    cancel: &AtomicBool,
    events: &Sender<RadioEvent>,
) -> Result<IqFileSummary, String> {
    let t0 = Instant::now();
    let offset = spec.target_hz as f64 - spec.centre_hz as f64;
    if offset.abs() > 0.45 * spec.sample_rate as f64 {
        return Err(format!(
            "target {} Hz is outside the recording ({} Hz ± {} S/s / 2)",
            spec.target_hz, spec.centre_hz, spec.sample_rate
        ));
    }
    let mut pipeline = RxPipeline::new(spec.sample_rate, offset, spec.target_hz);
    let mut buf = vec![0u8; 1 << 20];
    let mut done = 0u64;
    let (mut n_bursts, mut n_caps) = (0u32, 0u32);
    let fs = spec.sample_rate as f64;
    let session = super::rx::new_session();
    let mut emit = |bs: Vec<super::pipeline::Burst>| -> bool {
        for b in bs {
            n_bursts += 1;
            tracing::debug!(
                "IQ file burst at {:.3} s: {:.1} ms, SNR {:.1} dB, offset {:.1} kHz, dev {:?}",
                b.start_sample as f64 / fs,
                b.duration_us as f64 / 1e3,
                b.snr_db,
                b.offset_hz / 1e3,
                b.deviation_hz
            );
            for mut cap in burst_captures(&b, session, fs) {
                n_caps += 1;
                cap.location = spec.location.clone();
                if events.send(RadioEvent::SignalCaptured(cap)).is_err() {
                    return false;
                }
            }
        }
        bursts_found.store(n_bursts, Ordering::Relaxed);
        true
    };
    let mut cancelled = false;
    loop {
        if cancel.load(Ordering::Relaxed) {
            cancelled = true;
            break;
        }
        let n = file.read(&mut buf).map_err(|e| format!("{}: {e}", spec.path.display()))?;
        if n == 0 {
            break;
        }
        done += n as u64;
        let bs = pipeline.process(&buf[..n], spec.format);
        if !emit(bs) {
            cancelled = true;
            break;
        }
        if total > 0 {
            progress.store(((done as f64 / total as f64) * 1000.0).min(1000.0) as u32, Ordering::Relaxed);
        }
    }
    if !cancelled {
        let bs = pipeline.flush();
        emit(bs);
        progress.store(1000, Ordering::Relaxed);
    }
    Ok(IqFileSummary {
        bursts: n_bursts,
        captures: n_caps,
        seconds: spec.seconds(done),
        elapsed: t0.elapsed(),
        cancelled,
    })
}

/// Resolve a user path: as given (with `~/`), else relative to each of `dirs` in turn.
pub fn find_file(user: &str, dirs: &[&Path]) -> Option<PathBuf> {
    let expanded = if let Some(rest) = user.strip_prefix("~/") {
        dirs::home_dir().map(|h| h.join(rest)).unwrap_or_else(|| PathBuf::from(user))
    } else {
        PathBuf::from(user)
    };
    if expanded.is_file() {
        return Some(expanded);
    }
    if expanded.is_relative() {
        for d in dirs {
            let p = d.join(&expanded);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    None
}

/// True for file names the IQ input understands.
pub fn is_iq_path(path: &Path) -> bool {
    IqFormat::from_path(path).is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// URH's default names write 433.92 as `433_92`: they read as 92 MHz (and 2.5 MS/s as 5). The
    /// time stamp before them, and the names of other programs, read as before.
    #[test]
    fn urh_names_get_their_decimal_point_back() {
        let read = |name: &str| {
            let h = parse_name_hints(name);
            (h.centre, h.rate)
        };
        assert_eq!(read("HackRF-20231104_153000-433_92MHz-2MSps-2MHz.complex"), (Some(433_920_000), Some(2_000_000)));
        assert_eq!(read("AirSpy R2-20231104_153000-868_35MHz-2_5MSps.complex"), (Some(868_350_000), Some(2_500_000)));
        assert_eq!(read("RTL-SDR-20231104_153000-315MHz-1MSps-1MHz.complex"), (Some(315_000_000), Some(1_000_000)));
        // Two fields, not one number.
        assert_eq!(read("fob_433.92M_2M.cu8"), (Some(433_920_000), Some(2_000_000)));
        assert_eq!(read("hcs362-pwm-button2-868.3M_1000k.cu8"), (Some(868_300_000), Some(1_000_000)));
        assert_eq!(urh_decimals("g001_433.92M_250k"), "g001_433.92M_250k");
        assert_eq!(urh_decimals("20231104_153000"), "20231104_153000");
    }

    #[test]
    fn name_hints() {
        let h = parse_name_hints("kat_433670000Hz_2000000sps_rx433920000Hz_20261104-153000.cs8");
        assert_eq!(h, NameHints { centre: Some(433_670_000), rate: Some(2_000_000), target: Some(433_920_000), latitude: None, longitude: None });
        let h = parse_name_hints("g001_433.92M_250k.cu8");
        assert_eq!(h, NameHints { centre: Some(433_920_000), rate: Some(250_000), target: None, latitude: None, longitude: None });
        let h = parse_name_hints("gqrx_20231104_120000_433920000_2000000_fc.raw");
        assert_eq!((h.centre, h.rate), (Some(433_920_000), Some(2_000_000)));
        let h = parse_name_hints("fob 315MHz 2.4M.cs8");
        assert_eq!((h.centre, h.rate), (Some(315_000_000), Some(2_400_000)));
        assert_eq!(parse_name_hints("capture.cs8"), NameHints::default());
        let h = parse_name_hints("hcs362-pwm-button2-868.3M_1000k.cu8");
        assert_eq!((h.centre, h.rate), (Some(868_300_000), Some(1_000_000)));
        // A unit-bearing token wins over a bare 10-digit field whatever the order (rtl_433_tests
        // names like Doitrand's and GM TPMS's; the bare number used to beat the real rate/freq).
        let h = parse_name_hints("doitrand_0001001010_433.92M_250k.cu8");
        assert_eq!((h.centre, h.rate), (Some(433_920_000), Some(250_000)));
        let h = parse_name_hints("gm_1111111111_315M_1000k.cu8");
        assert_eq!((h.centre, h.rate), (Some(315_000_000), Some(1_000_000)));
        // With no unit-bearing token, bare numbers still fill both (gqrx order: freq then rate).
        let h = parse_name_hints("gqrx_433920000_2000000.raw");
        assert_eq!((h.centre, h.rate), (Some(433_920_000), Some(2_000_000)));
    }

    #[test]
    fn frequency_arguments_take_any_unit() {
        // Any unit case, spaces, Hz / kHz / GHz; a bare number is MHz below 10 000.
        for s in ["433.92MHz", "433.92mhz", "433.92 MHz", " 433.92 mhz ", "433.92m", "433920000Hz", "433920 kHz", "433920K", "0.43392GHz"] {
            assert_eq!(parse_frequency_arg(s), Some(433_920_000), "{s}");
        }
        assert_eq!(parse_frequency_arg("315"), Some(315_000_000));
        assert_eq!(parse_frequency_arg("868350000"), Some(868_350_000));
        assert_eq!(parse_frequency_arg("4.29GHz"), Some(4_290_000_000));
        // Units mean what they say ("433.92Hz" is 433.92 Hz); out of range (9999 MHz, 4.3 GHz no
        // longer fits a u32 in Hz) or junk is None.
        // Two numbers are no frequency ("433.92 315" was read as 433.92315 MHz).
        for s in ["433.92Hz", "5", "5M", "9999", "4.3GHz", "", "MHz", "433.92 MHz MHz", "-433.92", "NaN", "inf", "433,92", "433.92 315", "433 920 000"] {
            assert_eq!(parse_frequency_arg(s), None, "{s}");
        }
    }

    #[test]
    fn arguments() {
        assert_eq!(parse_frequency_arg("433.92"), Some(433_920_000));
        assert_eq!(parse_frequency_arg("433920000"), Some(433_920_000));
        assert_eq!(parse_frequency_arg("433.92M"), Some(433_920_000));
        assert_eq!(parse_frequency_arg("x"), None);
        assert_eq!(parse_rate_arg("2M"), Some(2_000_000));
        assert_eq!(parse_rate_arg("2.4"), Some(2_400_000));
        assert_eq!(parse_rate_arg("2048k"), Some(2_048_000));
        assert_eq!(parse_rate_arg("250000"), Some(250_000));
        assert_eq!(parse_rate_arg("2e6"), Some(2_000_000));
        assert_eq!(parse_rate_arg("fast"), None);
    }

    #[test]
    fn spec_resolution() {
        let s = IqFileSpec::resolve(PathBuf::from("kat_433670000Hz_2000000sps_rx433920000Hz_x.cs8"), None, None, 315_000_000).unwrap();
        assert_eq!((s.centre_hz, s.target_hz, s.sample_rate), (433_670_000, 433_920_000, 2_000_000));
        // An explicit centre keeps the recorded target offset.
        let s = IqFileSpec::resolve(PathBuf::from("kat_433670000Hz_2000000sps_rx433920000Hz_x.cs8"), Some(433_680_000), None, 0).unwrap();
        assert_eq!(s.target_hz, 433_930_000);
        let s = IqFileSpec::resolve(PathBuf::from("fob.cu8"), None, Some(2_048_000), 868_350_000).unwrap();
        assert_eq!((s.format, s.centre_hz, s.target_hz, s.sample_rate), (IqFormat::Cu8, 868_350_000, 868_350_000, 2_048_000));
        assert!(IqFileSpec::resolve(PathBuf::from("fob.sub"), None, None, 0).is_err());
    }

    /// A PortaPack capture: `.C8` / `.C16` with the `.TXT` its Capture app writes beside it.
    #[test]
    fn portapack_captures() {
        // Mayhem's file, with the lines it adds when it has a position.
        let text = "center_frequency=433650000\nsample_rate=1000000\nlatitude=1.2345678\nlongitude=2.3456789\n";
        assert_eq!(parse_sidecar(text), NameHints { centre: Some(433_650_000), rate: Some(1_000_000), target: None, latitude: Some(1.2345678), longitude: Some(2.3456789) });
        assert_eq!(parse_sidecar("sample_rate = 500000 \r\n"), NameHints { centre: None, rate: Some(500_000), target: None, latitude: None, longitude: None });
        for junk in ["", "notes about this fob", "center_frequency=\nsample_rate=0\n", "sample_rate=fast", "sample_rate=-5"] {
            assert_eq!(parse_sidecar(junk), NameHints::default(), "{junk:?}");
        }
        // Saved again by an editor (a byte-order mark first); a centre no radio tunes is ignored.
        let bom = "\u{feff}center_frequency=433650000\r\nsample_rate=1000000\r\n";
        assert_eq!(parse_sidecar(bom), NameHints { centre: Some(433_650_000), rate: Some(1_000_000), target: None, latitude: None, longitude: None });
        assert_eq!(parse_sidecar("center_frequency=1\nsample_rate=1000000\n"), NameHints { centre: None, rate: Some(1_000_000), target: None, latitude: None, longitude: None });

        let dir = std::env::temp_dir().join(format!("kat-portapack-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        // No sidecar: the formats alone, the name's hints and the defaults as for any recording.
        let s = IqFileSpec::resolve(dir.join("BBD_0001.C16"), None, None, 315_000_000).unwrap();
        assert_eq!((s.format, s.centre_hz, s.sample_rate), (IqFormat::Cs16, 315_000_000, DEFAULT_FILE_RATE));
        let s = IqFileSpec::resolve(dir.join("fob_433.92M_250k.c8"), None, None, 0).unwrap();
        assert_eq!((s.format, s.centre_hz, s.sample_rate), (IqFormat::Cs8, 433_920_000, 250_000));
        // With it: the sidecar wins over the name, the command over both.
        std::fs::write(dir.join("BBD_0001.TXT"), "center_frequency=433650000\nsample_rate=1000000\n").unwrap();
        let s = IqFileSpec::resolve(dir.join("BBD_0001.C16"), None, None, 315_000_000).unwrap();
        assert_eq!((s.centre_hz, s.target_hz, s.sample_rate), (433_650_000, 433_650_000, 1_000_000));
        let s = IqFileSpec::resolve(dir.join("BBD_0001.C16"), Some(433_920_000), Some(500_000), 0).unwrap();
        assert_eq!((s.centre_hz, s.sample_rate), (433_920_000, 500_000));
        std::fs::write(dir.join("fob_433.92M_250k.txt"), "sample_rate=2000000\n").unwrap();
        let s = IqFileSpec::resolve(dir.join("fob_433.92M_250k.c8"), None, None, 0).unwrap();
        assert_eq!((s.centre_hz, s.sample_rate), (433_920_000, 2_000_000), "lower-case .txt; the name's frequency stays");
        // A rate the pipeline cannot decode is refused as for any file, too low or too high.
        std::fs::write(dir.join("slow.TXT"), "center_frequency=433920000\nsample_rate=100000\n").unwrap();
        assert!(IqFileSpec::resolve(dir.join("slow.C16"), None, None, 0).is_err());
        std::fs::write(dir.join("huge.TXT"), "center_frequency=433920000\nsample_rate=4000000000\n").unwrap();
        assert!(IqFileSpec::resolve(dir.join("huge.C16"), None, None, 0).is_err());
        // A sidecar that is not UTF-8 (or cut inside a character) still gives its numbers.
        std::fs::write(dir.join("latin.TXT"), b"center_frequency=433650000\nsample_rate=1000000\nnote=caf\xe9\n").unwrap();
        let s = IqFileSpec::resolve(dir.join("latin.C8"), None, None, 0).unwrap();
        assert_eq!((s.centre_hz, s.sample_rate), (433_650_000, 1_000_000));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
