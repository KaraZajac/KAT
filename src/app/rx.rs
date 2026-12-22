//! Receive features on the app side: IQ files (`:iq`, `kat --iq`, `.cs8`/`.cu8` in the `:load`
//! browser), IQ recording (`:record`), frequency hopping (`:hop`, the Hop setting), and the state the
//! header and status bar show. Recording and hopping are the selected radio's (app/radios.rs). A
//! child module of `app` (`mod rx;`), so it can use App's fields.

use std::collections::HashMap;
use std::path::PathBuf;

use anyhow::Result;

use super::{App, RadioDevice, RadioState};
use crate::capture::{Capture, OnAir};
use crate::radio::dsp::IqFormat;
use crate::radio::hopper::{fob_not_heard, format_mhz, parse_frequency_list, HopPlan, DECODE_PAUSE_DWELLS};
use crate::radio::iq_file::{find_file, parse_frequency_arg, parse_rate_arg, IqFileJob, IqFileSpec};
use crate::radio::recorder::{recording_file_name, resolve_record_path, RecordingStatus, RecordingSummary};
use crate::radio::rx::lo_for;
use crate::plural;

/// App-side receive state (the `rx` field of `App`).
pub struct RxExtras {
    /// IQ file being processed in the background.
    pub iq_job: Option<IqFileJob>,
    /// Captures the job added to the list, for its report (the list also grows with what the
    /// radios hear meanwhile, and shrinks when captures are deleted).
    iq_added: usize,
    /// Captures already looked at by the pause-after-decode logic.
    seen_captures: usize,
    /// With duplicates kept (`ignore_duplicates = false`): when each decoded signal was last on
    /// the air, per receive session (each radio's receive runs and IQ files have their own, so
    /// several radios do not wipe each other's).
    recent: HashMap<u64, HashMap<SignalKey, OnAir>>,
}

/// A decoded signal for [RxExtras::repeat_of_recent]: protocol, data, serial, button, counter (as
/// `files::is_duplicate` compares them: `data` holds only the fixed part of a long frame such as
/// Honda V5's, so without the counter two quick presses were one).
type SignalKey = (String, u64, Option<u32>, Option<u8>, Option<u16>);

/// "A fob on 433.92 MHz is not heard: 433.00 MHz hears 431.86–433.64 MHz (use 433.92)", when a
/// fob frequency of the default hop list is near `targets` but none of them hears it
/// ([fob_not_heard]). `433` is 433.000 MHz, and a receiver hears only 0.64 MHz above it.
pub(super) fn not_heard_note(device: &RadioDevice, targets: &[u32]) -> Option<String> {
    let heard = device.heard_range()?;
    let (fob, target) = fob_not_heard(targets, heard)?;
    let edge = |d: f64| format_mhz(((f64::from(target) + d) / 1e4).round() as u32 * 10_000);
    Some(format!(
        "A fob on {} MHz is not heard: {} MHz hears {}–{} MHz (use {})",
        format_mhz(fob),
        format_mhz(target),
        edge(heard.0),
        edge(heard.1),
        format_mhz(fob)
    ))
}

/// Receive sessions [RxExtras::repeat_of_recent] remembers (the newest: several radios receive
/// at once, and every retune starts a session).
const RECENT_SESSIONS: usize = 16;

/// Repeats of one signal closer than this on the air are one press, as in Flipper-ARF's receive
/// history (`subghz_history_add_to_history`: 500 ms; Momentum uses 600 ms).
const REPEAT_WINDOW_US: u64 = 500_000;

/// A received burst (live or from an IQ file) as captures: one per distinct decode, as a RAW
/// `.sub` import gives and as ProtoPirate's receive history lists every decoded frame (a burst can
/// hold several: back-to-back presses with new counters, a fob alternating two frames). Each holds
/// the pulses of its frame and that frame's repeats, the last one also the burst's tail, so a
/// press that repeats one frame is one capture of the whole burst, on the air when its pulses were.
/// A frame that comes back later in the burst is left out (`ignore_duplicates`), or with duplicates
/// kept is a capture of its own, for [RxExtras::repeat_of_recent] to judge by its on-air time.
/// Nothing decoded: the KeeLoq keystore fallback, else one unknown capture of the burst (config
/// `show_unknown_signals`).
fn received_captures(
    protocols: &mut crate::protocols::ProtocolRegistry,
    burst: Capture,
    show_unknown: bool,
    keep_duplicates: bool,
) -> Vec<Capture> {
    use crate::capture::StoredLevelDuration;
    let pairs: Vec<crate::radio::LevelDuration> =
        burst.raw_pairs.iter().map(|p| crate::radio::LevelDuration::new(p.level, p.duration_us)).collect();
    let decodes = protocols.process_signal_stream_path_located(&pairs, burst.frequency, burst.received_rf);
    if decodes.is_empty() {
        let mut capture = burst;
        if let Some((name, decoded)) = protocols.process_signal_path(&pairs, capture.frequency, capture.received_rf) {
            capture.protocol = Some(name);
            super::files::set_decode(&mut capture, &decoded);
        }
        return if show_unknown || capture.protocol.is_some() { vec![capture] } else { Vec::new() };
    }
    // Consecutive decodes of the same frame (its repeats) form one group of pulses, from its first
    // frame's start to its last frame's end, the last group to the burst's end. Each frame's place
    // comes from the decoder pass: segments are not always end to end (an `autobf` unchecked PSA
    // frame lies inside the next frame's segment), so adding up their lengths shifted every later
    // capture's pulses, and could run past the burst.
    let key = |name: &str, d: &crate::protocols::DecodedSignal| (name.to_string(), d.data, d.extra, d.serial, d.button, d.counter);
    let mut groups: Vec<(String, crate::protocols::DecodedSignal, usize, usize)> = Vec::new(); // (name, decode, start, end)
    for (name, decoded, at) in decodes {
        match groups.last_mut() {
            Some(g) if key(&g.0, &g.1) == key(&name, &decoded) => g.3 = g.3.max(at.end),
            _ => groups.push((name, decoded, at.start, at.end)),
        }
    }
    if let Some(last) = groups.last_mut() {
        last.3 = pairs.len();
    }
    // Time from the burst's start to each pair, for the groups' on-air times.
    let offsets: Vec<u64> = std::iter::once(0)
        .chain(burst.raw_pairs.iter().scan(0u64, |t, p| {
            *t += u64::from(p.duration_us);
            Some(*t)
        }))
        .collect();
    let mut seen = std::collections::HashSet::new();
    let mut out = Vec::new();
    for (name, decoded, start, end) in groups {
        if !seen.insert(key(&name, &decoded)) && !keep_duplicates {
            continue;
        }
        let mut capture = burst.clone();
        capture.raw_pairs = burst.raw_pairs[start..end]
            .iter()
            .map(|p| StoredLevelDuration { level: p.level, duration_us: p.duration_us })
            .collect();
        capture.on_air = burst.on_air.map(|t| OnAir {
            session: t.session,
            start_us: t.start_us + offsets[start],
            end_us: t.start_us + offsets[end],
        });
        capture.protocol = Some(name);
        super::files::set_decode(&mut capture, &decoded);
        out.push(capture);
    }
    out
}

/// Most raw IQ the listed captures keep in memory (bytes): two minutes of signal at 2 MS/s.
const IQ_MEMORY_MAX: usize = 512 << 20;

/// Drop the raw IQ of the oldest captures once the list holds more than `max` bytes of it: a burst
/// is 4 MB a second at 2 MS/s, nothing let go of it, and a receiver left on for a day in a busy band
/// (unknown signals are listed) filled the memory. The captures keep their pulses and their decode;
/// only a `.fob` exported from them later has no IQ. Captures of one burst share their buffer, which
/// counts once.
fn trim_iq(captures: &mut [Capture], max: usize) {
    let mut held = 0;
    let mut last: Option<std::sync::Arc<crate::capture::BurstIq>> = None;
    for c in captures.iter_mut().rev() {
        let Some(iq) = &c.iq else { continue };
        if !last.as_ref().is_some_and(|l| std::sync::Arc::ptr_eq(l, iq)) {
            held += iq.samples.len();
            last = Some(iq.clone());
        }
        if held > max {
            c.iq = None;
        }
    }
}

impl App {
    /// [received_captures] of a burst into the list. A decoded capture equal to one in the list
    /// (protocol, data, serial, button, counter) is skipped (config `ignore_duplicates`, the default). With
    /// duplicates kept, every press is listed, and only a repeat of a signal on the air less than
    /// 500 ms before is skipped, as a Flipper's receive history does: the same press still going,
    /// or reported twice (by the AM and FM paths, or on both sides of a long transmission's cut).
    ///
    /// `radio`: the radio that received it (None: an IQ file). One heard while another of KAT's
    /// radios was transmitting near its frequency is KAT's own transmission ([Capture::own_tx]):
    /// listed as such, with no key search, and the status line says the transmission was heard.
    pub(super) fn add_received_signal(&mut self, burst: Capture, radio: Option<usize>) {
        let show_unknown = self.storage.config.show_unknown_signals;
        let keep_duplicates = !self.storage.config.ignore_duplicates;
        let own_tx = radio.and_then(|i| self.own_tx_of(&burst, i));
        let (mut added, mut duplicates) = (0, 0);
        let mut listed = Vec::new();
        for mut capture in received_captures(&mut self.protocols, burst, show_unknown, keep_duplicates) {
            capture.own_tx = own_tx.clone();
            // autobf: listed only if its key is found (app/auto_bf.rs); never for KAT's own.
            if capture.protocol.as_deref() == Some(crate::protocols::PSA_UNCHECKED_NAME) {
                if own_tx.is_none() {
                    self.auto_bf_unchecked(capture);
                }
                continue;
            }
            match self.list_received(capture) {
                Some(id) => {
                    listed.push(id);
                    added += 1;
                }
                None => duplicates += 1,
            }
        }
        if radio.is_none() {
            self.rx.iq_added += added;
        }
        if let Some(tx) = &own_tx {
            if added + duplicates > 0 {
                let heard_by = radio.and_then(|i| self.radios.get(i)).map_or("A radio", |r| r.name.as_str());
                let what = if listed.is_empty() { " (already listed)".to_string() } else { format!(": {}", super::input::ids_text(&listed)) };
                self.status_message = Some(format!("{heard_by} heard {tx}'s transmission{what}"));
            }
            return;
        }
        self.auto_bf_listed(listed);
        match (added, duplicates) {
            (0, 0) => {}
            // Duplicates kept: the same press, still on the air.
            (0, _) if keep_duplicates => {}
            (0, _) => self.status_message = Some("Duplicate signal ignored".to_string()),
            (1, _) => self.status_message = Some("New signal captured".to_string()),
            (n, _) => self.status_message = Some(format!("{n} new signals captured")),
        }
    }
}

impl App {
    /// List one received capture unless the duplicate rules skip it (`ignore_duplicates`: equal to
    /// one in the list; with duplicates kept, a repeat on the air within 500 ms); its id if listed.
    pub(super) fn list_received(&mut self, mut capture: Capture) -> Option<u32> {
        let skip = if self.storage.config.ignore_duplicates {
            self.capture_duplicate_of_existing(&capture)
        } else {
            self.rx.repeat_of_recent(&capture)
        };
        if skip {
            return None;
        }
        capture.id = self.next_capture_id;
        self.next_capture_id += 1;
        let id = capture.id;
        // Autosaved to the session file on the next tick (app/persistence.rs).
        self.captures.push(capture);
        trim_iq(&mut self.captures, IQ_MEMORY_MAX);
        // Selected only when that takes nothing from the user (app/input.rs).
        self.follow_new_capture();
        Some(id)
    }
}

impl RxExtras {
    pub fn new() -> Self {
        Self {
            iq_job: None,
            iq_added: 0,
            seen_captures: 0,
            recent: HashMap::new(),
        }
    }

    /// Whether `capture` repeats a decoded signal that was on the air less than [REPEAT_WINDOW_US]
    /// before it in the same receive session; that sighting then lasts until the repeat's end.
    /// Otherwise `capture` becomes the signal's latest sighting. Unknown signals, and captures
    /// without an on-air time, never repeat.
    fn repeat_of_recent(&mut self, capture: &Capture) -> bool {
        let (Some(name), Some(t)) = (&capture.protocol, capture.on_air) else { return false };
        // Keep the newest sessions (their ids grow), and in this one forget signals long gone.
        if !self.recent.contains_key(&t.session) && self.recent.len() >= RECENT_SESSIONS {
            if let Some(&oldest) = self.recent.keys().min() {
                self.recent.remove(&oldest);
            }
        }
        let recent = self.recent.entry(t.session).or_default();
        recent.retain(|_, s| s.end_us + 10 * REPEAT_WINDOW_US >= t.start_us);
        let key = (name.clone(), capture.data, capture.serial, capture.button, capture.counter);
        match recent.get_mut(&key) {
            Some(s) if t.start_us <= s.end_us + REPEAT_WINDOW_US => {
                s.end_us = s.end_us.max(t.end_us);
                true
            }
            _ => {
                recent.insert(key, t);
                false
            }
        }
    }
}

impl Default for RxExtras {
    fn default() -> Self {
        Self::new()
    }
}

/// What the header shows about a radio's receiving.
pub struct RxHeader {
    /// Hopping: (frequency now, position, list length).
    pub hop: Option<(u32, usize, usize)>,
    pub recording: Option<RecordingStatus>,
}

impl super::Radio {
    /// Its hopping and recording, for the header.
    pub fn rx_header(&self) -> RxHeader {
        let hop = if self.hop.enabled {
            self.device.hop_state().map(|(plan, idx)| {
                let f = if self.state == RadioState::Receiving { self.device.rx_frequency() } else { plan.frequencies[0] };
                (f, idx, plan.frequencies.len())
            })
        } else {
            None
        };
        RxHeader { hop, recording: self.device.recording_status() }
    }
}

/// Receive-side controls, forwarded to the active device.
impl RadioDevice {
    pub fn iq_format(&self) -> IqFormat {
        match self {
            RadioDevice::HackRf(h) => h.iq_format(),
            RadioDevice::RtlSdr(r) => r.iq_format(),
            RadioDevice::Flipper(f) => f.iq_format(),
            RadioDevice::Soapy(s) => s.iq_format(),
        }
    }

    pub fn sample_rate(&self) -> u32 {
        match self {
            RadioDevice::HackRf(h) => h.sample_rate(),
            RadioDevice::RtlSdr(r) => r.sample_rate(),
            RadioDevice::Flipper(f) => f.sample_rate(),
            RadioDevice::Soapy(s) => s.sample_rate(),
        }
    }

    /// What it hears around the frequency it is tuned to, in Hz from it; None for a Flipper (its
    /// CC1101 hears the preset's bandwidth, not KAT's detector band).
    pub fn heard_range(&self) -> Option<(f64, f64)> {
        match self {
            RadioDevice::Flipper(_) => None,
            _ => Some(crate::radio::rx::heard_range(self.sample_rate())),
        }
    }

    /// Frequency being received right now (follows hops).
    pub fn rx_frequency(&self) -> u32 {
        match self {
            RadioDevice::HackRf(h) => h.rx_frequency(),
            RadioDevice::RtlSdr(r) => r.rx_frequency(),
            RadioDevice::Flipper(f) => f.rx_frequency(),
            RadioDevice::Soapy(s) => s.rx_frequency(),
        }
    }

    pub fn set_hopping(&mut self, plan: Option<HopPlan>) {
        match self {
            RadioDevice::HackRf(h) => h.set_hopping(plan),
            RadioDevice::RtlSdr(r) => r.set_hopping(plan),
            RadioDevice::Flipper(f) => f.set_hopping(plan),
            RadioDevice::Soapy(s) => s.set_hopping(plan),
        }
    }

    pub fn hop_state(&self) -> Option<(HopPlan, usize)> {
        match self {
            RadioDevice::HackRf(h) => h.hop_state(),
            RadioDevice::RtlSdr(r) => r.hop_state(),
            RadioDevice::Flipper(f) => f.hop_state(),
            RadioDevice::Soapy(s) => s.hop_state(),
        }
    }

    pub fn hop_pause(&mut self, dwells: u32) {
        match self {
            RadioDevice::HackRf(h) => h.hop_pause(dwells),
            RadioDevice::RtlSdr(r) => r.hop_pause(dwells),
            RadioDevice::Flipper(f) => f.hop_pause(dwells),
            RadioDevice::Soapy(s) => s.hop_pause(dwells),
        }
    }

    pub fn start_recording(&mut self, path: PathBuf) -> Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.start_recording(path),
            RadioDevice::RtlSdr(r) => r.start_recording(path),
            RadioDevice::Flipper(f) => f.start_recording(path),
            RadioDevice::Soapy(s) => s.start_recording(path),
        }
    }

    pub fn stop_recording(&mut self) -> Option<RecordingSummary> {
        match self {
            RadioDevice::HackRf(h) => h.stop_recording(),
            RadioDevice::RtlSdr(r) => r.stop_recording(),
            RadioDevice::Flipper(f) => f.stop_recording(),
            RadioDevice::Soapy(s) => s.stop_recording(),
        }
    }

    pub fn recording_status(&self) -> Option<RecordingStatus> {
        match self {
            RadioDevice::HackRf(h) => h.recording_status(),
            RadioDevice::RtlSdr(r) => r.recording_status(),
            RadioDevice::Flipper(f) => f.recording_status(),
            RadioDevice::Soapy(s) => s.recording_status(),
        }
    }

    pub fn take_ended_recording(&mut self) -> Option<RecordingSummary> {
        match self {
            RadioDevice::HackRf(h) => h.take_ended_recording(),
            RadioDevice::RtlSdr(r) => r.take_ended_recording(),
            RadioDevice::Flipper(f) => f.take_ended_recording(),
            RadioDevice::Soapy(s) => s.take_ended_recording(),
        }
    }
}

/// "12.3 MB"
fn size_str(bytes: u64) -> String {
    if bytes >= 1 << 30 {
        format!("{:.2} GB", bytes as f64 / (1u64 << 30) as f64)
    } else {
        format!("{:.1} MB", bytes as f64 / (1u64 << 20) as f64)
    }
}

fn recording_summary_text(prefix: &str, s: &RecordingSummary) -> String {
    let name = s.path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
    let mut msg = format!("{prefix}: {name} ({})", size_str(s.bytes));
    if s.dropped_buffers > 0 {
        msg.push_str(&format!(", {} buffers dropped (disk too slow)", s.dropped_buffers));
    }
    if let Some(e) = &s.error {
        msg.push_str(&format!(", error: {e}"));
    }
    msg
}

impl App {
    /// The selected radio's hop plan: set by `:hop`, else `[radio] hop_frequencies` / `hop_dwell_ms`.
    pub fn hop_plan(&self) -> HopPlan {
        self.selected().and_then(|r| r.hop.plan.clone()).unwrap_or_else(|| {
            let c = &self.storage.config;
            HopPlan::new(c.hop_frequencies.clone(), c.hop_dwell_ms)
        })
    }

    /// `:iq <path> [freq MHz|Hz] [rate]`, `:iq stop`
    pub(super) fn cmd_iq(&mut self, args: &[&str]) -> Result<()> {
        if args.is_empty() {
            self.last_error = Some("Usage: :iq <file.cs8|.cu8|.C16> [freq MHz] [rate, e.g. 2M] | :iq stop".to_string());
            return Ok(());
        }
        if args.len() == 1 && args[0].eq_ignore_ascii_case("stop") {
            match &self.rx.iq_job {
                Some(job) => {
                    job.cancel();
                    self.status_message = Some("Stopping IQ file...".to_string());
                }
                None => self.last_error = Some("No IQ file is being processed".to_string()),
            }
            return Ok(());
        }
        // The path may contain spaces: take the longest leading run of words naming a file.
        let import_dir = self.storage.import_dir().clone();
        let export_dir = self.storage.export_dir().clone();
        let mut found = None;
        for k in (1..=args.len()).rev() {
            let cand = args[..k].join(" ");
            let cand = cand.trim_matches('"');
            if let Some(p) = find_file(cand, &[import_dir.as_path(), export_dir.as_path()]) {
                found = Some((p, k));
                break;
            }
        }
        let Some((path, used)) = found else {
            self.last_error = Some(format!("File not found: {}", args.join(" ")));
            return Ok(());
        };
        let rest = &args[used..];
        let freq = match rest.first() {
            Some(s) => match parse_frequency_arg(s) {
                Some(f) => Some(f),
                None => {
                    self.last_error = Some(format!("Invalid frequency: {s}"));
                    return Ok(());
                }
            },
            None => None,
        };
        let rate = match rest.get(1) {
            Some(s) => match parse_rate_arg(s) {
                Some(r) => Some(r),
                None => {
                    self.last_error = Some(format!("Invalid sample rate: {s}"));
                    return Ok(());
                }
            },
            None => None,
        };
        self.start_iq_file(path, freq, rate);
        Ok(())
    }

    /// Process an IQ file in the background (`:iq`, `kat --iq`, the `:load` browser). Its captures
    /// arrive like live ones (decode, de-duplication, research mode); progress shows in the status bar.
    pub fn start_iq_file(&mut self, path: PathBuf, freq: Option<u32>, rate: Option<u32>) {
        self.last_error = None;
        if self.rx.iq_job.as_ref().is_some_and(|j| !j.is_finished()) {
            self.last_error = Some("An IQ file is already being processed (:iq stop)".to_string());
            return;
        }
        let spec = match IqFileSpec::resolve(path, freq, rate, self.frequency()) {
            Ok(s) => s,
            Err(e) => {
                self.last_error = Some(e);
                return;
            }
        };
        let name = spec.path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        let desc = format!(
            "{} ({} MHz, {:.3} MS/s, {})",
            name,
            format_mhz(spec.target_hz),
            spec.sample_rate as f64 / 1e6,
            spec.format.extension()
        );
        match IqFileJob::spawn(spec, self.radio_event_tx.clone()) {
            Ok(job) => {
                self.rx.iq_added = 0;
                self.rx.iq_job = Some(job);
                self.status_message = Some(format!("IQ file: {desc}"));
                tracing::info!("Processing IQ file {desc}");
            }
            Err(e) => self.last_error = Some(e),
        }
    }

    /// `:record [path]`, `:record stop`: the selected radio's IQ.
    pub(super) fn cmd_record(&mut self, args: &[&str]) -> Result<()> {
        let Some(i) = self.selected_radio() else {
            self.last_error = Some(if args.first().is_some_and(|a| a.eq_ignore_ascii_case("stop")) {
                "Not recording".to_string()
            } else {
                super::radios::NO_RADIO.to_string()
            });
            return Ok(());
        };
        if args.first().is_some_and(|a| a.eq_ignore_ascii_case("stop")) {
            // The selected radio's recording, else the one that runs.
            let running = (0..self.radios.len()).find(|&j| self.radios[j].device.recording_status().is_some());
            let j = if self.radios[i].device.recording_status().is_some() { Some(i) } else { running };
            match j.and_then(|j| self.radios[j].device.stop_recording()) {
                Some(sum) => self.status_message = Some(recording_summary_text("Recording saved", &sum)),
                None => self.last_error = Some("Not recording".to_string()),
            }
            return Ok(());
        }
        let radio = &self.radios[i];
        if !radio.device.supports_recording() {
            self.last_error = Some("A Flipper gives pulses, not IQ: :record needs a HackRF or an RTL-SDR".to_string());
            return Ok(());
        }
        if radio.hop.enabled {
            self.last_error = Some("Stop hopping first (:hop off): a recording has one centre frequency".to_string());
            return Ok(());
        }
        if let Some(st) = radio.device.recording_status() {
            self.last_error = Some(format!("Already recording to {} (:record stop)", st.path.display()));
            return Ok(());
        }
        if radio.state == RadioState::Idle {
            self.toggle_radio(i)?;
        }
        if self.radios[i].state != RadioState::Receiving {
            if self.last_error.is_none() {
                self.last_error = Some("Receiver is not running".to_string());
            }
            return Ok(());
        }
        let several = self.several_radios();
        let radio = &mut self.radios[i];
        let (format, rate) = (radio.device.iq_format(), radio.device.sample_rate());
        let target = radio.tuning.frequency;
        let dir = self.storage.export_dir().clone();
        let default_name = recording_file_name(lo_for(target, rate), rate, target, format);
        let path = match args.first() {
            Some(_) => resolve_record_path(&dir, &args.join(" "), format, &default_name),
            None => dir.join(default_name),
        };
        // Never replace an earlier recording (`:record x` twice used to truncate the first), nor take
        // another one's sidecar for its own.
        let path = if args.is_empty() { crate::export::unique_path(&path) } else { crate::radio::recorder::free_record_path(&path) };
        match radio.device.start_recording(path.clone()) {
            Ok(()) => {
                // A name of the user's says nothing of how the samples are tuned (below the
                // target): written beside it for `:iq`, as a PortaPack's .TXT.
                if !args.is_empty() {
                    if let Err(e) = crate::radio::recorder::write_recording_sidecar(&path, lo_for(target, rate), rate, target) {
                        tracing::warn!("Recording sidecar for {}: {e}", path.display());
                    }
                }
                let with = if several { format!(" from {}", radio.name) } else { String::new() };
                self.status_message = Some(format!(
                    "Recording raw IQ{with} to {} (:record stop)",
                    path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default()
                ));
                tracing::info!("Recording IQ from {} to {:?}", radio.name, path);
            }
            Err(e) => self.last_error = Some(format!("Cannot record to {}: {e}", path.display())),
        }
        Ok(())
    }

    /// `:hop`, `:hop on|off`, `:hop <MHz> <MHz> ...`, `:hop dwell <ms>`, `:hop default`: the
    /// selected radio's hopping.
    pub(super) fn cmd_hop(&mut self, args: &[&str]) -> Result<()> {
        let Some(i) = self.selected_radio() else {
            self.last_error = Some(super::radios::NO_RADIO.to_string());
            return Ok(());
        };
        match args {
            [] => self.set_hopping(!self.radios[i].hop.enabled),
            [a] if a.eq_ignore_ascii_case("on") => self.set_hopping(true),
            [a] if a.eq_ignore_ascii_case("off") => self.set_hopping(false),
            [a] if a.eq_ignore_ascii_case("default") => {
                self.radios[i].hop.plan = None;
                self.set_hopping(true);
            }
            [a, ms] if a.eq_ignore_ascii_case("dwell") => match ms.parse::<u32>() {
                Ok(v) => {
                    let plan = HopPlan::new(self.hop_plan().frequencies, v);
                    let dwell = plan.dwell_ms;
                    self.radios[i].hop.plan = Some(plan);
                    if self.radios[i].hop.enabled {
                        self.set_hopping(true);
                    } else {
                        self.status_message = Some(format!("Hop dwell {dwell} ms"));
                    }
                }
                Err(_) => self.last_error = Some("Usage: :hop dwell <ms>".to_string()),
            },
            // The plan drops repeated frequencies: it is checked after that, before it replaces
            // the radio's list (`:hop 433.92 433920000` stored a one-frequency plan, and the
            // working list was lost).
            list => match parse_frequency_list(&list.join(" ")).map(|f| HopPlan::new(f, self.hop_plan().dwell_ms)) {
                Ok(plan) if plan.frequencies.len() >= 2 => {
                    self.radios[i].hop.plan = Some(plan);
                    self.set_hopping(true);
                }
                Ok(_) => self.last_error = Some("Give at least two different frequencies to hop between".to_string()),
                Err(e) => self.last_error = Some(format!("{e}. Usage: :hop on|off | :hop <MHz> <MHz> ... | :hop dwell <ms>")),
            },
        }
        Ok(())
    }

    /// Switch the selected radio's frequency hopping on or off (`:hop`, the Hop setting).
    pub fn set_hopping(&mut self, on: bool) {
        let plan = self.hop_plan();
        let several = self.several_radios();
        let Some(radio) = self.selected_mut() else {
            self.last_error = Some(super::radios::NO_RADIO.to_string());
            return;
        };
        let on_radio = if several { format!(" ({})", radio.name) } else { String::new() };
        if on {
            if !radio.device.supports_hopping() {
                self.last_error =
                    Some("Hopping needs a HackRF or an RTL-SDR (a Flipper restarts rx_raw for every frequency)".to_string());
                return;
            }
            if radio.device.recording_status().is_some() {
                self.last_error = Some("Stop recording first (:record stop)".to_string());
                return;
            }
            if plan.frequencies.len() < 2 {
                self.last_error = Some("The hop list needs at least two frequencies (:hop <MHz> <MHz> ...)".to_string());
                return;
            }
            let desc = plan.describe();
            let note = not_heard_note(&radio.device, &plan.frequencies).map(|n| format!(". {n}")).unwrap_or_default();
            radio.device.set_hopping(Some(plan));
            radio.hop.enabled = true;
            radio.hop.home = radio.tuning.frequency;
            let when = if radio.state == RadioState::Receiving { "" } else { " (starts with RX: r)" };
            self.status_message = Some(format!("Hopping{on_radio}: {desc}{when}{note}"));
        } else {
            radio.device.set_hopping(None);
            radio.hop.enabled = false;
            let back = format_mhz(radio.tuning.frequency);
            self.status_message = Some(format!("Hopping off{on_radio}, back on {back} MHz"));
        }
    }

    /// Background receive work, called every main-loop tick: IQ file progress/result, recordings
    /// that ended with RX, hopping off after a manual `:freq`, and ProtoPirate's pause after a decode.
    pub fn poll_rx(&mut self) {
        if self.rx.iq_job.as_ref().is_some_and(|j| j.is_finished()) {
            let job = self.rx.iq_job.take().expect("finished job");
            let name = job.spec.path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
            match job.join() {
                Ok(sum) => {
                    // The job's last captures may still be queued: take them in before counting.
                    let _ = self.process_radio_events();
                    let added = self.rx.iq_added;
                    let verb = if sum.cancelled { "stopped" } else { "done" };
                    self.status_message = Some(format!(
                        "IQ file {verb}: {name}: {} burst{}, {} capture{}, {added} added to the list ({:.1} s of IQ in {:.1} s)",
                        sum.bursts,
                        plural(sum.bursts as usize),
                        sum.captures,
                        plural(sum.captures as usize),
                        sum.seconds,
                        sum.elapsed.as_secs_f64()
                    ));
                }
                Err(e) => self.last_error = Some(format!("IQ file {name}: {e}")),
            }
        }
        for r in &mut self.radios {
            if let Some(sum) = r.device.take_ended_recording() {
                self.status_message = Some(recording_summary_text("Recording stopped with RX", &sum));
            }
            if r.hop.enabled && r.tuning.frequency != r.hop.home {
                // `:freq` (or the Freq setting) picked one frequency: stop hopping.
                r.device.set_hopping(None);
                r.hop.enabled = false;
                self.status_message = Some(format!("Hopping off: listening on {} MHz", format_mhz(r.tuning.frequency)));
            }
        }
        if self.captures.len() < self.rx.seen_captures {
            self.rx.seen_captures = self.captures.len();
        }
        // A decode holds a hopping radio on its frequency for a few dwells (ProtoPirate's pause).
        let new = &self.captures[self.rx.seen_captures..];
        for r in &mut self.radios {
            if r.hop.enabled
                && r.state == RadioState::Receiving
                && new.iter().any(|c| c.protocol.is_some() && c.radio.as_deref() == Some(r.name.as_str()))
            {
                r.device.hop_pause(DECODE_PAUSE_DWELLS as u32);
            }
        }
        self.rx.seen_captures = self.captures.len();
    }

    /// The running IQ file's progress (0..=1), for the status bar.
    pub fn iq_progress(&self) -> Option<f32> {
        self.rx.iq_job.as_ref().map(|j| j.progress())
    }

    /// Bursts found so far by the running IQ file (status bar).
    pub fn iq_job_bursts(&self) -> Option<u32> {
        self.rx.iq_job.as_ref().map(|j| j.bursts())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::capture::{RfModulation, StoredLevelDuration};

    /// A RAW `.sub` capture as one burst of KAT's AM path.
    fn burst(path: &str) -> Capture {
        let text = std::fs::read_to_string(path).unwrap();
        let crate::export::flipper::SubContent::Raw(sub) = crate::export::flipper::parse_sub_content(&text).unwrap() else {
            panic!("{path}: not RAW");
        };
        Capture::from_pairs_with_rf(0, sub.frequency, sub.pairs, Some(RfModulation::AM))
    }

    /// `:hop 315 433` and `:freq 433` (433.000 MHz) say that a fob on 433.92 MHz is not heard
    /// (a tester's hopping heard nothing at all); the frequencies fobs are on say nothing.
    #[test]
    fn a_frequency_that_misses_the_fobs_near_it_says_so() {
        use crate::radio::devices::FoundRadio;
        let config = crate::storage::Config::default();
        let t = super::super::radios::Tuning { frequency: 433_920_000, lna_gain: 24, vga_gain: 20, amp: false };
        let hackrf = super::super::Radio::new(FoundRadio::hackrf(None), "HackRF".to_string(), t, &config);
        let rtl = super::super::Radio::new(FoundRadio::rtlsdr(0, None, false), "RTL-SDR".to_string(), t, &config);
        for radio in [&hackrf, &rtl] {
            assert_eq!(
                not_heard_note(&radio.device, &[315_000_000, 433_000_000]).as_deref(),
                Some("A fob on 433.92 MHz is not heard: 433.00 MHz hears 431.86–433.64 MHz (use 433.92)")
            );
            assert!(not_heard_note(&radio.device, &[433_000_000]).is_some());
            assert_eq!(not_heard_note(&radio.device, &[315_000_000, 433_920_000]), None);
            assert_eq!(not_heard_note(&radio.device, &crate::radio::hopper::DEFAULT_HOP_FREQUENCIES), None);
            assert_eq!(not_heard_note(&radio.device, &[434_000_000]), None, "hears 433.92 and 434.42");
        }
        let flipper = super::super::Radio::new(FoundRadio::flipper("/dev/ttyACM0".to_string(), None), "Flipper".to_string(), t, &config);
        assert_eq!(not_heard_note(&flipper.device, &[433_000_000]), None, "not KAT's detector band");
    }

    #[test]
    fn every_distinct_frame_of_a_burst_is_a_capture() {
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = crate::protocols::ProtocolRegistry::new();
        // Kia V1: ten presses back to back (no gap over 1.7 ms) are ten captures, in order.
        let got = received_captures(&mut reg, burst("IMPORTS/kia-hyundai/kiav1_5cl_5op.sub"), true, false);
        assert_eq!(got.len(), 10);
        assert!(got.iter().all(|c| c.protocol.as_deref() == Some("Kia V1") && c.serial == Some(0xB444706E)));
        assert!(got.windows(2).all(|w| w[0].counter < w[1].counter), "{:?}", got.iter().map(|c| c.counter).collect::<Vec<_>>());
        // Ford V0: three frames, each repeated; one capture each, and their pulses are the burst's.
        let b = burst("IMPORTS/ford/3_unlock_ford.sub");
        let all = b.raw_pairs.len();
        let got = received_captures(&mut reg, b, true, false);
        assert_eq!(got.iter().map(|c| c.counter).collect::<Vec<_>>(), [Some(0x872C), Some(0x872D), Some(0x872E)]);
        assert_eq!(got.iter().map(|c| c.raw_pairs.len()).sum::<usize>(), all);
        // Nothing decodes: the whole burst as one unknown capture in research mode, else nothing.
        let noise: Vec<StoredLevelDuration> =
            (0..60).map(|i| StoredLevelDuration { level: i % 2 == 0, duration_us: 70 + 13 * (i % 7) }).collect();
        let b = Capture::from_pairs_with_rf(0, 433_920_000, noise, Some(RfModulation::AM));
        let got = received_captures(&mut reg, b.clone(), true, false);
        assert_eq!((got.len(), got[0].protocol.as_deref(), got[0].raw_pairs.len()), (1, None, 60));
        assert!(received_captures(&mut reg, b, false, false).is_empty());
    }

    /// With `autobf` an unchecked PSA frame lies inside the next frame's segment
    /// (`Lock_honda.sub`: Honda Static chips and noise, which PSA's AM path takes for a frame). The
    /// captures were cut by adding up segment lengths, which shifted every later capture's pulses
    /// (and could run past the burst); each capture's pulses are now its own frame's.
    #[test]
    fn overlapping_frames_keep_their_own_pulses() {
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = crate::protocols::ProtocolRegistry::new();
        reg.set_auto_key_search(true);
        let b = burst("IMPORTS/honda/lock_honda.sub");
        let pairs: Vec<crate::radio::LevelDuration> =
            b.raw_pairs.iter().map(|p| crate::radio::LevelDuration::new(p.level, p.duration_us)).collect();
        let located = reg.process_signal_stream_path_located(&pairs, b.frequency, b.received_rf);
        assert!(
            located.windows(2).any(|w| w[1].2.start < w[0].2.end),
            "the recording has overlapping segments: {:?}",
            located.iter().map(|(n, _, at)| (n.as_str(), at.clone())).collect::<Vec<_>>()
        );
        let got = received_captures(&mut reg, b.clone(), true, false);
        let decoded: Vec<&Capture> = got.iter().filter(|c| c.protocol.as_deref() != Some(crate::protocols::PSA_UNCHECKED_NAME)).collect();
        assert!(!decoded.is_empty());
        for c in decoded {
            assert!(c.raw_pairs.len() <= b.raw_pairs.len());
            let own: Vec<crate::radio::LevelDuration> =
                c.raw_pairs.iter().map(|p| crate::radio::LevelDuration::new(p.level, p.duration_us)).collect();
            let again = reg.process_signal_stream_path(&own, c.frequency, c.received_rf);
            assert!(
                again.iter().any(|(n, d, _)| Some(n.as_str()) == c.protocol.as_deref() && d.data == c.data),
                "{:?} {:X}: its pulses decode as {:?}",
                c.protocol,
                c.data,
                again.iter().map(|(n, d, _)| (n.as_str(), d.data)).collect::<Vec<_>>()
            );
        }
    }

    /// Each capture of a burst is on the air when its own pulses were: back to back from the
    /// burst's start to its end.
    #[test]
    fn captures_carry_their_frames_on_air_time() {
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = crate::protocols::ProtocolRegistry::new();
        let mut b = burst("IMPORTS/ford/3_unlock_ford.sub");
        let total: u64 = b.raw_pairs.iter().map(|p| u64::from(p.duration_us)).sum();
        b.on_air = Some(OnAir { session: 7, start_us: 1_000_000, end_us: 1_000_000 + total });
        let got = received_captures(&mut reg, b, true, false);
        let times: Vec<OnAir> = got.iter().map(|c| c.on_air.unwrap()).collect();
        assert_eq!(times.len(), 3);
        assert_eq!((times[0].session, times[0].start_us, times[2].end_us), (7, 1_000_000, 1_000_000 + total));
        assert!(times.windows(2).all(|w| w[0].end_us == w[1].start_us && w[0].start_us < w[0].end_us), "{times:?}");
    }

    /// Two rounds of a four-button remote in one burst (`princeton_raw.sub` twice, 2.1 s apart):
    /// four captures with duplicates ignored; with them kept, eight (each button came back 2.1 s
    /// later: a new press), while the candidates of one press (Princeton's decodes differ in the
    /// measured TE) are still one capture.
    #[test]
    fn kept_duplicates_list_each_press_of_a_long_burst() {
        let path = "REFERENCES/Flipper-ARF/applications/debug/unit_tests/resources/unit_tests/subghz/princeton_raw.sub";
        if !std::path::Path::new(path).exists() {
            eprintln!("Skip: {path} not found (the references are not checked out)");
            return;
        }
        let mut reg = crate::protocols::ProtocolRegistry::new();
        let mut b = burst(path);
        let once = b.raw_pairs.clone();
        b.raw_pairs.extend(once);
        let total: u64 = b.raw_pairs.iter().map(|p| u64::from(p.duration_us)).sum();
        b.on_air = Some(OnAir { session: 3, start_us: 0, end_us: total });
        let buttons = |got: &[Capture]| got.iter().map(|c| c.button.unwrap()).collect::<Vec<_>>();
        // As add_received_signal filters them: against the list, or by the 500 ms rule.
        let mut listed: Vec<Capture> = Vec::new();
        for c in received_captures(&mut reg, b.clone(), true, false) {
            if !super::super::files::is_duplicate(&listed, &c) {
                listed.push(c);
            }
        }
        assert_eq!(buttons(&listed), [0xF3, 0xFC, 0x30, 0xC0]);
        let mut rx = RxExtras::new();
        let kept: Vec<Capture> = received_captures(&mut reg, b, true, true).into_iter().filter(|c| !rx.repeat_of_recent(c)).collect();
        assert_eq!(buttons(&kept), [0xF3, 0xFC, 0x30, 0xC0, 0xF3, 0xFC, 0x30, 0xC0]);
    }

    /// Two radios receiving at once are two sessions: each keeps its own history, so a press one
    /// radio is still hearing stays one press while the other's captures come in between (they
    /// used to wipe it). Only the newest sessions are kept.
    #[test]
    fn several_radios_keep_their_own_repeats() {
        let mut rx = RxExtras::new();
        let at = |session: u64, start_ms: u64, end_ms: u64, data: u64| {
            let mut c = Capture::from_pairs_with_rf(0, 433_920_000, Vec::new(), Some(RfModulation::AM));
            c.protocol = Some("Princeton".to_string());
            c.data = data;
            c.on_air = Some(OnAir { session, start_us: start_ms * 1000, end_us: end_ms * 1000 });
            c
        };
        assert!(!rx.repeat_of_recent(&at(1, 0, 100, 0xA)));
        assert!(!rx.repeat_of_recent(&at(2, 90_000, 90_100, 0xB)), "the other radio's own clock");
        assert!(rx.repeat_of_recent(&at(1, 300, 400, 0xA)), "radio 1's press, still on the air");
        assert!(rx.repeat_of_recent(&at(2, 90_200, 90_300, 0xB)), "radio 2's");
        for s in 3..3 + RECENT_SESSIONS as u64 {
            rx.repeat_of_recent(&at(s, 0, 100, 0xC));
        }
        assert!(rx.recent.len() <= RECENT_SESSIONS && !rx.recent.contains_key(&1), "{:?}", rx.recent.keys());
    }

    /// The raw IQ of the oldest captures goes once the list holds more than the limit; captures of
    /// one burst share their buffer, which counts once, and keep or lose it together.
    #[test]
    fn the_oldest_captures_lose_their_raw_iq_past_the_limit() {
        let burst = |bytes: usize| {
            Some(std::sync::Arc::new(crate::capture::BurstIq {
                format: "cs8".to_string(),
                sample_rate: 2_000_000,
                center_frequency: 433_670_000,
                samples: vec![0; bytes],
            }))
        };
        let capture = |iq: &Option<std::sync::Arc<crate::capture::BurstIq>>| {
            let mut c = Capture::from_pairs(0, 433_920_000, Vec::new());
            c.iq = iq.clone();
            c
        };
        let (a, b, d) = (burst(40), burst(40), burst(40));
        // b is one burst on both paths (AM and FM); one capture has none (a file).
        let mut list = vec![capture(&a), capture(&b), capture(&b), capture(&None), capture(&d)];
        let held = |list: &[Capture]| list.iter().map(|c| c.iq.is_some()).collect::<Vec<_>>();
        trim_iq(&mut list, 120);
        assert_eq!(held(&list), [true, true, true, false, true], "120 bytes in three buffers");
        trim_iq(&mut list, 100);
        assert_eq!(held(&list), [false, true, true, false, true], "the oldest burst's went");
        trim_iq(&mut list, 60);
        assert_eq!(held(&list), [false, false, false, false, true]);
        trim_iq(&mut list, 10);
        assert_eq!(held(&list), [false; 5], "one burst past the limit");
    }

    /// Two quick presses of a long-frame remote (Honda V5: `data` is the fixed part, only the counter
    /// moves) are two presses with duplicates kept: the second one was dropped as a repeat, so
    /// `ignore_duplicates = false` listed fewer presses than `true`.
    #[test]
    fn a_new_counter_is_a_new_press() {
        let mut rx = RxExtras::new();
        let at = |start_ms: u64, counter: u16| {
            let mut c = Capture::from_pairs_with_rf(0, 433_920_000, Vec::new(), Some(RfModulation::FM));
            c.protocol = Some("Honda V5".to_string());
            c.data = 0xFFFF_FFFF_FFF1_2345;
            c.serial = Some(0x1234_5678);
            c.button = Some(1);
            c.counter = Some(counter);
            c.on_air = Some(OnAir { session: 1, start_us: start_ms * 1000, end_us: (start_ms + 100) * 1000 });
            c
        };
        let (first, repeat, next) = (at(0, 0x100), at(150, 0x100), at(300, 0x101));
        assert!(!rx.repeat_of_recent(&first));
        assert!(rx.repeat_of_recent(&repeat), "the same press");
        assert!(!rx.repeat_of_recent(&next), "the next press, 50 ms later");
        // As with duplicates ignored.
        assert!(!super::super::files::is_duplicate(std::slice::from_ref(&first), &next));
    }

    /// With duplicates kept, a signal repeats only within 500 ms of its last sighting in the same
    /// session (a press still on the air, the AM and FM paths, the overlap at a cut); a later press,
    /// another session, unknown signals and captures without an on-air time are new.
    #[test]
    fn repeats_within_half_a_second_are_one_press() {
        let mut rx = RxExtras::new();
        let at = |session: u64, start_ms: u64, end_ms: u64| {
            let mut c = Capture::from_pairs_with_rf(0, 433_920_000, Vec::new(), Some(RfModulation::AM));
            c.protocol = Some("Princeton".to_string());
            c.data = 0x95D5D4;
            c.serial = Some(0x95D5D);
            c.button = Some(4);
            c.on_air = Some(OnAir { session, start_us: start_ms * 1000, end_us: end_ms * 1000 });
            c
        };
        assert!(!rx.repeat_of_recent(&at(1, 0, 100)), "first sighting");
        assert!(rx.repeat_of_recent(&at(1, 0, 100)), "the same burst on the FM path");
        assert!(rx.repeat_of_recent(&at(1, 450, 550)), "350 ms after it ended: still that press");
        assert!(rx.repeat_of_recent(&at(1, 1000, 1100)), "450 ms after the extended sighting");
        assert!(rx.repeat_of_recent(&at(1, 900, 1200)), "overlapping (a transmission cut at 3 s)");
        assert!(!rx.repeat_of_recent(&at(1, 1800, 1900)), "600 ms later: a new press");
        assert!(!rx.repeat_of_recent(&at(2, 1850, 1950)), "another session");
        let mut other = at(2, 1900, 2000);
        other.button = Some(8);
        assert!(!rx.repeat_of_recent(&other), "another button");
        let mut unknown = at(2, 1950, 2050);
        unknown.protocol = None;
        assert!(!rx.repeat_of_recent(&unknown) && !rx.repeat_of_recent(&unknown), "unknown signals never repeat");
        let mut untimed = at(2, 0, 0);
        untimed.on_air = None;
        assert!(!rx.repeat_of_recent(&untimed) && !rx.repeat_of_recent(&untimed), "no on-air time");
    }
}
