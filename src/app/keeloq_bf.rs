//! "Recover key (KeeLoq magic serial)" — Flipper-ARF's KeeLoq Decrypt ("BF2"): find the
//! manufacturer key of a KeeLoq remote KAT has no key for, from two or more captures of it
//! ([`crate::protocols::keeloq_bf`], on all cores), save it as ARF does (`BF_<serial>` in the user
//! keystore) and decode the remote's captures with it.

use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::Instant;

use super::App;
use crate::capture::{Capture, CaptureStatus};
use crate::protocols::keeloq_bf::{self as bf, Control, Frame, Outcome};
use crate::protocols::keeloq_common::{add_keeloq_key, MfKey};
use crate::protocols::key_search::{
    ENGINE_CPU, ENGINE_CPU_FASTER, ENGINE_CPU_GPU_FAILED, ENGINE_CPU_GPU_STALLED, ENGINE_CPU_TIMED, ENGINE_GPU,
    ENGINE_GPU_STARTING,
};

/// A running KeeLoq key search.
pub(super) struct KeeloqBfJob {
    pub(super) capture_id: u32,
    serial: u32,
    learnings: Vec<u32>,
    captures: usize,
    pub(super) ctl: Arc<Control>,
    handle: std::thread::JoinHandle<Outcome>,
    started: Instant,
    /// The engine the search runs on, when the progress line first saw it and its progress then
    /// ([`phase_rate`]).
    phase: std::cell::Cell<(u8, Instant, u64)>,
}

/// A KeeLoq code word (identified or not): a 64-bit KeeLoq frame, or a Microchip HCS361 / HCS362
/// frame (its first 64 bits are the same code word).
fn is_keeloq(c: &Capture) -> bool {
    (c.data_count_bit == 64 && c.protocol.as_deref().is_some_and(|p| p.starts_with("KeeLoq"))) || is_chip(c)
}

/// A Microchip HCS361 / HCS362 capture (`Microchip-HCS36x [KeeLoq (…)]`, receive only).
fn is_chip(c: &Capture) -> bool {
    c.protocol.as_deref().is_some_and(crate::protocols::is_keeloq_chip)
}

/// "6/7" for the status line.
fn types_label(learnings: &[u32]) -> String {
    learnings.iter().map(u32::to_string).collect::<Vec<_>>().join("/")
}

/// What a key search's progress line says it runs on ([`crate::protocols::key_search`]): this
/// search's own engine, not whether a GPU is up (one that stopped answering hands the search to
/// the CPU, which goes on from `cpu_from_pct` % of it). Short: the line is the status bar's title,
/// cut in the middle where it does not fit.
pub(super) fn engine_note(engine: u8, cpu_from_pct: u64) -> String {
    let from = match cpu_from_pct {
        0 => "from the start".to_string(),
        pct => format!("from {pct}%"),
    };
    match engine {
        ENGINE_GPU_STARTING => " (starting the GPU)".to_string(),
        ENGINE_GPU => " (GPU)".to_string(),
        ENGINE_CPU_GPU_STALLED => format!(" (CPU {from}: the GPU stopped responding)"),
        ENGINE_CPU_GPU_FAILED => format!(" (CPU {from}: the GPU failed)"),
        ENGINE_CPU_TIMED => " (timing the CPU, then the GPU)".to_string(),
        ENGINE_CPU_FASTER => " (CPU, faster here than the GPU)".to_string(),
        _ => String::new(),
    }
}

/// The time left of a search at `done` of `total`, from its rate within the current phase
/// (`phase`: the engine it runs on, when the progress line first saw it and the progress then):
/// a GPU that came up after a minute, a CPU that took over from it, are measured on their own.
/// The rate, and the time left ("?" before there is a rate).
pub(super) fn phase_rate(phase: &std::cell::Cell<(u8, Instant, u64)>, engine: u8, done: u64, total: u64) -> (f64, String) {
    let (phase_engine, mut since, mut from) = phase.get();
    if engine != phase_engine || done < from {
        (since, from) = (Instant::now(), done);
        phase.set((engine, since, from));
    }
    let rate = (done - from) as f64 / since.elapsed().as_secs_f64().max(0.001);
    let left = if done > from { duration_label(total.saturating_sub(done) as f64 / rate) } else { "?".to_string() };
    (rate, left)
}

/// "12 s", "4 min", "1 h 05 min".
pub(super) fn duration_label(secs: f64) -> String {
    let s = secs.max(0.0).round() as u64;
    match s {
        0..=99 => format!("{s} s"),
        100..=5999 => format!("{} min", (s + 30) / 60),
        _ => format!("{} h {:02} min", s / 3600, (s % 3600) / 60),
    }
}

impl App {
    /// Whether the signal menu offers the search for this capture: a KeeLoq frame no key decrypts
    /// (`KeeLoq (Unknown)`, or an HCS361 / HCS362 frame `Microchip-HCS36x [KeeLoq (Unknown)]`).
    pub(super) fn keeloq_bf_offered(c: &Capture) -> bool {
        match c.protocol.as_deref() {
            Some(p) if is_chip(c) => p.ends_with(&format!("[{}]", bf::UNKNOWN_NAME)),
            p => c.data_count_bit == 64 && p == Some(bf::UNKNOWN_NAME),
        }
    }

    /// The captured frames of remote `serial`, one per hop code, oldest first.
    fn keeloq_frames_of(&self, serial: u32) -> Vec<Frame> {
        let mut captures: Vec<&Capture> =
            self.captures.iter().filter(|c| is_keeloq(c) && c.serial == Some(serial)).collect();
        captures.sort_by_key(|c| c.id);
        let mut frames: Vec<Frame> = Vec::new();
        for f in captures.into_iter().map(|c| Frame::from_data(c.data)) {
            if f.serial() == serial && !frames.iter().any(|g| g.hop == f.hop) {
                frames.push(f);
            }
        }
        frames
    }

    /// Start the search for the remote of capture `id` (`types`: learning types; Auto = 6, 7).
    pub(super) fn start_keeloq_key_recovery(&mut self, id: u32, types: Option<Vec<u32>>) {
        // An autobf PSA search (well under a second) may finish beside it.
        if self.long_key_search_runs() {
            self.last_error = Some("A key recovery is already running".to_string());
            return;
        }
        let Some(capture) = self.captures.iter().find(|c| c.id == id) else {
            self.last_error = Some(format!("Capture #{id:02} not found"));
            return;
        };
        if !is_keeloq(capture) {
            self.last_error = Some(format!("Capture #{id:02} is not a KeeLoq frame"));
            return;
        }
        let serial = Frame::from_data(capture.data).serial();
        let frames = self.keeloq_frames_of(serial);
        let learnings = types.unwrap_or_else(|| bf::AUTO_TYPES.to_vec());
        if let Err(e) = bf::check_input(&frames, &learnings) {
            self.last_error = Some(format!("Recover key of remote {serial:07X}: {e}"));
            return;
        }
        let ctl = Arc::new(Control::default());
        let worker = Arc::clone(&ctl);
        let (job_frames, job_types) = (frames.clone(), learnings.clone());
        let handle = std::thread::spawn(move || bf::search(&job_frames, &job_types, &worker));
        self.status_message = Some(format!(
            "Recovering the KeeLoq key of remote {serial:07X} from {} captures (type {})…",
            frames.len(),
            types_label(&learnings)
        ));
        self.keeloq_bf_job = Some(KeeloqBfJob {
            capture_id: id,
            serial,
            learnings,
            captures: frames.len(),
            ctl,
            handle,
            started: Instant::now(),
            phase: std::cell::Cell::new((ENGINE_CPU, Instant::now(), 0)),
        });
    }

    /// Ask a running search to stop; false when none runs.
    pub(super) fn cancel_keeloq_key_recovery(&mut self) -> bool {
        let Some(job) = &self.keeloq_bf_job else {
            return false;
        };
        job.ctl.cancel.store(true, Ordering::Relaxed);
        self.status_message = Some("Cancelling key recovery…".to_string());
        true
    }

    /// Progress of a running search, for [App::job_status] (the status bar title). It used to
    /// rewrite the status line every tick, wiping every other message for the whole search.
    pub(super) fn keeloq_key_recovery_progress(&self) -> Option<String> {
        let job = self.keeloq_bf_job.as_ref().filter(|j| !j.handle.is_finished())?;
        let total = job.ctl.total.load(Ordering::Relaxed).max(1);
        let tested = job.ctl.tested.load(Ordering::Relaxed).min(total);
        let engine = job.ctl.engine.load(Ordering::Relaxed);
        let (rate, left) = phase_rate(&job.phase, engine, tested, total);
        let cpu_from = job.ctl.cpu_from.load(Ordering::Relaxed).min(total) * 100 / total;
        Some(format!(
            "Recovering the KeeLoq key of remote {:07X} (type {})… {}%, {:.0} M keys/s{}, {} left",
            job.serial,
            types_label(&job.learnings),
            (tested * 100 / total).min(99),
            rate / 1e6,
            engine_note(engine, cpu_from),
            left
        ))
    }

    /// The result of the search once it has finished (every tick).
    pub(super) fn poll_keeloq_key_recovery(&mut self) {
        let Some(job) = &self.keeloq_bf_job else {
            return;
        };
        if !job.handle.is_finished() {
            return;
        }
        let Some(job) = self.keeloq_bf_job.take() else {
            return;
        };
        let secs = job.started.elapsed().as_secs_f64().max(0.001);
        match job.handle.join() {
            Ok(Outcome::Found(found)) => self.apply_recovered_key(job.capture_id, job.serial, &found, job.captures),
            Ok(Outcome::NotFound) => {
                let rate = job.ctl.tested.load(Ordering::Relaxed) as f64 / secs;
                let mut msg = format!("No magic-serial key fits remote {:07X} (type {})", job.serial, types_label(&job.learnings));
                if !job.learnings.contains(&8) {
                    if job.captures >= 3 && rate > 0.0 {
                        msg += &format!(
                            "; type 8 searches 2^40 keys, about {} here: :klbf {} 8",
                            duration_label(bf::space(8) as f64 / rate),
                            job.capture_id
                        );
                    } else {
                        msg += "; type 8 needs three captures of the remote";
                    }
                }
                self.last_error = Some(msg);
            }
            Ok(Outcome::Cancelled) => {
                self.status_message = Some(format!("Key recovery for remote {:07X} cancelled", job.serial));
            }
            Err(_) => self.last_error = Some("Key recovery thread failed".to_string()),
        }
    }

    /// Use the key with the closest counters: add it to this session, save it to the user keystore as
    /// `BF_<serial>` (Flipper-ARF's name) when it is certain ([bf::confirmed]), and decode the remote's
    /// captures with it. `presses`: how many it was searched from, for capture `id`.
    fn apply_recovered_key(&mut self, id: u32, serial: u32, found: &[bf::Candidate], presses: usize) {
        let best = &found[0];
        let name = format!("BF_{serial:07X}");
        add_keeloq_key(MfKey { name: name.clone(), learning: best.learning, key: best.man_key });
        // A key that may be wrong is used this session, not saved: the user captures another press to
        // tell (the menu no longer offers the search for a remote that decodes, `:klbf` runs it).
        let saved = if !bf::confirmed(found, presses) {
            let why = if found.len() > 1 { "more than one key fits" } else { "two presses can fit a wrong key" };
            format!("not saved, as {why}: capture another press of the remote and run :klbf {id}")
        } else {
            match crate::keystore::append_user_key(self.storage.config_dir(), &name, best.learning, best.man_key) {
                Ok(path) => format!("saved as {name} in {}", path.display()),
                Err(e) => format!("not saved ({e}), usable until KAT exits"),
            }
        };
        let mut decoded = 0;
        for c in self.captures.iter_mut().filter(|c| is_keeloq(c) && c.serial == Some(serial)) {
            // An HCS361 / HCS362 frame keeps its own (receive-only) protocol: renamed to plain
            // KeeLoq it would be sent with the HCS200's line coding.
            let d = if is_chip(c) {
                crate::protocols::redecode_keeloq_chip(c.protocol.as_deref().unwrap_or(""), c.data, c.data_extra, c.data_count_bit)
                    .filter(|d| d.protocol_display_name.as_deref().is_some_and(|n| !n.ends_with(&format!("[{}]", bf::UNKNOWN_NAME))))
            } else {
                bf::decode_frame(c.data).filter(|d| d.crc_valid)
            };
            let Some(d) = d else {
                continue;
            };
            c.protocol = d.protocol_display_name;
            c.serial = d.serial;
            c.button = d.button;
            c.counter = d.counter;
            c.crc_valid = true;
            c.status = if d.encoder_capable { CaptureStatus::EncoderCapable } else { CaptureStatus::Decoded };
            c.key_recovery = Some(crate::capture::KeyRecovery::Recovered(format!("KeeLoq type {}", best.learning)));
            decoded += 1;
        }
        let also = if found.len() > 1 {
            format!(" ({} keys fit; the one with the closest counters is used)", found.len())
        } else {
            String::new()
        };
        let found_or = if bf::confirmed(found, presses) { "recovered" } else { "found, to be confirmed" };
        self.status_message = Some(format!(
            "KeeLoq key of remote {serial:07X} {found_or} (type {}, {:016X}): {saved}; {decoded} capture{} decoded{also}",
            best.learning,
            best.man_key,
            crate::plural(decoded)
        ));
    }

    /// `:klbf [ID] [auto|6|7|8]` (default: the selected capture, Auto) or `:klbf stop`.
    pub(super) fn klbf_command(&mut self, args: &[&str]) {
        match args.first().map(|a| a.to_ascii_lowercase()).as_deref() {
            Some("stop") | Some("cancel") => {
                if !self.cancel_keeloq_key_recovery() {
                    self.last_error = Some("No KeeLoq key recovery is running".to_string());
                }
                return;
            }
            Some("auto") | None => {
                let Some(id) = self.selected_capture.and_then(|i| self.captures.get(i)).map(|c| c.id) else {
                    self.last_error = Some("Usage: :klbf [ID] [auto|6|7|8] — select a KeeLoq capture or give its ID".to_string());
                    return;
                };
                return self.start_keeloq_key_recovery(id, None);
            }
            Some(_) => {}
        }
        // "3" or "#3", as the messages write capture numbers.
        let Ok(id) = args[0].trim_start_matches('#').parse::<u32>() else {
            self.last_error = Some("Usage: :klbf [ID] [auto|6|7|8] | :klbf stop".to_string());
            return;
        };
        let types = match args.get(1).map(|t| crate::headless::parse_bf_types(t)) {
            None => None,
            Some(Ok(t)) => Some(t),
            Some(Err(e)) => {
                self.last_error = Some(e);
                return;
            }
        };
        self.start_keeloq_key_recovery(id, types);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// HCS361 / HCS362 frames take part in the search like KeeLoq frames: offered while no key
    /// fits, collected with the remote's other frames; other receive-only protocols are not.
    #[test]
    fn hcs36x_frames_join_the_key_search() {
        let capture = |protocol: &str, bits: usize| {
            let mut c = Capture::from_pairs(1, 315_000_000, Vec::new());
            c.protocol = Some(protocol.to_string());
            c.data_count_bit = bits;
            c
        };
        let unknown = capture("Microchip-HCS361 [KeeLoq (Unknown)]", 67);
        assert!(is_keeloq(&unknown) && App::keeloq_bf_offered(&unknown));
        let known = capture("Microchip-HCS362 [KeeLoq (DoorHan)]", 69);
        assert!(is_keeloq(&known) && !App::keeloq_bf_offered(&known));
        assert!(App::keeloq_bf_offered(&capture("KeeLoq (Unknown)", 64)));
        assert!(!is_keeloq(&capture("Compustar-1WG3R", 35)));
        assert!(!is_keeloq(&capture("KeeLoq (Unknown)", 66)));
    }

    #[test]
    fn labels() {
        assert_eq!(types_label(&[6, 7]), "6/7");
        assert_eq!(duration_label(4.6), "5 s");
        assert_eq!(duration_label(1202.0), "20 min");
        assert_eq!(duration_label(7300.0), "2 h 01 min");
    }

    /// The progress line names the search's own engine, and where a CPU that took over from the
    /// GPU went on from.
    #[test]
    fn engine_notes() {
        assert_eq!(engine_note(ENGINE_CPU, 0), "");
        assert_eq!(engine_note(ENGINE_GPU_STARTING, 0), " (starting the GPU)");
        assert_eq!(engine_note(ENGINE_GPU, 0), " (GPU)");
        assert_eq!(engine_note(ENGINE_CPU_GPU_STALLED, 37), " (CPU from 37%: the GPU stopped responding)");
        assert_eq!(engine_note(ENGINE_CPU_GPU_FAILED, 0), " (CPU from the start: the GPU failed)");
        assert_eq!(engine_note(ENGINE_CPU_TIMED, 0), " (timing the CPU, then the GPU)");
        assert_eq!(engine_note(ENGINE_CPU_FASTER, 0), " (CPU, faster here than the GPU)");
        // A new engine starts a new phase: its rate is its own.
        let phase = std::cell::Cell::new((ENGINE_GPU, Instant::now() - std::time::Duration::from_secs(10), 0));
        let (rate, _) = phase_rate(&phase, ENGINE_GPU, 1000, 4000);
        assert!((90.0..=101.0).contains(&rate), "{rate}");
        let (rate, left) = phase_rate(&phase, ENGINE_CPU_GPU_STALLED, 900, 4000);
        assert_eq!((rate, left.as_str()), (0.0, "?"));
        assert_eq!(phase.get().2, 900);
    }
}
