//! "Recover seed (FAAC SLH)" — the signal-menu action that recovers a FAAC SLH gate remote's 32-bit
//! seed from three or more captured frames of it, on a background thread with progress and
//! cancellation (mirrors "Recover key (JLR)", [`super::jlr_bf`]). The manufacturer key is the public
//! FAAC_SLH key; the only per-remote secret is the 32-bit seed, so an exhaustive 2^32 search finishes
//! in minutes on a desktop CPU. On success the seed is saved by serial (`faac_slh_seeds`) so every
//! future press of that remote decodes with its counter and can be replayed / sent next — with no
//! further search.

use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::Instant;

use super::keeloq_bf::{duration_label, gpu_note};
use super::App;
use crate::capture::{Capture, CaptureStatus, KeyRecovery};
use crate::protocols::faac_slh::{self, RecoverControl, RECOVER_TOTAL};

/// The label stored on a capture's `key_recovery`.
const LABEL: &str = "FAAC SLH seed";

/// A running "Recover seed (FAAC SLH)" search.
pub(super) struct FaacBfJob {
    /// The remote's captures (all share the serial); re-deciphered / flagged when it ends.
    pub(super) capture_ids: Vec<u32>,
    /// The remote's 28-bit serial.
    pub(super) serial: u32,
    /// Frames that had to match (80% of `total`, >= 2).
    pub(super) min_match: usize,
    /// Distinct frames the search used.
    pub(super) total: usize,
    pub(super) ctl: Arc<RecoverControl>,
    pub(super) handle: std::thread::JoinHandle<Option<(u32, usize)>>,
    pub(super) started: Instant,
}

fn is_faac(c: &Capture) -> bool {
    c.protocol.as_deref() == Some("Faac SLH")
}

/// The 28-bit serial of a FAAC SLH capture (`fix >> 4`, `fix` = the top 32 bits).
fn serial_of(c: &Capture) -> u32 {
    ((c.data >> 32) as u32) >> 4
}

/// The distinct 64-bit frames of the remote with this serial among `captures`.
fn frames_of(captures: &[Capture], serial: u32) -> Vec<u64> {
    let mut out: Vec<u64> = Vec::new();
    for c in captures.iter().filter(|c| is_faac(c) && serial_of(c) == serial) {
        if !out.contains(&c.data) {
            out.push(c.data);
        }
    }
    out
}

/// Whether "Recover seed (FAAC SLH)" is offered for `c`: a FAAC SLH capture with no seed yet, whose
/// remote has three or more distinct frames in the session (needed to pin the 32-bit seed uniquely).
fn offered(captures: &[Capture], c: &Capture) -> bool {
    is_faac(c) && c.status != CaptureStatus::EncoderCapable && frames_of(captures, serial_of(c)).len() >= 3
}

impl App {
    /// Whether the signal menu offers "Recover seed (FAAC SLH)" for `c`.
    pub(super) fn faac_bf_offered(&self, c: &Capture) -> bool {
        offered(&self.captures, c)
    }

    /// Start the 2^32 seed search for the remote of capture `id` on a background thread.
    pub(super) fn start_faac_seed_recovery(&mut self, id: u32) {
        if self.long_key_search_runs() {
            self.last_error = Some("A key recovery is already running".to_string());
            return;
        }
        let Some(capture) = self.captures.iter().find(|c| c.id == id) else {
            self.last_error = Some(format!("Capture #{id:02} not found"));
            return;
        };
        if !is_faac(capture) {
            self.last_error = Some("Recover seed (FAAC SLH): not a FAAC SLH capture".to_string());
            return;
        }
        let serial = serial_of(capture);
        let frames = frames_of(&self.captures, serial);
        if frames.len() < 3 {
            self.last_error = Some(
                "Recover seed (FAAC SLH) needs three different presses of the remote: capture it a couple more times and try again"
                    .to_string(),
            );
            return;
        }
        let total = frames.len();
        let min_match = ((total * 80 + 99) / 100).max(2); // 80%, at least 2
        let capture_ids: Vec<u32> = self.captures.iter().filter(|c| is_faac(c) && serial_of(c) == serial).map(|c| c.id).collect();
        let ctl = Arc::new(RecoverControl::default());
        let worker = Arc::clone(&ctl);
        let handle = std::thread::spawn(move || faac_slh::recover_seed_with(&frames, min_match, &worker));
        self.status_message = Some(format!("Recovering the FAAC SLH seed of serial {serial:07X} (32-bit seed search)…"));
        self.faac_bf_job = Some(FaacBfJob { capture_ids, serial, min_match, total, ctl, handle, started: Instant::now() });
    }

    /// Ask a running FAAC SLH search to stop; false when none runs.
    pub(super) fn cancel_faac_seed_recovery(&mut self) -> bool {
        let Some(job) = &self.faac_bf_job else {
            return false;
        };
        job.ctl.cancel.store(true, Ordering::Relaxed);
        self.status_message = Some("Cancelling seed recovery…".to_string());
        true
    }

    /// Progress of a running FAAC SLH search, for [`App::job_status`].
    pub(super) fn faac_seed_recovery_progress(&self) -> Option<String> {
        let job = self.faac_bf_job.as_ref().filter(|j| !j.handle.is_finished())?;
        let done = job.ctl.tested.load(Ordering::Relaxed).min(RECOVER_TOTAL);
        let rate = done as f64 / job.started.elapsed().as_secs_f64().max(0.001);
        let left = if done > 0 { duration_label((RECOVER_TOTAL - done) as f64 / rate) } else { "?".to_string() };
        Some(format!(
            "Recovering the FAAC SLH seed of serial {:07X}… {}%, at most {left} left{}",
            job.serial,
            (done * 100 / RECOVER_TOTAL).min(99),
            gpu_note()
        ))
    }

    /// Finish a FAAC SLH search once its thread has ended.
    pub(super) fn poll_faac_seed_recovery(&mut self) {
        if self.faac_bf_job.as_ref().is_some_and(|j| j.handle.is_finished()) {
            if let Some(job) = self.faac_bf_job.take() {
                self.finish_faac_seed_recovery(job);
            }
        }
    }

    fn finish_faac_seed_recovery(&mut self, job: FaacBfJob) {
        let took = duration_label(job.started.elapsed().as_secs_f64());
        match job.handle.join() {
            Ok(Some((seed, matched))) => self.apply_faac_seed(job.serial, seed, matched, job.total, &took),
            Ok(None) => {
                if job.ctl.cancel.load(Ordering::Relaxed) {
                    self.status_message = Some(format!("Seed recovery for serial {:07X} cancelled", job.serial));
                } else {
                    for c in self.captures.iter_mut().filter(|c| job.capture_ids.contains(&c.id)) {
                        c.key_recovery = Some(KeyRecovery::NotFound(LABEL.to_string()));
                    }
                    self.last_error = Some(format!(
                        "No seed fits at least {}/{} frames of serial {:07X} (searched in {took}); the frames may be from more than one remote, or not FAAC_SLH",
                        job.min_match, job.total, job.serial
                    ));
                }
            }
            Err(_) => self.last_error = Some("Seed recovery thread failed".to_string()),
        }
    }

    /// Save the recovered seed (in-memory keystore and `faac_slh_seeds`), re-decipher the remote's
    /// captures so they show the counter and become sendable, and report it.
    fn apply_faac_seed(&mut self, serial: u32, seed: u32, matched: usize, total: usize, took: &str) {
        crate::protocols::keys::get_keystore_mut().remember_faac_slh_seed(serial, seed);
        let saved = match crate::keystore::append_faac_slh_seed(self.storage.config_dir(), serial, seed, "") {
            Ok(path) => format!("saved in {}", path.display()),
            Err(e) => format!("not saved ({e}), usable until KAT exits"),
        };
        let mut decoded = 0;
        for c in self.captures.iter_mut().filter(|c| is_faac(c) && serial_of(c) == serial) {
            if !faac_slh::frame_ok(c.data, seed) {
                continue; // a corrupted capture: leave it rather than mislabel its counter
            }
            let d = faac_slh::decode_with_seed(c.data, seed);
            super::files::set_decode(c, &d);
            c.key_recovery = Some(KeyRecovery::Recovered(LABEL.to_string()));
            decoded += 1;
        }
        let confirm = if total < 4 {
            " — with 3 frames a wrong seed can fit by chance; capture another press to be sure"
        } else {
            ""
        };
        self.status_message = Some(format!(
            "FAAC SLH seed of serial {serial:07X} recovered in {took} ({matched}/{total} frames match; {saved}); {decoded} capture{} can now decode and send{confirm}",
            crate::plural(decoded)
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn faac_capture(id: u32, serial: u32, btn: u8, hop: u32) -> Capture {
        let fix = (serial << 4) | u32::from(btn & 0x0F);
        let mut c = Capture::from_pairs(id, 433_920_000, Vec::new());
        c.protocol = Some("Faac SLH".to_string());
        c.data = (u64::from(fix) << 32) | u64::from(hop);
        c.data_count_bit = 64;
        c.serial = Some(serial);
        c.button = Some(btn);
        c.status = CaptureStatus::Decoded;
        c
    }

    /// `frames_of` gathers the distinct frames of one remote; a repeat (same frame) counts once.
    #[test]
    fn frames_are_distinct_per_serial() {
        let s = 0x0A0_CF56;
        let caps = vec![
            faac_capture(1, s, 4, 0x1111_1111),
            faac_capture(2, s, 4, 0x1111_1111), // same frame (repeat)
            faac_capture(3, s, 4, 0x2222_2222),
            faac_capture(4, s, 4, 0x3333_3333),
            faac_capture(5, 0x0B0_0000, 4, 0x4444_4444), // another remote
        ];
        assert_eq!(frames_of(&caps, s).len(), 3, "three distinct frames (the repeat is one)");
        assert_eq!(frames_of(&caps, 0x0B0_0000).len(), 1);
    }

    /// Offered only for a FAAC SLH capture with no seed and >= 3 distinct frames of its remote.
    #[test]
    fn offered_only_with_three_frames_and_no_seed() {
        let s = 0x0A0_CF56;
        let three = vec![
            faac_capture(1, s, 4, 0x1111_1111),
            faac_capture(2, s, 4, 0x2222_2222),
            faac_capture(3, s, 4, 0x3333_3333),
        ];
        assert!(offered(&three, &three[0]), "three distinct frames, no seed: offered");

        // Only two frames: not offered (cannot pin the seed).
        assert!(!offered(&three[..2], &three[0]));

        // Seed already known (deciphered / sendable): not offered.
        let mut known = three.clone();
        known[0].status = CaptureStatus::EncoderCapable;
        assert!(!offered(&known, &known[0]));

        // A non-FAAC capture is never offered this action.
        let mut other = three[0].clone();
        other.protocol = Some("KeeLoq".to_string());
        assert!(!offered(&three, &other));
    }
}
