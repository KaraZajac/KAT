//! Watching a GPU search (cargo feature `gpu`), for the HiTag2 Hell and KeeLoq searches.
//!
//! The GPU work runs on a thread of its own ([`super::THREAD_NAME`]) that the search's thread
//! watches ([`watch`]). A GPU that stops answering — a driver or shader-compiler call that never
//! returns, a dispatch that never finishes, a lost device (wgpu panics then) — is given up after
//! [`STARTUP_LIMIT`] or [`STALL_LIMIT`] and the search goes on on the CPU instead of sitting at 0 %
//! with nothing left to wake it; so is one that does not stop within [`CANCEL_GRACE`] of a cancel
//! (it is inside a call that has not returned). A GPU given up is set aside until KAT exits
//! ([`super::give_up`]).
//!
//! A search sweeps its range dispatch by dispatch, in increasing order ([`sweep`]), each sized so
//! its GPU compute takes about [`TARGET_DISPATCH`] ([`next_chunk`]), far below the 2 s after which
//! Windows resets a busy GPU (TDR) even on a slow integrated GPU. The size follows compute, not
//! wall-clock: [`sweep`] subtracts the fixed per-dispatch round-trip it measures, so a high-latency
//! GPU — a phone, whose round-trip dwarfs a small dispatch's compute — grows its batch to amortise
//! that round-trip instead of shrinking to one candidate per round-trip with the GPU all but idle.
//! Each dispatch is read back before the next one,
//! and its result is trusted once the GPU has answered a later submission: a GPU that Windows
//! resets during a dispatch can report it finished with a stale read, and the next submission
//! shows the lost device. What the GPU got through and trusted ([`Trusted`]) is where the CPU goes
//! on from when the GPU fails or stops answering partway.

use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};

/// How long the GPU may take to come up — adapter, kernel compile, first dispatch — before the
/// search gives it up for the CPU (1.2 s measured on an Intel UHD 630 with a cold shader cache).
const STARTUP_LIMIT: Duration = Duration::from_secs(60);
/// How long a running GPU may go without finishing a dispatch before the search gives it up.
const STALL_LIMIT: Duration = Duration::from_secs(15);
/// How long a cancelled GPU thread has to stop: it looks at its stop flag every [`POLL_PAUSE`] and
/// between dispatches, so one that does not answer is inside a driver call that has not returned
/// (a shader compile on DX12, say), and the next search would wait on that call too: the GPU is
/// given up as for a stall.
const CANCEL_GRACE: Duration = Duration::from_secs(2);
/// How often the watching thread looks at the GPU thread (and at `cancel`).
const WATCH_TICK: Duration = Duration::from_millis(50);
/// A watcher tick this late means the watcher itself did not run (the machine slept, or was
/// starved), so the time is not held against the GPU.
const ASLEEP: Duration = Duration::from_secs(2);
/// Pause between two looks at a dispatch in progress ([`wait_mapped`]).
const POLL_PAUSE: Duration = Duration::from_millis(1);
/// What one dispatch should take: [`next_chunk`] doubles or halves a sweep's dispatches to stay
/// within a factor of two of it.
pub(crate) const TARGET_DISPATCH: Duration = Duration::from_millis(150);

/// The watcher's limits and what it does with a GPU that stopped answering (short limits and no
/// give-up in the tests).
#[derive(Clone, Copy)]
pub(crate) struct Watchdog {
    pub startup: Duration,
    pub stall: Duration,
    pub cancel_grace: Duration,
    /// Called with why, for a GPU that stopped answering or did not stop when cancelled.
    pub give_up: fn(&str),
}

/// The watchdog of KAT's searches: [`STARTUP_LIMIT`], [`STALL_LIMIT`], [`CANCEL_GRACE`], and a GPU
/// that stopped answering set aside until KAT exits.
pub(crate) const WATCHDOG: Watchdog =
    Watchdog { startup: STARTUP_LIMIT, stall: STALL_LIMIT, cancel_grace: CANCEL_GRACE, give_up: super::give_up };

/// Short limits for the tests, which must not set the GPU aside for the other tests. Not shorter: on a
/// busy machine a test's fake GPU thread got no turn for 0.2 s, and a sweep that failed "stalled".
#[cfg(test)]
pub(crate) const TEST_WATCHDOG: Watchdog = Watchdog {
    startup: Duration::from_millis(1000),
    stall: Duration::from_millis(1000),
    cancel_grace: Duration::from_millis(200),
    give_up: |_| {},
};

/// What a sweep has trusted ([`Reads`]): how far from its range's start, and what its dispatches
/// found there (the KeeLoq search's survivors; nothing for HiTag2's, whose sweep ends at the first
/// dispatch that finds something).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Trusted {
    pub done: u64,
    pub found: Vec<u64>,
}

/// What the GPU thread and the watching thread share.
#[derive(Default)]
pub(crate) struct Shared {
    /// Set by the watcher: the GPU thread stops at its next chance.
    pub stop: AtomicBool,
    /// Candidates the GPU thread has scanned (the watcher passes it on as the search's progress).
    pub scanned: AtomicU64,
    /// What the GPU's reads have confirmed so far ([`Reads`]).
    trusted: Mutex<Trusted>,
    /// What the GPU thread is doing, for the watcher's reason when it gives up ([`Activity`]).
    activity: Mutex<Activity>,
}

/// What the GPU thread was last doing and how its dispatches went. The watcher's reason for giving
/// up says this — the phase the GPU never left, and the dispatches before it — since on a phone the
/// reason is all there is to tell a driver that hangs compiling from one that hangs running
/// (KAT-Mobile #15).
#[derive(Default)]
struct Activity {
    what: String,
    since: Option<Instant>,
    dispatches: u64,
    fastest: Option<Duration>,
    slowest: Option<Duration>,
}

/// A duration for a reason: milliseconds below a second, else seconds.
fn short(d: Duration) -> String {
    if d < Duration::from_secs(1) {
        format!("{} ms", d.as_millis())
    } else {
        format!("{:.1} s", d.as_secs_f64())
    }
}

impl Shared {
    fn trust(&self, done: u64, found: Vec<u64>) {
        let mut trusted = self.trusted.lock().unwrap_or_else(|e| e.into_inner());
        trusted.done = done;
        trusted.found.extend(found);
    }

    fn trusted(&self) -> Trusted {
        self.trusted.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    fn activity(&self) -> std::sync::MutexGuard<'_, Activity> {
        self.activity.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The GPU thread starts `what` ("opening the GPU", "compiling the kernel").
    pub(crate) fn doing(&self, what: &str) {
        let mut a = self.activity();
        a.what = what.to_string();
        a.since = Some(Instant::now());
    }

    /// A dispatch of `n` candidates starts ([`sweep`]).
    fn dispatching(&self, n: u64) {
        let mut a = self.activity();
        a.what = format!("running dispatch {} ({n} candidates)", a.dispatches + 1);
        a.since = Some(Instant::now());
    }

    /// The dispatch [`Shared::dispatching`] started finished, in `took`.
    fn dispatched(&self, took: Duration) {
        let mut a = self.activity();
        a.dispatches += 1;
        a.fastest = Some(a.fastest.map_or(took, |f| f.min(took)));
        a.slowest = Some(a.slowest.map_or(took, |s| s.max(took)));
    }

    /// What the GPU thread was doing at `now`, e.g. "compiling the kernel for 60.0 s" or "running
    /// dispatch 37 (128 candidates) for 15.0 s, after 36 dispatches of 180 ms–920 ms".
    pub(crate) fn report(&self, now: Instant) -> String {
        let a = self.activity();
        let mut out = match (a.what.as_str(), a.since) {
            ("", _) => "before it began".to_string(),
            (what, Some(t)) => format!("{what} for {}", short(now.saturating_duration_since(t))),
            (what, None) => what.to_string(),
        };
        if let (Some(fastest), Some(slowest)) = (a.fastest, a.slowest) {
            let s = if a.dispatches == 1 { "" } else { "es" };
            out += &format!(", after {} dispatch{s} of {}–{}", a.dispatches, short(fastest), short(slowest));
        }
        out
    }
}

/// A sweep's reads and the trust in them: a dispatch's read is trusted once the GPU has answered a
/// later submission (the next dispatch's, or the sweep's final one).
#[derive(Default)]
pub(crate) struct Reads {
    last: Option<(u64, Vec<u64>)>,
}

impl Reads {
    /// A dispatch reaching `done` (from the range's start) was read back with `found`: the GPU
    /// answered, so the read before it is trusted now.
    pub(crate) fn read(&mut self, shared: &Shared, done: u64, found: Vec<u64>) {
        if let Some((done, found)) = self.last.replace((done, found)) {
            shared.trust(done, found);
        }
    }

    /// The GPU answered after the last read: trust it too.
    pub(crate) fn settle(&mut self, shared: &Shared) {
        if let Some((done, found)) = self.last.take() {
            shared.trust(done, found);
        }
    }
}

/// How a watched GPU search ended ([`watch`]).
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Watched<T> {
    /// The GPU thread's answer, `Err` for no usable GPU or a device error.
    Done(Result<T, ()>),
    Cancelled,
    /// Cancelled, and the GPU thread did not stop within the grace; why, for the log.
    CancelledStuck(String),
    /// The GPU thread finished no dispatch in time, or panicked; why, for the log.
    Stalled(String),
}

/// A watched GPU search's end: how it ended, the candidates it scanned and what it had trusted
/// then (where a CPU goes on from).
#[derive(Debug)]
pub(crate) struct Ended<T> {
    pub how: Watched<T>,
    pub scanned: u64,
    pub trusted: Trusted,
}

/// Run `work` on a thread of its own ([`super::THREAD_NAME`]) and wait for its answer, passing its
/// scanned count to `progress` and calling `running` once it has finished its first dispatch.
/// Gives up on it — `stop` set, the thread left to end on its own, which a driver call that never
/// returns does not — when `cancel` is set, when the thread panics, and when it finishes no
/// dispatch within `watchdog.startup` of the start or `watchdog.stall` of the last one; a GPU that
/// stopped answering, or that did not stop within `watchdog.cancel_grace` of a cancel, goes to
/// `watchdog.give_up`.
pub(crate) fn watch<T: Send + 'static>(
    work: impl FnOnce(&Shared) -> Result<T, ()> + Send + 'static,
    cancel: &AtomicBool,
    progress: &dyn Fn(u64),
    running: &dyn Fn(),
    watchdog: Watchdog,
) -> Ended<T> {
    let shared = Arc::new(Shared::default());
    let (tx, rx) = mpsc::channel();
    let worker = Arc::clone(&shared);
    let spawned = std::thread::Builder::new().name(super::THREAD_NAME.to_string()).spawn(move || {
        super::mark_gpu_thread();
        let _ = tx.send(work(&worker));
    });
    // What the GPU had trusted when the watch ended: a thread given up on may still change it.
    let end = |how: Watched<T>| Ended { how, scanned: shared.scanned.load(Ordering::Relaxed), trusted: shared.trusted() };
    let stuck = |how: Watched<T>, why: &str| {
        (watchdog.give_up)(why);
        end(how)
    };
    if spawned.is_err() {
        return end(Watched::Done(Err(())));
    }
    let mut seen = 0u64;
    let mut last_tick = Instant::now();
    let mut last_change = last_tick;
    loop {
        let answer = rx.recv_timeout(WATCH_TICK);
        let scanned = shared.scanned.load(Ordering::Relaxed);
        progress(scanned);
        match answer {
            Ok(result) => return end(Watched::Done(result)),
            // Ended without an answer: it panicked (wgpu panics when the device is lost).
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                let why = format!("search thread panicked ({})", shared.report(Instant::now()));
                return stuck(Watched::Stalled(why.clone()), &why);
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
        }
        if cancel.load(Ordering::Relaxed) {
            shared.stop.store(true, Ordering::Relaxed);
            return match rx.recv_timeout(watchdog.cancel_grace) {
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    let why = format!("did not stop when its search was cancelled ({})", shared.report(Instant::now()));
                    stuck(Watched::CancelledStuck(why.clone()), &why)
                }
                _ => end(Watched::Cancelled),
            };
        }
        let now = Instant::now();
        if now.duration_since(last_tick) > ASLEEP {
            last_change = now;
        }
        last_tick = now;
        if scanned != seen {
            if seen == 0 {
                running();
            }
            seen = scanned;
            last_change = now;
        }
        let (limit, what) = if seen == 0 { (watchdog.startup, "did not start") } else { (watchdog.stall, "stopped answering") };
        if now.duration_since(last_change) > limit {
            shared.stop.store(true, Ordering::Relaxed);
            let why = format!("{what}: no dispatch finished in {} s ({})", limit.as_secs_f64(), shared.report(now));
            return stuck(Watched::Stalled(why.clone()), &why);
        }
    }
}

/// A sweep's dispatch sizes, in candidates: the first, the most, and the quantum every size and
/// dispatch start is a multiple of (the KeeLoq kernel takes 32 candidates per thread).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Chunks {
    pub first: u64,
    pub max: u64,
    pub quantum: u64,
}

/// How a [`sweep`] ended.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Sweep {
    /// The whole range was read, and every read is trusted ([`Shared`]).
    Done,
    /// Told to stop ([`Shared::stop`]) before the end.
    Stopped,
    /// A dispatch found something and the sweep ends at it (HiTag2's lowest hit; the caller checks
    /// it on the CPU, so it need not wait for the GPU's next answer).
    Found(Vec<u64>),
}

/// Sweep `range` dispatch by dispatch in increasing order, `chunks` candidates at a time
/// ([`next_chunk`]). `dispatch(from, n)` runs one dispatch over `from..from + n` and reads it back:
/// what it found, `None` when told to stop, `Err` on a device error. With `early`, the first
/// dispatch that finds something ends the sweep. After the last dispatch `settle` sees whether the
/// GPU is still there (a reset during the last dispatch shows on the next submission) before its
/// read is trusted. Counts the candidates of `range` read in [`Shared::scanned`].
pub(crate) fn sweep(
    range: Range<u64>,
    chunks: Chunks,
    shared: &Shared,
    early: bool,
    mut dispatch: impl FnMut(u64, u64) -> Result<Option<Vec<u64>>, ()>,
    settle: impl FnOnce() -> Result<(), ()>,
) -> Result<Sweep, ()> {
    let quantum = chunks.quantum.max(1);
    let mut pos = range.start / quantum * quantum;
    let end = range.end.div_ceil(quantum) * quantum;
    let mut chunk = chunks.first.max(quantum);
    // The least a full dispatch has taken: the fixed per-dispatch overhead (buffer writes, submit,
    // the read-back round-trip), which `next_chunk` subtracts so it sizes on GPU compute time. On a
    // phone this round-trip is large and would otherwise collapse the dispatch size to one candidate.
    let mut overhead = Duration::MAX;
    let mut reads = Reads::default();
    while pos < end {
        if shared.stop.load(Ordering::Relaxed) {
            return Ok(Sweep::Stopped);
        }
        let n = chunk.min(end - pos);
        shared.dispatching(n);
        let started = Instant::now();
        let Some(found) = dispatch(pos, n)? else {
            return Ok(Sweep::Stopped);
        };
        let took = started.elapsed();
        shared.dispatched(took);
        let (lo, hi) = (pos.max(range.start), (pos + n).min(range.end));
        shared.scanned.fetch_add(hi.saturating_sub(lo), Ordering::Relaxed);
        if early && !found.is_empty() {
            reads.read(shared, hi - range.start, Vec::new());
            return Ok(Sweep::Found(found));
        }
        reads.read(shared, hi.saturating_sub(range.start), found);
        if n == chunk {
            overhead = overhead.min(took);
            chunk = next_chunk(chunk, took.saturating_sub(overhead), chunks.max, quantum);
        }
        pos += n;
    }
    shared.doing("checking the GPU after the last dispatch");
    settle()?;
    reads.settle(shared);
    Ok(Sweep::Done)
}

/// The size of the next dispatch after one of `n` whose GPU compute took `compute`: twice as many
/// below half [`TARGET_DISPATCH`], half as many above twice it, within `quantum..=max`, a multiple
/// of `quantum`.
///
/// `compute` is the dispatch's wall-clock time with the fixed per-dispatch overhead (buffer writes,
/// submit, the read-back round-trip) taken out — [`sweep`] measures that overhead as the least a
/// dispatch has taken and subtracts it. Sizing on compute, not wall-clock, is what keeps a
/// high-latency GPU usable: on a phone one round-trip can dwarf a small dispatch's compute, so on
/// wall-clock every dispatch looks "too slow" and the size collapses to one candidate per
/// round-trip (the GPU all but idle); on compute the size grows until the batch amortises the
/// round-trip. On a desktop the overhead is ~0 and this is the wall-clock rule unchanged.
pub(crate) fn next_chunk(n: u64, compute: Duration, max: u64, quantum: u64) -> u64 {
    let quantum = quantum.max(1);
    if compute < TARGET_DISPATCH / 2 {
        n.saturating_mul(2).min(max).max(quantum)
    } else if compute > TARGET_DISPATCH * 2 {
        (n / 2 / quantum).max(1) * quantum
    } else {
        n
    }
}

/// Wait until a buffer is mapped (`Ok(true)`), `stop` is set (`Ok(false)`) or the device fails
/// (`Err`). Polls without blocking: wgpu's `Maintain::Wait` gives up after 5 s and treats the
/// submission as done, so a dispatch still running would be read as finished, and a map callback
/// it did not fire would leave the search waiting for good.
pub(crate) fn wait_mapped(
    ctx: &super::Context,
    mapped: &mpsc::Receiver<Result<(), wgpu::BufferAsyncError>>,
    stop: &AtomicBool,
) -> Result<bool, ()> {
    loop {
        ctx.device.poll(wgpu::Maintain::Poll);
        match mapped.try_recv() {
            Ok(Ok(())) => return Ok(true),
            Ok(Err(_)) | Err(mpsc::TryRecvError::Disconnected) => return Err(()),
            Err(mpsc::TryRecvError::Empty) => {}
        }
        if ctx.has_failed() {
            return Err(());
        }
        if stop.load(Ordering::Relaxed) {
            return Ok(false);
        }
        std::thread::sleep(POLL_PAUSE);
    }
}

/// Whether the GPU is still there after a sweep's last dispatch: an empty submission shows a device
/// that Windows reset during that dispatch (a panic, or the failed flag), as the next dispatch's
/// would have.
pub(crate) fn still_there(ctx: &super::Context) -> Result<(), ()> {
    ctx.queue.submit(Some(ctx.device.create_command_encoder(&Default::default()).finish()));
    ctx.device.poll(wgpu::Maintain::Poll);
    if ctx.has_failed() {
        Err(())
    } else {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU32;

    /// A worker that does nothing until the watcher stops it (a driver call that never returns,
    /// but one that lets the test end), then sets `exited`.
    fn hang(shared: &Shared, exited: &AtomicBool) {
        for _ in 0..2000 {
            if shared.stop.load(Ordering::Relaxed) {
                exited.store(true, Ordering::Relaxed);
                return;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// `progress` for the tests: the scanned count, kept in `cell`.
    fn progress_in(cell: &AtomicU64) -> impl Fn(u64) + '_ {
        move |scanned| cell.store(scanned, Ordering::Relaxed)
    }

    /// A worker that answers: its progress is passed on, `running` is told once, on its own named
    /// thread.
    #[test]
    fn watch_returns_the_answer_with_its_progress() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU64::new(0));
        let runs = AtomicU32::new(0);
        let ended = watch(
            |shared: &Shared| {
                assert_eq!(std::thread::current().name(), Some(super::super::THREAD_NAME));
                assert!(super::super::on_gpu_thread(), "marked for the panic hook");
                for _ in 0..3 {
                    shared.scanned.fetch_add(100, Ordering::Relaxed);
                    std::thread::sleep(Duration::from_millis(60));
                }
                Ok(Some(42))
            },
            &cancel,
            &progress_in(&progress),
            &|| {
                runs.fetch_add(1, Ordering::Relaxed);
            },
            TEST_WATCHDOG,
        );
        assert_eq!(ended.how, Watched::Done(Ok(Some(42))));
        assert_eq!((ended.scanned, progress.load(Ordering::Relaxed)), (300, 300));
        assert_eq!(runs.load(Ordering::Relaxed), 1);
        let none = watch(|_: &Shared| Err::<(), ()>(()), &cancel, &progress_in(&progress), &|| {}, TEST_WATCHDOG);
        assert_eq!(none.how, Watched::Done(Err(())), "no usable GPU");
    }

    /// A GPU that never finishes its first dispatch (the reported hang: 0 %, nothing left to wake
    /// the search) is given up after the startup limit, and its thread is told to stop.
    #[test]
    fn watch_gives_up_on_a_gpu_that_never_starts() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU64::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let t = Instant::now();
        let stuck = move |shared: &Shared| {
            hang(shared, &flag);
            Ok(())
        };
        let ended = watch(stuck, &cancel, &progress_in(&progress), &|| {}, TEST_WATCHDOG);
        assert!(matches!(ended.how, Watched::Stalled(ref why) if why.starts_with("did not start")), "{ended:?}");
        assert!(t.elapsed() >= TEST_WATCHDOG.startup && t.elapsed() < Duration::from_secs(3), "{:?}", t.elapsed());
        std::thread::sleep(Duration::from_millis(100));
        assert!(exited.load(Ordering::Relaxed), "the GPU thread is told to stop");
        assert_eq!(progress.load(Ordering::Relaxed), 0);
    }

    /// A GPU that stops after some dispatches is given up after the stall limit, keeping the
    /// progress it made and what it trusted.
    #[test]
    fn watch_gives_up_on_a_gpu_that_stops() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU64::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let ended = watch(
            move |shared: &Shared| {
                shared.scanned.fetch_add(4, Ordering::Relaxed);
                hang(shared, &flag);
                Ok(())
            },
            &cancel,
            &progress_in(&progress),
            &|| {},
            TEST_WATCHDOG,
        );
        assert!(matches!(ended.how, Watched::Stalled(ref why) if why.starts_with("stopped answering")), "{ended:?}");
        assert_eq!(progress.load(Ordering::Relaxed), 4);
    }

    /// A GPU that never starts is given up with the phase it never left: what tells a driver that
    /// hangs compiling from one that hangs running, when the reason is all a phone shows.
    #[test]
    fn a_stall_says_what_the_gpu_was_doing() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU64::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let ended = watch(
            move |shared: &Shared| {
                shared.doing("compiling the kernel");
                hang(shared, &flag);
                Ok(())
            },
            &cancel,
            &progress_in(&progress),
            &|| {},
            TEST_WATCHDOG,
        );
        let Watched::Stalled(why) = &ended.how else { panic!("{ended:?}") };
        let limit = format!("{} s", TEST_WATCHDOG.startup.as_secs_f64());
        assert!(why.starts_with(&format!("did not start: no dispatch finished in {limit} (compiling the kernel for ")), "{why}");
    }

    /// A sweep that hangs partway is given up naming the dispatch it hung in and the ones before.
    #[test]
    fn a_stall_in_a_sweep_names_the_dispatch() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU64::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let ended = watch(
            move |shared: &Shared| {
                let mut calls = 0;
                let chunks = Chunks { first: 4, max: 4, quantum: 1 };
                sweep(0..1000, chunks, shared, false, |_, _| {
                    calls += 1;
                    if calls < 3 {
                        std::thread::sleep(Duration::from_millis(5));
                        return Ok(Some(Vec::new()));
                    }
                    hang(shared, &flag);
                    Ok(None)
                }, || Ok(()))
                .map(|_| ())
            },
            &cancel,
            &progress_in(&progress),
            &|| {},
            TEST_WATCHDOG,
        );
        let Watched::Stalled(why) = &ended.how else { panic!("{ended:?}") };
        let limit = format!("{} s", TEST_WATCHDOG.stall.as_secs_f64());
        assert!(why.starts_with(&format!("stopped answering: no dispatch finished in {limit} (running dispatch 3 (4 candidates) for ")), "{why}");
        assert!(why.contains(", after 2 dispatches of "), "{why}");
        assert_eq!(progress.load(Ordering::Relaxed), 8);
    }

    #[test]
    fn a_report_reads_well_before_anything_and_after_one_dispatch() {
        let shared = Shared::default();
        assert_eq!(shared.report(Instant::now()), "before it began");
        shared.dispatching(16);
        shared.dispatched(Duration::from_millis(1500));
        shared.dispatching(32);
        let report = shared.report(Instant::now());
        assert!(report.starts_with("running dispatch 2 (32 candidates) for "), "{report}");
        assert!(report.ends_with(", after 1 dispatch of 1.5 s–1.5 s"), "{report}");
    }

    /// A panic on the GPU thread (wgpu's answer to a lost device) ends the watch at once.
    #[test]
    fn watch_survives_a_panicking_gpu_thread() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU64::new(0));
        let t = Instant::now();
        let ended = watch(
            |_: &Shared| -> Result<(), ()> { panic!("Error in Device::poll: device lost (test)") },
            &cancel,
            &progress_in(&progress),
            &|| {},
            TEST_WATCHDOG,
        );
        assert!(matches!(ended.how, Watched::Stalled(_)), "{ended:?}");
        assert!(t.elapsed() < TEST_WATCHDOG.startup, "{:?}", t.elapsed());
    }

    /// Cancel works while the GPU is stuck (before, it was read only between dispatches).
    #[test]
    fn watch_cancels_a_stuck_gpu() {
        let (cancel, progress) = (Arc::new(AtomicBool::new(false)), AtomicU64::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let canceller = Arc::clone(&cancel);
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(60));
            canceller.store(true, Ordering::Relaxed);
        });
        let long = Watchdog {
            startup: Duration::from_secs(30),
            stall: Duration::from_secs(30),
            cancel_grace: Duration::from_secs(1),
            ..TEST_WATCHDOG
        };
        let t = Instant::now();
        let stuck = move |shared: &Shared| {
            hang(shared, &flag);
            Ok(())
        };
        let ended = watch(stuck, &cancel, &progress_in(&progress), &|| {}, long);
        assert_eq!(ended.how, Watched::Cancelled, "it stopped when told: the GPU is kept");
        assert!(t.elapsed() < Duration::from_secs(2), "{:?}", t.elapsed());
        assert!(exited.load(Ordering::Relaxed), "the GPU thread is told to stop");
        assert!(!super::super::on_gpu_thread(), "only the GPU thread is marked");
    }

    /// A GPU thread that does not stop when the search is cancelled (inside a driver call that has
    /// not returned) is given up: the next search would wait on that call too.
    #[test]
    fn a_cancel_the_gpu_does_not_answer_gives_it_up() {
        static GAVE_UP: AtomicU32 = AtomicU32::new(0);
        let (cancel, progress) = (AtomicBool::new(true), AtomicU64::new(0));
        let t = Instant::now();
        let deaf = |_: &Shared| {
            std::thread::sleep(Duration::from_millis(800));
            Ok(())
        };
        let watchdog = Watchdog {
            give_up: |_| {
                GAVE_UP.fetch_add(1, Ordering::Relaxed);
            },
            ..TEST_WATCHDOG
        };
        let ended = watch(deaf, &cancel, &progress_in(&progress), &|| {}, watchdog);
        assert!(matches!(ended.how, Watched::CancelledStuck(_)), "{ended:?}");
        assert!(t.elapsed() < Duration::from_millis(700), "{:?}", t.elapsed());
        assert_eq!(GAVE_UP.load(Ordering::Relaxed), 1, "set aside");
    }

    /// The dispatches of a fake GPU over `range`: each finds the candidates of `found` it covers;
    /// dispatch number `fail` (from 1) fails, or hangs until told to stop.
    fn fake_sweep(
        range: Range<u64>,
        chunks: Chunks,
        found: &'static [u64],
        fail: Option<(usize, bool)>,
    ) -> impl FnOnce(&Shared) -> Result<Sweep, ()> + Send + 'static {
        move |shared: &Shared| {
            let mut count = 0;
            let dispatch = |from: u64, n: u64| {
                count += 1;
                match fail {
                    Some((at, true)) if at == count => {
                        while !shared.stop.load(Ordering::Relaxed) {
                            std::thread::sleep(Duration::from_millis(2));
                        }
                        return Ok(None);
                    }
                    Some((at, false)) if at == count => return Err(()),
                    _ => {}
                }
                Ok(Some(found.iter().copied().filter(|c| (from..from + n).contains(c)).collect()))
            };
            sweep(range, chunks, shared, false, dispatch, || Ok(()))
        }
    }

    /// A finished sweep trusts every read; one that fails or stops answering partway trusts every
    /// read but the last (the GPU did not answer after it), and the watcher hands that over.
    #[test]
    fn a_sweep_trusts_a_read_once_the_gpu_answers_again() {
        static FOUND: [u64; 4] = [1005, 1100, 1350, 1700];
        let chunks = Chunks { first: 100, max: 100, quantum: 1 };
        let cancel = AtomicBool::new(false);
        let watched = |fail| watch(fake_sweep(1000..1800, chunks, &FOUND, fail), &cancel, &|_| {}, &|| {}, TEST_WATCHDOG);

        let all = watched(None);
        assert_eq!(all.how, Watched::Done(Ok(Sweep::Done)));
        assert_eq!((all.scanned, all.trusted), (800, Trusted { done: 800, found: FOUND.to_vec() }));

        // Dispatch 5 (1400..1500) fails: 1000..1400 was read, 1000..1300 is trusted.
        let failed = watched(Some((5, false)));
        assert_eq!(failed.how, Watched::Done(Err(())));
        assert_eq!((failed.scanned, failed.trusted), (400, Trusted { done: 300, found: vec![1005, 1100] }));

        // Dispatch 5 never finishes: given up after the stall limit, with the same trust.
        let t = Instant::now();
        let stalled = watched(Some((5, true)));
        assert!(matches!(stalled.how, Watched::Stalled(ref why) if why.starts_with("stopped answering")), "{stalled:?}");
        assert!(t.elapsed() < TEST_WATCHDOG.stall + Duration::from_secs(1), "{:?}", t.elapsed());
        assert_eq!(stalled.trusted, Trusted { done: 300, found: vec![1005, 1100] });

        // The first dispatch fails: nothing read, nothing trusted.
        let first = watched(Some((1, false)));
        assert_eq!((first.scanned, first.trusted), (0, Trusted::default()));
    }

    /// Dispatches start on the quantum below the range and cover it; only the range's candidates
    /// count, and an early sweep ends at the first dispatch that finds something.
    #[test]
    fn a_sweep_covers_its_range_in_quantum_steps() {
        let shared = Shared::default();
        let mut seen = Vec::new();
        let chunks = Chunks { first: 64, max: 64, quantum: 32 };
        let swept = sweep(
            1000..1200,
            chunks,
            &shared,
            false,
            |from, n| {
                seen.push((from, n));
                Ok(Some(Vec::new()))
            },
            || Ok(()),
        );
        assert_eq!(swept, Ok(Sweep::Done));
        assert_eq!(seen, [(992, 64), (1056, 64), (1120, 64), (1184, 32)]);
        assert_eq!(shared.scanned.load(Ordering::Relaxed), 200);
        assert_eq!(shared.trusted(), Trusted { done: 200, found: Vec::new() });

        let shared = Shared::default();
        let found = sweep(0..1000, Chunks { first: 10, max: 10, quantum: 1 }, &shared, true, |from, n| {
            Ok(Some((from..from + n).filter(|&c| c == 37 || c == 55).collect()))
        }, || Ok(()));
        assert_eq!(found, Ok(Sweep::Found(vec![37])));
        assert_eq!(shared.scanned.load(Ordering::Relaxed), 40);
        assert_eq!(shared.trusted().done, 30, "the dispatch before the find");

        // A GPU gone after the last dispatch: its read is not trusted.
        let shared = Shared::default();
        let gone = sweep(0..20, Chunks { first: 10, max: 10, quantum: 1 }, &shared, false, |_, _| Ok(Some(Vec::new())), || Err(()));
        assert_eq!(gone, Err(()));
        assert_eq!(shared.trusted().done, 10);
    }

    /// Sizes stay multiples of the quantum, within it and the most.
    #[test]
    fn chunks_follow_the_gpu_in_quanta() {
        let fast = Duration::from_millis(10);
        let slow = Duration::from_millis(400);
        assert_eq!(next_chunk(64, fast, 1 << 20, 32), 128);
        assert_eq!(next_chunk(1 << 20, fast, 1 << 20, 32), 1 << 20);
        assert_eq!(next_chunk(128, slow, 1 << 20, 32), 64);
        assert_eq!(next_chunk(32, slow, 1 << 20, 32), 32);
        assert_eq!(next_chunk(96, slow, 1 << 20, 32), 32);
        assert_eq!(next_chunk(64, TARGET_DISPATCH, 1 << 20, 32), 64);
    }

    /// Sizing on compute time (wall-clock minus the fixed round-trip, as [`sweep`] measures it)
    /// keeps a high-latency GPU — a phone — from collapsing to one candidate per round-trip.
    #[test]
    fn sizing_amortises_a_high_round_trip() {
        // The batch sizes a sweep steps through on a GPU with a fixed `overhead` per dispatch and
        // `per_candidate` of compute, `on_compute` as the fix does (wall-clock minus the least a
        // dispatch has taken, mirroring `sweep`) or on raw wall-clock as the old rule did.
        fn sizes(overhead: Duration, per_candidate: Duration, on_compute: bool) -> Vec<u64> {
            let (max, quantum) = (512u64, 1u64);
            let mut chunk = 4u64;
            let mut floor = Duration::MAX;
            (0..24)
                .map(|_| {
                    let took = overhead + per_candidate * chunk as u32;
                    floor = floor.min(took);
                    let seen = if on_compute { took.saturating_sub(floor) } else { took };
                    chunk = next_chunk(chunk, seen, max, quantum);
                    chunk
                })
                .collect()
        }

        // A phone: a 400 ms round-trip dwarfs a small batch's compute (10 µs/candidate).
        let (overhead, per_candidate) = (Duration::from_millis(400), Duration::from_micros(10));
        // The old rule read every dispatch as "too slow" and the batch collapsed to one candidate.
        assert_eq!(*sizes(overhead, per_candidate, false).last().unwrap(), 1);
        // The fix grows the batch to the cap, amortising the round-trip over real work.
        assert_eq!(*sizes(overhead, per_candidate, true).last().unwrap(), 512);

        // A desktop is unaffected: negligible overhead, so it settles where compute ≈ the target.
        let desktop = sizes(Duration::from_micros(50), Duration::from_micros(600), true);
        assert!((128..=512).contains(desktop.last().unwrap()), "{desktop:?}");
    }
}
