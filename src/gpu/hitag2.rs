//! GPU driver for the HiTag2 Hell search (cargo feature `gpu`).
//!
//! [`lowest_hit`] runs `hitag2.wgsl` over the layer-0 candidates in increasing order and returns the
//! lowest candidate index that yields a state verifying any request.
//! [`super::super::protocols::hitag2_hell`] then finalises that one candidate on the CPU (its exact
//! `states` + `verify_state`), so the recovered key equals the CPU-only search. Honours `cancel` and
//! advances `progress` like the CPU path.
//!
//! The GPU work runs on a thread of its own that the search's thread watches ([`watch`]). A GPU
//! that stops answering — a driver or shader-compiler call that never returns, a dispatch that
//! never finishes, a lost device (wgpu panics then) — is given up after [`STARTUP_LIMIT`] or
//! [`STALL_LIMIT`] and the search runs on the CPU instead of sitting at 0 % with nothing left to
//! wake it; so is one that does not stop within [`CANCEL_GRACE`] of a cancel (it is inside a call
//! that has not returned). Dispatches are sized to take about [`TARGET_DISPATCH`] ([`next_chunk`]),
//! far below the 2 s after which Windows resets a busy GPU (TDR) even on a slow integrated GPU.

use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

use wgpu::util::DeviceExt;

/// Most candidates in one dispatch (the candidate buffer's size): 512 × 1024 threads / 64 = 8192
/// workgroups.
const MAX_CHUNK: u32 = 512;
/// Candidates in the first dispatch, before [`next_chunk`] has measured the GPU: about 30 ms on an
/// Intel UHD 630, so even a GPU fifty times slower stays below Windows' 2 s watchdog.
const FIRST_CHUNK: u32 = 4;
/// What one dispatch should take: [`next_chunk`] doubles or halves the candidates per dispatch to
/// stay within a factor of two of it. Measured for 128 candidates: 0.07–0.11 s on a Radeon RX
/// 5500 (Navi 14), 0.73–1.2 s on an Intel UHD 630 (Mesa).
const TARGET_DISPATCH: Duration = Duration::from_millis(150);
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
/// Survivor slots; a verified candidate is rare (false rate ≈ 2^-15 per extra frame), so this is
/// ample. On overflow (`count > CAP`), GPU threads write out of order so the true lowest candidate
/// could be dropped; `parse_survivors` therefore returns `Err(())` to fall back to the CPU.
const CAP: u32 = 4096;

/// What the GPU search found.
pub enum GpuSearch {
    /// The lowest layer-0 candidate index with a verifying state.
    Hit(u32),
    NoHit,
    Cancelled,
    /// No usable GPU (or a device error): the caller runs the CPU search.
    Unavailable,
    /// The GPU stopped answering: it is given up until KAT exits ([`super::give_up`]) and the
    /// caller runs the CPU search.
    Stalled,
}

/// One request for the kernel (matches `Req` in hitag2.wgsl).
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub struct GpuReq {
    pub uid: u32,
    pub cnt: u32,
    pub btn: u32,
    pub has_second: u32,
    pub s_hop: u32,
    pub s_cnt: u32,
    pub s_btn: u32,
    pub full_nonce: u32,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    n_cands: u32,
    hop: u32,
    poly_lo: u32,
    poly_hi: u32,
    n_reqs: u32,
    base_idx: u32,
    _p0: u32,
    _p1: u32,
}

/// The lowest candidate index in `cands` (searched over `range`) with a state verifying any of
/// `reqs`. `cancel` stops it at once; `progress` counts candidates scanned; `running` is called
/// once the GPU has finished its first dispatch (it is coming up until then).
pub fn lowest_hit(
    hop: u32,
    reqs: Vec<GpuReq>,
    cands: Arc<[u64]>,
    range: Range<u32>,
    cancel: &AtomicBool,
    progress: &AtomicU32,
    running: &dyn Fn(),
) -> GpuSearch {
    if reqs.is_empty() || range.start >= range.end.min(cands.len() as u32) {
        return GpuSearch::NoHit;
    }
    let limits = Limits { startup: STARTUP_LIMIT, stall: STALL_LIMIT, cancel_grace: CANCEL_GRACE };
    // The context comes up on the GPU thread too: opening the adapter is a driver call as well.
    let work = move |shared: &Shared| match super::context() {
        Some(ctx) => pollster::block_on(run(ctx, hop, &reqs, &cands, range, shared)),
        None => Err(()),
    };
    match watch(work, cancel, progress, running, limits) {
        Watched::Done(Ok(Some(idx))) => GpuSearch::Hit(idx),
        Watched::Done(Ok(None)) if cancel.load(Ordering::Relaxed) => GpuSearch::Cancelled,
        Watched::Done(Ok(None)) => GpuSearch::NoHit,
        Watched::Done(Err(())) => GpuSearch::Unavailable,
        Watched::Cancelled => GpuSearch::Cancelled,
        Watched::CancelledStuck(why) => {
            super::give_up(&why);
            GpuSearch::Cancelled
        }
        Watched::Stalled(why) => {
            super::give_up(&why);
            GpuSearch::Stalled
        }
    }
}

/// What the GPU thread and the watching thread share.
#[derive(Default)]
struct Shared {
    /// Set by the watcher: the GPU thread stops at its next chance.
    stop: AtomicBool,
    /// Candidates the GPU thread has scanned (the watcher copies it into the search's progress).
    scanned: AtomicU32,
}

/// The watcher's limits ([`STARTUP_LIMIT`], [`STALL_LIMIT`], [`CANCEL_GRACE`]; short ones in the
/// tests).
#[derive(Clone, Copy)]
struct Limits {
    startup: Duration,
    stall: Duration,
    cancel_grace: Duration,
}

/// How a watched GPU search ended ([`watch`]).
#[derive(Debug, PartialEq, Eq)]
enum Watched {
    /// The GPU thread's answer: the lowest hit or none, `Err` for no usable GPU or a device error.
    Done(Result<Option<u32>, ()>),
    Cancelled,
    /// Cancelled, and the GPU thread did not stop within `limits.cancel_grace`; why, for the log.
    CancelledStuck(String),
    /// The GPU thread finished no dispatch in time, or panicked; why, for the log.
    Stalled(String),
}

/// Run `work` on a thread of its own ([`super::THREAD_NAME`]) and wait for its answer, copying its
/// scanned count into `progress` (on top of what `progress` held) and calling `running` once it has
/// finished its first dispatch. Gives up on it — `stop` set, the thread left to end on its own,
/// which a driver call that never returns does not — when `cancel` is set, when the thread panics,
/// and when it finishes no dispatch within `limits.startup` of the start or `limits.stall` of the
/// last one.
fn watch(
    work: impl FnOnce(&Shared) -> Result<Option<u32>, ()> + Send + 'static,
    cancel: &AtomicBool,
    progress: &AtomicU32,
    running: &dyn Fn(),
    limits: Limits,
) -> Watched {
    let shared = Arc::new(Shared::default());
    let (tx, rx) = mpsc::channel();
    let worker = Arc::clone(&shared);
    let spawned = std::thread::Builder::new().name(super::THREAD_NAME.to_string()).spawn(move || {
        super::mark_gpu_thread();
        let _ = tx.send(work(&worker));
    });
    if spawned.is_err() {
        return Watched::Done(Err(()));
    }
    let before = progress.load(Ordering::Relaxed);
    let mut seen = 0u32;
    let mut last_tick = Instant::now();
    let mut last_change = last_tick;
    loop {
        let answer = rx.recv_timeout(WATCH_TICK);
        let scanned = shared.scanned.load(Ordering::Relaxed);
        progress.store(before.saturating_add(scanned), Ordering::Relaxed);
        match answer {
            Ok(result) => return Watched::Done(result),
            // Ended without an answer: it panicked (wgpu panics when the device is lost).
            Err(mpsc::RecvTimeoutError::Disconnected) => return Watched::Stalled("search thread panicked".to_string()),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
        }
        if cancel.load(Ordering::Relaxed) {
            shared.stop.store(true, Ordering::Relaxed);
            return match rx.recv_timeout(limits.cancel_grace) {
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    Watched::CancelledStuck("did not stop when its search was cancelled".to_string())
                }
                _ => Watched::Cancelled,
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
        let (limit, what) = if seen == 0 { (limits.startup, "did not start") } else { (limits.stall, "stopped answering") };
        if now.duration_since(last_change) > limit {
            shared.stop.store(true, Ordering::Relaxed);
            return Watched::Stalled(format!("{what}: no dispatch finished in {} s", limit.as_secs_f64()));
        }
    }
}

/// The candidates for the next dispatch after one of `n` took `took`: twice as many below half
/// [`TARGET_DISPATCH`], half as many above twice it, within 1..=[`MAX_CHUNK`].
fn next_chunk(n: u32, took: Duration) -> u32 {
    if took < TARGET_DISPATCH / 2 {
        n.saturating_mul(2).min(MAX_CHUNK)
    } else if took > TARGET_DISPATCH * 2 {
        (n / 2).max(1)
    } else {
        n
    }
}

/// Decode the GPU output buffer (`[count, idx_0, idx_1, …]`): returns `Err(())` on overflow
/// (`count > CAP`) or truncated readback so the caller falls back to the CPU instead of missing
/// the true lowest candidate.
fn parse_survivors(words: &[u32]) -> Result<Option<u32>, ()> {
    let &raw_count = words.first().ok_or(())?;
    if raw_count > CAP {
        return Err(());
    }
    let count = raw_count as usize;
    let hits = words.get(1..1 + count).ok_or(())?;
    Ok(hits.iter().copied().min())
}

/// Wait until the staging buffer is mapped (`Ok(true)`), `stop` is set (`Ok(false)`) or the device
/// fails (`Err`). Polls without blocking: wgpu's `Maintain::Wait` gives up after 5 s and treats the
/// submission as done, so a dispatch still running would be read as finished without a hit.
fn wait_mapped(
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

async fn run(
    ctx: &super::Context,
    hop: u32,
    reqs: &[GpuReq],
    cands: &[u64],
    range: Range<u32>,
    shared: &Shared,
) -> Result<Option<u32>, ()> {
    let device = &ctx.device;
    let queue = &ctx.queue;
    let poly = (0xCE00_44C1_01CDu64 >> 1) | (1 << 47);

    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("hitag2-hell"),
        source: wgpu::ShaderSource::Wgsl(include_str!("hitag2.wgsl").into()),
    });
    let reqs_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("reqs"),
        contents: bytemuck::cast_slice(reqs),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let cands_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("cands"),
        size: (MAX_CHUNK as u64) * 8,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let out_size = (1 + CAP as u64) * 4;
    let out = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("out"),
        size: out_size,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let staging = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("staging"),
        size: out_size,
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let params_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("params"),
        size: std::mem::size_of::<Params>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: None,
        entries: &[uniform(0), storage(1, true), storage(2, true), storage(3, false)],
    });
    let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: None,
        layout: &bgl,
        entries: &[
            wgpu::BindGroupEntry { binding: 0, resource: params_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: cands_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 2, resource: reqs_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 3, resource: out.as_entire_binding() },
        ],
    });
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: None,
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    // The backend compiles the kernel here (SPIR-V for the Vulkan driver; HLSL for DX12's FXC,
    // which can take very long on it): the watcher gives up on a compile that does not return.
    let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("hitag2-hell"),
        layout: Some(&layout),
        module: &shader,
        entry_point: "main",
        compilation_options: Default::default(),
    });
    if ctx.has_failed() {
        return Err(());
    }

    let mut cbuf: Vec<u32> = Vec::with_capacity(MAX_CHUNK as usize * 2);
    let end = range.end.min(cands.len() as u32);
    let mut base = range.start;
    let mut chunk = FIRST_CHUNK;
    while base < end {
        if shared.stop.load(Ordering::Relaxed) {
            return Ok(None);
        }
        if ctx.has_failed() {
            return Err(());
        }
        let n = chunk.min(end - base);
        // this chunk's candidates as (lo, hi) pairs
        cbuf.clear();
        for &c in &cands[base as usize..(base + n) as usize] {
            cbuf.push(c as u32);
            cbuf.push((c >> 32) as u32);
        }
        // Queued writes run at the start of the next submission, before its dispatch.
        queue.write_buffer(&cands_buf, 0, bytemuck::cast_slice(&cbuf));
        let params = Params { n_cands: n, hop, poly_lo: poly as u32, poly_hi: (poly >> 32) as u32, n_reqs: reqs.len() as u32, base_idx: base, _p0: 0, _p1: 0 };
        queue.write_buffer(&params_buf, 0, bytemuck::bytes_of(&params));
        queue.write_buffer(&out, 0, &[0u8; 4]); // reset count

        let started = Instant::now();
        let threads = n * 1024;
        let wg = threads.div_ceil(64);
        let mut enc = device.create_command_encoder(&Default::default());
        {
            let mut pass = enc.begin_compute_pass(&Default::default());
            pass.set_pipeline(&pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups(wg, 1, 1);
        }
        enc.copy_buffer_to_buffer(&out, 0, &staging, 0, out_size);
        queue.submit(Some(enc.finish()));

        let slice = staging.slice(..);
        let (tx, rx) = mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        if !wait_mapped(ctx, &rx, &shared.stop)? {
            return Ok(None);
        }
        let data = slice.get_mapped_range();
        let words: &[u32] = bytemuck::cast_slice(&data);
        let parsed = parse_survivors(words);
        drop(data);
        staging.unmap();
        let lowest = parsed?;

        shared.scanned.fetch_add(n, Ordering::Relaxed);
        if let Some(idx) = lowest {
            return Ok(Some(idx));
        }
        if n == chunk {
            chunk = next_chunk(chunk, started.elapsed());
        }
        base += n;
    }
    // "No hit" over the whole range only counts with the GPU still there. A reset during the last
    // dispatch (Windows' watchdog) lets DX12 report the work done and its read may be stale; the
    // next submission shows the lost device (a panic, or the failed flag), as the next chunk's
    // would have, and the search goes to the CPU.
    queue.submit(Some(device.create_command_encoder(&Default::default()).finish()));
    device.poll(wgpu::Maintain::Poll);
    if ctx.has_failed() {
        return Err(());
    }
    Ok(None)
}

fn uniform(binding: u32) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
        count: None,
    }
}
fn storage(binding: u32, read_only: bool) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only }, has_dynamic_offset: false, min_binding_size: None },
        count: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_survivors_picks_lowest_and_rejects_overflow() {
        assert_eq!(parse_survivors(&[]), Err(()));
        assert_eq!(parse_survivors(&[0]), Ok(None));
        assert_eq!(parse_survivors(&[3, 42, 7, 19]), Ok(Some(7)));
        assert_eq!(parse_survivors(&[2, 5]), Err(()), "truncated payload must fail");
        let mut exact = vec![0u32; 1 + CAP as usize];
        exact[0] = CAP;
        exact[1..].fill(99);
        exact[CAP as usize] = 3;
        assert_eq!(parse_survivors(&exact), Ok(Some(3)));
        // Overflow: GPU threads write out of order, so clamping could miss the true lowest hit.
        exact[0] = CAP + 1;
        assert_eq!(parse_survivors(&exact), Err(()));
    }

    /// The dispatches a GPU taking `per_candidate` per candidate gets, starting from
    /// [`FIRST_CHUNK`]: the duration of each of the first `count`.
    fn dispatches(per_candidate: Duration, count: usize) -> Vec<(u32, Duration)> {
        let mut n = FIRST_CHUNK;
        (0..count)
            .map(|_| {
                let took = per_candidate * n;
                let this = (n, took);
                n = next_chunk(n, took);
                this
            })
            .collect()
    }

    /// The chunk follows the GPU: a fast one grows to fill [`TARGET_DISPATCH`] (or [`MAX_CHUNK`]),
    /// a slow one shrinks, never below one candidate; no dispatch of a GPU up to fifty times slower
    /// than the measured Intel UHD 630 (about 7.5 ms per candidate) comes near Windows' 2 s TDR.
    #[test]
    fn dispatches_follow_the_gpu() {
        assert_eq!(next_chunk(8, Duration::from_millis(10)), 16);
        assert_eq!(next_chunk(MAX_CHUNK, Duration::from_millis(1)), MAX_CHUNK);
        assert_eq!(next_chunk(8, Duration::from_millis(150)), 8);
        assert_eq!(next_chunk(8, Duration::from_millis(400)), 4);
        assert_eq!(next_chunk(1, Duration::from_secs(5)), 1);
        // Navi 14 (≈ 0.65 ms per candidate), UHD 630 (≈ 7.5 ms), a GPU fifty times slower than it.
        for per_candidate_us in [650u64, 7_500, 375_000] {
            let per_candidate = Duration::from_micros(per_candidate_us);
            let runs = dispatches(per_candidate, 40);
            for &(n, took) in &runs {
                assert!(took < Duration::from_secs(2), "{per_candidate:?}: {n} candidates take {took:?}");
            }
            // Settled: within a factor of two of the target, or at a bound.
            let (n, took) = runs[runs.len() - 1];
            let settled = (TARGET_DISPATCH / 2..=TARGET_DISPATCH * 2).contains(&took) || n == MAX_CHUNK || n == 1;
            assert!(settled, "{per_candidate:?}: settles at {n} candidates, {took:?}");
        }
    }

    /// Short limits for the watcher tests.
    const TEST_LIMITS: Limits =
        Limits { startup: Duration::from_millis(300), stall: Duration::from_millis(200), cancel_grace: Duration::from_millis(200) };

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

    /// A worker that answers: its progress is mirrored on top of what `progress` held, `running`
    /// is told once, on its own named thread.
    #[test]
    fn watch_returns_the_answer_with_its_progress() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU32::new(1000));
        let runs = AtomicU32::new(0);
        let watched = watch(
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
            &progress,
            &|| {
                runs.fetch_add(1, Ordering::Relaxed);
            },
            TEST_LIMITS,
        );
        assert_eq!(watched, Watched::Done(Ok(Some(42))));
        assert_eq!(progress.load(Ordering::Relaxed), 1300);
        assert_eq!(runs.load(Ordering::Relaxed), 1);
        let none = watch(|_: &Shared| Err(()), &cancel, &progress, &|| {}, TEST_LIMITS);
        assert_eq!(none, Watched::Done(Err(())), "no usable GPU");
    }

    /// A GPU that never finishes its first dispatch (the reported hang: 0 %, nothing left to wake
    /// the search) is given up after the startup limit, and its thread is told to stop.
    #[test]
    fn watch_gives_up_on_a_gpu_that_never_starts() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU32::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let t = Instant::now();
        let stuck = move |shared: &Shared| {
            hang(shared, &flag);
            Ok(None)
        };
        let watched = watch(stuck, &cancel, &progress, &|| {}, TEST_LIMITS);
        assert!(matches!(watched, Watched::Stalled(ref why) if why.starts_with("did not start")), "{watched:?}");
        assert!(t.elapsed() >= TEST_LIMITS.startup && t.elapsed() < Duration::from_secs(3), "{:?}", t.elapsed());
        std::thread::sleep(Duration::from_millis(100));
        assert!(exited.load(Ordering::Relaxed), "the GPU thread is told to stop");
        assert_eq!(progress.load(Ordering::Relaxed), 0);
    }

    /// A GPU that stops after some dispatches is given up after the stall limit, keeping the
    /// progress it made (the caller resets it for the CPU search).
    #[test]
    fn watch_gives_up_on_a_gpu_that_stops() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU32::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let watched = watch(
            move |shared: &Shared| {
                shared.scanned.fetch_add(4, Ordering::Relaxed);
                hang(shared, &flag);
                Ok(None)
            },
            &cancel,
            &progress,
            &|| {},
            TEST_LIMITS,
        );
        assert!(matches!(watched, Watched::Stalled(ref why) if why.starts_with("stopped answering")), "{watched:?}");
        assert_eq!(progress.load(Ordering::Relaxed), 4);
    }

    /// A panic on the GPU thread (wgpu's answer to a lost device) ends the watch at once.
    #[test]
    fn watch_survives_a_panicking_gpu_thread() {
        let (cancel, progress) = (AtomicBool::new(false), AtomicU32::new(0));
        let t = Instant::now();
        let watched = watch(|_: &Shared| panic!("Error in Device::poll: device lost (test)"), &cancel, &progress, &|| {}, TEST_LIMITS);
        assert!(matches!(watched, Watched::Stalled(_)), "{watched:?}");
        assert!(t.elapsed() < TEST_LIMITS.startup, "{:?}", t.elapsed());
    }

    /// Cancel works while the GPU is stuck (before, it was read only between dispatches).
    #[test]
    fn watch_cancels_a_stuck_gpu() {
        let (cancel, progress) = (Arc::new(AtomicBool::new(false)), AtomicU32::new(0));
        let exited = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&exited);
        let canceller = Arc::clone(&cancel);
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(60));
            canceller.store(true, Ordering::Relaxed);
        });
        let long = Limits { startup: Duration::from_secs(30), stall: Duration::from_secs(30), cancel_grace: Duration::from_secs(1) };
        let t = Instant::now();
        let stuck = move |shared: &Shared| {
            hang(shared, &flag);
            Ok(None)
        };
        let watched = watch(stuck, &cancel, &progress, &|| {}, long);
        assert_eq!(watched, Watched::Cancelled, "it stopped when told: the GPU is kept");
        assert!(t.elapsed() < Duration::from_secs(2), "{:?}", t.elapsed());
        assert!(exited.load(Ordering::Relaxed), "the GPU thread is told to stop");
        assert!(!super::super::on_gpu_thread(), "only the GPU thread is marked");
    }

    /// A GPU thread that does not stop when the search is cancelled (inside a driver call that has
    /// not returned) is given up: the next search would wait on that call too.
    #[test]
    fn a_cancel_the_gpu_does_not_answer_gives_it_up() {
        let (cancel, progress) = (AtomicBool::new(true), AtomicU32::new(0));
        let t = Instant::now();
        let deaf = |_: &Shared| {
            std::thread::sleep(Duration::from_millis(800));
            Ok(None)
        };
        let watched = watch(deaf, &cancel, &progress, &|| {}, TEST_LIMITS);
        assert!(matches!(watched, Watched::CancelledStuck(_)), "{watched:?}");
        assert!(t.elapsed() < Duration::from_millis(700), "{:?}", t.elapsed());
    }
}
