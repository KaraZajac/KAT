//! GPU driver for the HiTag2 Hell search (cargo feature `gpu`).
//!
//! [`lowest_hit`] runs `hitag2.wgsl` over the layer-0 candidates in increasing order and returns the
//! lowest candidate index that yields a state verifying any request.
//! [`super::super::protocols::hitag2_hell`] then finalises that one candidate on the CPU (its exact
//! `states` + `verify_state`), so the recovered key equals the CPU-only search. Honours `cancel` and
//! advances `progress` like the CPU path.
//!
//! The GPU work runs on a watched thread of its own and sweeps the range in dispatches of about
//! 150 ms ([`super::watch`]). A GPU that fails partway or stops answering hands the rest of the
//! range to the CPU, from where its trusted reads got to ([`GpuSearch::Failed`],
//! [`GpuSearch::Stalled`]).

use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{mpsc, Arc};

use wgpu::util::DeviceExt;

use super::watch::{self, Chunks, Shared, Sweep, Watched, Watchdog};
use crate::protocols::hitag2_hell::GpuSearch;

/// Most candidates in one dispatch (the candidate buffer's size): 512 × 1024 threads / 64 = 8192
/// workgroups.
const MAX_CHUNK: u32 = 512;
/// Candidates in the first dispatch, before [`watch::next_chunk`] has measured the GPU: about 30 ms
/// on an Intel UHD 630, so even a GPU fifty times slower stays below Windows' 2 s watchdog.
const FIRST_CHUNK: u32 = 4;
/// Dispatch sizes ([`watch::next_chunk`]). Measured for 128 candidates: 0.07–0.11 s on a Radeon RX
/// 5500 (Navi 14), 0.73–1.2 s on an Intel UHD 630 (Mesa).
const CHUNKS: Chunks = Chunks { first: FIRST_CHUNK as u64, max: MAX_CHUNK as u64, quantum: 1 };
/// Survivor slots; a verified candidate is rare (false rate ≈ 2^-15 per extra frame), so this is
/// ample. On overflow (`count > CAP`), GPU threads write out of order so the true lowest candidate
/// could be dropped; `parse_survivors` therefore returns `Err(())` to fall back to the CPU.
const CAP: u32 = 4096;

/// The LFSR's feedback taps for `lfsr_inv` (the kernels' `poly_lo`/`poly_hi`).
const POLY: u64 = (0xCE00_44C1_01CDu64 >> 1) | (1 << 47);

/// One request for the kernel (matches `Req` in hitag2.wgsl and hitag2.cl).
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
    let range = range.start..range.end.min(cands.len() as u32);
    if reqs.is_empty() || range.is_empty() {
        return GpuSearch::NoHit;
    }
    if !super::hitag2_gpu_left() {
        return GpuSearch::Unavailable;
    }
    let swept = range.clone();
    // The backends come up on the GPU thread too: opening one is a driver call as well.
    let work = move |shared: &Shared| {
        #[cfg(feature = "opencl")]
        if let Some(result) = try_opencl(hop, &reqs, &cands, swept.clone(), shared) {
            return result;
        }
        super::using(super::InUse::Wgpu);
        shared.doing("opening the GPU");
        match super::context() {
            Some(ctx) => pollster::block_on(run(ctx, hop, &reqs, &cands, swept, shared)),
            None => Err(()),
        }
    };
    lowest_hit_with(work, range, cancel, progress, running, watch::WATCHDOG)
}

/// [`lowest_hit`] with the GPU's `work` (a fake GPU in the tests), which sweeps `range` and answers
/// with its lowest hit: what it found, or where the CPU goes on from.
pub(crate) fn lowest_hit_with(
    work: impl FnOnce(&Shared) -> Result<Option<u32>, ()> + Send + 'static,
    range: Range<u32>,
    cancel: &AtomicBool,
    progress: &AtomicU32,
    running: &dyn Fn(),
    watchdog: Watchdog,
) -> GpuSearch {
    let before = progress.load(Ordering::Relaxed);
    let scanned = |scanned: u64| progress.store(before.saturating_add(scanned as u32), Ordering::Relaxed);
    let ended = watch::watch(work, cancel, &scanned, running, watchdog);
    let upto = range.start.saturating_add(ended.trusted.done as u32).min(range.end);
    match ended.how {
        Watched::Done(Ok(Some(idx))) => GpuSearch::Hit(idx),
        Watched::Done(Ok(None)) if cancel.load(Ordering::Relaxed) => GpuSearch::Cancelled,
        Watched::Done(Ok(None)) => GpuSearch::NoHit,
        // Nothing read: no usable GPU, or one that failed on its first dispatch.
        Watched::Done(Err(())) if ended.scanned == 0 => GpuSearch::Unavailable,
        Watched::Done(Err(())) => GpuSearch::Failed { upto },
        Watched::Cancelled | Watched::CancelledStuck(_) => GpuSearch::Cancelled,
        Watched::Stalled(_) => GpuSearch::Stalled { upto },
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
    let poly = POLY;

    shared.doing("compiling the kernel");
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

    // One dispatch: candidates `base..base + n`, and their lowest hit, read back at once.
    let mut cbuf: Vec<u32> = Vec::with_capacity(MAX_CHUNK as usize * 2);
    let dispatch = |base: u64, n: u64| -> Result<Option<Vec<u64>>, ()> {
        if ctx.has_failed() {
            return Err(());
        }
        let (base, n) = (base as u32, n as u32);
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
        if !watch::wait_mapped(ctx, &rx, &shared.stop)? {
            return Ok(None);
        }
        let data = slice.get_mapped_range();
        let parsed = parse_survivors(bytemuck::cast_slice(&data));
        drop(data);
        staging.unmap();
        Ok(Some(parsed?.map(u64::from).into_iter().collect()))
    };
    // "No hit" over the whole range only counts with the GPU still there after the last dispatch
    // ([`watch::still_there`]); a hit is checked on the CPU.
    let swept = u64::from(range.start)..u64::from(range.end);
    match watch::sweep(swept, CHUNKS, shared, true, dispatch, || watch::still_there(ctx))? {
        Sweep::Found(hits) => Ok(hits.first().map(|&idx| idx as u32)),
        Sweep::Done | Sweep::Stopped => Ok(None),
    }
}

/// The search on OpenCL, when this one should try it: `None` to go on to wgpu. With
/// [`super::Backend::OpenCl`] it is OpenCL or nothing (a GPU that cannot do it is recorded,
/// [`super::last_problem`], and the search goes to the CPU); with `Auto` on Android, an Adreno's
/// OpenCL is tried first and anything else goes to Vulkan as before (KAT-Mobile #15).
#[cfg(feature = "opencl")]
fn try_opencl(
    hop: u32,
    reqs: &[GpuReq],
    cands: &[u64],
    range: Range<u32>,
    shared: &Shared,
) -> Option<Result<Option<u32>, ()>> {
    let strict = match super::backend() {
        super::Backend::OpenCl => true,
        super::Backend::Auto if cfg!(target_os = "android") => false,
        _ => return None,
    };
    if super::opencl_given_up() {
        return strict.then_some(Err(()));
    }
    super::using(super::InUse::OpenCl);
    shared.doing("opening OpenCL");
    let device = match super::opencl::device() {
        Ok(device) if strict || device.is_adreno() => device,
        Ok(_) => return None,
        Err(why) if strict => {
            super::note_problem(format!("OpenCL unavailable: {why}"));
            return Some(Err(()));
        }
        Err(_) => return None,
    };
    shared.doing("building the OpenCL kernel");
    match OpenClSearch::new(device, hop, reqs) {
        Ok(search) => Some(search.run(cands, range, shared)),
        // A kernel this OpenCL cannot build: with `Auto` the search goes to Vulkan as it would
        // without OpenCL (a phone whose Vulkan works loses nothing), the reason kept.
        Err(why) => {
            super::note_problem(format!("OpenCL ({}; {}): {why}", device.name, device.version));
            if strict {
                Some(Err(()))
            } else {
                None
            }
        }
    }
}

/// [`run`] on OpenCL, built and ready: the kernel (hitag2.cl), its buffers and fixed arguments.
#[cfg(feature = "opencl")]
struct OpenClSearch {
    device: &'static super::opencl::Device,
    kernel: super::opencl::Kernel<'static>,
    cands: super::opencl::Buffer<'static>,
    out: super::opencl::Buffer<'static>,
    _reqs: super::opencl::Buffer<'static>,
}

#[cfg(feature = "opencl")]
impl OpenClSearch {
    /// Build the kernel and set it up for `reqs`; `Err` with why (the compiler's log on a build
    /// that fails).
    fn new(device: &'static super::opencl::Device, hop: u32, reqs: &[GpuReq]) -> Result<OpenClSearch, String> {
        let kernel = device.kernel(include_str!("hitag2.cl"), "hitag2_hell")?;
        let reqs_buf = device.buffer(std::mem::size_of_val(reqs), true)?;
        device.write(&reqs_buf, 0, bytemuck::cast_slice(reqs))?;
        let cands = device.buffer(MAX_CHUNK as usize * 8, true)?;
        let out = device.buffer((1 + CAP as usize) * 4, false)?;
        // n_cands (0) and base_idx (5) change with each dispatch.
        kernel.arg_u32(1, hop)?;
        kernel.arg_u32(2, POLY as u32)?;
        kernel.arg_u32(3, (POLY >> 32) as u32)?;
        kernel.arg_u32(4, reqs.len() as u32)?;
        kernel.arg_buffer(6, &cands)?;
        kernel.arg_buffer(7, &reqs_buf)?;
        kernel.arg_buffer(8, &out)?;
        Ok(OpenClSearch { device, kernel, cands, out, _reqs: reqs_buf })
    }

    /// Sweep `range` of `cands`: the same dispatches over the same watched sweep as [`run`], so
    /// progress, cancelling, the watchdog and the CPU's take-over are as with wgpu.
    fn run(&self, cands: &[u64], range: Range<u32>, shared: &Shared) -> Result<Option<u32>, ()> {
        let device = self.device;
        let fail = |why: String| super::note_problem(format!("OpenCL ({}; {}): {why}", device.name, device.version));
        let mut cbuf: Vec<u32> = Vec::with_capacity(MAX_CHUNK as usize * 2);
        let mut words = vec![0u32; 1 + CAP as usize];
        let dispatch = |base: u64, n: u64| -> Result<Option<Vec<u64>>, ()> {
            let (base, n) = (base as u32, n as u32);
            cbuf.clear();
            for &c in &cands[base as usize..(base + n) as usize] {
                cbuf.push(c as u32);
                cbuf.push((c >> 32) as u32);
            }
            device.write(&self.cands, 0, bytemuck::cast_slice(&cbuf)).map_err(fail)?;
            device.write(&self.out, 0, &[0u8; 4]).map_err(fail)?; // reset count
            self.kernel.arg_u32(0, n).map_err(fail)?;
            self.kernel.arg_u32(5, base).map_err(fail)?;
            let done = device.run(&self.kernel, n as usize * 1024).map_err(fail)?;
            if !super::opencl::wait(&done, &shared.stop).map_err(fail)? {
                return Ok(None);
            }
            // Read the survivor count first; most dispatches have none, so the 16 KiB of slots is
            // not copied back over the bus for them. `need` is clamped to the buffer, so an
            // overflowed count (which `parse_survivors` then rejects) cannot read past the end.
            device.read(&self.out, bytemuck::cast_slice_mut(&mut words[..1])).map_err(fail)?;
            let need = (1 + words[0] as usize).min(words.len());
            if need > 1 {
                device.read(&self.out, bytemuck::cast_slice_mut(&mut words[..need])).map_err(fail)?;
            }
            Ok(Some(parse_survivors(&words[..need])?.map(u64::from).into_iter().collect()))
        };
        let swept = u64::from(range.start)..u64::from(range.end);
        match watch::sweep(swept, CHUNKS, shared, true, dispatch, || device.finish().map_err(fail))? {
            Sweep::Found(hits) => Ok(hits.first().map(|&idx| idx as u32)),
            Sweep::Done | Sweep::Stopped => Ok(None),
        }
    }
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
    use std::time::Duration;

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

    fn next(n: u64, took: Duration) -> u64 {
        watch::next_chunk(n, took, CHUNKS.max, CHUNKS.quantum)
    }

    /// The dispatches a GPU taking `per_candidate` per candidate gets, starting from
    /// [`FIRST_CHUNK`]: the duration of each of the first `count`.
    fn dispatches(per_candidate: Duration, count: usize) -> Vec<(u64, Duration)> {
        let mut n = CHUNKS.first;
        (0..count)
            .map(|_| {
                let took = per_candidate * n as u32;
                let this = (n, took);
                n = next(n, took);
                this
            })
            .collect()
    }

    /// The chunk follows the GPU: a fast one grows to fill the target dispatch time (or
    /// [`MAX_CHUNK`]), a slow one shrinks, never below one candidate; no dispatch of a GPU up to
    /// fifty times slower than the measured Intel UHD 630 (about 7.5 ms per candidate) comes near
    /// Windows' 2 s TDR.
    #[test]
    fn dispatches_follow_the_gpu() {
        assert_eq!(next(8, Duration::from_millis(10)), 16);
        assert_eq!(next(MAX_CHUNK as u64, Duration::from_millis(1)), MAX_CHUNK as u64);
        assert_eq!(next(8, Duration::from_millis(150)), 8);
        assert_eq!(next(8, Duration::from_millis(400)), 4);
        assert_eq!(next(1, Duration::from_secs(5)), 1);
        // Navi 14 (≈ 0.65 ms per candidate), UHD 630 (≈ 7.5 ms), a GPU fifty times slower than it.
        for per_candidate_us in [650u64, 7_500, 375_000] {
            let per_candidate = Duration::from_micros(per_candidate_us);
            let runs = dispatches(per_candidate, 40);
            for &(n, took) in &runs {
                assert!(took < Duration::from_secs(2), "{per_candidate:?}: {n} candidates take {took:?}");
            }
            // Settled: within a factor of two of the target, or at a bound.
            let (n, took) = runs[runs.len() - 1];
            let target = watch::TARGET_DISPATCH;
            let settled = (target / 2..=target * 2).contains(&took) || n == MAX_CHUNK as u64 || n == 1;
            assert!(settled, "{per_candidate:?}: settles at {n} candidates, {took:?}");
        }
    }
}
