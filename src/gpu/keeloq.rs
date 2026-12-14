//! GPU filter for the KeeLoq magic-serial search (cargo feature `gpu`).
//!
//! [`filter`] runs the bitsliced `keeloq.wgsl` kernel over a candidate range and returns the
//! manufacturer keys that pass every frame's button/discriminator check — a superset of what the
//! CPU search accepts. [`crate::protocols::keeloq_bf::search_range`] then runs the authoritative
//! `verify` on the survivors, so the final candidates and their order are identical to the CPU-only
//! search. It declines (the CPU searches the range) when no GPU is present or the range is too
//! small to be worth it.
//!
//! The GPU work runs on a watched thread of its own and sweeps the range in dispatches of about
//! 150 ms, reading the survivors back after each one ([`super::watch`]). A GPU that fails partway
//! (a device error, a survivor buffer that overflows) or stops answering hands the rest of the
//! range to the CPU, with the survivors of the part it got through.

use std::ops::Range;
use std::sync::atomic::Ordering;
use std::sync::mpsc;

use wgpu::util::DeviceExt;

use super::watch::{self, Chunks, Shared, Sweep, Watched, Watchdog};
use crate::protocols::keeloq_bf::{device_key, layout, Control, Frame, GpuFilter};
use crate::protocols::key_search::{ENGINE_CPU_GPU_FAILED, ENGINE_CPU_GPU_STALLED, ENGINE_GPU, ENGINE_GPU_STARTING};

/// Below this many candidates the CPU is used (setup cost, and it keeps the unit tests GPU-free).
const MIN_RANGE: u64 = 1 << 24;
/// Survivor slots in the output buffer; must match `CAP` in `keeloq.wgsl`.
const CAP: u32 = 4096;
/// Most workgroups in one dispatch (×64 threads ×32 lanes ≈ 2^27 candidates): the 65535 per
/// dimension that Vulkan, and wgpu's default limits, guarantee.
const MAX_WORKGROUPS: u64 = 65535;
/// Dispatch sizes in candidates ([`watch::next_chunk`]): 2^19 in the first, before the GPU is
/// measured (0.2 ms on a Radeon RX 5500, so even a GPU 500 times slower stays far below Windows'
/// 2 s watchdog), up to [`MAX_WORKGROUPS`] (60 ms on it: each dispatch is read back, so fewer and
/// longer ones keep the card busier); whole threads of 32 lanes.
const CHUNKS: Chunks = Chunks { first: 1 << 19, max: MAX_WORKGROUPS * 64 * 32, quantum: 32 };

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    shift: u32,
    width: u32,
    n_frames: u32,
    base_lo: u32,
    base_hi: u32,
    threads: u32,
    _pad0: u32,
    _pad1: u32,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FrameGpu {
    fix: u32,
    hop: u32,
    known_lo: u32,
    known_hi: u32,
}

/// The candidate manufacturer keys (`man`, i.e. candidate `<< shift`) the GPU keeps for `range`
/// and how far it got, or [`GpuFilter::Declined`] for the CPU. `ctl.cancel` stops it; `ctl.tested`
/// tracks progress and `ctl.engine` says what runs.
pub fn filter(frames: &[Frame], learning: u32, range: Range<u64>, ctl: &Control) -> GpuFilter {
    let (shift, width) = layout(learning);
    let end = range.end.min(1 << width);
    // Set aside by an earlier search (or type): no thread, and the progress line keeps its note.
    if range.start >= end || end - range.start < MIN_RANGE || super::given_up() {
        return GpuFilter::Declined;
    }
    let gpu_frames: Vec<FrameGpu> = frames
        .iter()
        .map(|f| {
            let known = device_key(learning, f.fix, 0);
            FrameGpu { fix: f.fix, hop: f.hop, known_lo: known as u32, known_hi: (known >> 32) as u32 }
        })
        .collect();
    let swept = range.start..end;
    // The context comes up on the GPU thread too: opening the adapter is a driver call as well.
    let work = move |shared: &Shared| {
        super::using(super::InUse::Wgpu);
        shared.doing("opening the GPU");
        match super::context() {
            Some(ctx) => pollster::block_on(run(ctx, &gpu_frames, shift, width, swept, shared)),
            None => Err(()),
        }
    };
    filter_with(work, learning, range.start..end, ctl, watch::WATCHDOG)
}

/// [`filter`] with the GPU's `work` (a fake GPU in the tests) over `range`, within the learning
/// type's space: `work` sweeps it and answers whether it got to the end (`false`: told to stop),
/// leaving its survivors (candidates) in what it trusted.
pub(crate) fn filter_with(
    work: impl FnOnce(&Shared) -> Result<bool, ()> + Send + 'static,
    learning: u32,
    range: Range<u64>,
    ctl: &Control,
    watchdog: Watchdog,
) -> GpuFilter {
    let (shift, _) = layout(learning);
    let before = ctl.tested.load(Ordering::Relaxed);
    // A later type of the same search stays "(GPU)" while its kernel compiles.
    if ctl.engine.load(Ordering::Relaxed) != ENGINE_GPU {
        ctl.engine.store(ENGINE_GPU_STARTING, Ordering::Relaxed);
    }
    let running = || ctl.engine.store(ENGINE_GPU, Ordering::Relaxed);
    let progress = |scanned: u64| ctl.tested.store(before + scanned, Ordering::Relaxed);
    let ended = watch::watch(work, &ctl.cancel, &progress, &running, watchdog);
    let upto = range.start.saturating_add(ended.trusted.done).min(range.end);
    let mans: Vec<u64> = ended.trusted.found.iter().filter(|c| range.contains(c)).map(|&c| c << shift).collect();
    let kept = |upto: u64, handover: Option<u8>| GpuFilter::Kept { mans, upto, handover };
    match ended.how {
        Watched::Done(Ok(true)) => kept(range.end, None),
        // Cancelled: what the GPU got through is kept, as the CPU search keeps its keys.
        Watched::Done(Ok(false)) | Watched::Cancelled | Watched::CancelledStuck(_) => kept(upto, None),
        // Nothing read: no usable GPU, or one that failed on its first dispatch.
        Watched::Done(Err(())) if ended.scanned == 0 => GpuFilter::Declined,
        Watched::Done(Err(())) => kept(upto, Some(ENGINE_CPU_GPU_FAILED)),
        Watched::Stalled(_) => kept(upto, Some(ENGINE_CPU_GPU_STALLED)),
    }
}

/// Sweep `range` on the GPU; true once all of it is read and trusted, false when told to stop.
async fn run(
    ctx: &super::Context,
    frames: &[FrameGpu],
    shift: u32,
    width: u32,
    range: Range<u64>,
    shared: &Shared,
) -> Result<bool, ()> {
    let device = &ctx.device;
    let queue = &ctx.queue;

    shared.doing("compiling the kernel");
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("keeloq-bf"),
        source: wgpu::ShaderSource::Wgsl(include_str!("keeloq.wgsl").into()),
    });

    let frames_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("frames"),
        contents: bytemuck::cast_slice(frames),
        usage: wgpu::BufferUsages::STORAGE,
    });
    let out_len_u32 = 1 + (CAP as u64) * 2;
    let out_size = out_len_u32 * 4;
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
        entries: &[uniform_entry(0), storage_entry(1, true), storage_entry(2, false)],
    });
    let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: None,
        layout: &bgl,
        entries: &[
            wgpu::BindGroupEntry { binding: 0, resource: params_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: frames_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 2, resource: out.as_entire_binding() },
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
        label: Some("keeloq-bf"),
        layout: Some(&layout),
        module: &shader,
        entry_point: "main",
        compilation_options: Default::default(),
    });
    if ctx.has_failed() {
        return Err(());
    }

    // One dispatch: candidates `from..from + n` (whole threads of 32 lanes; the kernel iterates
    // gt = candidate >> 5) and their survivors, read back at once. The host drops survivors outside
    // the range ([`filter_with`]).
    let dispatch = |from: u64, n: u64| -> Result<Option<Vec<u64>>, ()> {
        if ctx.has_failed() {
            return Err(());
        }
        let (base, threads) = (from >> 5, n >> 5);
        let params = Params {
            shift,
            width,
            n_frames: frames.len() as u32,
            base_lo: base as u32,
            base_hi: (base >> 32) as u32,
            threads: threads as u32,
            _pad0: 0,
            _pad1: 0,
        };
        // Queued writes run at the start of the next submission, before its dispatch.
        queue.write_buffer(&params_buf, 0, bytemuck::bytes_of(&params));
        queue.write_buffer(&out, 0, &[0u8; 4]); // reset the survivor count
        let mut enc = device.create_command_encoder(&Default::default());
        {
            let mut pass = enc.begin_compute_pass(&Default::default());
            pass.set_pipeline(&pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups(threads.div_ceil(64) as u32, 1, 1);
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
        let survivors = parse_survivors(bytemuck::cast_slice(&data));
        drop(data);
        staging.unmap();
        survivors.map(Some)
    };
    match watch::sweep(range, CHUNKS, shared, false, dispatch, || watch::still_there(ctx))? {
        Sweep::Done => Ok(true),
        Sweep::Stopped | Sweep::Found(_) => Ok(false),
    }
}

/// Decode a dispatch's survivor buffer (`[count, lo_0, hi_0, lo_1, hi_1, …]`) into candidates;
/// `Err(())` when more survived than the buffer holds (the CPU takes the range from there) or the
/// read is short.
fn parse_survivors(words: &[u32]) -> Result<Vec<u64>, ()> {
    let &count = words.first().ok_or(())?;
    if count > CAP {
        return Err(());
    }
    let pairs = words.get(1..1 + 2 * count as usize).ok_or(())?;
    Ok(pairs.chunks_exact(2).map(|p| (u64::from(p[1]) << 32) | u64::from(p[0])).collect())
}

fn uniform_entry(binding: u32) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Uniform,
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    }
}

fn storage_entry(binding: u32, read_only: bool) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Storage { read_only },
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn parse_survivors_reads_pairs_and_rejects_overflow() {
        assert_eq!(parse_survivors(&[]), Err(()));
        assert_eq!(parse_survivors(&[0]), Ok(Vec::new()));
        assert_eq!(parse_survivors(&[2, 5, 0, 7, 1]), Ok(vec![5, (1 << 32) | 7]));
        assert_eq!(parse_survivors(&[2, 5, 0]), Err(()), "truncated payload must fail");
        let mut full = vec![0u32; 1 + 2 * CAP as usize];
        full[0] = CAP;
        assert_eq!(parse_survivors(&full).map(|s| s.len()), Ok(CAP as usize));
        full[0] = CAP + 1;
        assert_eq!(parse_survivors(&full), Err(()));
    }

    /// The dispatches a GPU taking `per_candidate` gets, starting from [`CHUNKS`]`.first`: the
    /// duration of each of the first `count`.
    fn dispatches(per_candidate: Duration, count: usize) -> Vec<(u64, Duration)> {
        let mut n = CHUNKS.first;
        (0..count)
            .map(|_| {
                let took = per_candidate.mul_f64(n as f64);
                let this = (n, took);
                n = watch::next_chunk(n, took, CHUNKS.max, CHUNKS.quantum);
                this
            })
            .collect()
    }

    /// The dispatches follow the GPU: no dispatch of a GPU up to fifty times slower than an Intel
    /// UHD 630 comes near Windows' 2 s TDR; a fast one grows to [`CHUNKS`]`.max`. Rates: a Radeon RX
    /// 5500 (Navi 14) at about 2.2 G candidates/s, measured with `gpu_type8_throughput`; the UHD 630
    /// taken as eleven times slower, its ratio for the HiTag2 kernel.
    #[test]
    fn dispatches_stay_short() {
        for per_second in [2.2e9f64, 2.2e9 / 11.0, 2.2e9 / 11.0 / 50.0] {
            let per_candidate = Duration::from_secs_f64(1.0 / per_second);
            let runs = dispatches(per_candidate, 40);
            for &(n, took) in &runs {
                assert!(took < Duration::from_secs(2), "{per_second}/s: {n} candidates take {took:?}");
                assert_eq!(n % CHUNKS.quantum, 0);
            }
            let (n, took) = runs[runs.len() - 1];
            let settled = (watch::TARGET_DISPATCH / 2..=watch::TARGET_DISPATCH * 2).contains(&took) || n == CHUNKS.max;
            assert!(settled, "{per_second}/s: settles at {n} candidates, {took:?}");
        }
    }
}
