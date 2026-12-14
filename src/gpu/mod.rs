//! Optional GPU compute backend for key recovery (cargo feature `gpu`).
//!
//! KAT's key searches ([`crate::protocols::keeloq_bf`], later the HiTag2 Hell attack) are
//! bitsliced boolean kernels over a candidate range — the shape a GPU runs well. This module hosts
//! the device and the WGSL kernels; a search asks [`keeloq::filter`] for the candidates a GPU keeps,
//! then finishes on the CPU exactly as the CPU-only path does, so the result is identical.
//!
//! The backend is [`wgpu`]: one WGSL source runs on Vulkan (Linux/Windows), Metal (macOS) and DX12
//! (Windows), compiled in-process by `naga` with no external shader toolchain. It is optional and
//! off by default; the CPU search is always built and is the oracle the GPU is tested against
//! ([`keeloq`] tests). Without a usable adapter [`context`] is `None` and callers fall back to the
//! CPU.
//!
//! A GPU kernel must bitslice like the CPU (32 candidates per thread, lane = bit): a scalar
//! one-key-per-thread port is slower than KAT's AVX2 search. See `keeloq.wgsl`.
//!
//! Both searches run their GPU work on a watched thread of their own ([`watch`]): a GPU that stops
//! answering is set aside ([`give_up`]) and the CPU goes on from where the GPU got to.

pub mod hitag2;
pub mod keeloq;
#[cfg(feature = "opencl")]
pub mod opencl;
pub mod watch;

use std::sync::{
    atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering},
    Arc, Mutex, OnceLock,
};

/// Which GPU backend the key searches use: KAT Mobile's Settings ([`set_backend`]), or
/// `KAT_GPU_BACKEND` (`auto`, `vulkan`, `opencl`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Backend {
    /// wgpu (Vulkan, Metal, DX12) on the desktop. On Android, a HiTag2 search goes to OpenCL first
    /// when the phone's OpenCL GPU is a Qualcomm Adreno (KAT-Mobile #15), else to Vulkan.
    Auto = 0,
    /// wgpu only.
    Vulkan = 1,
    /// OpenCL only, for the HiTag2 search (KeeLoq's has no OpenCL kernel and keeps wgpu).
    OpenCl = 2,
}

impl Backend {
    /// `auto`, `vulkan` (or `wgpu`), `opencl`.
    pub fn parse(name: &str) -> Option<Backend> {
        match name.trim().to_ascii_lowercase().as_str() {
            "auto" => Some(Backend::Auto),
            "vulkan" | "wgpu" => Some(Backend::Vulkan),
            "opencl" => Some(Backend::OpenCl),
            _ => None,
        }
    }
}

static PREFERRED: AtomicU8 = AtomicU8::new(Backend::Auto as u8);

/// Choose the backend for the searches that follow (KAT Mobile's Settings).
#[allow(dead_code)]
pub fn set_backend(backend: Backend) {
    PREFERRED.store(backend as u8, Ordering::SeqCst);
}

/// The backend the searches use: `KAT_GPU_BACKEND` if it is set, else [`set_backend`]'s.
pub fn backend() -> Backend {
    static FROM_ENV: OnceLock<Option<Backend>> = OnceLock::new();
    let env = *FROM_ENV.get_or_init(|| std::env::var("KAT_GPU_BACKEND").ok().and_then(|v| Backend::parse(&v)));
    env.unwrap_or(match PREFERRED.load(Ordering::SeqCst) {
        1 => Backend::Vulkan,
        2 => Backend::OpenCl,
        _ => Backend::Auto,
    })
}

/// The backend a search is bringing up or running, which [`give_up`] sets aside.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum InUse {
    None = 0,
    Wgpu = 1,
    OpenCl = 2,
}

static IN_USE: AtomicU8 = AtomicU8::new(InUse::None as u8);

/// A search is about to bring up, or run on, `backend`.
pub(crate) fn using(backend: InUse) {
    IN_USE.store(backend as u8, Ordering::SeqCst);
}

fn in_use() -> InUse {
    match IN_USE.load(Ordering::SeqCst) {
        1 => InUse::Wgpu,
        2 => InUse::OpenCl,
        _ => InUse::None,
    }
}

/// Why the GPU last failed or was set aside, for KAT Mobile's recovery view and bug reports (a
/// phone has no log to read): the watcher's reason ([`watch`]) with the phase the GPU was in, or a
/// backend that could not come up. The last few, each with its number ([`PROBLEMS`]), so a search
/// shows every one it ran into (an OpenCL that could not build its kernel, then a Vulkan that
/// stalled), not only the latest.
static PROBLEM_LOG: Mutex<Vec<(u64, String)>> = Mutex::new(Vec::new());

/// How many problems [`PROBLEM_LOG`] keeps.
const PROBLEMS_KEPT: usize = 4;

/// What the driver last reported (an uncaptured wgpu error, a lost device), added to the next
/// reason [`give_up`] records.
static DRIVER_NOTE: Mutex<Option<String>> = Mutex::new(None);

fn problem_log() -> std::sync::MutexGuard<'static, Vec<(u64, String)>> {
    PROBLEM_LOG.lock().unwrap_or_else(|e| e.into_inner())
}

/// Why the GPU last failed or was set aside, if it did.
#[allow(dead_code)]
pub fn last_problem() -> Option<String> {
    problem_log().last().map(|(_, problem)| problem.clone())
}

/// How many problems [`note_problem`] has recorded: a search notes the count when it starts and
/// shows [`problems_since`] it, so only what came up while it ran (not, say, a GPU the user turned
/// off before).
static PROBLEMS: AtomicU64 = AtomicU64::new(0);

/// [`PROBLEMS`].
#[allow(dead_code)]
pub fn problems_noted() -> u64 {
    PROBLEMS.load(Ordering::SeqCst)
}

/// The problems noted after the first `count` (of the last [`PROBLEMS_KEPT`]), oldest first.
#[allow(dead_code)]
pub fn problems_since(count: u64) -> Vec<String> {
    problem_log().iter().filter(|(n, _)| *n > count).map(|(_, problem)| problem.clone()).collect()
}

/// Record `problem` (and log it).
pub(crate) fn note_problem(problem: String) {
    tracing::warn!("GPU: {problem}");
    let mut log = problem_log();
    let n = PROBLEMS.fetch_add(1, Ordering::SeqCst) + 1;
    log.push((n, problem));
    if log.len() > PROBLEMS_KEPT {
        log.remove(0);
    }
}

fn note_driver(note: String) {
    *DRIVER_NOTE.lock().unwrap_or_else(|e| e.into_inner()) = Some(note);
}

/// A ready GPU device and queue, plus the adapter's name for display.
pub struct Context {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub name: String,
    pub backend: wgpu::Backend,
    failed: Arc<AtomicBool>,
}

impl Context {
    /// True once wgpu reports an uncaptured validation/OOM error or device loss.
    pub fn has_failed(&self) -> bool {
        self.failed.load(Ordering::SeqCst)
    }
}

static CONTEXT: OnceLock<Option<Context>> = OnceLock::new();

/// Set once a search gave up on wgpu because it stopped answering (a driver or shader compiler
/// that never returned, a dispatch that never finished, a lost device): searches then leave it alone
/// until KAT exits, without calling the driver again: a call that hung once would hang the next
/// search too, and [CONTEXT] may still be initialising on the abandoned thread.
static GAVE_UP: AtomicBool = AtomicBool::new(false);

/// [GAVE_UP] for OpenCL: a separate driver stack, so a HiTag2 search may still try wgpu.
static GAVE_UP_OPENCL: AtomicBool = AtomicBool::new(false);

/// Name of the thread a GPU search runs on ([`watch::watch`], for `gpu::hitag2` and `gpu::keeloq`):
/// the panic hook leaves the terminal alone for it, since wgpu turns a lost device into a panic
/// there and the search goes on on the CPU.
pub const THREAD_NAME: &str = "kat-gpu";

thread_local! {
    /// Set on a GPU search's own thread ([THREAD_NAME]), for the panic hook ([on_gpu_thread]).
    static ON_GPU_THREAD: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Mark this thread as a GPU search's ([on_gpu_thread]).
pub(crate) fn mark_gpu_thread() {
    let _ = ON_GPU_THREAD.try_with(|on| on.set(true));
}

/// Whether this thread is a GPU search's, for the panic hook. False where the thread's local data
/// is gone (a panic in a thread-local destructor), where `std::thread::current()` would itself
/// panic and abort before the terminal is restored.
pub fn on_gpu_thread() -> bool {
    ON_GPU_THREAD.try_with(|on| on.get()).unwrap_or(false)
}

/// The shared GPU context, initialised once. `None` when no adapter could be opened (no GPU, no
/// driver, a headless CI machine), after a device error or after a search gave up on the GPU
/// ([give_up]): callers then use the CPU path.
pub fn context() -> Option<&'static Context> {
    if GAVE_UP.load(Ordering::SeqCst) {
        return None;
    }
    CONTEXT.get_or_init(|| pollster::block_on(init())).as_ref().filter(|c| !c.has_failed())
}

/// Stop using the backend a search was on for the rest of the session ([GAVE_UP],
/// [GAVE_UP_OPENCL]); outside a search (KAT Mobile keeping off the GPU after a crash), both. `why`,
/// with what the driver last reported, becomes [`last_problem`].
pub fn give_up(why: &str) {
    let note = DRIVER_NOTE.lock().unwrap_or_else(|e| e.into_inner()).take();
    let why = match note {
        Some(note) => format!("{why}; {note}"),
        None => why.to_string(),
    };
    let what = match in_use() {
        InUse::OpenCl => {
            GAVE_UP_OPENCL.store(true, Ordering::SeqCst);
            "OpenCL"
        }
        InUse::Wgpu => {
            GAVE_UP.store(true, Ordering::SeqCst);
            "Vulkan"
        }
        InUse::None => {
            GAVE_UP.store(true, Ordering::SeqCst);
            GAVE_UP_OPENCL.store(true, Ordering::SeqCst);
            "GPU"
        }
    };
    note_problem(format!("{what} {why}; set aside until the app restarts"));
}

/// Whether a search gave up on OpenCL ([GAVE_UP_OPENCL]).
pub fn opencl_given_up() -> bool {
    GAVE_UP_OPENCL.load(Ordering::SeqCst)
}

/// Whether a HiTag2 search has a GPU backend left to try, one not set aside by [`give_up`].
pub(crate) fn hitag2_gpu_left() -> bool {
    let opencl = cfg!(feature = "opencl") && !opencl_given_up();
    match backend() {
        Backend::OpenCl => opencl,
        Backend::Vulkan => !given_up(),
        Backend::Auto => !given_up() || (cfg!(target_os = "android") && opencl),
    }
}

/// Whether a search gave up on the GPU ([give_up]): the searches go straight to the CPU, and a
/// search's progress line keeps saying why.
pub fn given_up() -> bool {
    GAVE_UP.load(Ordering::SeqCst)
}

async fn init() -> Option<Context> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends: wgpu::Backends::PRIMARY, // Vulkan, Metal, DX12 — the platforms KAT ships
        ..Default::default()
    });
    let adapter = instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            ..Default::default()
        })
        .await?;
    let info = adapter.get_info();
    // A software rasteriser (llvmpipe/lavapipe, WARP) is slower than the CPU search and only shows
    // up as a GPU by accident; decline it so the CPU path is used instead.
    if info.device_type == wgpu::DeviceType::Cpu {
        return None;
    }
    let (device, queue) = adapter
        .request_device(
            &wgpu::DeviceDescriptor { label: Some("kat-recovery"), ..Default::default() },
            None,
        )
        .await
        .ok()?;
    let failed = Arc::new(AtomicBool::new(false));
    let err_flag = failed.clone();
    device.on_uncaptured_error(Box::new(move |err| {
        tracing::warn!("GPU error (falling back to CPU): {err}");
        note_driver(format!("the driver reported an error: {err}"));
        err_flag.store(true, Ordering::SeqCst);
    }));
    let lost_flag = failed.clone();
    device.set_device_lost_callback(move |reason, msg| {
        tracing::warn!("GPU device lost ({reason:?}: {msg}); falling back to CPU");
        note_driver(format!("the driver lost the device ({reason:?}: {msg})"));
        lost_flag.store(true, Ordering::SeqCst);
    });
    Some(Context { device, queue, name: info.name, backend: info.backend, failed })
}

/// Whether a usable GPU is present. Used by the GPU equivalence tests and the TUI recovery view.
#[allow(dead_code)]
pub fn available() -> bool {
    context().is_some()
}

/// Whether the GPU is up already, without starting it: for the UI thread, which must not wait
/// for a driver (a search brings the GPU up on its own thread, the first time one runs).
pub fn is_up() -> bool {
    !GAVE_UP.load(Ordering::SeqCst) && CONTEXT.get().is_some_and(|c| c.as_ref().is_some_and(|ctx| !ctx.has_failed()))
}

/// A short description of the GPU KAT would use, e.g. for a startup line or `--help`. Brings the
/// GPU up: not for a thread that must not wait on a driver ([`description_if_up`]).
#[allow(dead_code)]
pub fn description() -> Option<String> {
    context().map(describe)
}

/// [`description`] of the GPU a search is on, if it is up already ([`is_up`]; OpenCL's when the
/// search is on OpenCL), without starting it.
pub fn description_if_up() -> Option<String> {
    #[cfg(feature = "opencl")]
    if in_use() == InUse::OpenCl && !opencl_given_up() {
        if let Some(description) = opencl::description_if_open() {
            return Some(description);
        }
    }
    if !is_up() {
        return None;
    }
    CONTEXT.get()?.as_ref().map(describe)
}

fn describe(c: &Context) -> String {
    format!("{} ({:?})", c.name, c.backend)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A search shows every problem noted since it started, oldest first, and only those; the log
    /// keeps the last few.
    #[test]
    fn a_search_sees_the_problems_since_it_started() {
        let before = problems_noted();
        note_problem("OpenCL (Adreno): clBuildProgram failed".into());
        note_problem("Vulkan stopped answering".into());
        let since = problems_since(before);
        assert_eq!(since, ["OpenCL (Adreno): clBuildProgram failed", "Vulkan stopped answering"]);
        assert_eq!(last_problem().as_deref(), Some("Vulkan stopped answering"));
        assert!(problems_since(problems_noted()).is_empty());
        for n in 0..PROBLEMS_KEPT + 2 {
            note_problem(format!("problem {n}"));
        }
        assert_eq!(problems_since(before).len(), PROBLEMS_KEPT);
    }

    #[test]
    fn backends_parse_from_their_names() {
        assert_eq!(Backend::parse("OpenCL"), Some(Backend::OpenCl));
        assert_eq!(Backend::parse(" vulkan "), Some(Backend::Vulkan));
        assert_eq!(Backend::parse("wgpu"), Some(Backend::Vulkan));
        assert_eq!(Backend::parse("auto"), Some(Backend::Auto));
        assert_eq!(Backend::parse("cuda"), None);
    }
}
