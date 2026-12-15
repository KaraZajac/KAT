//! OpenCL compute backend for the HiTag2 Hell search (cargo feature `opencl`).
//!
//! The library is loaded at run time (`libOpenCL.so`, `OpenCL.dll`, the macOS framework), so KAT
//! runs where there is none: [`device`] is then `Err` with why, and a search uses Vulkan or the
//! CPU. On Android it is the GPU vendor's own library — Qualcomm's on Snapdragon phones — which an
//! app may load only if its manifest names it (`<uses-native-library android:name="libOpenCL.so">`).
//!
//! Why a second backend: on an Adreno 750 the Vulkan path stopped answering partway through a
//! HiTag2 search (KAT-Mobile #15), while Qualcomm's OpenCL is a separate driver stack and the compute
//! API Qualcomm tunes its GPUs for. [`super::hitag2`] runs the same search through it, over the same
//! watched sweep ([`super::watch`]), so progress, cancelling, the watchdog and the CPU's take-over
//! work as they do with Vulkan.
//!
//! Only what the search needs is wrapped: one device, its context and in-order queue, a program
//! built from source, buffers, kernel arguments, and a dispatch whose completion is polled so a
//! stop is seen within a millisecond (a blocking wait could not be interrupted).

use std::ffi::{c_char, c_void, CString};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::OnceLock;
use std::time::Duration;

type ClInt = i32;
type ClUint = u32;
type ClUlong = u64;
type Handle = *mut c_void;

const CL_SUCCESS: ClInt = 0;
const CL_PLATFORM_VENDOR: ClUint = 0x0903;
const CL_PLATFORM_NAME: ClUint = 0x0902;
const CL_DEVICE_TYPE_CPU: ClUlong = 1 << 1;
const CL_DEVICE_TYPE_GPU: ClUlong = 1 << 2;
const CL_DEVICE_NAME: ClUint = 0x102B;
const CL_DEVICE_VENDOR: ClUint = 0x102C;
const CL_DEVICE_VERSION: ClUint = 0x102F;
const CL_DRIVER_VERSION: ClUint = 0x102D;
const CL_PROGRAM_BUILD_LOG: ClUint = 0x1183;
const CL_MEM_READ_WRITE: ClUlong = 1 << 0;
const CL_MEM_READ_ONLY: ClUlong = 1 << 2;
const CL_TRUE: ClUint = 1;
const CL_EVENT_COMMAND_EXECUTION_STATUS: ClUint = 0x11D3;
const CL_COMPLETE: ClInt = 0;
const CL_KERNEL_WORK_GROUP_SIZE: ClUint = 0x11B0;
/// `cl_qcom_perf_hint`: hold high GPU clocks for a compute context, so the Adreno governor does not
/// downclock in the gaps between dispatches — the main reason the Adreno search ran far below the
/// phone's own CPU (KAT-Mobile #15). Passed as context properties only on an Adreno; a driver
/// without the extension rejects them and the context is opened again without them.
const CL_CONTEXT_PERF_HINT_QCOM: isize = 0x40C2;
const CL_PERF_HINT_HIGH_QCOM: isize = 0x40C3;

/// How often a dispatch's completion is polled ([`wait`]), as [`super::watch`]'s wgpu wait does.
const POLL_PAUSE: Duration = Duration::from_millis(1);

type GetPlatformIds = unsafe extern "system" fn(ClUint, *mut Handle, *mut ClUint) -> ClInt;
type GetPlatformInfo = unsafe extern "system" fn(Handle, ClUint, usize, *mut c_void, *mut usize) -> ClInt;
type GetDeviceIds = unsafe extern "system" fn(Handle, ClUlong, ClUint, *mut Handle, *mut ClUint) -> ClInt;
type GetDeviceInfo = unsafe extern "system" fn(Handle, ClUint, usize, *mut c_void, *mut usize) -> ClInt;
type CreateContext =
    unsafe extern "system" fn(*const isize, ClUint, *const Handle, *const c_void, *mut c_void, *mut ClInt) -> Handle;
type CreateCommandQueue = unsafe extern "system" fn(Handle, Handle, ClUlong, *mut ClInt) -> Handle;
type CreateProgramWithSource =
    unsafe extern "system" fn(Handle, ClUint, *const *const c_char, *const usize, *mut ClInt) -> Handle;
type BuildProgram =
    unsafe extern "system" fn(Handle, ClUint, *const Handle, *const c_char, *const c_void, *mut c_void) -> ClInt;
type GetProgramBuildInfo = unsafe extern "system" fn(Handle, Handle, ClUint, usize, *mut c_void, *mut usize) -> ClInt;
type CreateKernel = unsafe extern "system" fn(Handle, *const c_char, *mut ClInt) -> Handle;
type GetKernelWorkGroupInfo =
    unsafe extern "system" fn(Handle, Handle, ClUint, usize, *mut c_void, *mut usize) -> ClInt;
type CreateBuffer = unsafe extern "system" fn(Handle, ClUlong, usize, *mut c_void, *mut ClInt) -> Handle;
type SetKernelArg = unsafe extern "system" fn(Handle, ClUint, usize, *const c_void) -> ClInt;
type EnqueueWriteBuffer = unsafe extern "system" fn(
    Handle,
    Handle,
    ClUint,
    usize,
    usize,
    *const c_void,
    ClUint,
    *const Handle,
    *mut Handle,
) -> ClInt;
type EnqueueReadBuffer =
    unsafe extern "system" fn(Handle, Handle, ClUint, usize, usize, *mut c_void, ClUint, *const Handle, *mut Handle) -> ClInt;
type EnqueueNdRangeKernel = unsafe extern "system" fn(
    Handle,
    Handle,
    ClUint,
    *const usize,
    *const usize,
    *const usize,
    ClUint,
    *const Handle,
    *mut Handle,
) -> ClInt;
type GetEventInfo = unsafe extern "system" fn(Handle, ClUint, usize, *mut c_void, *mut usize) -> ClInt;
type QueueCall = unsafe extern "system" fn(Handle) -> ClInt;
type Release = unsafe extern "system" fn(Handle) -> ClInt;

/// The OpenCL entry points the search uses, from the library loaded at run time. The library stays
/// loaded for the life of the process (it is kept in [`DEVICE`]), so the pointers stay valid.
struct Api {
    get_platform_ids: GetPlatformIds,
    get_platform_info: GetPlatformInfo,
    get_device_ids: GetDeviceIds,
    get_device_info: GetDeviceInfo,
    create_context: CreateContext,
    create_command_queue: CreateCommandQueue,
    create_program_with_source: CreateProgramWithSource,
    build_program: BuildProgram,
    get_program_build_info: GetProgramBuildInfo,
    create_kernel: CreateKernel,
    get_kernel_work_group_info: GetKernelWorkGroupInfo,
    create_buffer: CreateBuffer,
    set_kernel_arg: SetKernelArg,
    enqueue_write_buffer: EnqueueWriteBuffer,
    enqueue_read_buffer: EnqueueReadBuffer,
    enqueue_nd_range_kernel: EnqueueNdRangeKernel,
    get_event_info: GetEventInfo,
    flush: QueueCall,
    finish: QueueCall,
    release_event: Release,
    release_mem_object: Release,
    release_kernel: Release,
    release_program: Release,
    release_context: Release,
    _lib: libloading::Library,
}

/// Where the OpenCL library may be: `KAT_OPENCL_LIB` first (a test points it at a loader of its
/// own), then the platform's usual names. On Android the bare name goes through the app's linker
/// namespace, which has the vendor library when the manifest declares it; the paths are fallbacks.
fn library_candidates() -> Vec<String> {
    let mut names = Vec::new();
    if let Some(path) = std::env::var_os("KAT_OPENCL_LIB") {
        names.push(path.to_string_lossy().into_owned());
    }
    let usual: &[&str] = if cfg!(target_os = "android") {
        &["libOpenCL.so", "/vendor/lib64/libOpenCL.so", "/system/vendor/lib64/libOpenCL.so", "/system/lib64/libOpenCL.so"]
    } else if cfg!(target_os = "windows") {
        &["OpenCL.dll"]
    } else if cfg!(target_os = "macos") {
        &["/System/Library/Frameworks/OpenCL.framework/OpenCL"]
    } else {
        &["libOpenCL.so.1", "libOpenCL.so"]
    };
    names.extend(usual.iter().map(|s| s.to_string()));
    names
}

impl Api {
    fn load() -> Result<Api, String> {
        let mut tried = Vec::new();
        for name in library_candidates() {
            // SAFETY: loading a system OpenCL library runs its initialisers, which is what any
            // OpenCL application does; nothing else is called until the symbols are resolved.
            match unsafe { libloading::Library::new(&name) } {
                Ok(lib) => return Api::resolve(lib).map_err(|e| format!("{name}: {e}")),
                Err(e) => tried.push(format!("{name}: {e}")),
            }
        }
        Err(format!("no OpenCL library ({})", tried.join("; ")))
    }

    fn resolve(lib: libloading::Library) -> Result<Api, String> {
        // SAFETY: each symbol is looked up by its OpenCL name and given that function's C
        // signature (OpenCL 1.2, `CL_API_CALL` = "system"); `lib` is kept in the struct, so the
        // pointers outlive their use.
        unsafe {
            macro_rules! sym {
                ($name:literal) => {
                    *lib.get(concat!($name, "\0").as_bytes()).map_err(|e| format!("{}: {e}", $name))?
                };
            }
            Ok(Api {
                get_platform_ids: sym!("clGetPlatformIDs"),
                get_platform_info: sym!("clGetPlatformInfo"),
                get_device_ids: sym!("clGetDeviceIDs"),
                get_device_info: sym!("clGetDeviceInfo"),
                create_context: sym!("clCreateContext"),
                create_command_queue: sym!("clCreateCommandQueue"),
                create_program_with_source: sym!("clCreateProgramWithSource"),
                build_program: sym!("clBuildProgram"),
                get_program_build_info: sym!("clGetProgramBuildInfo"),
                create_kernel: sym!("clCreateKernel"),
                get_kernel_work_group_info: sym!("clGetKernelWorkGroupInfo"),
                create_buffer: sym!("clCreateBuffer"),
                set_kernel_arg: sym!("clSetKernelArg"),
                enqueue_write_buffer: sym!("clEnqueueWriteBuffer"),
                enqueue_read_buffer: sym!("clEnqueueReadBuffer"),
                enqueue_nd_range_kernel: sym!("clEnqueueNDRangeKernel"),
                get_event_info: sym!("clGetEventInfo"),
                flush: sym!("clFlush"),
                finish: sym!("clFinish"),
                release_event: sym!("clReleaseEvent"),
                release_mem_object: sym!("clReleaseMemObject"),
                release_kernel: sym!("clReleaseKernel"),
                release_program: sym!("clReleaseProgram"),
                release_context: sym!("clReleaseContext"),
                _lib: lib,
            })
        }
    }
}

/// An OpenCL error code's name, for the reasons the search records.
fn error_name(code: ClInt) -> &'static str {
    match code {
        -1 => "CL_DEVICE_NOT_FOUND",
        -2 => "CL_DEVICE_NOT_AVAILABLE",
        -3 => "CL_COMPILER_NOT_AVAILABLE",
        -4 => "CL_MEM_OBJECT_ALLOCATION_FAILURE",
        -5 => "CL_OUT_OF_RESOURCES",
        -6 => "CL_OUT_OF_HOST_MEMORY",
        -11 => "CL_BUILD_PROGRAM_FAILURE",
        -14 => "CL_EXEC_STATUS_ERROR_FOR_EVENTS_IN_WAIT_LIST",
        -30 => "CL_INVALID_VALUE",
        -33 => "CL_INVALID_DEVICE",
        -34 => "CL_INVALID_CONTEXT",
        -36 => "CL_INVALID_COMMAND_QUEUE",
        -38 => "CL_INVALID_MEM_OBJECT",
        -45 => "CL_INVALID_PROGRAM_EXECUTABLE",
        -46 => "CL_INVALID_KERNEL_NAME",
        -48 => "CL_INVALID_KERNEL",
        -49 => "CL_INVALID_ARG_INDEX",
        -50 => "CL_INVALID_ARG_VALUE",
        -51 => "CL_INVALID_ARG_SIZE",
        -52 => "CL_INVALID_KERNEL_ARGS",
        -54 => "CL_INVALID_WORK_GROUP_SIZE",
        -63 => "CL_INVALID_GLOBAL_WORK_SIZE",
        -64 => "CL_INVALID_PROPERTY",
        -1001 => "CL_PLATFORM_NOT_FOUND_KHR",
        _ => "an OpenCL error",
    }
}

fn check(code: ClInt, what: &str) -> Result<(), String> {
    if code == CL_SUCCESS {
        Ok(())
    } else {
        Err(format!("{what} failed: {} ({code})", error_name(code)))
    }
}

/// A string-valued `clGet*Info` query.
fn info_string(query: impl Fn(usize, *mut c_void, *mut usize) -> ClInt) -> String {
    let mut len = 0usize;
    if query(0, std::ptr::null_mut(), &mut len) != CL_SUCCESS || len == 0 {
        return String::new();
    }
    let mut buf = vec![0u8; len];
    if query(len, buf.as_mut_ptr().cast(), std::ptr::null_mut()) != CL_SUCCESS {
        return String::new();
    }
    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    String::from_utf8_lossy(&buf[..end]).trim().to_string()
}

/// Whether an OpenCL device's vendor or name says Qualcomm Adreno.
fn is_adreno(vendor: &str, name: &str) -> bool {
    let both = format!("{vendor} {name}").to_ascii_lowercase();
    both.contains("qualcomm") || both.contains("adreno")
}

/// A work-group size for the HiTag2 kernel given the most its register use allows (`max_wg`): the
/// Adreno preferred multiple (64), or the largest power of two below it. Each divides the search's
/// n×1024 global size, so the dispatch is always valid. `None` (the driver chooses) when `max_wg`
/// is 0 — the device could not say.
fn pick_local(max_wg: usize) -> Option<usize> {
    [64usize, 32, 16, 8, 4, 2, 1].into_iter().find(|&c| c <= max_wg)
}

/// The OpenCL device a search runs on, with its context and in-order queue.
pub struct Device {
    api: Api,
    device: Handle,
    context: Handle,
    queue: Handle,
    /// The device's name, e.g. "QUALCOMM Adreno(TM) 750".
    pub name: String,
    /// The device's vendor, e.g. "QUALCOMM".
    pub vendor: String,
    /// The OpenCL version and driver, for the log.
    pub version: String,
}

// SAFETY: OpenCL contexts, devices and command queues may be used from any thread (OpenCL 1.1+);
// the one call that is not thread-safe, `clSetKernelArg` on a shared kernel, is made on a kernel
// that only its own search's thread holds ([`Kernel`]).
unsafe impl Send for Device {}
unsafe impl Sync for Device {}

static DEVICE: OnceLock<Result<Device, String>> = OnceLock::new();

/// The OpenCL GPU KAT would use, opened once: `Err` with why there is none (no library, no
/// platform, no GPU device). A driver call that never returns leaves the first caller waiting —
/// which is the watched GPU thread ([`super::watch`]), never the UI.
pub fn device() -> Result<&'static Device, String> {
    DEVICE.get_or_init(open).as_ref().map_err(Clone::clone)
}

/// [`device`]'s description if OpenCL is already up, without opening it.
pub fn description_if_open() -> Option<String> {
    DEVICE.get()?.as_ref().ok().map(Device::describe)
}

fn open() -> Result<Device, String> {
    let api = Api::load()?;
    let mut count: ClUint = 0;
    // SAFETY: the count query, then a buffer of that many platform handles.
    check(unsafe { (api.get_platform_ids)(0, std::ptr::null_mut(), &mut count) }, "clGetPlatformIDs")?;
    if count == 0 {
        return Err("no OpenCL platform".into());
    }
    let mut platforms = vec![std::ptr::null_mut(); count as usize];
    check(unsafe { (api.get_platform_ids)(count, platforms.as_mut_ptr(), std::ptr::null_mut()) }, "clGetPlatformIDs")?;
    // A CPU device (PoCL, say) is slower than KAT's own CPU search; the tests allow one.
    let kinds = if std::env::var_os("KAT_OPENCL_ALLOW_CPU").is_some() {
        CL_DEVICE_TYPE_GPU | CL_DEVICE_TYPE_CPU
    } else {
        CL_DEVICE_TYPE_GPU
    };
    let mut seen = Vec::new();
    for &platform in &platforms {
        let pname = info_string(|n, v, r| unsafe { (api.get_platform_info)(platform, CL_PLATFORM_NAME, n, v, r) });
        let pvendor = info_string(|n, v, r| unsafe { (api.get_platform_info)(platform, CL_PLATFORM_VENDOR, n, v, r) });
        let mut ndev: ClUint = 0;
        if unsafe { (api.get_device_ids)(platform, kinds, 0, std::ptr::null_mut(), &mut ndev) } != CL_SUCCESS || ndev == 0 {
            seen.push(format!("{pname} ({pvendor}): no GPU device"));
            continue;
        }
        let mut devices = vec![std::ptr::null_mut(); ndev as usize];
        check(
            unsafe { (api.get_device_ids)(platform, kinds, ndev, devices.as_mut_ptr(), std::ptr::null_mut()) },
            "clGetDeviceIDs",
        )?;
        let device = devices[0];
        let query = |param: ClUint| info_string(|n, v, r| unsafe { (api.get_device_info)(device, param, n, v, r) });
        let (name, vendor) = (query(CL_DEVICE_NAME), query(CL_DEVICE_VENDOR));
        let version = format!("{}, driver {}", query(CL_DEVICE_VERSION), query(CL_DRIVER_VERSION));
        // On an Adreno, open the context asking the governor to hold high clocks for compute
        // (`cl_qcom_perf_hint`). A terminating 0 ends the property list; a driver without the
        // extension rejects it (CL_INVALID_PROPERTY), so the context is then opened without it.
        let perf_hint: [isize; 3] = [CL_CONTEXT_PERF_HINT_QCOM, CL_PERF_HINT_HIGH_QCOM, 0];
        let props: *const isize =
            if is_adreno(&vendor, &name) { perf_hint.as_ptr() } else { std::ptr::null() };
        let mut err: ClInt = 0;
        // SAFETY: one device, the Qualcomm perf-hint properties (or none), no callback.
        let mut context =
            unsafe { (api.create_context)(props, 1, &device, std::ptr::null(), std::ptr::null_mut(), &mut err) };
        if err != CL_SUCCESS && !props.is_null() {
            err = 0;
            // SAFETY: the same, now with no properties.
            context = unsafe {
                (api.create_context)(std::ptr::null(), 1, &device, std::ptr::null(), std::ptr::null_mut(), &mut err)
            };
        }
        check(err, "clCreateContext")?;
        let queue = unsafe { (api.create_command_queue)(context, device, 0, &mut err) };
        if err != CL_SUCCESS {
            // SAFETY: the context created just above, released once.
            unsafe { (api.release_context)(context) };
            return Err(format!("clCreateCommandQueue failed: {} ({err})", error_name(err)));
        }
        return Ok(Device { api, device, context, queue, name, vendor, version });
    }
    Err(format!("no OpenCL GPU ({})", seen.join("; ")))
}

impl Device {
    /// A short description, e.g. "QUALCOMM Adreno(TM) 750 (OpenCL)".
    pub fn describe(&self) -> String {
        format!("{} (OpenCL)", self.name)
    }

    /// Whether this is a Qualcomm Adreno, the GPU the search prefers OpenCL on (KAT-Mobile #15).
    pub fn is_adreno(&self) -> bool {
        is_adreno(&self.vendor, &self.name)
    }

    /// Build `source` and get its kernel `entry`; a build failure carries the compiler's log.
    pub fn kernel(&self, source: &str, entry: &str) -> Result<Kernel<'_>, String> {
        let api = &self.api;
        let src = CString::new(source).map_err(|_| "kernel source has a NUL".to_string())?;
        let ptr = src.as_ptr();
        let mut err: ClInt = 0;
        // SAFETY: one NUL-terminated string (lengths NULL).
        let program = unsafe { (api.create_program_with_source)(self.context, 1, &ptr, std::ptr::null(), &mut err) };
        check(err, "clCreateProgramWithSource")?;
        let program = Owned { api, handle: program, release: api.release_program };
        let built = unsafe {
            (api.build_program)(program.handle, 1, &self.device, c"".as_ptr(), std::ptr::null(), std::ptr::null_mut())
        };
        if built != CL_SUCCESS {
            let log = info_string(|n, v, r| unsafe {
                (api.get_program_build_info)(program.handle, self.device, CL_PROGRAM_BUILD_LOG, n, v, r)
            });
            let log: String = log.chars().take(600).collect();
            return Err(format!("clBuildProgram failed: {} ({built}){}", error_name(built), if log.is_empty() { String::new() } else { format!(": {log}") }));
        }
        let name = CString::new(entry).map_err(|_| "kernel name has a NUL".to_string())?;
        let kernel = unsafe { (api.create_kernel)(program.handle, name.as_ptr(), &mut err) };
        check(err, "clCreateKernel")?;
        // The work-group size the dispatch will ask for: the most the kernel's register use allows
        // ([`pick_local`]). NULL (the driver's own choice) if the query fails.
        let mut max_wg: usize = 0;
        let rc = unsafe {
            (api.get_kernel_work_group_info)(
                kernel,
                self.device,
                CL_KERNEL_WORK_GROUP_SIZE,
                std::mem::size_of::<usize>(),
                (&mut max_wg as *mut usize).cast(),
                std::ptr::null_mut(),
            )
        };
        let local = if rc == CL_SUCCESS { pick_local(max_wg) } else { None };
        Ok(Kernel {
            device: self,
            kernel: Owned { api, handle: kernel, release: api.release_kernel },
            _program: program,
            local,
        })
    }

    /// A device buffer of `bytes`, read-only to the kernel or not.
    pub fn buffer(&self, bytes: usize, read_only: bool) -> Result<Buffer<'_>, String> {
        let mut err: ClInt = 0;
        let flags = if read_only { CL_MEM_READ_ONLY } else { CL_MEM_READ_WRITE };
        // SAFETY: no host pointer; the size is the caller's.
        let mem = unsafe { (self.api.create_buffer)(self.context, flags, bytes.max(4), std::ptr::null_mut(), &mut err) };
        check(err, "clCreateBuffer")?;
        Ok(Buffer { mem: Owned { api: &self.api, handle: mem, release: self.api.release_mem_object }, bytes })
    }

    /// Copy `data` into `buf` at `offset`, waiting for the copy (in-order queue: after the work
    /// already queued).
    pub fn write(&self, buf: &Buffer<'_>, offset: usize, data: &[u8]) -> Result<(), String> {
        if offset + data.len() > buf.bytes {
            return Err("write past the end of a buffer".into());
        }
        // SAFETY: blocking write from a live slice into a buffer at least that large.
        let code = unsafe {
            (self.api.enqueue_write_buffer)(
                self.queue,
                buf.mem.handle,
                CL_TRUE,
                offset,
                data.len(),
                data.as_ptr().cast(),
                0,
                std::ptr::null(),
                std::ptr::null_mut(),
            )
        };
        check(code, "clEnqueueWriteBuffer")
    }

    /// Copy `out.len()` bytes from the start of `buf`, waiting for the copy.
    pub fn read(&self, buf: &Buffer<'_>, out: &mut [u8]) -> Result<(), String> {
        if out.len() > buf.bytes {
            return Err("read past the end of a buffer".into());
        }
        // SAFETY: blocking read into a live slice from a buffer at least that large.
        let code = unsafe {
            (self.api.enqueue_read_buffer)(
                self.queue,
                buf.mem.handle,
                CL_TRUE,
                0,
                out.len(),
                out.as_mut_ptr().cast(),
                0,
                std::ptr::null(),
                std::ptr::null_mut(),
            )
        };
        check(code, "clEnqueueReadBuffer")
    }

    /// Queue `kernel` over `global` work items (at its chosen work-group size, or the driver's
    /// choice) and send it to the GPU; the [`Event`] says when it is done ([`wait`]).
    pub fn run(&self, kernel: &Kernel<'_>, global: usize) -> Result<Event<'_>, String> {
        let mut event: Handle = std::ptr::null_mut();
        let local = kernel.local;
        let local_ptr = local.as_ref().map_or(std::ptr::null(), |l| l as *const usize);
        // SAFETY: a 1-D range with no offset; an explicit local size that divides `global` (always
        // a multiple of 1024) and fits the kernel, or NULL for the driver to choose; the event is
        // ours to release.
        let code = unsafe {
            (self.api.enqueue_nd_range_kernel)(
                self.queue,
                kernel.kernel.handle,
                1,
                std::ptr::null(),
                &global,
                local_ptr,
                0,
                std::ptr::null(),
                &mut event,
            )
        };
        check(code, "clEnqueueNDRangeKernel")?;
        let event = Event { inner: Owned { api: &self.api, handle: event, release: self.api.release_event } };
        check(unsafe { (self.api.flush)(self.queue) }, "clFlush")?;
        Ok(event)
    }

    /// Whether the device is still answering: everything queued has finished without an error.
    pub fn finish(&self) -> Result<(), String> {
        check(unsafe { (self.api.finish)(self.queue) }, "clFinish")
    }
}

/// An OpenCL object released when dropped (the API keeps one still in use alive until its work
/// is done, so dropping after a stop is safe).
struct Owned<'a> {
    api: &'a Api,
    handle: Handle,
    release: Release,
}

impl Drop for Owned<'_> {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            // SAFETY: a handle this wrapper created, released once.
            unsafe { (self.release)(self.handle) };
        }
    }
}

/// A built kernel and its program, for one search's thread.
pub struct Kernel<'a> {
    device: &'a Device,
    kernel: Owned<'a>,
    _program: Owned<'a>,
    /// The work-group size to dispatch with ([`pick_local`]), or `None` for the driver's choice.
    local: Option<usize>,
}

impl Kernel<'_> {
    /// Set argument `index` to a `u32`.
    pub fn arg_u32(&self, index: u32, value: u32) -> Result<(), String> {
        // SAFETY: a 4-byte scalar argument.
        let code = unsafe {
            (self.device.api.set_kernel_arg)(self.kernel.handle, index, 4, (&value as *const u32).cast())
        };
        check(code, "clSetKernelArg")
    }

    /// Set argument `index` to a buffer.
    pub fn arg_buffer(&self, index: u32, buf: &Buffer<'_>) -> Result<(), String> {
        let handle = buf.mem.handle;
        // SAFETY: a `cl_mem` argument is passed as a pointer to the handle.
        let code = unsafe {
            (self.device.api.set_kernel_arg)(
                self.kernel.handle,
                index,
                std::mem::size_of::<Handle>(),
                (&handle as *const Handle).cast(),
            )
        };
        check(code, "clSetKernelArg")
    }
}

/// A device buffer.
pub struct Buffer<'a> {
    mem: Owned<'a>,
    bytes: usize,
}

/// A queued command's completion.
pub struct Event<'a> {
    inner: Owned<'a>,
}

impl Event<'_> {
    /// `Ok(true)` once complete, `Ok(false)` while queued or running, `Err` if it failed (a GPU
    /// reset shows here as an error status).
    fn complete(&self) -> Result<bool, String> {
        let mut status: ClInt = 0;
        // SAFETY: a 4-byte `cl_int` status query.
        let code = unsafe {
            (self.inner.api.get_event_info)(
                self.inner.handle,
                CL_EVENT_COMMAND_EXECUTION_STATUS,
                4,
                (&mut status as *mut ClInt).cast(),
                std::ptr::null_mut(),
            )
        };
        check(code, "clGetEventInfo")?;
        match status {
            CL_COMPLETE => Ok(true),
            s if s < 0 => Err(format!("the dispatch failed on the GPU: {} ({s})", error_name(s))),
            _ => Ok(false),
        }
    }
}

/// Wait until `event` is complete (`Ok(true)`), `stop` is set (`Ok(false)`, the work left to finish
/// on its own) or it failed (`Err`). Polls, as the Vulkan wait does, so a stop is seen at once.
pub fn wait(event: &Event<'_>, stop: &AtomicBool) -> Result<bool, String> {
    loop {
        if event.complete()? {
            return Ok(true);
        }
        if stop.load(Ordering::Relaxed) {
            return Ok(false);
        }
        std::thread::sleep(POLL_PAUSE);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn error_names_cover_the_common_failures() {
        assert_eq!(error_name(-5), "CL_OUT_OF_RESOURCES");
        assert_eq!(error_name(-11), "CL_BUILD_PROGRAM_FAILURE");
        assert_eq!(error_name(-1001), "CL_PLATFORM_NOT_FOUND_KHR");
        assert_eq!(error_name(-9999), "an OpenCL error");
        assert_eq!(check(0, "x"), Ok(()));
        assert_eq!(check(-5, "clFinish"), Err("clFinish failed: CL_OUT_OF_RESOURCES (-5)".to_string()));
    }

    #[test]
    fn the_override_comes_first_then_the_platform_names() {
        let names = library_candidates();
        assert!(!names.is_empty());
        if cfg!(target_os = "linux") && std::env::var_os("KAT_OPENCL_LIB").is_none() {
            assert_eq!(names, ["libOpenCL.so.1", "libOpenCL.so"]);
        }
    }

    #[test]
    fn pick_local_fits_the_kernel_and_divides_the_global_size() {
        assert_eq!(pick_local(0), None, "no answer from the device → let the driver choose");
        assert_eq!(pick_local(1), Some(1));
        assert_eq!(pick_local(50), Some(32), "largest power of two that fits");
        assert_eq!(pick_local(64), Some(64));
        assert_eq!(pick_local(1024), Some(64), "capped at the Adreno preferred multiple");
        // Whatever it returns divides every n×1024 global size, so the dispatch is always valid.
        for max_wg in 1..=4096usize {
            if let Some(local) = pick_local(max_wg) {
                assert!(local <= max_wg);
                for n in [1u64, 2, 4, 7, 511, 512] {
                    assert_eq!((n * 1024) % local as u64, 0, "{n}×1024 not divisible by {local}");
                }
            }
        }
    }

    #[test]
    fn adreno_is_recognised_by_vendor_or_name() {
        for (vendor, name, adreno) in [
            ("QUALCOMM", "QUALCOMM Adreno(TM) 750", true),
            ("Qualcomm", "Adreno (TM) 640", true),
            ("ARM", "Mali-G715", false),
            ("Advanced Micro Devices, Inc.", "gfx1012", false),
            ("The pocl project", "cpu-haswell-AMD Ryzen", false),
        ] {
            assert_eq!(is_adreno(vendor, name), adreno, "{vendor} {name}");
        }
    }
}
