//! What a long key search runs on, for its progress line: the HiTag2 Hell search
//! ([`super::hitag2_hell::BruteForceControl::engine`]) and the KeeLoq magic-serial one
//! ([`super::keeloq_bf::Control::engine`]). The GPU is used with the cargo feature `gpu`; the CPU
//! is always there to take over.

/// The CPU (no GPU, a range too small for it, or a build without one).
pub const ENGINE_CPU: u8 = 0;
/// The GPU is coming up (adapter, kernel compile, first dispatch).
pub const ENGINE_GPU_STARTING: u8 = 1;
/// The GPU.
pub const ENGINE_GPU: u8 = 2;
/// The CPU, after the GPU stopped answering (it is set aside until KAT exits): the CPU goes on from
/// where the GPU got to.
pub const ENGINE_CPU_GPU_STALLED: u8 = 3;
/// The CPU, after the GPU failed partway (a device error, or a hit the CPU did not confirm): the
/// CPU goes on from where the GPU got to (from the start after an unconfirmed hit).
pub const ENGINE_CPU_GPU_FAILED: u8 = 4;
