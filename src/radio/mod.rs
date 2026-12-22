//! Radio subsystem: HackRF, RTL-SDR, Flipper Zero and SoapySDR control.

/// Which radios are plugged in, and what tells two of a kind apart.
pub mod devices;
mod flipper;
mod hackrf;
pub mod hopper;
pub mod iq_file;
pub mod recorder;
mod rtlsdr;
pub mod rx;
mod soapy;
#[cfg(test)]
mod sim;

// The signal side of a radio is the core's: filters, the receive pipeline, presets, waveforms and the
// Flipper's console.
pub use kat_core::radio::{demodulator, dsp, pipeline, preset, tx, LevelDuration};
pub(crate) use kat_core::radio::flipper_console::{self, FlipperProbe, RadioChoice};

/// What to do about a radio that is plugged in but may not be opened: Windows needs a WinUSB
/// driver for it (Zadig installs one), Linux the udev rules its package provides.
#[cfg(windows)]
pub(crate) const USB_ACCESS_HINT: &str = "install its WinUSB driver with Zadig";
#[cfg(not(windows))]
pub(crate) const USB_ACCESS_HINT: &str = "check its USB permissions / udev rules";
pub use flipper::FlipperController;
pub use hackrf::HackRfController;
pub use rtlsdr::{RtlDevice, RtlSdrController};
pub use soapy::{helper_main as soapy_helper_main, SoapyController, HELPER_FLAG as SOAPY_HELPER_FLAG};

