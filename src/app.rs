//! Application state management.

use anyhow::Result;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;

use crate::capture::{ButtonCommand, Capture};
use crate::protocols::{
    is_keeloq_non_car, psa_recover_key, ProtocolRegistry, PsaBruteForceControl, PsaBruteForceOutcome,
    PSA_BRUTE_FORCE_TOTAL,
};
use crate::radio::{FlipperController, HackRfController, LevelDuration, RtlSdrController, SoapyController};
use crate::storage::Storage;

mod rx;
mod files;
mod radios;
mod flipper_radio;
pub use radios::{Radio, Tuning};

/// Active radio device: HackRF (full TX/RX), RTL-SDR (receive-only), a Flipper Zero on USB (TX/RX
/// through its console, pulses instead of IQ: see [crate::radio::flipper]) or a radio SoapySDR
/// drives (receive-only, through KAT's SoapySDR helper: see [crate::radio::soapy]).
pub enum RadioDevice {
    HackRf(HackRfController),
    RtlSdr(RtlSdrController),
    Flipper(FlipperController),
    Soapy(SoapyController),
}

impl RadioDevice {
    pub fn supports_tx(&self) -> bool {
        match self {
            RadioDevice::HackRf(h) => h.supports_tx(),
            RadioDevice::RtlSdr(r) => r.supports_tx(),
            RadioDevice::Flipper(f) => f.supports_tx(),
            RadioDevice::Soapy(s) => s.supports_tx(),
        }
    }

    /// Frequency hopping: the SDRs retune between reads; a Flipper would restart `rx_raw` each time.
    pub fn supports_hopping(&self) -> bool {
        !matches!(self, RadioDevice::Flipper(_))
    }

    /// `:record` writes raw IQ, which a Flipper does not give.
    pub fn supports_recording(&self) -> bool {
        !matches!(self, RadioDevice::Flipper(_))
    }

    pub fn start_receiving(&mut self, frequency: u32) -> anyhow::Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.start_receiving(frequency),
            RadioDevice::RtlSdr(r) => r.start_receiving(frequency),
            RadioDevice::Flipper(f) => f.start_receiving(frequency),
            RadioDevice::Soapy(s) => s.start_receiving(frequency),
        }
    }

    pub fn stop_receiving(&mut self) -> anyhow::Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.stop_receiving(),
            RadioDevice::RtlSdr(r) => r.stop_receiving(),
            RadioDevice::Flipper(f) => f.stop_receiving(),
            RadioDevice::Soapy(s) => s.stop_receiving(),
        }
    }

    pub fn set_frequency(&mut self, frequency: u32) -> anyhow::Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.set_frequency(frequency),
            RadioDevice::RtlSdr(r) => r.set_frequency(frequency),
            RadioDevice::Flipper(f) => f.set_frequency(frequency),
            RadioDevice::Soapy(s) => s.set_frequency(frequency),
        }
    }

    pub fn set_lna_gain(&mut self, gain: u32) -> anyhow::Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.set_lna_gain(gain),
            // An RTL-SDR has one tuner gain, the VGA setting (below): the LNA setting used to set
            // it too, so whichever was set last won (at startup the VGA default).
            RadioDevice::RtlSdr(_) => Ok(()),
            // The Flipper's gain is its preset's.
            RadioDevice::Flipper(_) => Ok(()),
            // A SoapySDR radio gets one gain from KAT too (the VGA setting).
            RadioDevice::Soapy(_) => Ok(()),
        }
    }

    pub fn set_vga_gain(&mut self, gain: u32) -> anyhow::Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.set_vga_gain(gain),
            RadioDevice::RtlSdr(r) => r.set_gain(gain),
            RadioDevice::Flipper(_) => Ok(()),
            RadioDevice::Soapy(s) => s.set_gain(gain),
        }
    }

    pub fn set_amp_enable(&mut self, enabled: bool) -> anyhow::Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.set_amp_enable(enabled),
            // None has an amplifier KAT switches.
            RadioDevice::RtlSdr(_) | RadioDevice::Flipper(_) | RadioDevice::Soapy(_) => Ok(()),
        }
    }

    pub fn transmit(
        &mut self,
        signal: &[LevelDuration],
        frequency: u32,
        settings: &crate::radio::tx::TxSettings,
    ) -> anyhow::Result<()> {
        match self {
            RadioDevice::HackRf(h) => h.transmit(signal, frequency, settings),
            RadioDevice::RtlSdr(r) => r.transmit(signal, frequency),
            RadioDevice::Flipper(f) => f.transmit(signal, frequency, settings),
            RadioDevice::Soapy(s) => s.transmit(signal, frequency),
        }
    }

    /// Display name for UI (e.g. "HackRF", "RTL-SDR (RX only)").
    pub fn display_name(&self) -> &'static str {
        match self {
            RadioDevice::HackRf(_) => "HackRF",
            RadioDevice::RtlSdr(_) => "RTL-SDR (RX only)",
            RadioDevice::Flipper(_) => "Flipper Zero",
            RadioDevice::Soapy(_) => "SoapySDR (RX only)",
        }
    }

    /// Shared atomic for RSSI (UI reads so RX never blocks on channel). None if no radio, or one
    /// that gives no level (a Flipper streams demodulated pulses only).
    pub fn rssi_source(&self) -> Option<Arc<AtomicU32>> {
        match self {
            RadioDevice::HackRf(h) => Some(h.rssi_source()),
            RadioDevice::RtlSdr(r) => Some(r.rssi_source()),
            RadioDevice::Flipper(_) => None,
            RadioDevice::Soapy(s) => Some(s.rssi_source()),
        }
    }
}

// App features in their own files: saved session, saved-fob matching, the Analyze and Compare
// overlays (impl App blocks).
mod analyze_view;
mod command_history;
pub use analyze_view::AnalyzeView;
mod compare_view;
pub use compare_view::CompareView;
mod list_view;
pub use list_view::{Column, ListView, Sort};
mod fob_matching;
mod persistence;

/// Input mode for the application
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputMode {
    /// Normal navigation mode
    Normal,
    /// Command input mode (after pressing :)
    Command,
    /// Typing the list's filter (after pressing /; app/list_view.rs)
    Filter,
    /// Signal action popup menu
    SignalMenu,
    /// Tab bar - selecting which radio setting
    SettingsSelect,
    /// Editing a radio setting value
    SettingsEdit,
    /// Startup warning: HackRF not detected (dismiss to continue)
    HackRfNotDetected,
    /// Startup prompt: found .fob files, import? (y/n)
    StartupImport,
    /// Startup prompt: restore the captures of the saved session? (y/n)
    SessionRestore,
    /// `:clear` confirmation: delete every capture and the saved session? (y/n)
    ConfirmClear,
    /// Analyze overlay (the scrollable signal report)
    Analyze,
    /// Compare overlay (the bits of several captures lined up)
    Compare,
    /// Export: editing filename (before format-specific steps)
    ExportFilename,
    /// Fob export metadata: editing year field
    FobMetaYear,
    /// Fob export metadata: editing make field
    FobMetaMake,
    /// Fob export metadata: editing model field
    FobMetaModel,
    /// Fob export metadata: editing region field
    FobMetaRegion,
    /// Fob export metadata: editing command field
    FobMetaCommand,
    /// Fob export metadata: editing notes field
    FobMetaNotes,
    /// Capture metadata (Year/Make/Model/Region/Command) for vuln lookup — press i on a capture
    CaptureMetaYear,
    CaptureMetaMake,
    CaptureMetaModel,
    CaptureMetaRegion,
    CaptureMetaCommand,
    /// License overlay (centered box)
    License,
    /// Credits overlay (centered box)
    Credits,
    /// :load file browser (import .fob/.sub from import dir)
    LoadFileBrowser,
    /// `:new`: the "Add Manually" type picker (app/add_manually.rs)
    NewRemote,
    /// `:new`: editing a type's serial / button / counter / seed / key before creating it
    NewRemoteEdit,
    /// Signal menu "Send button…": a gate remote's native buttons
    SendButton,
    /// `:flipper`: what the Flipper's firmware and radios offer (scrollable)
    Flipper,
    /// Help overlay (`?`, F1, `:help`), scrolled like the License overlay
    Help,
    /// "Quit? … is still running" (y/n): `q` while a key search, IQ file, recording or transmit
    /// queue runs (app/input.rs)
    ConfirmQuit,
    /// `:delete all` confirmation (y/n); `u` undoes it afterwards
    ConfirmDeleteAll,
    /// `:radios`: the radios KAT has and found, scrolled like the help (app/radios.rs)
    Radios,
    /// The key "Recover key (HiTag2)" found, in the byte orders the other tools take
    /// (app/hitag2_bf.rs), scrolled and closed like the help
    Hitag2Key,
    /// The notes of a newer KAT GitHub release ("what's new"), scrolled and closed like the help
    /// (app/updates.rs). Shown once when an update is found, and reopenable with `:whatsnew`.
    UpdateNotes,
}

/// Export format being used
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportFormat {
    Fob,
    Flipper,
    /// Flipper key file (`.sub` with Protocol/Bit/Key, no RAW_Data; app/key_files.rs).
    FlipperKey,
}

mod tx;
pub use tx::{tx_power_label, TX_POWER_STEPS};
mod key_files;
// `:new` ("Add Manually" remotes) and the signal menu's "Send button…".
mod add_manually;
mod keeloq_bf;
mod hitag2_bf;
pub use hitag2_bf::Hitag2KeyReport;
mod jlr_bf;
mod faac_bf;
mod auto_bf;
mod input;
mod updates;
pub use add_manually::{PickerRow, PICKER_VISIBLE_ROWS};
pub use input::LOAD_BROWSER_ROWS;

/// Items available in the signal action menu
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SignalAction {
    Replay,
    SendNextCode,
    /// Gate / garage remotes: pick one of the protocol's native buttons to send (app/add_manually.rs).
    SendButton,
    Lock,
    Unlock,
    Trunk,
    Panic,
    ExportFob,
    ExportFlipper,
    /// Flipper key file via the protocol's `to_flipper_key` (only when it writes one).
    ExportFlipperKey,
    /// The signal report (app/analyze_view.rs): modulation, pulse widths, coding, rows and bits of
    /// any capture, and a decoded one's timing against its protocol definition (ProtoPirate's
    /// Timing Tuner).
    Analyze,
    Delete,
    /// PSA TEA frame: run ProtoPirate's key brute force on a background thread.
    RecoverKey,
    /// KeeLoq frame no key decrypts: Flipper-ARF's magic-serial key search (app/keeloq_bf.rs).
    RecoverKeeloqKey,
    /// Fiat V1 / Renault V1 / Fiat V2 / Hitag2 RKE frame without a key: qDoctor's HiTag2 Hell (app/hitag2_bf.rs).
    RecoverHitag2Key,
    /// Ford V1 (JLR) frame without the car key: brute-force the 32-bit key from two presses (app/jlr_bf.rs).
    RecoverJlrKey,
    /// FAAC SLH frame without the seed: brute-force the 32-bit seed from three presses (app/faac_bf.rs).
    RecoverFaacSeed,
    /// Stop a running "Recover key".
    CancelKeyRecovery,
    /// Fiat V1 capture the user confirms is a Renault-Nissan Alliance remote: tag its UID as Nissan
    /// (Nissan button map + no-epoch key schedule; `protocols/remote_tags.rs`).
    TagNissan,
    /// Clear a per-remote tag (back to plain Fiat V1).
    ClearRemoteTag,
}

impl SignalAction {
    /// All actions (car keyfob menu). Barrier/alarm menu is built separately to include SendNextCode only there.
    pub const ALL: [SignalAction; 9] = [
        SignalAction::Replay,
        SignalAction::Lock,
        SignalAction::Unlock,
        SignalAction::Trunk,
        SignalAction::Panic,
        SignalAction::ExportFob,
        SignalAction::ExportFlipper,
        SignalAction::Analyze,
        SignalAction::Delete,
    ];

    pub fn label(&self) -> &'static str {
        match self {
            SignalAction::Replay => "Replay",
            SignalAction::SendNextCode => "Send next code",
            SignalAction::SendButton => "Send button…",
            SignalAction::Lock => "TX Lock",
            SignalAction::Unlock => "TX Unlock",
            SignalAction::Trunk => "TX Trunk",
            SignalAction::Panic => "TX Panic",
            SignalAction::ExportFob => "Export .fob",
            SignalAction::ExportFlipper => "Export .sub (Flipper)",
            SignalAction::ExportFlipperKey => "Export Flipper key (.sub)",
            SignalAction::Analyze => "Analyze",
            SignalAction::Delete => "Delete Signal",
            SignalAction::RecoverKey => "Recover key (PSA brute force)",
            SignalAction::RecoverKeeloqKey => "Recover key (KeeLoq magic serial)",
            SignalAction::RecoverHitag2Key => "Recover key (HiTag2)",
            SignalAction::RecoverJlrKey => "Recover key (JLR)",
            SignalAction::RecoverFaacSeed => "Recover seed (FAAC SLH)",
            SignalAction::CancelKeyRecovery => "Cancel key recovery",
            SignalAction::TagNissan => "Nissan (Renault-Alliance)",
            SignalAction::ClearRemoteTag => "Clear Nissan tag",
        }
    }
}

/// Radio settings selectable via Tab
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsField {
    /// Which radio the other tabs set (only with several radios: [App::settings_fields]).
    Radio,
    Freq,
    /// Frequency hopping on/off
    Hop,
    Lna,
    Vga,
    /// An RTL-SDR's one tuner gain (kept as its VGA setting): its tab instead of LNA, VGA and AMP.
    Gain,
    Amp,
    /// TX power (TX VGA gain + RF amp) used for every transmission.
    TxPower,
    /// Which of a Flipper's radios KAT asks for: the built-in CC1101 or an external module.
    FlipperRadio,
    /// A Flipper's receive preset (doctor-firmware's `rx_raw`: F4 for Ford and Jaguar Land Rover keys, …).
    FlipperPreset,
}

impl SettingsField {
    pub fn label(&self) -> &'static str {
        match self {
            SettingsField::Radio => "Radio",
            SettingsField::Freq => "Freq",
            SettingsField::Hop => "Hop",
            SettingsField::Lna => "LNA",
            SettingsField::Vga => "VGA",
            SettingsField::Gain => "Gain",
            SettingsField::Amp => "AMP",
            SettingsField::TxPower => "TX",
            SettingsField::FlipperRadio => "CC1101",
            SettingsField::FlipperPreset => "Preset",
        }
    }
}

/// Common keyfob frequencies (Hz)
pub const PRESET_FREQUENCIES: [(u32, &str); 10] = [
    (300_000_000, "300.00 MHz"),
    (303_875_000, "303.875 MHz"),
    (310_000_000, "310.00 MHz"),
    (315_000_000, "315.00 MHz"),
    (318_000_000, "318.00 MHz"),
    (390_000_000, "390.00 MHz"),
    (433_920_000, "433.92 MHz"),
    (434_420_000, "434.42 MHz"),
    (868_350_000, "868.35 MHz"),
    (915_000_000, "915.00 MHz"),
];

/// LNA gain steps (dB)
pub const LNA_STEPS: [u32; 6] = [0, 8, 16, 24, 32, 40];

/// VGA gain steps (dB, subset for menu)
pub const VGA_STEPS: [u32; 8] = [0, 8, 16, 20, 24, 32, 40, 62];

/// Radio state
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadioState {
    /// Not connected
    Disconnected,
    /// Connected but idle
    Idle,
    /// Receiving signals
    Receiving,
    /// Transmitting
    #[allow(dead_code)]
    Transmitting,
}

impl std::fmt::Display for RadioState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RadioState::Disconnected => write!(f, "DISCONNECTED"),
            RadioState::Idle => write!(f, "IDLE"),
            RadioState::Receiving => write!(f, "RX"),
            RadioState::Transmitting => write!(f, "TX"),
        }
    }
}

/// Events from the radio subsystem
#[allow(clippy::large_enum_variant)] // one event per capture; boxing would touch every sender in src/radio
pub enum RadioEvent {
    /// New signal captured
    SignalCaptured(Capture),
    /// Error occurred
    Error(String),
    /// Something the user should know that is no error (a Flipper's radios, …): a status message.
    Notice(String),
    /// State changed
    #[allow(dead_code)]
    StateChanged(RadioState),
}

/// License text (embedded at compile time)
#[cfg(not(feature = "gpl-tuners"))]
pub const LICENSE_TEXT: &str = include_str!("../LICENSE");
/// With the gpl-tuners feature, KAT's license and what the GPL drivers make of the whole.
#[cfg(feature = "gpl-tuners")]
pub const LICENSE_TEXT: &str = concat!(
    include_str!("../LICENSE"),
    "\n---\n\n",
    "This build of KAT also contains the drivers for RTL-SDR dongles with an E4000, FC0012, FC0013 ",
    "or FC2580 tuner, ported from librtlsdr and licensed under the GNU General Public License, ",
    "version 2 or (at your option) any later version, and the rtl-sdr-rs library they are part of, ",
    "licensed under the Mozilla Public License 2.0. This program as a whole is therefore distributed ",
    "under the terms of the GNU General Public License, version 3 or (at your option) any later ",
    "version: version 3 because some of the libraries of its GPU key recovery are under the Apache ",
    "License 2.0. The COPYING file next to it holds that license. It comes with ABSOLUTELY NO ",
    "WARRANTY. Its source code is at https://github.com/KaraZajac/KAT. KAT's own source files stay ",
    "available under the BSD 3-Clause License above.\n",
);

/// A running PSA key brute force (ProtoPirate's `psa_brute_force_run`, on a thread so the UI stays
/// responsive; ≈0.5 s worst case on a 16-core PC, longer on small machines): the "Recover key"
/// action, or `autobf` (app/auto_bf.rs).
struct PsaRecoverJob {
    /// The listed capture whose key is searched; None for an unchecked frame.
    capture_id: Option<u32>,
    /// A `PSA [unchecked]` frame, listed only if its key is found.
    unchecked: Option<Box<Capture>>,
    /// Started by `autobf`: reports quietly, and quitting does not wait for it.
    auto: bool,
    ctl: Arc<PsaBruteForceControl>,
    handle: std::thread::JoinHandle<PsaBruteForceOutcome>,
}

/// Main application state
pub struct App {
    /// Current input mode
    pub input_mode: InputMode,
    /// Command input buffer
    pub command_input: String,
    /// The commands run from it (Up / Down on the command line).
    command_history: command_history::CommandHistory,
    /// List of captures
    pub captures: Vec<Capture>,
    /// Currently selected capture index
    pub selected_capture: Option<usize>,
    /// The list's filter and sort: what it shows of `captures`, in which order (app/list_view.rs)
    pub list_view: ListView,
    /// First row the captures table shows: kept by the renderer between frames (ratatui scrolls it
    /// just enough to keep the selection in view for the table's real height).
    pub captures_table_offset: std::cell::Cell<usize>,
    /// Last error message
    pub last_error: Option<String>,
    /// Last status message
    pub status_message: Option<String>,

    // -- Signal action menu state --
    /// Currently selected signal menu item index
    pub signal_menu_index: usize,

    // -- License/Credits overlay --
    /// Scroll offset for license/credits overlay (lines)
    pub overlay_scroll: usize,
    /// The `:flipper` overlay's text (app/flipper_radio.rs).
    pub flipper_overview: String,
    /// Largest useful `overlay_scroll` of the License / Credits / help overlay as the renderer
    /// last drew it (set every frame), so scrolling stops at the last line.
    pub overlay_scroll_max: std::cell::Cell<usize>,
    /// Rows of text the open overlay showed in the last frame (set by the renderer): its PgUp /
    /// PgDn step.
    pub overlay_page_rows: std::cell::Cell<usize>,
    /// Rows of the captures list the last frame showed (set by the renderer): PgUp / PgDn step.
    pub list_page_rows: std::cell::Cell<usize>,
    /// Signal-menu target, delete undo, transmit progress (app/input.rs)
    input: input::InputState,

    // -- Settings menu state --
    /// Currently selected settings field
    pub settings_field_index: usize,
    /// Currently selected value index within the settings field editor
    pub settings_value_index: usize,

    /// Next capture ID
    next_capture_id: u32,
    /// Storage manager
    pub storage: Storage,
    /// Protocol registry
    protocols: ProtocolRegistry,
    /// The radios KAT found (HackRF, RTL-SDR, Flipper Zero), each tuned on its own (app/radios.rs)
    radios: Vec<Radio>,
    /// The radio `:freq`, `:lna`, `r` … act on (an index into `radios`)
    selected_radio: usize,
    /// The radio that transmits; None when none can
    tx_radio: Option<usize>,
    /// What `:freq`, `:lna` … set while there is no radio (`:iq` takes its frequency from it)
    offline_tuning: Tuning,
    /// Why the kinds of radio KAT has none of are not in use ("RTL-SDR: not found"; `:radios`)
    radio_problems: Vec<String>,
    /// The last transmissions, to tell KAT's own transmissions heard by its other radios
    recent_tx: Vec<radios::TxWindow>,
    /// Events of IQ files (each radio has its own channel)
    radio_event_rx: Receiver<RadioEvent>,
    /// Sender for IQ file events (cloned to each job)
    #[allow(dead_code)]
    radio_event_tx: Sender<RadioEvent>,
    /// IQ files, IQ recording and frequency hopping (src/app/rx.rs)
    pub rx: rx::RxExtras,
    /// Set by :q / :quit so the main loop can exit cleanly (terminal cleanup)
    pub quit_requested: bool,
    /// Why no radio could be opened at startup, per device ("HackRF: not found · RTL-SDR: found
    /// but busy …"), for the no-device popup; None when a radio is in use.
    pub radio_open_error: Option<String>,

    // -- Startup import state --
    /// .fob files found on startup in export_dir
    pub pending_fob_files: Vec<std::path::PathBuf>,

    // -- Export state --
    /// Capture ID being exported
    pub export_capture_id: Option<u32>,
    /// Export filename input buffer (without extension)
    pub export_filename: String,
    /// The 8 hex digits that end the suggested `.fob` name, while the name is still the suggestion:
    /// it then follows the vehicle details typed into the form. None once the name was edited.
    export_name_suffix: Option<String>,
    /// Which export format is in progress
    pub export_format: Option<ExportFormat>,

    // -- .fob export metadata state --
    /// Year input buffer
    pub fob_meta_year: String,
    /// Make input buffer
    pub fob_meta_make: String,
    /// Model input buffer
    pub fob_meta_model: String,
    /// Region input buffer (e.g. NA, EU, APAC, etc.)
    pub fob_meta_region: String,
    /// Command input buffer (e.g. Unlock, Lock)
    pub fob_meta_command: String,
    /// Notes input buffer
    pub fob_meta_notes: String,

    // -- Capture metadata (Year/Make/Model/Region/Command for vuln lookup, set via 'i') --
    pub capture_meta_year: String,
    pub capture_meta_make: String,
    pub capture_meta_model: String,
    pub capture_meta_region: String,
    pub capture_meta_command: String,
    /// Which capture is being edited (when in CaptureMeta* modes)
    pub capture_meta_capture_id: Option<u32>,

    // -- Pending transmit (so UI can draw TX state before blocking) --
    /// Queued transmissions (signal, frequency, modulation); the main loop draws, then runs them
    /// one at a time, first in first out.
    pending_transmit_queue: tx::TransmitQueue,
    /// TX VGA gain in dB (0-47) for every transmission (config `tx_vga_gain`, `:txpower`).
    pub tx_vga_gain: u32,
    /// TX RF amplifier on/off (config `tx_amp`, `:txpower ... amp on|off`).
    pub tx_amp: bool,
    /// The transmitting radio and the state to give it back when the queue is empty (set when the
    /// first item is queued).
    pending_transmit_restore: Option<(usize, RadioState)>,

    /// PSA key recovery running in the background (at most one key recovery at a time).
    psa_recover_job: Option<PsaRecoverJob>,
    /// Key searches waiting for the background job (`autobf`, app/auto_bf.rs).
    auto_bf: auto_bf::AutoBf,
    /// KeeLoq magic-serial key search running in the background.
    keeloq_bf_job: Option<keeloq_bf::KeeloqBfJob>,
    /// HiTag2 key search running in the background.
    hitag2_bf_job: Option<hitag2_bf::Hitag2BfJob>,
    /// Ford V1 (JLR) 32-bit key search running in the background (app/jlr_bf.rs).
    jlr_bf_job: Option<jlr_bf::JlrBfJob>,
    /// FAAC SLH 32-bit seed search running in the background (app/faac_bf.rs).
    faac_bf_job: Option<faac_bf::FaacBfJob>,
    /// Whether the signal menu offers "Recover key (HiTag2)" (app/hitag2_bf.rs): the menu asks on
    /// every frame it draws.
    hitag2_offer_memo: std::cell::Cell<Option<hitag2_bf::OfferMemo>>,
    /// The selected capture's HITAG2 key (app/hitag2_bf.rs): the detail panel asks on every frame
    /// it draws.
    hitag2_key_memo: std::cell::Cell<Option<hitag2_bf::ShownKeyMemo>>,
    /// The last key "Recover key (HiTag2)" found, for its overlay.
    hitag2_key_report: Option<hitag2_bf::Hitag2KeyReport>,
    /// That overlay is still to open: the search finished while a menu, form or prompt was open.
    hitag2_key_report_due: bool,
    /// Highest capture id the Fiat V1 epoch auto-refit has examined (app/hitag2_bf.rs): it re-fits
    /// a saved key whose counter has wrapped past what a decode's one-wrap retry reaches, so a
    /// capture resolves without the user asking. New captures (RX, import, restore) get ids above it.
    hitag2_refit_watermark: u32,
    /// UIDs whose saved key fit no epoch on a full sweep, and the key-store generation then: not
    /// swept again (on each later press) until the saved keys change (app/hitag2_bf.rs).
    hitag2_refit_failed: std::collections::HashSet<u32>,
    hitag2_refit_failed_gen: u64,

    // -- :load file browser --
    /// Current directory in the load file browser
    pub load_browser_cwd: PathBuf,
    /// Selected index in the file list
    pub load_browser_selected: usize,
    /// Scroll offset for the file list (so selection stays in view)
    pub load_browser_scroll: usize,
    /// Entries: (display name, full path, is_dir)
    pub load_browser_entries: Vec<(String, PathBuf, bool)>,

    // -- v1.5: saved session, saved-fob matching, timing analysis --
    /// Session autosave/restore (app/persistence.rs)
    session: persistence::SessionState,
    /// Saved .fob index and per-capture matches (app/fob_matching.rs)
    saved_fobs: fob_matching::SavedFobState,
    /// Open Analyze overlay (app/analyze_view.rs)
    analyze_view: Option<analyze_view::AnalyzeView>,
    /// Open Compare overlay (app/compare_view.rs)
    compare_view: Option<compare_view::CompareView>,
    /// `:new` picker / field form and the "Send button…" list (app/add_manually.rs)
    add_manually: add_manually::AddManuallyState,
    /// A newer KAT from GitHub, and `:update` installing it (app/updates.rs)
    update: updates::UpdateState,
    /// Whether the "what's new" popup has been shown for the available update this session (so it
    /// opens once when found, not every tick). Reset when a different version is found.
    update_notes_auto_shown: bool,
}

impl App {
    /// Create a new application instance
    pub fn new() -> Result<Self> {
        let storage = Storage::new()?;

        // ── Load protocol encryption keys from embedded keystore ─────────
        crate::protocols::keys::load_keystore_from_embedded();
        // ── … plus the user's KeeLoq keys (Flipper `keeloq_mfcodes_user` format), if present ──
        let user_keystore_msg = crate::keystore::load_user_keystore(storage.config_dir());
        // ── … and the HiTag2 keys saved per remote (Flipper-ARF's `hitag2_keys.txt`), if any ──
        let hitag2_keys_msg = crate::protocols::hitag2_keys::load(storage.config_dir());
        // ── … and the user's recovered FAAC SLH seeds (`faac_slh_seeds`), if any, so learned gate remotes decode + replay ──
        let faac_slh_seeds_msg = crate::keystore::load_faac_slh_seeds(storage.config_dir());
        // ── … and the user's JLR car keys (`jlr_keys`), if any, for Ford V1 (JLR) decipher ──
        let jlr_keys_msg = crate::keystore::load_jlr_keys(storage.config_dir());
        // ── … and the user's Audi BCM2 car keys (`audi_bcm2_keys`), if any, for the Audi V3 encoder ──
        let audi_bcm2_keys_msg = crate::keystore::load_audi_bcm2_keys(storage.config_dir());
        // ── … and the user's BMW/Mini CAS3 fob secrets (`bmw_cas3_keys`), if any, for BMW/Mini V3 verify/encode ──
        let bmw_cas3_keys_msg = crate::keystore::load_bmw_cas3_keys(storage.config_dir());
        // ── … and the user's BMW CAS4 master keys (`bmw_cas4_keys`), if any (CAS4 remote work, still in progress) ──
        let bmw_cas4_keys_msg = crate::keystore::load_bmw_cas4_keys(storage.config_dir());
        // ── … and the PSA older-code key (`psa_bsi_key`), if any, for the issue #6 two-button remotes ──
        let psa_bsi_key_msg = crate::keystore::load_psa_bsi_key(storage.config_dir());
        // ── … and the PSA 2-Button cipher key (`psa_2button_key`), if any (Valeo flip key; no built-in) ──
        let psa_2button_key_msg = crate::keystore::load_psa_2button_key(storage.config_dir());
        // ── … and the per-remote user tags (`remote_tags.txt`), e.g. a Nissan-tagged Fiat V1 remote ──
        let remote_tags_msg = crate::protocols::remote_tags::load(storage.config_dir());

        let mut protocols = ProtocolRegistry::new();
        protocols.set_auto_key_search(storage.config.autobf);
        let (radio_event_tx, radio_event_rx) = mpsc::channel();

        // The radios (config `device`: every HackRF, RTL-SDR, Flipper Zero and SoapySDR radio found, app/radios.rs);
        // keep why each kind could not be used (no-device popup, `:radios`).
        let (radios, radio_problems) = radios::open_radios(&storage.config);
        let radio_open_error = (radios.is_empty() && !radio_problems.is_empty()).then(|| radio_problems.join(" · "));
        let tx_radio = radios::choose_tx(
            &radios.iter().map(|r| &r.found).collect::<Vec<_>>(),
            storage.config.tx_radio.as_ref(),
        );
        for r in &radios {
            tracing::info!("Radio {}: {} ({})", r.name, r.found.identity(), crate::radio::hopper::format_mhz(r.tuning.frequency));
        }
        if !radios.is_empty() {
            for p in &radio_problems {
                tracing::info!("Not in use: {p}");
            }
        }
        let device_detected = !radios.is_empty();

        // Captures start empty; the saved session (if any) is offered for restore, then the
        // .fob/.sub files of the import folder (see app/persistence.rs).
        let captures: Vec<Capture> = Vec::new();
        let next_capture_id = 1u32;

        // Without a radio, `:freq` and the gains keep the config's defaults.
        let offline_tuning = Tuning::defaults(&storage.config);
        let (tx_vga_gain, tx_amp) = (storage.config.tx_vga_gain.min(tx::TX_VGA_MAX), storage.config.tx_amp);

        // Recursively scan import directory for .fob and .sub at startup (separate from export dir)
        let pending_fob_files =
            crate::export::scan_import_files_recursive(storage.import_dir());
        let initial_mode = if !device_detected {
            InputMode::HackRfNotDetected
        } else if !pending_fob_files.is_empty() {
            tracing::info!(
                "Found {} importable file(s) in import dir (recursive)",
                pending_fob_files.len()
            );
            InputMode::StartupImport
        } else {
            InputMode::Normal
        };

        let mut app = Self {
            input_mode: initial_mode,
            command_input: String::new(),
            command_history: Default::default(),
            captures,
            selected_capture: None,
            list_view: ListView::default(),
            captures_table_offset: std::cell::Cell::new(0),
            last_error: None,
            status_message: None,
            signal_menu_index: 0,
            overlay_scroll: 0,
            flipper_overview: String::new(),
            overlay_scroll_max: std::cell::Cell::new(0),
            overlay_page_rows: std::cell::Cell::new(10),
            list_page_rows: std::cell::Cell::new(10),
            input: input::InputState::default(),
            settings_field_index: 0,
            settings_value_index: 0,
            next_capture_id,
            storage,
            protocols,
            radios,
            selected_radio: 0,
            tx_radio,
            offline_tuning,
            radio_problems,
            recent_tx: Vec::new(),
            radio_event_rx,
            radio_event_tx,
            rx: rx::RxExtras::new(),
            quit_requested: false,
            pending_fob_files,
            export_capture_id: None,
            export_filename: String::new(),
            export_name_suffix: None,
            export_format: None,
            fob_meta_year: String::new(),
            fob_meta_make: String::new(),
            fob_meta_model: String::new(),
            fob_meta_region: String::new(),
            fob_meta_command: String::new(),
            fob_meta_notes: String::new(),
            capture_meta_year: String::new(),
            capture_meta_make: String::new(),
            capture_meta_model: String::new(),
            capture_meta_region: String::new(),
            capture_meta_command: String::new(),
            capture_meta_capture_id: None,
            pending_transmit_queue: tx::TransmitQueue::new(),
            tx_vga_gain,
            tx_amp,
            pending_transmit_restore: None,
            psa_recover_job: None,
            auto_bf: auto_bf::AutoBf::default(),
            keeloq_bf_job: None,
            hitag2_bf_job: None,
            jlr_bf_job: None,
            faac_bf_job: None,
            hitag2_offer_memo: std::cell::Cell::new(None),
            hitag2_key_memo: std::cell::Cell::new(None),
            hitag2_key_report: None,
            hitag2_key_report_due: false,
            hitag2_refit_watermark: 0,
            hitag2_refit_failed: std::collections::HashSet::new(),
            hitag2_refit_failed_gen: 0,
            load_browser_cwd: PathBuf::new(),
            load_browser_selected: 0,
            load_browser_scroll: 0,
            load_browser_entries: Vec::new(),
            session: persistence::SessionState::default(),
            saved_fobs: fob_matching::SavedFobState::default(),
            analyze_view: None,
            compare_view: None,
            radio_open_error,
            add_manually: add_manually::AddManuallyState::default(),
            update: updates::UpdateState::default(),
            update_notes_auto_shown: false,
        };
        if let Some(why) = &app.radio_open_error {
            tracing::warn!("No radio: {why}");
        }
        // Saved-session restore prompt, session writer, saved-fob index (app/persistence.rs).
        app.init_app_extensions();
        for msg in [user_keystore_msg, hitag2_keys_msg, faac_slh_seeds_msg, jlr_keys_msg, audi_bcm2_keys_msg, bmw_cas3_keys_msg, bmw_cas4_keys_msg, psa_bsi_key_msg, psa_2button_key_msg, remote_tags_msg].into_iter().flatten() {
            tracing::info!("{msg}");
            app.status_message.get_or_insert(msg);
        }
        // config.ini problems (logged by Storage, all kept in `storage.warnings`): the first one
        // in the status line, so a typo does not go unnoticed.
        if let Some(first) = app.storage.warnings.first() {
            let more = app.storage.warnings.len() - 1;
            let msg = if more == 0 { first.clone() } else { format!("{first} (+{more} more in kat.log)") };
            app.last_error.get_or_insert(msg);
        }
        Ok(app)
    }

    /// Display name of the selected radio's kind, if any (e.g. "HackRF", "RTL-SDR (RX only)"): the
    /// header with one radio.
    pub fn radio_device_name(&self) -> Option<&'static str> {
        self.selected().map(|r| r.device.display_name())
    }

    /// True if a radio here transmits (a HackRF or a Flipper; an RTL-SDR is receive-only).
    #[allow(dead_code)]
    pub fn can_transmit(&self) -> bool {
        self.tx_radio().is_some()
    }

    /// The settings bar's tabs: with several radios a Radio tab first (which radio the others
    /// set), then the settings the selected radio has (a Flipper has only its frequency, an
    /// RTL-SDR one gain: the tabs used to offer a HackRF's for every radio, and setting them
    /// reported success), and the TX power when the radio that transmits uses it.
    pub fn settings_fields(&self) -> Vec<SettingsField> {
        let mut fields = Vec::new();
        if self.several_radios() {
            fields.push(SettingsField::Radio);
        }
        fields.push(SettingsField::Freq);
        fields.extend_from_slice(radios::kind_settings(self.selected().map(Radio::kind)));
        if self.tx_power_applies() {
            fields.push(SettingsField::TxPower);
        }
        fields
    }

    /// Select the next capture in the list (as shown: its filter and sort)
    pub fn next_capture(&mut self) {
        self.step_capture(1);
    }

    /// Select the previous capture in the list
    pub fn previous_capture(&mut self) {
        self.step_capture(-1);
    }

    /// One row down or up; the first row when nothing is selected.
    fn step_capture(&mut self, delta: isize) {
        let view = self.visible_captures();
        let delta = if self.selected_capture.is_some() { delta } else { 0 };
        if let Some(at) = list_view::moved(&view, self.selected_capture, delta) {
            self.selected_capture = Some(at);
        }
    }

    /// `r`: start or stop receiving on the selected radio.
    pub fn toggle_receiving(&mut self) -> Result<()> {
        // Clear any previous error when user takes action
        self.last_error = None;
        match self.selected_radio() {
            Some(i) => self.toggle_radio(i),
            None => {
                self.last_error = Some(radios::NO_RADIO.to_string());
                Ok(())
            }
        }
    }

    /// Execute a command
    pub fn execute_command(&mut self, command: &str) -> Result<()> {
        // The command word in any case (`:FREQ 315` used to be an unknown command), with or
        // without a `:` typed after the prompt's own.
        let (typed, rest) = input::split_command(command);
        if typed.is_empty() {
            return Ok(());
        }
        let word = typed.to_ascii_lowercase();
        let args: Vec<&str> = rest.split_whitespace().collect();
        // The ID list of `:lock`, `:replay` … ("2", "1-3, 7", "4 5"), if one was given.
        let id_spec = (!args.is_empty()).then(|| args.join(" "));

        self.last_error = None;
        self.status_message = None;

        match word.as_str() {
            // Asks first while a key search, IQ file, recording or transmit queue runs.
            "q" | "quit" | "exit" | "x" | "wq" => self.quit_requested = self.request_quit(),
            // Without asking.
            "q!" | "quit!" | "exit!" => self.quit_requested = true,
            "freq" => {
                // "433.92", "433.92M", "433.92 MHz", "433920000", "433920000Hz" (any case)
                match crate::radio::iq_file::parse_frequency_arg(&args.join(" ")) {
                    Some(hz) => self.set_frequency(hz)?,
                    None => {
                        self.last_error = Some("Usage: :freq <MHz> (e.g. 433.92; 300–928 MHz)".to_string());
                    }
                }
            }
            "iq" => self.cmd_iq(&args)?,
            // What the list shows, and in which order (app/list_view.rs)
            "filter" => self.filter_command(rest),
            "sort" => self.sort_command(&args),
            "radios" => self.cmd_radios(),
            "radio" => self.cmd_radio(&args),
            "txradio" => self.cmd_txradio(&args),
            "flipper" => self.cmd_flipper(&args),
            "record" | "rec" => self.cmd_record(&args)?,
            "hop" => self.cmd_hop(&args)?,
            "unlock" => self.transmit_command(id_spec, ButtonCommand::Unlock)?,
            "lock" => self.transmit_command(id_spec, ButtonCommand::Lock)?,
            "trunk" => self.transmit_command(id_spec, ButtonCommand::Trunk)?,
            "panic" => self.transmit_command(id_spec, ButtonCommand::Panic)?,
            "license" | "licence" => {
                self.input_mode = InputMode::License;
                self.overlay_scroll = 0;
            }
            "credits" => {
                self.input_mode = InputMode::Credits;
                self.overlay_scroll = 0;
            }
            "help" | "h" | "?" => self.open_help(),
            "load" => {
                // The rest of the line as typed, so file names with spaces and capitals work.
                if rest.is_empty() {
                    self.open_load_browser()?;
                } else {
                    self.load_path(rest)?;
                }
            }
            "new" => self.new_remote_command(&args),
            "delete" | "del" => {
                // An ID list like :replay's; `all` asks first (app/input.rs).
                match id_spec.as_deref() {
                    None => {
                        self.last_error = Some("Usage: :delete <ID> (e.g. 4, 1-3, 1,5) or :delete all".to_string());
                    }
                    Some(spec) if spec.eq_ignore_ascii_case("all") => self.request_delete_all(),
                    Some(spec) => self.delete_capture(spec)?,
                }
            }
            // `:timing` is the report's old name.
            "analyze" | "analyse" | "timing" => {
                self.analyze_command(args.first().copied());
            }
            // The IDs in the order given; a `/` between them makes groups (`1-5 / 6-10`).
            "compare" | "cmp" => {
                self.compare_command(id_spec.as_deref());
            }
            "klbf" => {
                self.klbf_command(&args);
            }
            "clear" => {
                self.request_clear();
            }
            "replay" => match id_spec.as_deref() {
                Some(spec) => self.transmit_id_list(spec, None)?,
                None => self.last_error = Some("Usage: :replay <ID> (e.g. 1, 1,3,5, 1-5)".to_string()),
            },
            "lna" => self.gain_command(SettingsField::Lna, &args)?,
            "vga" => self.gain_command(SettingsField::Vga, &args)?,
            "amp" => match args.first().map(|a| a.to_ascii_lowercase()).as_deref() {
                // Toggle if no argument
                None => self.toggle_amp()?,
                Some("on" | "1" | "true") => self.set_amp(true)?,
                Some("off" | "0" | "false") => self.set_amp(false)?,
                Some(_) => self.last_error = Some("Usage: :amp [on|off]".to_string()),
            },
            "txpower" => self.txpower_command(&args),
            "update" => self.update_command(&args),
            "whatsnew" | "changelog" => self.show_update_notes(),
            _ => {
                self.last_error = Some(format!("Unknown command: {typed} (:help lists commands)"));
            }
        }

        Ok(())
    }

    /// Set the receive frequency
    fn set_frequency(&mut self, hz: u32) -> Result<()> {
        // Validate frequency range (common keyfob frequencies)
        if !(300_000_000..=928_000_000).contains(&hz) {
            self.last_error = Some(format!(
                "{} MHz is out of range: KAT receives 300–928 MHz (e.g. :freq 433.92)",
                crate::radio::hopper::format_mhz(hz)
            ));
            return Ok(());
        }

        let Some(i) = self.selected_radio() else {
            self.offline_tuning.frequency = hz;
            self.status_message = Some(format!("Frequency set to {} MHz", crate::radio::hopper::format_mhz(hz)));
            return Ok(());
        };
        let several = self.several_radios();
        let radio = &mut self.radios[i];
        // One frequency picked: hopping stops, also when it is the one hopping was started from (which
        // `poll_rx` cannot tell from no change: the radio hopped on under "Frequency set to …").
        if std::mem::take(&mut radio.hop.enabled) {
            radio.device.set_hopping(None);
        }
        radio.tuning.frequency = hz;
        // If receiving, restart receiver so the new frequency takes effect
        if radio.state == RadioState::Receiving {
            radio.device.stop_receiving()?;
            // A radio may refuse the new frequency (a Flipper's CC1101 has gaps in 300–928 MHz):
            // then it is not receiving, and the header must not say RX.
            if let Err(e) = radio.device.start_receiving(hz) {
                radio.state = RadioState::Idle;
                radio.last_error = Some(format!("{e:#}"));
                return Err(e.context(radio.name.clone()));
            }
        } else {
            radio.device.set_frequency(hz)?;
        }
        let on = if several { format!(" on {}", radio.name) } else { String::new() };
        let note = rx::not_heard_note(&radio.device, &[hz]).map(|n| format!(". {n}")).unwrap_or_default();
        self.status_message = Some(format!("Frequency set to {} MHz{on}{note}", crate::radio::hopper::format_mhz(hz)));
        Ok(())
    }

    /// " on RTL-SDR 2" with several radios: the radio a setting was changed on.
    fn on_selected(&self) -> String {
        match self.selected() {
            Some(radio) if self.several_radios() => format!(" on {}", radio.name),
            _ => String::new(),
        }
    }

    /// Why the selected radio has no such setting (app/radios.rs); None when it has one, and
    /// without a radio (the settings are kept as a HackRF's).
    fn missing_setting(&self, field: SettingsField) -> Option<String> {
        let radio = self.selected()?;
        radios::missing_setting(radio.kind(), &radio.name, field)
    }

    /// `:lna <dB>` / `:vga <dB>` ("16", "16dB", "16 dB") on the selected radio.
    fn gain_command(&mut self, field: SettingsField, args: &[&str]) -> Result<()> {
        let gain = args.first().and_then(|a| a.to_ascii_lowercase().trim_end_matches("db").parse::<u32>().ok());
        match (field, gain) {
            (SettingsField::Lna, Some(gain)) => return self.set_lna_gain(gain),
            (_, Some(gain)) => return self.set_vga_gain(gain),
            _ => {}
        }
        // No gain given: say how, unless the radio has no such setting at all.
        self.last_error = Some(self.missing_setting(field).unwrap_or_else(|| match field {
            SettingsField::Lna => "Usage: :lna <0-40> (dB, in 8 dB steps)".to_string(),
            _ => "Usage: :vga <0-62> (dB, even numbers)".to_string(),
        }));
        Ok(())
    }

    /// Set the LNA gain: 0-40 dB in 8 dB steps. A value in between goes down to the step below,
    /// as libhackrf does, and the message says so ("LNA gain set to 16 dB" after `:lna 20`
    /// looked like a typo ignored).
    fn set_lna_gain(&mut self, gain: u32) -> Result<()> {
        if let Some(why) = self.missing_setting(SettingsField::Lna) {
            self.last_error = Some(why);
            return Ok(());
        }
        if gain > 40 {
            self.last_error = Some("LNA gain must be 0-40 dB".to_string());
            return Ok(());
        }
        let set = (gain / 8) * 8;
        self.tuning_mut().lna_gain = set;

        if let Some(radio) = self.selected_mut() {
            radio.device.set_lna_gain(set)?;
        }

        let steps = if set == gain { "" } else { " (8 dB steps)" };
        self.status_message = Some(format!("LNA gain set to {set} dB{}{steps}", self.on_selected()));
        Ok(())
    }

    /// Set the VGA gain: 0-62 dB in 2 dB steps (an odd value goes down to the even one below, as
    /// libhackrf does). It is an RTL-SDR's one gain: its tuner takes its next gain step from
    /// there (it has about 50 dB).
    fn set_vga_gain(&mut self, gain: u32) -> Result<()> {
        if let Some(why) = self.missing_setting(SettingsField::Vga) {
            self.last_error = Some(why);
            return Ok(());
        }
        let one_gain = self.selected().is_some_and(|r| r.kind() == crate::radio::devices::RadioKind::RtlSdr);
        let name = if one_gain { "Gain" } else { "VGA gain" };
        if gain > 62 {
            self.last_error = Some(format!("{name} must be 0-62 dB"));
            return Ok(());
        }
        let set = (gain / 2) * 2;
        self.tuning_mut().vga_gain = set;

        if let Some(radio) = self.selected_mut() {
            radio.device.set_vga_gain(set)?;
        }

        let steps = if set == gain { "" } else { " (2 dB steps)" };
        self.status_message = Some(format!("{name} set to {set} dB{}{steps}", self.on_selected()));
        Ok(())
    }

    /// Toggle amplifier
    fn toggle_amp(&mut self) -> Result<()> {
        self.set_amp(!self.tuning().amp)
    }

    /// Set amplifier state
    fn set_amp(&mut self, enabled: bool) -> Result<()> {
        if let Some(why) = self.missing_setting(SettingsField::Amp) {
            self.last_error = Some(why);
            return Ok(());
        }
        self.tuning_mut().amp = enabled;

        if let Some(radio) = self.selected_mut() {
            radio.device.set_amp_enable(enabled)?;
        }

        self.status_message =
            Some(format!("Amp {}{}", if enabled { "enabled" } else { "disabled" }, self.on_selected()));
        Ok(())
    }

    /// Transmit a command for one or more captures. ID spec: "1", "1, 3, 5", "1-5", or mixed
    /// (app/input.rs).
    fn transmit_command(&mut self, id_spec: Option<String>, command: ButtonCommand) -> Result<()> {
        let id_spec = match id_spec.as_deref() {
            Some(s) if !s.is_empty() => s,
            _ => {
                let name = format!("{:?}", command).to_lowercase();
                self.last_error = Some(format!("Usage: :{} <ID> (e.g. 1, 1,3,5, 1-5)", name));
                return Ok(());
            }
        };
        self.transmit_id_list(id_spec, Some(command))
    }

    /// Transmit a command for a single capture by ID.
    fn transmit_one_command(&mut self, id: u32, command: ButtonCommand) -> Result<()> {
        use crate::protocols::DecodedSignal;

        if !self.transmit_allowed() {
            return Ok(());
        }

        // As the presses queued before it leave it (app/tx.rs): a rolling code never goes out twice.
        let capture = match self.captures.iter().find(|c| c.id == id) {
            Some(c) => tx::capture_as_queued(&self.pending_transmit_queue, c),
            None => {
                self.last_error = Some(format!("Capture #{:02} not found", id));
                return Ok(());
            }
        };

        if capture.protocol.is_none() {
            self.last_error = Some("Cannot transmit: unknown protocol".to_string());
            return Ok(());
        }

        let protocol_name = capture.protocol.as_ref().unwrap();
        let protocol = match self.protocols.get(protocol_name) {
            Some(p) => p,
            None => {
                self.last_error = Some(format!("Protocol {} not supported for encoding", protocol_name));
                return Ok(());
            }
        };

        if !protocol.supports_encoding() {
            self.last_error = Some(receive_only_reason(protocol_name));
            return Ok(());
        }
        if let Some(why) = no_encoder_refusal(&capture) {
            self.last_error = Some(why);
            return Ok(());
        }
        // A remote KAT can only replay: its encoder would send the captured press, not this button.
        if let Some(why) = replay_only_refusal(&capture) {
            self.last_error = Some(why);
            return Ok(());
        }

        // Create a DecodedSignal from the capture (with its display name: KeeLoq encodes with the
        // manufacturer it names, as Flipper-ARF does with a key file's `Manufacture`)
        let decoded = DecodedSignal {
            serial: capture.serial,
            button: capture.button,
            counter: capture.counter,
            crc_valid: capture.crc_valid,
            data: capture.data,
            data_count_bit: capture.data_count_bit,
            encoder_capable: true,
            extra: capture.data_extra,
            protocol_display_name: capture.protocol.clone(),
        };

        // Generate the signal with the new button: the reference's copies, or the key file's `Repeat`
        let button_code = command.code();
        let signal = match crate::protocols::transmission(protocol, &decoded, Some(button_code), capture.key_repeat, capture.tx_clock(protocol, &decoded)) {
            Some(s) => s,
            None => {
                self.last_error = Some(tx_failure(capture.key_repeat, "Failed to encode signal"));
                return Ok(());
            }
        };

        let (preset, modulation) = capture.tx_preset();
        let sent = self.tx_sent_frame(id, protocol_name, &decoded, Some(button_code), &signal);
        // A command the remote has no button for: its encoder keeps the captured one. "TX Panic" on a
        // captured Unlock sent a fresh Unlock, and said "Transmitted Panic".
        use crate::protocols::OtherButton;
        let what = match sent.as_ref().and_then(|s| crate::protocols::other_button(protocol_name, button_code, &decoded, s)) {
            Some(OtherButton::Named(name)) => {
                self.last_error = Some(format!("Not sent: KAT knows no {command:?} button of {protocol_name} (it would send {name})"));
                return Ok(());
            }
            // The captured button has no name: it is sent, and called what it is.
            Some(OtherButton::Captured(code)) => {
                let code = code.map_or_else(String::new, |c| format!(" (0x{c:X})"));
                format!("the captured button{code}, as KAT does not know {protocol_name}'s {command:?},")
            }
            None => format!("{command:?}"),
        };
        // A rolling code's capture advances to the frame sent once it went out (app/tx.rs).
        let advance = self.tx_advance(id, protocol_name, &decoded, sent);
        self.queue_transmit_advancing(signal, capture.heard_frequency(), modulation, advance);
        self.status_message = Some(format!(
            "Transmitted {} for #{:02} ({}, {}){}",
            what,
            id,
            modulation,
            preset.label(),
            heard_note(&capture)
        ));
        Ok(())
    }

    /// Replay a capture by re-transmitting its raw level/duration pairs (no re-encoding).
    pub fn replay_capture(&mut self, id: u32) -> Result<()> {
        if !self.transmit_allowed() {
            return Ok(());
        }

        let capture = match self.captures.iter().find(|c| c.id == id) {
            Some(c) => c,
            None => {
                self.last_error = Some(format!("Capture #{:02} not found", id));
                return Ok(());
            }
        };

        // Without recorded pulses (a key file), Replay works only for a remote KAT can only replay:
        // its encoder rebuilds the captured frame.
        let (signal, what) = if capture.raw_pairs.is_empty() {
            match replay_from_fields(&self.protocols, capture) {
                Some(signal) => (signal, "the captured frame, rebuilt from its fields".to_string()),
                None => {
                    self.last_error = Some("No raw signal to replay (capture has no level/duration data)".to_string());
                    return Ok(());
                }
            }
        } else {
            let signal: Vec<LevelDuration> = capture
                .raw_pairs
                .iter()
                .map(|p| LevelDuration::new(p.level, p.duration_us))
                .collect();
            let pairs = format!("{} pairs", signal.len());
            (signal, pairs)
        };
        let frequency = capture.heard_frequency();
        let (preset, modulation) = capture.tx_preset();
        let at = heard_note(capture);

        self.queue_transmit(signal, frequency, modulation);
        self.status_message = Some(format!(
            "Replayed #{:02} ({}, {}, {}){}",
            id,
            what,
            modulation,
            preset.label(),
            at
        ));
        Ok(())
    }

    /// Transmit the next KeeLoq rolling code for a barrier/alarm capture (same button, counter+1).
    pub fn transmit_next_code(&mut self, id: u32) -> Result<()> {
        self.transmit_button(id, None)
    }

    /// Transmit the next code of a capture with one of its protocol's native buttons (`None`: the
    /// captured button): the protocol's encoder with that button (counter + 1 for rolling codes,
    /// kept on the capture once sent, so the next press sends the code after).
    pub fn transmit_button(&mut self, id: u32, native_button: Option<u8>) -> Result<()> {
        use crate::protocols::DecodedSignal;

        if !self.transmit_allowed() {
            return Ok(());
        }

        // As the presses queued before it leave it (app/tx.rs): a rolling code never goes out twice.
        let capture = match self.captures.iter().find(|c| c.id == id) {
            Some(c) => tx::capture_as_queued(&self.pending_transmit_queue, c),
            None => {
                self.last_error = Some(format!("Capture #{:02} not found", id));
                return Ok(());
            }
        };

        if capture.protocol.is_none() {
            self.last_error = Some("Cannot transmit: unknown protocol".to_string());
            return Ok(());
        }

        let protocol_name = capture.protocol.as_ref().unwrap();
        let protocol = match self.protocols.get(protocol_name) {
            Some(p) => p,
            None => {
                self.last_error = Some(format!("Protocol {} not supported for encoding", protocol_name));
                return Ok(());
            }
        };

        if !protocol.supports_encoding() {
            self.last_error = Some(receive_only_reason(protocol_name));
            return Ok(());
        }
        if let Some(why) = no_encoder_refusal(&capture) {
            self.last_error = Some(why);
            return Ok(());
        }
        // A remote KAT can only replay: its encoder would send the captured press, not a new one.
        if let Some(why) = replay_only_refusal(&capture) {
            self.last_error = Some(why);
            return Ok(());
        }

        let button = native_button.or(capture.button).unwrap_or(0);
        let decoded = DecodedSignal {
            serial: capture.serial,
            button: capture.button,
            counter: capture.counter,
            crc_valid: capture.crc_valid,
            data: capture.data,
            data_count_bit: capture.data_count_bit,
            encoder_capable: true,
            extra: capture.data_extra,
            protocol_display_name: capture.protocol.clone(),
        };

        // "Send next code" (no native button chosen): the encoder's own next code of the captured
        // button, which it can tell from a generic command (`encode_next`).
        let clock = capture.tx_clock(protocol, &decoded);
        let built = match native_button {
            // "Send button…": a chosen native button (Fiat V1's Close/Trunk/Lock/Unlock), signed
            // straight by the encoder rather than read as a generic command code.
            Some(b) => crate::protocols::transmission_native(protocol, &decoded, b, capture.key_repeat, clock),
            // "Send next code": the captured button's next rolling code.
            None => crate::protocols::transmission(protocol, &decoded, None, capture.key_repeat, clock),
        };
        let signal = match built {
            Some(s) => s,
            None => {
                self.last_error = Some(tx_failure(capture.key_repeat, "Failed to encode next code"));
                return Ok(());
            }
        };

        let (preset, modulation) = capture.tx_preset();
        // "Send next code" (no button chosen) records the frame `encode_next` built.
        let frame = self.tx_sent_frame(id, protocol_name, &decoded, native_button, &signal);
        let advance = self.tx_advance(id, protocol_name, &decoded, frame);
        // The button the frame sent carries (a BF2 PSA remote's held capture goes out as a new
        // press), named as the remote's frame type numbers it (`capture_button_name`).
        let sent = advance.as_ref().and_then(|(_, s)| s.button).unwrap_or(button);
        self.queue_transmit_advancing(signal, capture.heard_frequency(), modulation, advance);
        let what = if native_button.is_some() { "Sent" } else { "Sent next code," };
        let label = crate::protocols::capture_button_name(protocol_name, sent, capture.data, capture.data_extra, capture.serial)
            .unwrap_or_else(|| crate::protocols::gate_buttons::button_label(protocol_name, sent));
        self.status_message = Some(format!(
            "{} {} (0x{:02X}) for #{:02} ({}, {}){}",
            what,
            label,
            sent,
            id,
            modulation,
            preset.label(),
            heard_note(&capture)
        ));
        Ok(())
    }

    /// `d`: delete the selected capture (`u` brings it back). Without one it says so.
    pub fn delete_selected_capture(&mut self) -> Result<()> {
        match self.selected_id() {
            Some(id) => self.delete_capture(&id.to_string()),
            None => Ok(()),
        }
    }

    /// True if a capture with the same protocol, data, serial, and button already exists.
    /// Unknown signals (no protocol) are never treated as duplicates so they can be kept for research.
    fn capture_duplicate_of_existing(&self, capture: &Capture) -> bool {
        files::is_duplicate(&self.captures, capture)
    }

    /// Process pending radio events
    pub fn process_radio_events(&mut self) -> Result<()> {
        self.poll_psa_key_recovery();
        self.poll_keeloq_key_recovery();
        self.poll_hitag2_key_recovery();
        self.poll_jlr_key_recovery();
        self.poll_faac_seed_recovery();
        self.auto_bf_tick();
        // Each radio's level, captures and stopped receivers (app/radios.rs), then the IQ files'.
        self.poll_radios();
        while let Ok(event) = self.radio_event_rx.try_recv() {
            match event {
                RadioEvent::SignalCaptured(capture) => self.add_received_signal(capture, None),
                RadioEvent::Error(e) => self.last_error = Some(e),
                RadioEvent::Notice(text) => self.status_message = Some(text),
                RadioEvent::StateChanged(_) => {}
            }
        }
        // Saved-fob matching of new captures + session autosave (app/persistence.rs).
        self.poll_app_extensions();
        Ok(())
    }

    // -- Signal Action Menu helpers --

    /// Signal actions shown in the menu. With HackRF: Replay always; Lock/Unlock/Trunk/Panic only when
    /// the selected capture is encoder-capable and not a barrier/gate/garage or alarm (KeeLoq barrier
    /// and alarm protocols get Replay + export + delete only). Without TX (e.g. RTL-SDR): only export and delete.
    pub fn available_signal_actions(&self) -> Vec<SignalAction> {
        // No capture to act on (the menu's capture was deleted): nothing to offer.
        if self.signal_menu_capture().is_none() {
            return Vec::new();
        }
        let mut actions = self.signal_actions_base();
        self.adjust_signal_actions(&mut actions);
        self.add_send_button_action(&mut actions);
        self.add_remote_tag_action(&mut actions);
        if let Some(action) = self.key_recovery_action() {
            actions.insert(0, action);
        }
        actions
    }

    /// Offer "Tag as Nissan (Renault-Alliance)" on a Fiat V1 capture whose UID is not tagged, or
    /// "Clear Nissan tag" when it is: a Nissan Qashqai (and its Alliance siblings) decodes as Fiat
    /// V1 and cannot be told apart on air (`protocols/remote_tags.rs`), so the user confirms it.
    fn add_remote_tag_action(&self, actions: &mut Vec<SignalAction>) {
        let Some(c) = self.signal_menu_capture() else { return };
        if c.protocol_name() != "Fiat V1" {
            return;
        }
        let Some(uid) = c.serial else { return };
        if uid == 0 || uid == u32::MAX {
            return;
        }
        if crate::protocols::remote_tags::tag_of(uid).is_some() {
            actions.push(SignalAction::ClearRemoteTag);
        } else {
            actions.push(SignalAction::TagNissan);
        }
    }

    /// "Recover key" for an undecrypted PSA (TEA) capture, a KeeLoq frame no key decrypts or a
    /// HiTag2 frame without a key, or "Cancel key recovery" while one runs for it.
    fn key_recovery_action(&self) -> Option<SignalAction> {
        let c = self.signal_menu_capture()?;
        if self.key_search_runs_for(c.id) {
            return Some(SignalAction::CancelKeyRecovery);
        }
        // A PSA search (well under a second) runs beside a long one, or waits for the PSA search
        // that runs (app/auto_bf.rs).
        if crate::protocols::psa_needs_key_search(c.protocol_name(), c.serial, c.data, c.data_extra) {
            return Some(SignalAction::RecoverKey);
        }
        if self.long_key_search_runs() {
            return None;
        }
        if Self::keeloq_bf_offered(c) {
            return Some(SignalAction::RecoverKeeloqKey);
        }
        if self.hitag2_bf_offered(c) {
            return Some(SignalAction::RecoverHitag2Key);
        }
        if self.jlr_bf_offered(c) {
            return Some(SignalAction::RecoverJlrKey);
        }
        self.faac_bf_offered(c).then_some(SignalAction::RecoverFaacSeed)
    }

    /// Whether a key search runs for capture `id` (the signal menu offers to cancel it).
    fn key_search_runs_for(&self, id: u32) -> bool {
        self.psa_recover_job.as_ref().is_some_and(|j| j.capture_id == Some(id))
            || self.keeloq_bf_job.as_ref().is_some_and(|j| j.capture_id == id)
            || self.hitag2_bf_job.as_ref().is_some_and(|j| j.capture_ids.contains(&id))
            || self.jlr_bf_job.as_ref().is_some_and(|j| j.capture_ids.contains(&id))
            || self.faac_bf_job.as_ref().is_some_and(|j| j.capture_ids.contains(&id))
    }

    fn signal_actions_base(&self) -> Vec<SignalAction> {
        let has_tx = self.tx_radio().is_some();
        let selected = self.signal_menu_capture();
        // A remote KAT can only replay (a HiTag2 key it does not know) is offered Replay, not the
        // car commands or "Send next code", which would send the captured press whatever they ask.
        let encoder_capable = selected.is_some_and(builds_codes);
        // Gate/garage/barrier remotes (and KeeLoq barrier/alarm manufacturers) get the replay /
        // next-code menu instead of the car commands.
        let is_non_car_keeloq = selected.is_some_and(|c| {
            is_keeloq_non_car(c.protocol_name())
                || crate::protocols::protocol_info(c.protocol_name())
                    .is_some_and(|i| i.category == crate::protocols::info::Category::Gate)
        });

        if !has_tx {
            return SignalAction::ALL
                .iter()
                .filter(|a| {
                    matches!(
                        a,
                        SignalAction::ExportFob
                            | SignalAction::ExportFlipper
                            | SignalAction::Analyze
                            | SignalAction::Delete
                    )
                })
                .copied()
                .collect();
        }

        // Barrier/gate/garage or alarm: Replay, Send next code (encoder next rolling code), export + delete
        if encoder_capable && is_non_car_keeloq {
            return vec![
                SignalAction::Replay,
                SignalAction::SendNextCode,
                SignalAction::ExportFob,
                SignalAction::ExportFlipper,
                SignalAction::Analyze,
                SignalAction::Delete,
            ];
        }

        if encoder_capable {
            SignalAction::ALL.to_vec()
        } else {
            // Unknown or decoded-only: only Replay + export + delete (no TX Lock/Unlock/Trunk/Panic)
            SignalAction::ALL
                .iter()
                .filter(|a| {
                    !matches!(
                        a,
                        SignalAction::Lock
                            | SignalAction::Unlock
                            | SignalAction::Trunk
                            | SignalAction::Panic
                    )
                })
                .copied()
                .collect()
        }
    }

    /// Execute the highlighted signal action on the menu's capture
    pub fn execute_signal_action(&mut self) -> Result<()> {
        // A new action: the previous message goes.
        self.clear_messages();
        // The highlighted action left the list (a key search ended, say): run nothing until the
        // user picks a row again; the row now at the top can be Replay.
        if self.signal_menu_disarmed() {
            self.status_message = Some("The highlighted action is gone; choose one with ↑ / ↓".to_string());
            return Ok(());
        }
        // The row on screen, which follows its action when the list changes (sync_signal_menu);
        // never clamped onto another row (that landed on "Delete Signal").
        let Some(action) = self.available_signal_actions().get(self.signal_menu_index).copied() else {
            return Ok(());
        };
        let capture_id = match self.signal_menu_capture() {
            Some(c) => c.id,
            None => {
                self.last_error = Some("No capture selected".to_string());
                return Ok(());
            }
        };

        match action {
            SignalAction::Replay => {
                self.replay_capture(capture_id)?;
            }
            SignalAction::SendNextCode => {
                self.transmit_next_code(capture_id)?;
            }
            SignalAction::SendButton => {
                self.open_send_button_menu(capture_id);
            }
            SignalAction::Lock => {
                self.transmit_command(Some(capture_id.to_string()), ButtonCommand::Lock)?;
            }
            SignalAction::Unlock => {
                self.transmit_command(Some(capture_id.to_string()), ButtonCommand::Unlock)?;
            }
            SignalAction::Trunk => {
                self.transmit_command(Some(capture_id.to_string()), ButtonCommand::Trunk)?;
            }
            SignalAction::Panic => {
                self.transmit_command(Some(capture_id.to_string()), ButtonCommand::Panic)?;
            }
            SignalAction::ExportFob => {
                self.export_fob(capture_id)?;
            }
            SignalAction::ExportFlipper => {
                self.export_flipper(capture_id)?;
            }
            SignalAction::ExportFlipperKey => {
                self.export_flipper_key(capture_id)?;
            }
            SignalAction::Analyze => {
                self.open_analysis(capture_id);
            }
            SignalAction::Delete => {
                let id_str = capture_id.to_string();
                self.delete_capture(&id_str)?;
            }
            SignalAction::RecoverKey => {
                self.start_psa_key_recovery(capture_id);
            }
            SignalAction::RecoverKeeloqKey => {
                self.start_keeloq_key_recovery(capture_id, None);
            }
            SignalAction::RecoverHitag2Key => {
                self.start_hitag2_key_recovery(capture_id);
            }
            SignalAction::RecoverJlrKey => {
                self.start_jlr_key_recovery(capture_id);
            }
            SignalAction::RecoverFaacSeed => {
                self.start_faac_seed_recovery(capture_id);
            }
            SignalAction::CancelKeyRecovery => {
                // The search that runs for this capture (an autobf PSA search may run beside a
                // long one).
                if self.faac_bf_job.as_ref().is_some_and(|j| j.capture_ids.contains(&capture_id)) {
                    self.cancel_faac_seed_recovery();
                } else if self.jlr_bf_job.as_ref().is_some_and(|j| j.capture_ids.contains(&capture_id)) {
                    self.cancel_jlr_key_recovery();
                } else if self.hitag2_bf_job.as_ref().is_some_and(|j| j.capture_ids.contains(&capture_id)) {
                    self.cancel_hitag2_key_recovery();
                } else if self.keeloq_bf_job.as_ref().is_some_and(|j| j.capture_id == capture_id) {
                    self.cancel_keeloq_key_recovery();
                } else if let Some(job) = &self.psa_recover_job {
                    job.ctl.cancel.store(true, Ordering::Relaxed);
                    self.status_message = Some("Cancelling key recovery…".to_string());
                }
            }
            SignalAction::TagNissan => {
                self.set_remote_tag(capture_id, Some(crate::protocols::remote_tags::RemoteTag::Nissan));
            }
            SignalAction::ClearRemoteTag => {
                self.set_remote_tag(capture_id, None);
            }
        }
        Ok(())
    }

    /// Set or clear the Nissan tag of a capture's remote (by UID), persisting it to
    /// `remote_tags.txt`. The session keeps the change even when the file cannot be written.
    fn set_remote_tag(&mut self, capture_id: u32, tag: Option<crate::protocols::remote_tags::RemoteTag>) {
        let Some(uid) = self.captures.iter().find(|c| c.id == capture_id).and_then(|c| c.serial) else {
            self.last_error = Some(format!("Capture #{capture_id:02} has no UID to tag"));
            return;
        };
        let dir = self.storage.config_dir().to_path_buf();
        match crate::protocols::remote_tags::set_tag(&dir, uid, tag) {
            Ok(_) => {
                self.status_message = Some(match tag {
                    Some(t) => format!("Remote {uid:08X} tagged as {} — buttons and key schedule now Nissan", t.make()),
                    None => format!("Remote {uid:08X} tag cleared — back to Fiat V1"),
                });
            }
            Err(e) => {
                self.last_error = Some(format!("Could not write the tag for {uid:08X}: {e} (kept for this session)"));
            }
        }
    }

    /// Start ProtoPirate's PSA TEA key brute force for a capture on a background thread (the
    /// "Recover key" action); while another PSA search runs it waits, first in line. It runs
    /// beside a long KeeLoq or HiTag2 search.
    fn start_psa_key_recovery(&mut self, id: u32) {
        let Some(capture) = self.captures.iter().find(|c| c.id == id) else {
            self.last_error = Some(format!("Capture #{:02} not found", id));
            return;
        };
        let Some(extra) = capture.data_extra else {
            self.last_error =
                Some("Capture has no key2; re-import it from its raw pairs".to_string());
            return;
        };
        if self.psa_recover_job.is_some() {
            self.queue_asked_key_search(id);
            self.status_message = Some(format!("Key recovery for #{id:02} queued"));
            return;
        }
        let data = capture.data;
        self.spawn_psa_job(data, extra, Some(id), None, false);
        // Its progress is job_status() (status bar title), not this line: rewriting the message
        // every tick wiped every other message.
        self.status_message = Some(format!("Recovering PSA key for #{:02}…", id));
    }

    /// Run the PSA key search on (`data`, `extra`) on a background thread, for listed capture
    /// `capture_id` or for an `unchecked` frame.
    fn spawn_psa_job(&mut self, data: u64, extra: u64, capture_id: Option<u32>, unchecked: Option<Box<Capture>>, auto: bool) {
        let ctl = Arc::new(PsaBruteForceControl::default());
        let worker = Arc::clone(&ctl);
        let handle = std::thread::spawn(move || psa_recover_key(data, extra, &worker));
        self.psa_recover_job = Some(PsaRecoverJob { capture_id, unchecked, auto, ctl, handle });
    }

    /// Progress of a running PSA key recovery, for [App::job_status].
    fn psa_key_recovery_progress(&self) -> Option<String> {
        let job = self.psa_recover_job.as_ref().filter(|j| !j.handle.is_finished())?;
        let done = u64::from(job.ctl.progress.load(Ordering::Relaxed));
        let pct = (done * 100 / u64::from(PSA_BRUTE_FORCE_TOTAL)).min(99);
        Some(match (job.capture_id, job.auto) {
            (Some(id), false) => format!("Recovering PSA key for #{id:02}… {pct}%"),
            (Some(id), true) => format!("Checking the PSA key of #{id:02}… {pct}%"),
            (None, _) => format!("Checking a PSA frame… {pct}%"),
        })
    }

    /// Collect the result of a running PSA key recovery (progress: [App::job_status]).
    fn poll_psa_key_recovery(&mut self) {
        let Some(job) = &self.psa_recover_job else {
            return;
        };
        if !job.handle.is_finished() {
            return;
        }
        let Some(job) = self.psa_recover_job.take() else {
            return;
        };
        let outcome = job.handle.join();
        match (job.capture_id, job.unchecked) {
            (Some(id), _) => self.psa_search_done(id, job.auto, outcome),
            (None, Some(frame)) => self.unchecked_search_done(*frame, outcome),
            (None, None) => {}
        }
    }

    /// Path relative to the import directory for display; falls back to full path if not under import_dir.
    fn path_relative_to_import(path: &std::path::Path, import_dir: &std::path::Path) -> String {
        path.strip_prefix(import_dir)
            .map(|p| p.to_string_lossy().to_string())
            .unwrap_or_else(|_| path.to_string_lossy().to_string())
    }

    /// `Year_Make_Model_Region_Command`, the name of a `.fob` export: a detail that is not set is
    /// "Unknown".
    fn export_stem(year: &str, make: &str, model: &str, region: &str, command: &str) -> String {
        let part = |text: &str| match text.trim() {
            "" | "-" => "Unknown".to_string(),
            set => set.replace(' ', "_"),
        };
        // Makes such as "Kia/Hyundai" must not turn the name into a path, and metadata typed with
        // `i` may hold characters a Flipper's FAT card refuses (the export would fail).
        files::safe_stem(&[year, make, model, region, command].map(part).join("_"))
    }

    /// Default export filename for .fob: Year_Make_Model_Region_Command (same format for all captures).
    /// Uses capture metadata when set; fallbacks: make from protocol for known, command from button_name(), else "Unknown".
    fn default_export_filename(capture: &Capture) -> String {
        let make = match capture.make.as_deref().filter(|s| !s.trim().is_empty()) {
            Some(make) => make,
            None if capture.protocol_name().eq_ignore_ascii_case("unknown") => "",
            None => capture.protocol_make(),
        };
        Self::export_stem(
            capture.year.as_deref().unwrap_or(""),
            make,
            capture.model.as_deref().unwrap_or(""),
            capture.region.as_deref().unwrap_or(""),
            capture.command.as_deref().unwrap_or_else(|| capture.button_name()),
        )
    }

    /// Start .fob export by entering filename input mode
    pub fn export_fob(&mut self, id: u32) -> Result<()> {
        if !self.captures.iter().any(|c| c.id == id) {
            self.last_error = Some(format!("Capture #{:02} not found", id));
            return Ok(());
        }

        // Pre-fill filename: Year_Make_Model_Region_Command_8HEX for all .fob exports
        let capture = self.captures.iter().find(|c| c.id == id);
        let default_name = capture
            .map(Self::default_export_filename)
            .unwrap_or_else(|| format!("capture_{}", id));
        let suffix_nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos() as u64;
        let suffix = (suffix_nanos.wrapping_add(id as u64 * 2654435761) % 0x100_000_000) as u32;
        self.export_filename = format!("{}_{:08X}", default_name, suffix);
        self.export_name_suffix = Some(format!("{suffix:08X}"));

        // Pre-fill metadata from capture if set, otherwise make from protocol
        let make = capture
            .and_then(|c| c.make.clone())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| {
                capture
                    .map(|c| c.protocol_make().to_string())
                    .unwrap_or_default()
            });
        self.export_capture_id = Some(id);
        self.export_format = Some(ExportFormat::Fob);
        self.fob_meta_year = capture
            .and_then(|c| c.year.as_ref())
            .cloned()
            .unwrap_or_default();
        self.fob_meta_make = make;
        self.fob_meta_model = capture
            .and_then(|c| c.model.as_ref())
            .cloned()
            .unwrap_or_default();
        self.fob_meta_region = capture
            .and_then(|c| c.region.as_ref())
            .cloned()
            .unwrap_or_default();
        self.fob_meta_command = capture
            .and_then(|c| c.command.clone())
            .unwrap_or_else(|| {
                let b = capture.map(|c| c.button_name().to_string()).unwrap_or_default();
                if b.is_empty() || b == "-" {
                    String::new()
                } else {
                    b
                }
            });
        self.fob_meta_notes = String::new();
        self.input_mode = InputMode::ExportFilename;
        Ok(())
    }

    /// Complete the .fob export with collected metadata
    pub fn complete_fob_export(&mut self) -> Result<()> {
        let id = match self.export_capture_id {
            Some(id) => id,
            None => {
                self.last_error = Some("No capture selected for export".to_string());
                return Ok(());
            }
        };

        let capture = match self.captures.iter().find(|c| c.id == id) {
            Some(c) => c.clone(),
            None => {
                self.last_error = Some(format!("Capture #{:02} not found", id));
                return Ok(());
            }
        };

        let metadata = crate::export::fob::FobMetadata {
            year: self.fob_meta_year.parse::<u32>().ok(),
            make: self.fob_meta_make.clone(),
            model: self.fob_meta_model.clone(),
            region: self.fob_meta_region.clone(),
            command: self.fob_meta_command.clone(),
            notes: self.fob_meta_notes.clone(),
        };

        // All .fob exports use Year_Make_Model_Region_Command_8HEX; append 8-hex if user removed it
        let already_has_8hex = self.export_filename.len() >= 9
            && self.export_filename.as_bytes()[self.export_filename.len() - 9] == b'_'
            && self.export_filename[self.export_filename.len() - 8..]
                .chars()
                .all(|c| c.is_ascii_hexdigit());
        let stem = if already_has_8hex {
            self.export_filename.trim().to_string()
        } else {
            let base = self.export_filename.trim();
            let suffix_nanos = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos() as u64;
            let suffix = (suffix_nanos.wrapping_add(id as u64 * 2654435761) % 0x100_000_000) as u32;
            let hex_suffix = format!("{:08X}", suffix);
            if base.is_empty() {
                format!("unknown_{}_{}", id, hex_suffix)
            } else {
                format!("{}_{}", base, hex_suffix)
            }
        };

        self.export_capture_id = None;
        self.export_format = None;
        // Never over an existing file; a failure is reported and KAT keeps running (app/files.rs).
        let path = match self.export_path(&stem, "fob") {
            Ok(path) => path,
            Err(e) => {
                self.last_error = Some(e);
                return Ok(());
            }
        };
        let result = crate::export::fob::export_fob(
            &capture,
            &path,
            self.storage.config.include_raw_pairs,
            Some(&metadata),
        );
        if self.report_export(&path, result) {
            // Saved-fob matching picks the new file up (app/fob_matching.rs).
            self.saved_fobs_rescan();
        }
        Ok(())
    }

    /// Open the capture metadata form for the given capture (Year/Make/Model/Region). Called when user presses 'i'.
    pub fn open_capture_meta_form(&mut self, capture_id: u32) {
        let capture = self.captures.iter().find(|c| c.id == capture_id);
        self.capture_meta_year = capture
            .and_then(|c| c.year.as_ref())
            .map(|s| s.to_string())
            .unwrap_or_default();
        self.capture_meta_make = capture
            .and_then(|c| c.make.as_ref())
            .map(|s| s.to_string())
            .unwrap_or_default();
        self.capture_meta_model = capture
            .and_then(|c| c.model.as_ref())
            .map(|s| s.to_string())
            .unwrap_or_default();
        self.capture_meta_region = capture
            .and_then(|c| c.region.as_ref())
            .map(|s| s.to_string())
            .unwrap_or_default();
        self.capture_meta_command = capture
            .and_then(|c| c.command.clone())
            .unwrap_or_else(|| {
                let b = capture.map(|c| c.button_name().to_string()).unwrap_or_default();
                if b.is_empty() || b == "-" {
                    String::new()
                } else {
                    b
                }
            });
        self.capture_meta_capture_id = Some(capture_id);
        self.input_mode = InputMode::CaptureMetaYear;
    }

    /// Save capture metadata from the form into the selected capture and return to Normal.
    pub fn save_capture_meta(&mut self) {
        let id = match self.capture_meta_capture_id {
            Some(id) => id,
            None => {
                self.input_mode = InputMode::Normal;
                self.capture_meta_capture_id = None;
                return;
            }
        };
        if let Some(capture) = self.captures.iter_mut().find(|c| c.id == id) {
            capture.year = Some(self.capture_meta_year.clone()).filter(|s| !s.is_empty());
            capture.make = Some(self.capture_meta_make.clone()).filter(|s| !s.is_empty());
            capture.model = Some(self.capture_meta_model.clone()).filter(|s| !s.is_empty());
            capture.region = Some(self.capture_meta_region.clone()).filter(|s| !s.is_empty());
            capture.command = Some(self.capture_meta_command.clone()).filter(|s| !s.is_empty());
            // A form submit is a new action: its own message replaces the last one.
            self.last_error = None;
            self.status_message = Some(format!("Saved metadata for #{:02}", id));
        } else {
            self.last_error = Some(format!("Capture #{:02} is no longer in the list; metadata not saved", id));
        }
        self.input_mode = InputMode::Normal;
        self.capture_meta_capture_id = None;
    }

    /// Cancel capture metadata form without saving.
    pub fn cancel_capture_meta(&mut self) {
        self.input_mode = InputMode::Normal;
        self.capture_meta_capture_id = None;
    }

    /// Open the :load file browser starting at the config import directory.
    pub fn open_load_browser(&mut self) -> Result<()> {
        self.load_browser_cwd = self.storage.import_dir().clone();
        self.load_browser_selected = 0;
        self.refresh_load_browser_entries()?;
        self.input_mode = InputMode::LoadFileBrowser;
        Ok(())
    }

    /// Refresh the file list for the current load-browser directory.
    pub fn refresh_load_browser_entries(&mut self) -> Result<()> {
        // Absolute, so ".." always leads somewhere (`:load .` then ".." used to reach "", which
        // cannot be read).
        if let Ok(dir) = std::fs::canonicalize(&self.load_browser_cwd) {
            self.load_browser_cwd = dir;
        }
        let mut entries: Vec<(String, PathBuf, bool)> = Vec::new();

        // ".." in every folder that has a parent, the import folder too: an empty import folder
        // (the default on a fresh install) was a dead end.
        if let Some(parent) = self.load_browser_cwd.parent() {
            entries.push(("..".to_string(), parent.to_path_buf(), true));
        }

        let dir_entries = match std::fs::read_dir(&self.load_browser_cwd) {
            Ok(d) => d,
            Err(e) => {
                // The folder's name, not its path: the reason must fit in the status line (the
                // browser shows the path).
                let name = self.load_browser_cwd.file_name().map(|n| n.to_string_lossy().to_string());
                let name = name.unwrap_or_else(|| self.load_browser_cwd.display().to_string());
                self.last_error = Some(format!("Cannot open folder {}: {} (Backspace: back)", name, e));
                self.load_browser_entries = entries;
                // Reset the selection and scroll too: kept from the old listing, they made the
                // renderer slice past the end of this one (a panic).
                self.load_browser_selected = 0;
                self.load_browser_scroll = 0;
                return Ok(());
            }
        };

        let mut dirs: Vec<(String, PathBuf)> = Vec::new();
        let mut files: Vec<(String, PathBuf)> = Vec::new();
        for e in dir_entries.flatten() {
            let path = e.path();
            let name = e
                .file_name()
                .to_string_lossy()
                .to_string();
            if path.is_dir() {
                dirs.push((name, path));
            } else if path.is_file() {
                let ext = path.extension().map(|e| e.to_string_lossy().to_lowercase());
                if ext.as_deref() == Some("fob") || ext.as_deref() == Some("sub") || crate::radio::iq_file::is_iq_path(&path) {
                    files.push((name, path));
                }
            }
        }

        dirs.sort_by_key(|a| a.0.to_lowercase());
        files.sort_by_key(|a| a.0.to_lowercase());

        for (name, path) in dirs {
            entries.push((name, path, true));
        }
        for (name, path) in files {
            entries.push((name, path, false));
        }

        self.load_browser_entries = entries;
        // The selection stays (clamped to the new list) and in view (app/input.rs).
        self.load_browser_select(self.load_browser_selected);
        Ok(())
    }

    /// Handle Enter in the load file browser: open dir or import file.
    pub fn load_browser_enter(&mut self) -> Result<()> {
        let Some((name, path, is_dir)) = self.load_browser_entries.get(self.load_browser_selected)
        else {
            return Ok(());
        };
        if name == ".." {
            // Up, with the folder just left selected (app/input.rs).
            return self.load_browser_up();
        }
        let path = path.clone();
        let is_dir = *is_dir;
        if is_dir {
            self.load_browser_cwd = path;
            self.load_browser_selected = 0;
            self.refresh_load_browser_entries()?;
        } else if crate::radio::iq_file::is_iq_path(&path) {
            // Raw IQ recording: run it through the receive pipeline in the background.
            self.input_mode = InputMode::Normal;
            self.start_iq_file(path, None, None);
        } else {
            // import_fob_files reports what it imported.
            self.pending_fob_files = vec![path];
            self.import_fob_files()?;
            self.input_mode = InputMode::Normal;
        }
        Ok(())
    }

    /// `:load <file|dir>`: import a `.sub` / `.fob` file, decode an IQ recording, or open the file
    /// browser in a directory. Found like `:iq` finds its file (as given, else in the import and
    /// export folders), with quotes removed and `~` expanded (app/input.rs).
    pub fn load_path(&mut self, arg: &str) -> Result<()> {
        let path = self.resolve_load_arg(arg);
        if path.is_dir() {
            self.load_browser_cwd = path;
            self.load_browser_selected = 0;
            self.refresh_load_browser_entries()?;
            self.input_mode = InputMode::LoadFileBrowser;
        } else if !path.exists() {
            self.last_error = Some(format!(
                "No such file or folder: {} (looked here, in the import folder and in the export folder)",
                path.display()
            ));
        } else if crate::radio::iq_file::is_iq_path(&path) {
            self.start_iq_file(path, None, None);
        } else {
            // import_fob_files reports what it imported.
            self.pending_fob_files = vec![path];
            self.import_fob_files()?;
        }
        Ok(())
    }

    /// Close the load file browser without importing.
    pub fn close_load_browser(&mut self) {
        self.input_mode = InputMode::Normal;
    }

    /// Import pending .fob and .sub files into captures list.
    /// .sub files are decoded with registered protocols after load (no metadata in file).
    /// With show_unknown_signals off, only decoded captures are added (as in live receive); with
    /// ignore_duplicates off, a signal already in the list is added again.
    /// The status line says what each file gave (app/files.rs); the first new capture is selected.
    pub fn import_fob_files(&mut self) -> Result<()> {
        let paths = std::mem::take(&mut self.pending_fob_files);
        let first_new = self.captures.len();
        let import_dir = self.storage.import_dir().clone();
        let mut importer = files::Importer {
            protocols: &mut self.protocols,
            captures: &mut self.captures,
            next_id: &mut self.next_capture_id,
            show_unknown: self.storage.config.show_unknown_signals,
            ignore_duplicates: self.storage.config.ignore_duplicates,
            import_dir: &import_dir,
            unchecked: Vec::new(),
            notes: Vec::new(),
        };
        let results: Vec<(String, files::FileImport)> = paths.iter().map(|path| importer.import(path)).collect();
        let unchecked = std::mem::take(&mut importer.unchecked);
        let damaged = files::damage_note(&importer.notes);
        // autobf: the new undecrypted PSA captures, and the frames listed only if their key is found.
        let new_ids: Vec<u32> = self.captures[first_new..].iter().map(|c| c.id).collect();
        self.auto_bf_listed(new_ids);
        for frame in unchecked {
            self.auto_bf_unchecked(frame);
        }

        // The first new capture is selected; a filter that would hide it goes.
        let filter_cleared = self.captures.len() > first_new && self.select_added(first_new);
        let (status, error) = files::import_summary(&results);
        if let Some(status) = status {
            let status = if filter_cleared { format!("{status} (filter cleared)") } else { status };
            self.status_message = Some(status + damaged.as_deref().unwrap_or(""));
        }
        if error.is_some() {
            self.last_error = error.map(|e| e + damaged.as_deref().unwrap_or(""));
        }
        Ok(())
    }

    /// Skip .fob import and start blank
    pub fn skip_fob_import(&mut self) {
        self.pending_fob_files.clear();
        self.status_message = Some("Starting with no imported signals".to_string());
    }

    /// Start .sub (Flipper) export by entering filename input mode
    pub fn export_flipper(&mut self, id: u32) -> Result<()> {
        if !self.captures.iter().any(|c| c.id == id) {
            self.last_error = Some(format!("Capture #{:02} not found", id));
            return Ok(());
        }

        let default_name = self.captures.iter().find(|c| c.id == id)
            .map(Self::default_export_filename)
            .unwrap_or_else(|| format!("capture_{}", id));

        self.export_capture_id = Some(id);
        self.export_filename = default_name;
        self.export_format = Some(ExportFormat::Flipper);
        self.input_mode = InputMode::ExportFilename;
        Ok(())
    }

    /// Complete Flipper .sub export (called after filename is confirmed)
    pub fn complete_flipper_export(&mut self) -> Result<()> {
        let id = match self.export_capture_id {
            Some(id) => id,
            None => {
                self.last_error = Some("No capture selected for export".to_string());
                return Ok(());
            }
        };

        let capture = match self.captures.iter().find(|c| c.id == id) {
            Some(c) => c.clone(),
            None => {
                self.last_error = Some(format!("Capture #{:02} not found", id));
                return Ok(());
            }
        };

        self.export_capture_id = None;
        self.export_format = None;
        // Never over an existing file; a failure is reported and KAT keeps running (app/files.rs).
        match self.export_path(&self.export_filename, "sub") {
            Ok(path) => {
                let result = crate::export::flipper::export_flipper_sub(&capture, &path);
                self.report_export(&path, result);
            }
            Err(e) => self.last_error = Some(e),
        }
        Ok(())
    }

    // -- Settings Menu helpers --

    /// Get the current value index for the active settings field: its row in
    /// [App::settings_value_rows] (a value that is no preset has a row of its own, so Enter on
    /// the highlighted row keeps it instead of applying the first preset)
    pub fn current_settings_value_index(&self) -> usize {
        self.settings_choices().1
    }

    /// Get the number of values for the active settings field
    pub fn settings_value_count(&self) -> usize {
        self.settings_value_rows().len()
    }

    /// Apply the selected settings value
    pub fn apply_settings_value(&mut self) -> Result<()> {
        use input::SettingChoice;
        let Some(&(_, choice)) = self.settings_choices().0.get(self.settings_value_index) else {
            return Ok(());
        };
        match choice {
            SettingChoice::Radio(i) => self.select_radio(i),
            SettingChoice::Freq(hz) => self.set_frequency(hz)?,
            SettingChoice::Hop(on) => self.set_hopping(on),
            SettingChoice::Lna(gain) => self.set_lna_gain(gain)?,
            SettingChoice::Vga(gain) => self.set_vga_gain(gain)?,
            SettingChoice::Amp(on) => self.set_amp(on)?,
            SettingChoice::TxStep(index) => self.apply_tx_power_value(index),
            SettingChoice::TxPower(gain, amp) => self.set_tx_power(gain, amp),
            SettingChoice::FlipperRadio(choice) => self.set_flipper_radio(choice),
            SettingChoice::FlipperPreset(preset) => self.set_flipper_preset(preset.map(str::to_string)),
            SettingChoice::FlipperPresetCurrent => {}
        }
        Ok(())
    }

    /// Add a demo capture (for testing without HackRF)
    #[allow(dead_code)]
    pub fn add_demo_capture(&mut self) {
        let capture = Capture {
            id: self.next_capture_id,
            timestamp: chrono::Utc::now(),
            frequency: 433_920_000,
            protocol: Some("Ford V0".to_string()),
            serial: Some(0x1A2B3C4D),
            button: Some(0x01),
            counter: Some(1234),
            crc_valid: true,
            data: 0x5A2B3C4D00001234,
            data_count_bit: 64,
            data_extra: None,
            raw_pairs: vec![],
            status: crate::capture::CaptureStatus::EncoderCapable,
            received_rf: None,
            rf_preset: None,
            year: None,
            make: None,
            model: None,
            region: None,
            command: None,
            source_file: None,
            on_air: None,
            key_recovery: None,
            key_repeat: None,
            radio: None,
            own_tx: None,
            measured: None,
            location: None,
            iq: None,
        };
        self.next_capture_id += 1;
        self.captures.push(capture);
    }
}

/// For a transmission's status message: " at 433.591 MHz, where it was heard" when the capture goes
/// out away from its listed frequency ([Capture::heard_frequency]), else nothing.
fn heard_note(capture: &Capture) -> String {
    let heard = capture.heard_frequency();
    if heard == capture.frequency {
        String::new()
    } else {
        format!(" at {:.3} MHz, where it was heard", f64::from(heard) / 1e6)
    }
}

/// The message for a transmission that produced no signal: a key file's `Repeat: 0` (a Flipper sends
/// nothing for it either), else `otherwise`.
fn tx_failure(key_repeat: Option<u32>, otherwise: &str) -> String {
    if key_repeat == Some(0) {
        "Nothing sent: the key file says Repeat: 0 (a Flipper sends nothing either)".to_string()
    } else {
        otherwise.to_string()
    }
}

/// Why a decoded protocol can't be transmitted, for the TX-refusal toast. A decode-only protocol
/// is receive-only in KAT by design; for the rolling/encrypted ones — nearly all of them, since
/// that is *why* they have no encoder — we also say a captured press can't be replayed, which is
/// the usual reason someone expects "emulate" to work and it doesn't. A Fixed-Code decode-only
/// protocol gets no replay caveat: a captured code there could in principle be replayed, KAT just
/// has no transmitter for it.
fn receive_only_reason(protocol_name: &str) -> String {
    match crate::protocols::protocol_info(protocol_name).map(|i| i.encryption) {
        Some(e) if e.contains("Fixed") => {
            format!("{protocol_name} is receive-only in KAT — no transmitter for this protocol")
        }
        Some(e) if e.contains("Rolling") || e.contains("rolling") => {
            format!("{protocol_name} is receive-only — it's a rolling code, so a captured press can't be replayed")
        }
        _ => {
            format!("{protocol_name} is receive-only — it's an encrypted code, so a captured press can't be replayed")
        }
    }
}

/// Whether KAT's encoder builds this capture's codes, which the car commands and "Send next code"
/// send: the capture is encoder-capable and not one KAT can only replay
/// ([`crate::protocols::hitag2_replay_only`]: a HiTag2 remote whose key KAT does not know).
fn builds_codes(c: &Capture) -> bool {
    c.status == crate::capture::CaptureStatus::EncoderCapable
        && !crate::protocols::hitag2_replay_only(c.protocol_name(), &c.decoded_signal())
}

/// Why nothing can be encoded from `c` although its protocol has an encoder: KAT cannot build this
/// remote's frames (its key or seed is not known), so its decode is not encoder-capable. The menu does
/// not offer TX for it, but `:lock 3` encoded it all the same, and sent a frame no receiver takes.
fn no_encoder_refusal(c: &Capture) -> Option<String> {
    (c.status != crate::capture::CaptureStatus::EncoderCapable)
        .then(|| format!("KAT cannot build this {} remote's codes: its key or seed is not known (Replay sends the captured press)", c.protocol_name()))
}

/// Why a car command or "Send next code" is not sent for `c`: KAT can only replay it
/// ([`crate::protocols::hitag2_replay_only`]), so its encoder would send the captured press, not
/// what was asked. None when the encoder builds the remote's codes.
fn replay_only_refusal(c: &Capture) -> Option<String> {
    let signal = c.decoded_signal();
    if !crate::protocols::hitag2_replay_only(c.protocol_name(), &signal) {
        return None;
    }
    // Renault V1 (ARF)'s decodes carry their frame type: "Renault V1 (ARF) [0x04]".
    let name = crate::protocols::info::strip_variant(c.protocol_name());
    Some(if crate::protocols::hitag2_key_known(name, &signal) || name == "Renault V1 (ARF)" {
        format!("KAT can only replay this {name} remote (Replay)")
    } else if crate::protocols::hitag2_hell::newer_fca_fob(name, &signal) {
        // No key search can find its key: say why, not "until Recover key finds it".
        format!("{name} key unknown: KAT can only replay this remote (Replay). It is a newer FCA fob (Hitag AES, not HiTag2), whose key cannot be recovered from recordings")
    } else {
        format!("{name} key unknown: KAT can only replay this remote (Replay) until Recover key (HiTag2) finds it")
    })
}

/// Replay of a capture without recorded pulses (a Flipper key file, a `.fob` saved without them):
/// its encoder rebuilds the captured frame unchanged, at the protocol's own timing. None for a
/// capture no encoder can rebuild. Two encoders can: a HiTag2 remote KAT can only replay
/// ([`crate::protocols::hitag2_replay_only`] — its encoder cannot re-encrypt, so it replays), and
/// a rolling encoder that re-emits the captured counter ([`ProtocolDecoder::encode_captured`] —
/// Nice FloR-S / Nice One, which also build the next code).
fn replay_from_fields(protocols: &ProtocolRegistry, c: &Capture) -> Option<Vec<LevelDuration>> {
    if c.has_raw_data() {
        return None;
    }
    let signal = crate::protocols::DecodedSignal { encoder_capable: true, ..c.decoded_signal() };
    let protocol = protocols.get(c.protocol_name()).filter(|p| p.supports_encoding())?;
    if crate::protocols::hitag2_replay_only(c.protocol_name(), &signal) {
        return crate::protocols::transmission(protocol, &signal, None, c.key_repeat, None);
    }
    let out = protocol.encode_captured(&signal)?;
    crate::protocols::repeated(protocol.name(), out, c.key_repeat)
}

#[cfg(test)]
mod replay_only_tests {
    use super::{builds_codes, replay_from_fields, replay_only_refusal};
    use crate::capture::{Capture, CaptureStatus, StoredLevelDuration};
    use crate::protocols::{DecodedSignal, ProtocolRegistry};

    /// A Fiat V1 capture of frame `signal`, encoder-capable as every Fiat V1 decode is, with no
    /// recorded pulses (a key file) or with some.
    fn fiat_v1(signal: &DecodedSignal, pulses: bool) -> Capture {
        let pairs = if pulses {
            vec![StoredLevelDuration { level: true, duration_us: 200 }, StoredLevelDuration { level: false, duration_us: 200 }]
        } else {
            Vec::new()
        };
        let mut c = Capture::from_pairs(1, 433_920_000, pairs);
        c.protocol = Some("Fiat V1".to_string());
        c.serial = signal.serial;
        c.button = signal.button;
        c.counter = signal.counter;
        c.crc_valid = signal.crc_valid;
        c.data = signal.data;
        c.data_count_bit = signal.data_count_bit;
        c.data_extra = signal.extra;
        c.status = CaptureStatus::EncoderCapable;
        c
    }

    /// A Fiat V1 remote whose key KAT does not know gets Replay, not the car commands: TX Lock
    /// would send the captured press. With an embedded key it builds the remote's codes.
    #[test]
    fn an_unknown_hitag2_key_is_replay_only() {
        let unknown = crate::protocols::fiat_v1_test_signal(0x5EED_0F41, 0x08, 0x101, false);
        let c = fiat_v1(&unknown, true);
        assert!(!builds_codes(&c));
        let why = replay_only_refusal(&c).expect("refused");
        assert!(why.starts_with("Fiat V1 key unknown") && why.contains("Recover key (HiTag2)"), "{why}");

        let known = fiat_v1(&crate::protocols::fiat_v1_test_signal(0x5EED_0F42, 0x08, 0x101, true), true);
        assert!(builds_codes(&known));
        assert_eq!(replay_only_refusal(&known), None);

        // A newer FCA fob (stellantis-us/2019_chrysler_pacifica…, Hitag AES): no "until Recover key finds it".
        let mut fca = fiat_v1(&unknown, true);
        fca.protocol = Some("Fiat V2".to_string());
        (fca.data, fca.data_count_bit, fca.data_extra) = (0x0001_D737_A2C3_5EFB, 112, Some(0x2023_5C16_7DE9));
        if crate::protocols::hitag2_replay_only("Fiat V2", &fca.decoded_signal()) {
            let why = replay_only_refusal(&fca).expect("refused");
            assert!(why.contains("newer FCA fob") && !why.contains("until Recover key"), "{why}");
        }

        // Renault V1 (ARF) is only ever replayed; other protocols keep their encoder.
        let mut arf = Capture::from_pairs(2, 433_920_000, Vec::new());
        arf.protocol = Some("Renault V1 (ARF) [Dynamic 0x2A]".to_string());
        arf.status = CaptureStatus::EncoderCapable;
        assert!(!builds_codes(&arf));
        assert_eq!(replay_only_refusal(&arf).as_deref(), Some("KAT can only replay this Renault V1 (ARF) remote (Replay)"));
        let mut keeloq = arf.clone();
        keeloq.protocol = Some("KeeLoq (DoorHan)".to_string());
        assert!(builds_codes(&keeloq));
        assert_eq!(replay_only_refusal(&keeloq), None);
    }

    /// Without recorded pulses (a key file), Replay of such a remote is its encoder's rebuild of
    /// the captured frame, which decodes as that same frame; a remote whose codes KAT builds, or
    /// a capture with pulses, is not rebuilt.
    #[test]
    fn a_key_file_replay_is_the_captured_frame() {
        let protocols = ProtocolRegistry::new();
        let unknown = crate::protocols::fiat_v1_test_signal(0x5EED_0F43, 0x08, 0x101, false);
        let signal = replay_from_fields(&protocols, &fiat_v1(&unknown, false)).expect("rebuilt");
        let heard = crate::protocols::fiat_v1_test_decode(&signal);
        assert!(!heard.is_empty());
        assert!(heard.iter().all(|d| (d.data, d.extra) == (unknown.data, unknown.extra)), "{heard:?}");
        assert!(replay_from_fields(&protocols, &fiat_v1(&unknown, true)).is_none(), "its pulses are replayed");
        let known = crate::protocols::fiat_v1_test_signal(0x5EED_0F44, 0x08, 0x101, true);
        assert!(replay_from_fields(&protocols, &fiat_v1(&known, false)).is_none(), "TX builds its codes");
    }
}

#[cfg(test)]
mod tx_refusal_tests {
    use super::receive_only_reason;

    /// The TX-refusal toast tells a user *why* a decode-only protocol won't emulate, tailored to
    /// its encryption. Rolling/encrypted codes (the reason most people expect "emulate" to work)
    /// say a captured press can't be replayed; a fixed-code decode-only protocol does not — a
    /// replay there could actuate, KAT just has no transmitter for it.
    #[test]
    fn receive_only_reason_is_tailored_by_encryption() {
        // Ford V3: rolling code (the tester's 2017 C-Max case).
        let ford_v3 = receive_only_reason("Ford V3");
        assert!(ford_v3.contains("rolling code"), "{ford_v3}");
        assert!(ford_v3.contains("can't be replayed"), "{ford_v3}");

        // A Fixed-Code decode-only protocol: no replay caveat, just "no transmitter".
        let urmet = receive_only_reason("Urmet");
        assert!(urmet.contains("no transmitter"), "{urmet}");
        assert!(!urmet.contains("replayed"), "{urmet}");

        // An encrypted (non-"Rolling"-labelled) decode-only protocol still warns against replay.
        let renault_v2 = receive_only_reason("Renault V2");
        assert!(renault_v2.contains("encrypted code"), "{renault_v2}");
        assert!(renault_v2.contains("can't be replayed"), "{renault_v2}");
    }
}
