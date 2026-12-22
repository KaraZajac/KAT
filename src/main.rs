//! KAT - Keyfob Analysis Toolkit
//!
//! A terminal UI application for capturing, decoding, and transmitting
//! keyfob signals with a HackRF, an RTL-SDR or a Flipper Zero.

mod app;
mod headless;
mod saved_fobs;
mod session;
mod storage;
mod ui;
mod update;

// The signal core: decoders and encoders, file formats, keys and analysis.
#[cfg(feature = "gpu")]
use kat_core::gpu;
use kat_core::{analysis, capture, export, keystore, protocols, vuln_db};
// The radios, and the core's receive pipeline and waveforms.
use kat_radio as radio;

use anyhow::Result;
use crossterm::{
    event::{self, Event, KeyCode, KeyEventKind},
    execute,
    terminal::{disable_raw_mode, enable_raw_mode, EnterAlternateScreen, LeaveAlternateScreen},
};
use ratatui::{backend::CrosstermBackend, Terminal};
use std::io::{self, IsTerminal, Write};
use std::panic;
use tracing_subscriber::{layer::SubscriberExt, util::SubscriberInitExt};

use app::{App, InputMode};
use ui::draw_ui;

const VERSION: &str = env!("CARGO_PKG_VERSION");

/// "s" unless there is exactly one: `format!("{n} capture{}", plural(n))`.
fn plural(n: usize) -> &'static str {
    if n == 1 {
        ""
    } else {
        "s"
    }
}

/// Restore the terminal to normal state (panic hook, [TerminalGuard]); harmless when it is
/// already restored.
fn restore_terminal() {
    // Disable raw mode first
    let _ = disable_raw_mode();
    let mut stdout = io::stdout();
    let _ = execute!(stdout, LeaveAlternateScreen, crossterm::cursor::Show);
    let _ = stdout.flush();
}

/// Graceful termination flag for Unix `SIGTERM` / `SIGHUP`, so exiting from an external signal
/// runs [`TerminalGuard`] and [`App`]'s `Drop` (stopping radios and flushing `session.json`).
#[cfg(unix)]
mod term_signal {
    use std::ffi::c_int;
    use std::sync::atomic::{AtomicBool, Ordering};

    pub(crate) const SIGHUP: c_int = 1;
    pub(crate) const SIGTERM: c_int = 15;

    static TERMINATE: AtomicBool = AtomicBool::new(false);

    extern "C" fn handle_signal(_sig: c_int) {
        TERMINATE.store(true, Ordering::SeqCst);
    }

    extern "C" {
        fn signal(sig: c_int, handler: extern "C" fn(c_int)) -> usize;
    }

    pub fn install() {
        // SAFETY: `handle_signal` only performs an async-signal-safe atomic store.
        unsafe {
            signal(SIGTERM, handle_signal);
            signal(SIGHUP, handle_signal);
        }
    }

    pub fn requested() -> bool {
        TERMINATE.load(Ordering::SeqCst)
    }

    #[cfg(test)]
    pub fn reset() {
        TERMINATE.store(false, Ordering::SeqCst);
    }
}

#[cfg(not(unix))]
mod term_signal {
    pub fn install() {}
    pub fn requested() -> bool {
        false
    }
}

/// Command-line options (`kat --help`).
#[derive(Debug, Default, PartialEq)]
struct CliOptions {
    /// IQ recording to decode at startup (`--iq <file>`)
    iq: Option<std::path::PathBuf>,
    /// Its centre frequency (`--freq`, MHz or Hz)
    freq: Option<u32>,
    /// Its sample rate (`--rate`, e.g. 2M, 2.4M, 2048000)
    rate: Option<u32>,
}

#[derive(Debug, PartialEq)]
enum CliAction {
    Run(CliOptions),
    /// `--decode <path>...`: print decodes without the TUI.
    Decode(headless::DecodeOptions),
    /// `--keeloq-bf <path>...`: recover a magic-serial KeeLoq manufacturer key.
    KeeloqBf(headless::KeeloqBfOptions),
    /// `--emit-next <path>...`: write a decoded remote's next rolling code as a transmittable RAW `.sub`.
    EmitNext(headless::EmitNextOptions),
    /// `--jlr-recover <path>...`: recover a Ford V1 (JLR) fob's 32-bit car key from captured presses.
    JlrRecover(headless::JlrRecoverOptions),
    /// `--faac-seed-bf <path>...`: recover a FAAC SLH remote's 32-bit seed from captured frames.
    FaacSeed(headless::FaacSeedOptions),
    /// `--update`: install the newest KAT from GitHub, as `:update` does.
    Update,
    Help,
    Version,
}

const USAGE: &str = "Usage: kat [--iq <file> [--freq <MHz|Hz>] [--rate <S/s>]]
       kat --decode <file|dir>... [--freq <MHz|Hz>] [--rate <S/s>] [--all] [--verbose]
       kat --keeloq-bf <file|dir>... [--type auto|6|7|8] [--save] [--freq <MHz|Hz>] [--rate <S/s>]
       kat --jlr-recover <file|dir>... [--save] [--show] [--freq <MHz|Hz>] [--rate <S/s>]
       kat --faac-seed-bf <file|dir>... [--save] [--show] [--freq <MHz|Hz>] [--rate <S/s>]
       kat --emit-next <file.sub>... [--button lock|unlock|trunk|panic] [--count <n>] [-o <out.sub>]
       kat --update

  --iq <file>     Decode an IQ recording at startup, with or without a radio attached:
                  .cs8 (hackrf_transfer), .cu8 (rtl_sdr / rtl_433), .cf32 (GNU Radio, URH),
                  .C8 / .C16 (PortaPack; its .TXT beside the file gives frequency and rate)
  -d, --decode <p>...
                  Decode files without the TUI and print one line per distinct decode:
                  Flipper .sub (RAW or key files) and IQ recordings; directories are searched
                  recursively (.fob files open in the app with :load). --all prints every
                  decode in stream order; -v, --verbose also prints each IQ burst and its
                  pulses to stderr.
  --keeloq-bf <p>...
                  Recover the manufacturer key of a \"magic serial\" KeeLoq remote (Flipper-ARF's
                  KeeLoq Decrypt) from two or more captures of it (.sub or IQ files).
                  --type: auto (6, then 7; the default), 6, 7 or 8 (8 searches 2^40 keys and
                  needs three captures); --save adds the key to keeloq_mfcodes_user as BF_<serial>.
  --jlr-recover <p>...
                  Recover the car key of a Jaguar Land Rover keyless fob (Ford V1 (JLR)) from two or
                  more different button presses of it (.sub or IQ files). The key is 32-bit effective,
                  so the search takes about a minute. --save adds the key to jlr_keys; --show prints
                  it (off by default: it is a vehicle secret).
  --faac-seed-bf <p>...
                  Recover the 32-bit seed of a FAAC SLH gate remote from three or more captured frames
                  of it (.sub or IQ files), by brute force over 2^32 using the keystore's FAAC_SLH
                  key. A captured programming frame gives the seed outright, with no search. --save
                  writes faac_<serial>.sub (a key file with the seed) for use with --emit-next;
                  --show prints the seed (off by default: it clones the remote).
  --emit-next <p>...
                  Write a decoded remote's NEXT rolling code as a transmittable RAW .sub: KAT
                  decodes the capture, advances the counter and re-encrypts with the fob's own
                  key, then checks the frame it built decodes back before writing it. A captured
                  code is single-use; this is a fresh one the car has not seen. --button picks
                  the button (default: the captured one); --count <n> writes n successive codes
                  (for receivers that need two in a row to resync); -o/--out sets the output
                  path (default <input>.next.sub). Transmitting is real RF — only where allowed.
  --freq <f>      Centre frequency of the recording, MHz (433.92) or Hz (433920000);
                  default: from a PortaPack's .TXT or the file name, else the configured
                  frequency (433.92 MHz for --decode)
  --rate <r>      Sample rate, 200k to 40M S/s (2M, 2.4M, 250k, 2048000); default: from a
                  PortaPack's .TXT or the file name, else 2M
  --update        Install the newest KAT from its GitHub releases (as :update does in the app):
                  this platform's download, checked against its SHA-256, replaces this binary.
                  At start the app asks GitHub whether a newer KAT is out (update_check in
                  config.ini turns that off)
  -h, --help      Show this help
  -V, --version   Show the version

Exit status: 0 on success; 1 when --decode could not read a file or found nothing to decode,
or --keeloq-bf / --jlr-recover found no key; 2 for a bad argument or a missing file.

In the app: :iq <file> [freq] [rate], :load <file>, :record [file] / :record stop, :hop on|off.";

/// Where a file KAT reads belongs on the command line (or in the app), by its extension.
fn file_hint(path: &str) -> String {
    let p = std::path::Path::new(path);
    if radio::iq_file::is_iq_path(p) {
        format!("kat --iq {path} decodes it in the app, kat --decode {path} prints its decodes")
    } else if export::has_extension(p, "sub") {
        format!("kat --decode {path} prints its decodes; in the app, :load {path} opens it")
    } else if export::has_extension(p, "fob") {
        format!("open it in the app with :load {path}")
    } else {
        "KAT reads .sub and .fob files and .cs8 / .cu8 / .cf32 / .C8 / .C16 recordings".to_string()
    }
}

/// The value of `--flag value` or `--flag=value`.
fn flag_value(inline: Option<String>, rest: &mut impl Iterator<Item = std::ffi::OsString>, flag: &str) -> Result<String, String> {
    match inline {
        Some(v) => Ok(v),
        None => {
            let v = rest.next().ok_or_else(|| format!("{flag} needs a value"))?;
            v.into_string().map_err(|v| format!("{flag} {}: not valid UTF-8 text", v.to_string_lossy()))
        }
    }
}

/// Minimal argument parser (no extra crate needed for three flags). The arguments are OS strings:
/// a path after `--decode`, `--keeloq-bf` or `--jlr-recover` may be any bytes the system allows (a
/// Latin-1 file name); everything else must be UTF-8 (`std::env::args` panicked on such a name).
fn parse_args<A: Into<std::ffi::OsString>>(args: impl IntoIterator<Item = A>) -> Result<CliAction, String> {
    let mut opts = CliOptions::default();
    let mut decode: Option<Vec<std::path::PathBuf>> = None;
    let mut keeloq_bf: Option<Vec<std::path::PathBuf>> = None;
    let mut emit_next: Option<Vec<std::path::PathBuf>> = None;
    let mut jlr_recover: Option<Vec<std::path::PathBuf>> = None;
    let mut faac_seed: Option<Vec<std::path::PathBuf>> = None;
    let mut bf_types: Option<Vec<u32>> = None;
    let mut emit_out: Option<std::path::PathBuf> = None;
    let mut emit_button: Option<u8> = None;
    let mut emit_count: Option<usize> = None;
    let mut save = false;
    let mut show = false;
    let mut all = false;
    let mut verbose = false;
    let mut it = args.into_iter().map(Into::into);
    while let Some(raw) = it.next() {
        let arg: String = match raw.into_string() {
            Ok(arg) => arg,
            Err(raw) => match decode.as_mut().or(keeloq_bf.as_mut()).or(emit_next.as_mut()).or(jlr_recover.as_mut()).or(faac_seed.as_mut()) {
                Some(paths) => {
                    paths.push(std::path::PathBuf::from(raw));
                    continue;
                }
                None => return Err(format!("{}: not valid UTF-8 text", raw.to_string_lossy())),
            },
        };
        // Paths after --decode / --keeloq-bf / --emit-next / --jlr-recover (up to the next flag).
        if let Some(paths) = decode.as_mut().or(keeloq_bf.as_mut()).or(emit_next.as_mut()).or(jlr_recover.as_mut()).or(faac_seed.as_mut()) {
            if !arg.starts_with('-') {
                paths.push(std::path::PathBuf::from(arg));
                continue;
            }
        }
        let (flag, inline) = match arg.split_once('=') {
            Some((f, v)) if f.starts_with("--") => (f.to_string(), Some(v.to_string())),
            _ => (arg.clone(), None),
        };
        match flag.as_str() {
            "-h" | "--help" => return Ok(CliAction::Help),
            "-V" | "--version" => return Ok(CliAction::Version),
            "--update" => return Ok(CliAction::Update),
            "--iq" => {
                let v = flag_value(inline, &mut it, "--iq")?;
                // A .sub or .fob would pass the existence check and then fail inside the TUI.
                if !radio::iq_file::is_iq_path(std::path::Path::new(&v)) {
                    return Err(format!("--iq {v}: not an IQ recording ({}); {}", radio::iq_file::IQ_EXTENSIONS, file_hint(&v)));
                }
                opts.iq = Some(std::path::PathBuf::from(v));
            }
            "-d" | "--decode" => {
                let paths = decode.get_or_insert_with(Vec::new);
                if let Some(v) = inline {
                    paths.push(std::path::PathBuf::from(v));
                }
            }
            "--keeloq-bf" => {
                let paths = keeloq_bf.get_or_insert_with(Vec::new);
                if let Some(v) = inline {
                    paths.push(std::path::PathBuf::from(v));
                }
            }
            "--emit-next" => {
                let paths = emit_next.get_or_insert_with(Vec::new);
                if let Some(v) = inline {
                    paths.push(std::path::PathBuf::from(v));
                }
            }
            "-o" | "--out" => emit_out = Some(std::path::PathBuf::from(flag_value(inline, &mut it, "--out")?)),
            "--button" => emit_button = Some(headless::parse_button(&flag_value(inline, &mut it, "--button")?)?),
            "--count" => {
                let v = flag_value(inline, &mut it, "--count")?;
                let n = v.parse::<usize>().ok().filter(|&n| (1..=256).contains(&n)).ok_or(format!("invalid --count: {v} (1 to 256)"))?;
                emit_count = Some(n);
            }
            "--jlr-recover" => {
                let paths = jlr_recover.get_or_insert_with(Vec::new);
                if let Some(v) = inline {
                    paths.push(std::path::PathBuf::from(v));
                }
            }
            "--faac-seed-bf" => {
                let paths = faac_seed.get_or_insert_with(Vec::new);
                if let Some(v) = inline {
                    paths.push(std::path::PathBuf::from(v));
                }
            }
            "--type" => bf_types = Some(headless::parse_bf_types(&flag_value(inline, &mut it, "--type")?)?),
            "--save" => save = true,
            "--show" => show = true,
            "--all" => all = true,
            "-v" | "--verbose" => verbose = true,
            "--freq" => {
                let v = flag_value(inline, &mut it, "--freq")?;
                opts.freq = Some(
                    radio::iq_file::parse_frequency_arg(&v)
                        .ok_or(format!("invalid frequency: {v} (MHz like 433.92, or Hz like 433920000)"))?,
                );
            }
            "--rate" => {
                let v = flag_value(inline, &mut it, "--rate")?;
                // Checked here: a rate the decoder refuses (below 200 kS/s) used to fail only later.
                let rate = radio::iq_file::parse_rate_arg(&v)
                    .filter(|&r| r >= radio::iq_file::MIN_FILE_RATE)
                    .ok_or(format!("invalid sample rate: {v} (200k to 40M S/s, e.g. 2M, 2.4M, 250k, 2048000)"))?;
                opts.rate = Some(rate);
            }
            other if !other.starts_with('-') => {
                return Err(format!("unexpected argument {other}: {}", file_hint(other)));
            }
            other => return Err(format!("unknown option: {other}")),
        }
    }
    // One job per run. A second one's paths went into the first one's list and its own work was
    // dropped without a word (`--keeloq-bf a --faac-seed-bf b` ran the KeeLoq search on both).
    let mut jobs = [
        ("--decode", decode.is_some()),
        ("--keeloq-bf", keeloq_bf.is_some()),
        ("--emit-next", emit_next.is_some()),
        ("--jlr-recover", jlr_recover.is_some()),
        ("--faac-seed-bf", faac_seed.is_some()),
    ]
    .into_iter()
    .filter_map(|(flag, given)| given.then_some(flag));
    if let (Some(a), Some(b)) = (jobs.next(), jobs.next()) {
        return Err(format!("{a} and {b} cannot be combined"));
    }
    // --emit-next's own options, ignored by the other jobs, are an error with them too.
    if emit_next.is_none() && (emit_out.is_some() || emit_button.is_some() || emit_count.is_some()) {
        return Err("--out, --button and --count are --emit-next options".to_string());
    }
    if let Some(paths) = keeloq_bf {
        if paths.is_empty() {
            return Err("--keeloq-bf needs at least one file or directory".to_string());
        }
        if opts.iq.is_some() || all || verbose {
            return Err("--keeloq-bf cannot be combined with --iq, --all or --verbose".to_string());
        }
        if show {
            return Err("--show is a --jlr-recover and --faac-seed-bf option".to_string());
        }
        let types = bf_types.unwrap_or_else(|| protocols::keeloq_bf::AUTO_TYPES.to_vec());
        return Ok(CliAction::KeeloqBf(headless::KeeloqBfOptions { paths, freq: opts.freq, rate: opts.rate, types, save }));
    }
    if let Some(paths) = emit_next {
        if paths.is_empty() {
            return Err("--emit-next needs at least one .sub file".to_string());
        }
        if opts.iq.is_some() || all || verbose || bf_types.is_some() || save || show {
            return Err("--emit-next cannot be combined with --iq, --all, --verbose, --type, --save or --show".to_string());
        }
        return Ok(CliAction::EmitNext(headless::EmitNextOptions {
            paths,
            out: emit_out,
            button: emit_button,
            count: emit_count.unwrap_or(1),
            freq: opts.freq,
            rate: opts.rate,
        }));
    }
    if let Some(paths) = faac_seed {
        if paths.is_empty() {
            return Err("--faac-seed-bf needs at least one file or directory".to_string());
        }
        if opts.iq.is_some() || all || verbose || bf_types.is_some() {
            return Err("--faac-seed-bf cannot be combined with --iq, --all, --verbose or --type".to_string());
        }
        return Ok(CliAction::FaacSeed(headless::FaacSeedOptions { paths, freq: opts.freq, rate: opts.rate, save, show }));
    }
    if let Some(paths) = jlr_recover {
        if paths.is_empty() {
            return Err("--jlr-recover needs at least one file or directory".to_string());
        }
        if opts.iq.is_some() || all || verbose || bf_types.is_some() {
            return Err("--jlr-recover cannot be combined with --iq, --all, --verbose or --type".to_string());
        }
        return Ok(CliAction::JlrRecover(headless::JlrRecoverOptions { paths, freq: opts.freq, rate: opts.rate, save, show }));
    }
    if bf_types.is_some() {
        return Err("--type is a --keeloq-bf option".to_string());
    }
    if save || show {
        return Err("--save and --show are key search options (--keeloq-bf, --jlr-recover, --faac-seed-bf)".to_string());
    }
    if let Some(paths) = decode {
        if paths.is_empty() {
            return Err("--decode needs at least one file or directory".to_string());
        }
        if opts.iq.is_some() {
            return Err("--iq and --decode cannot be combined".to_string());
        }
        return Ok(CliAction::Decode(headless::DecodeOptions { paths, freq: opts.freq, rate: opts.rate, all, verbose }));
    }
    if all || verbose {
        return Err("--all and --verbose are --decode options".to_string());
    }
    if opts.iq.is_none() && (opts.freq.is_some() || opts.rate.is_some()) {
        return Err("--freq and --rate describe the --iq recording".to_string());
    }
    Ok(CliAction::Run(opts))
}

/// Restores the terminal when `main` leaves it, whichever way (an error from `?`, a TUI error,
/// a panic unwinding); the panic hook restores it before the message is printed.
struct TerminalGuard;

impl Drop for TerminalGuard {
    fn drop(&mut self) {
        restore_terminal();
    }
}

fn main() -> Result<()> {
    // KAT's SoapySDR helper (kat-radio's src/soapy): a process of its own, started by KAT, never a TUI.
    if std::env::args_os().nth(1).is_some_and(|a| a == radio::SOAPY_HELPER_FLAG) {
        std::process::exit(radio::soapy_helper_main(std::env::args_os().skip(2).map(|a| a.to_string_lossy().into_owned())));
    }
    // The core reads the user's own rainbow tables from KAT's folder; it never looks for it itself.
    if let Some(dir) = storage::resolve_config_dir() {
        kat_core::storage::set_config_dir(dir);
    }
    let cli = match parse_args(std::env::args_os().skip(1)) {
        Ok(CliAction::Run(opts)) => opts,
        Ok(CliAction::Decode(opts)) => std::process::exit(headless::run(&opts)),
        Ok(CliAction::KeeloqBf(opts)) => {
            // A mistyped path used to be skipped silently, and the search ran on fewer captures.
            if let Some(path) = opts.paths.iter().find(|p| !p.exists()) {
                eprintln!("kat: --keeloq-bf {}: no such file or directory", path.display());
                std::process::exit(2);
            }
            std::process::exit(headless::keeloq_bf(&opts))
        }
        Ok(CliAction::EmitNext(opts)) => {
            if let Some(path) = opts.paths.iter().find(|p| !p.exists()) {
                eprintln!("kat: --emit-next {}: no such file or directory", path.display());
                std::process::exit(2);
            }
            std::process::exit(headless::emit_next(&opts))
        }
        Ok(CliAction::JlrRecover(opts)) => {
            if let Some(path) = opts.paths.iter().find(|p| !p.exists()) {
                eprintln!("kat: --jlr-recover {}: no such file or directory", path.display());
                std::process::exit(2);
            }
            std::process::exit(headless::jlr_recover(&opts))
        }
        Ok(CliAction::FaacSeed(opts)) => {
            if let Some(path) = opts.paths.iter().find(|p| !p.exists()) {
                eprintln!("kat: --faac-seed-bf {}: no such file or directory", path.display());
                std::process::exit(2);
            }
            std::process::exit(headless::faac_seed(&opts))
        }
        Ok(CliAction::Update) => std::process::exit(update::run_cli()),
        Ok(CliAction::Help) => {
            println!("KAT v{VERSION} - Keyfob Analysis Toolkit\n\n{USAGE}");
            return Ok(());
        }
        Ok(CliAction::Version) => {
            println!("kat {VERSION}");
            return Ok(());
        }
        Err(e) => {
            eprintln!("kat: {e}\nRun kat --help for the options.");
            std::process::exit(2);
        }
    };
    if let Some(path) = &cli.iq {
        if !path.is_file() {
            eprintln!("kat: --iq {}: no such file", path.display());
            std::process::exit(2);
        }
    }

    // Check if we have a TTY first
    if !std::io::stdout().is_terminal() {
        eprintln!("Error: KAT requires a terminal (TTY) to run.");
        eprintln!("Please run this program in a real terminal, not via a script or IDE runner.");
        std::process::exit(1);
    }

    // Set up panic hook to restore terminal on panic
    let default_panic = panic::take_hook();
    panic::set_hook(Box::new(move |panic_info| {
        // A GPU search's own thread (wgpu panics there when the device is lost): the search goes
        // on on the CPU and the TUI keeps running, so the terminal stays as it is and the panic
        // goes to the log, not over the screen.
        #[cfg(feature = "gpu")]
        if crate::gpu::on_gpu_thread() {
            tracing::error!("GPU search thread: {panic_info}");
            return;
        }
        restore_terminal();
        default_panic(panic_info);
    }));

    // Initialize logging to a file (not stdout, which would corrupt TUI)
    let log_file = crate::storage::resolve_config_dir()
        .unwrap_or_else(|| std::path::PathBuf::from(".").join("KAT"))
        .join("kat.log");
    
    // Create log directory if needed
    if let Some(parent) = log_file.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    
    // Set up file-based logging
    if let Ok(file) = std::fs::File::create(&log_file) {
        tracing_subscriber::registry()
            .with(
                tracing_subscriber::EnvFilter::try_from_default_env()
                    // The RTL-SDR driver's own messages too (the tuner it found, a step of opening
                    // a dongle that failed), but not the R820T driver's line per retune.
                    .unwrap_or_else(|_| "kat=info,rtl_sdr_rs=info,rtl_sdr_rs::tuners::r82xx=warn".into()),
            )
            .with(
                tracing_subscriber::fmt::layer()
                    .with_target(false)
                    .with_writer(std::sync::Mutex::new(file))
                    .with_ansi(false)
            )
            .init();
    }

    tracing::info!("Starting KAT v{}", VERSION);

    // Create the app (config, radio probe, saved session) before the terminal goes raw: an error
    // here (e.g. the config folder cannot be created) prints normally and leaves the shell usable.
    let mut app = App::new()?;
    if let Some(path) = cli.iq {
        // A file needs no radio: skip the "no device" warning, but not the restore and import
        // prompts (skipping the restore prompt left autosave off for the whole run).
        if app.input_mode == InputMode::HackRfNotDetected {
            app.input_mode = app.next_startup_mode();
        }
        app.start_iq_file(path, cli.freq, cli.rate);
    }
    // What an earlier update left beside the binary, and whether a newer KAT is out (in the
    // background, unless config.ini's update_check is off; src/update.rs).
    update::remove_old_files();
    app.start_update_check();

    // Trap SIGTERM / SIGHUP before entering raw mode so external shutdown restores the terminal
    // and flushes the saved session cleanly.
    term_signal::install();

    // Setup terminal (restored by the guard on every way out, before an error is printed)
    enable_raw_mode()?;
    let _restore = TerminalGuard;
    execute!(io::stdout(), EnterAlternateScreen)?;
    let backend = CrosstermBackend::new(io::stdout());
    let mut terminal = Terminal::new(backend)?;

    // An error is printed once, by `main`'s return, after the guard restored the terminal and
    // the app saved the session.
    run_app(&mut terminal, &mut app)
}

/// Run an app action from the key loop; if it fails (a radio that won't start or retune, a file
/// that can't be read or written…), say so in the status bar and keep going instead of ending KAT.
macro_rules! report {
    ($app:expr, $action:expr) => {
        if let Err(e) = $action {
            tracing::warn!("{e:#}");
            $app.last_error = Some(format!("{e:#}"));
        }
    };
}

fn run_app<B: ratatui::backend::Backend>(terminal: &mut Terminal<B>, app: &mut App) -> Result<()> {
    loop {
        if term_signal::requested() {
            tracing::info!("Termination signal received; shutting down cleanly");
            return Ok(());
        }
        // Under a filter the selection is a capture the list shows (app/list_view.rs).
        app.keep_selection_shown();
        terminal.draw(|f| draw_ui(f, app))?;

        // Queued transmissions go out one per pass, each after a frame that shows it ("Transmitting
        // 3/20…"), with the keys typed meanwhile read in between: Esc cancels the rest. (The whole
        // queue used to run without reading keys, so they all ran afterwards: q quit KAT.)
        let transmitting = app.has_pending_transmit();
        let wait = std::time::Duration::from_millis(if transmitting { 0 } else { 100 });
        let had_event = match event::poll(wait) {
            Ok(v) => v,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e.into()),
        };
        if term_signal::requested() {
            tracing::info!("Termination signal received; shutting down cleanly");
            return Ok(());
        }
        if had_event {
            if let Event::Key(key) = event::read()? {
                let pressed = key.kind == KeyEventKind::Press;
                // Ctrl-U / Ctrl-W / Alt-Backspace in a text field: clear it, delete its last word.
                let edited = pressed && app.line_edit_key(&key);
                // Ctrl-C, Ctrl-H; other Ctrl / Alt characters are dropped (app/input.rs).
                let code = app.key_code(&key).filter(|_| pressed && !edited);
                if let Some(code) = code {
                    // In the list every key is a new action: the last message or error goes.
                    let had_message = app.status_message.is_some() || app.last_error.is_some();
                    if app.input_mode == InputMode::Normal {
                        app.clear_messages();
                    }
                    match app.input_mode {
                        InputMode::Normal => match code {
                            // Ctrl-C arrives as q; both ask first while work runs (app/input.rs).
                            KeyCode::Char('q') => {
                                if app.request_quit() {
                                    return Ok(());
                                }
                            }
                            KeyCode::Char(':') => {
                                app.input_mode = InputMode::Command;
                                app.command_input.clear();
                            }
                            // What the list shows, and in which order (app/list_view.rs).
                            KeyCode::Char('/') => app.open_filter(),
                            KeyCode::Char('s') => app.sort_by_next_column(),
                            KeyCode::Char('S') => app.reverse_sort(),
                            KeyCode::Char('j') | KeyCode::Down => {
                                app.next_capture();
                            }
                            KeyCode::Char('k') | KeyCode::Up => {
                                app.previous_capture();
                            }
                            KeyCode::PageDown => app.page_captures(1),
                            KeyCode::PageUp => app.page_captures(-1),
                            KeyCode::Home | KeyCode::Char('g') => app.select_capture_edge(false),
                            KeyCode::End | KeyCode::Char('G') => app.select_capture_edge(true),
                            KeyCode::Char('r') => {
                                report!(app, app.toggle_receiving());
                            }
                            // Every radio at once; 1-9 select the radio the tuning keys and
                            // commands act on (app/radios.rs).
                            KeyCode::Char('R') => {
                                report!(app, app.toggle_all_receiving());
                            }
                            KeyCode::Char(c @ '1'..='9') => app.select_radio(c as usize - '1' as usize),
                            KeyCode::Char('d') => {
                                report!(app, app.delete_selected_capture());
                            }
                            KeyCode::Char('u') => app.undo_delete(),
                            // What the selected capture is: the Analyze report.
                            KeyCode::Char('a') => app.analyze_selected(),
                            // What its remote's bits mean: the presses of that remote lined up.
                            KeyCode::Char('c') => app.compare_selected(),
                            KeyCode::Enter => {
                                // Action menu of the selected capture (it stays on that capture)
                                app.open_signal_menu();
                            }
                            // Year / Make / Model / Region / Command of the selected capture
                            KeyCode::Char('i') => app.edit_selected_metadata(),
                            KeyCode::Tab => {
                                // Open settings selector
                                app.input_mode = InputMode::SettingsSelect;
                                app.settings_field_index = 0;
                            }
                            KeyCode::Char('?') | KeyCode::F(1) => app.open_help(),
                            // Esc clears the message (above) and drops queued transmissions.
                            // With neither there, it clears the list's filter: one thing a
                            // press, so dismissing a message does not cost the filter.
                            KeyCode::Esc => {
                                if !app.cancel_transmit_queue() && !had_message {
                                    app.clear_filter();
                                }
                            }
                            _ => {}
                        },

                        // The list's filter, typed (app/list_view.rs).
                        InputMode::Filter => app.filter_key(code),

                        InputMode::Command => match code {
                            KeyCode::Enter => {
                                let command = app.command_input.clone();
                                app.remember_command(&command);
                                report!(app, app.execute_command(&command));
                                if app.quit_requested {
                                    return Ok(());
                                }
                                app.command_input.clear();
                                if app.input_mode == InputMode::Command {
                                    app.input_mode = InputMode::Normal;
                                }
                            }
                            KeyCode::Char(c) => {
                                app.command_input.push(c);
                                app.command_edited();
                            }
                            // Backspace on the empty line closes it, as in vi.
                            KeyCode::Backspace if app.command_input.is_empty() => {
                                app.command_edited();
                                app.input_mode = InputMode::Normal;
                            }
                            KeyCode::Backspace => {
                                app.command_input.pop();
                                app.command_edited();
                            }
                            // The commands run before, and back to what was being typed.
                            KeyCode::Up => app.command_history_step(true),
                            KeyCode::Down => app.command_history_step(false),
                            KeyCode::Esc => {
                                app.command_input.clear();
                                app.command_edited();
                                app.input_mode = InputMode::Normal;
                            }
                            _ => {}
                        },

                        // The menu acts on the capture it was opened for, and its highlight stays on
                        // the same action when the list changes (app/input.rs).
                        InputMode::SignalMenu => match code {
                            KeyCode::Up | KeyCode::Char('k') => app.signal_menu_move(false),
                            KeyCode::Down | KeyCode::Char('j') => app.signal_menu_move(true),
                            KeyCode::Enter => {
                                report!(app, app.execute_signal_action());
                                // Only return to Normal if the action didn't change
                                // input mode (e.g. ExportFob sets FobMetaYear)
                                if app.input_mode == InputMode::SignalMenu {
                                    app.input_mode = InputMode::Normal;
                                }
                            }
                            KeyCode::Esc => {
                                app.input_mode = InputMode::Normal;
                            }
                            _ => {}
                        },

                        InputMode::SettingsSelect => match code {
                            KeyCode::Left | KeyCode::Char('h') => {
                                if app.settings_field_index > 0 {
                                    app.settings_field_index -= 1;
                                }
                            }
                            KeyCode::Right | KeyCode::Char('l') => {
                                if app.settings_field_index + 1 < app.settings_fields().len() {
                                    app.settings_field_index += 1;
                                }
                            }
                            // Tab / Shift-Tab go round the tabs.
                            KeyCode::Tab | KeyCode::BackTab => {
                                let tabs = app.settings_fields().len().max(1);
                                let step = if code == KeyCode::Tab { 1 } else { tabs - 1 };
                                app.settings_field_index = (app.settings_field_index + step) % tabs;
                            }
                            KeyCode::Enter => {
                                // Enter edit mode for this field
                                app.settings_value_index = app.current_settings_value_index();
                                app.input_mode = InputMode::SettingsEdit;
                            }
                            KeyCode::Esc => {
                                app.input_mode = InputMode::Normal;
                            }
                            _ => {}
                        },

                        InputMode::SettingsEdit => match code {
                            KeyCode::Up | KeyCode::Char('k') => {
                                if app.settings_value_index > 0 {
                                    app.settings_value_index -= 1;
                                }
                            }
                            KeyCode::Down | KeyCode::Char('j') => {
                                let max = app.settings_value_count();
                                if app.settings_value_index + 1 < max {
                                    app.settings_value_index += 1;
                                }
                            }
                            KeyCode::Enter => {
                                report!(app, app.apply_settings_value());
                                app.input_mode = InputMode::SettingsSelect;
                            }
                            KeyCode::Esc => {
                                app.input_mode = InputMode::SettingsSelect;
                            }
                            _ => {}
                        },

                        // Startup: HackRF not detected — any key to dismiss
                        InputMode::HackRfNotDetected => {
                            // Next: session restore prompt, then import prompt, then normal.
                            app.input_mode = app.next_startup_mode();
                        }

                        // Startup: found .fob files, y/n to import
                        InputMode::StartupImport => match code {
                            KeyCode::Char('y') | KeyCode::Char('Y') => {
                                report!(app, app.import_fob_files());
                                app.input_mode = InputMode::Normal;
                            }
                            KeyCode::Char('n') | KeyCode::Char('N') | KeyCode::Esc => {
                                app.skip_fob_import();
                                app.input_mode = InputMode::Normal;
                            }
                            _ => {}
                        },

                        // `:clear` cannot be undone: its y also forgets the last delete (`u`).
                        InputMode::ConfirmClear if matches!(code, KeyCode::Char('y' | 'Y')) => {
                            app.forget_deleted();
                            report!(app, app.handle_app_mode_key(code));
                        }

                        // Session restore prompt, :clear confirmation, Analyze and Compare overlays
                        // (app/persistence.rs)
                        InputMode::SessionRestore
                        | InputMode::ConfirmClear
                        | InputMode::Analyze
                        | InputMode::Compare => {
                            report!(app, app.handle_app_mode_key(code));
                        }

                        // "Quit? … is still running", `:delete all` (y/n; app/input.rs)
                        InputMode::ConfirmQuit | InputMode::ConfirmDeleteAll => {
                            if app.confirm_prompt_key(code) {
                                return Ok(());
                            }
                        }

                        // Export form (file name, .fob vehicle details) and capture metadata (`i`):
                        // Tab / Shift-Tab / Up / Down move between fields (app/input.rs)
                        InputMode::ExportFilename
                        | InputMode::FobMetaYear
                        | InputMode::FobMetaMake
                        | InputMode::FobMetaModel
                        | InputMode::FobMetaRegion
                        | InputMode::FobMetaCommand
                        | InputMode::FobMetaNotes
                        | InputMode::CaptureMetaYear
                        | InputMode::CaptureMetaMake
                        | InputMode::CaptureMetaModel
                        | InputMode::CaptureMetaRegion
                        | InputMode::CaptureMetaCommand => app.form_field_key(code),

                        // :new picker / field form, "Send button…" list (app/add_manually.rs)
                        InputMode::NewRemote | InputMode::NewRemoteEdit | InputMode::SendButton => {
                            // In the list, Esc first drops a transmission not sent yet.
                            let cancelled = code == KeyCode::Esc
                                && app.input_mode == InputMode::SendButton
                                && app.cancel_transmit_queue();
                            if !cancelled {
                                app.handle_add_manually_key(code);
                            }
                        }

                        // Folders, parent (Left / Backspace), files (app/input.rs)
                        InputMode::LoadFileBrowser => report!(app, app.load_browser_key(code)),

                        // Scroll within the text, Esc / Enter / q close (app/input.rs)
                        InputMode::License
                        | InputMode::Credits
                        | InputMode::Help
                        | InputMode::Radios
                        | InputMode::Flipper
                        | InputMode::Hitag2Key
                        | InputMode::UpdateNotes => {
                            app.overlay_key(code)
                        }
                    }
                }
            }
        }
        // After a key, draw its result (a prompt, a menu) before the next transmission blocks.
        if transmitting && !had_event {
            report!(app, app.step_transmit_queue());
        }

        // Process any pending radio events
        report!(app, app.process_radio_events());
        // IQ file progress, recordings, hopping (src/app/rx.rs)
        app.poll_rx();
        // The check for a newer KAT, the download of `:update` (src/app/updates.rs)
        app.poll_update();
        // The open signal menu follows its capture's actions (app/input.rs)
        app.sync_signal_menu();
    }
}

#[cfg(test)]
mod cli_tests {
    use super::*;

    /// A file name that is not UTF-8 (Latin-1 `café.sub`): kept as a path after `--decode`;
    /// elsewhere an error, not the panic of `std::env::args`.
    #[cfg(unix)]
    #[test]
    fn arguments_that_are_not_utf8() {
        use std::ffi::OsString;
        use std::os::unix::ffi::OsStringExt;
        let latin1 = OsString::from_vec(b"caf\xe9.sub".to_vec());
        match parse_args(vec![OsString::from("--decode"), latin1.clone()]) {
            Ok(CliAction::Decode(o)) => assert_eq!(o.paths, vec![std::path::PathBuf::from(latin1.clone())]),
            other => panic!("{other:?}"),
        }
        assert!(parse_args(vec![OsString::from("--freq"), latin1.clone()]).unwrap_err().contains("not valid UTF-8"));
        assert!(parse_args(vec![latin1]).unwrap_err().contains("not valid UTF-8"));
    }

    fn args(a: &[&str]) -> Vec<String> {
        a.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn parses_iq_options() {
        assert_eq!(parse_args(args(&[])), Ok(CliAction::Run(CliOptions::default())));
        assert_eq!(
            parse_args(args(&["--iq", "fob.cu8", "--freq", "433.92", "--rate=2.4M"])),
            Ok(CliAction::Run(CliOptions {
                iq: Some("fob.cu8".into()),
                freq: Some(433_920_000),
                rate: Some(2_400_000),
            }))
        );
        assert_eq!(parse_args(args(&["--help"])), Ok(CliAction::Help));
        assert_eq!(parse_args(args(&["-V"])), Ok(CliAction::Version));
        assert_eq!(parse_args(args(&["--update"])), Ok(CliAction::Update));
        assert!(parse_args(args(&["--iq"])).is_err());
        assert!(parse_args(args(&["--freq", "433.92"])).is_err());
        assert!(parse_args(args(&["--bogus"])).is_err());
        assert!(parse_args(args(&["--iq", "x.cs8", "--rate", "fast"])).is_err());
    }

    #[test]
    fn parses_decode_options() {
        let decode = |paths: &[&str], freq, rate, all| {
            Ok(CliAction::Decode(headless::DecodeOptions {
                paths: paths.iter().map(std::path::PathBuf::from).collect(),
                freq,
                rate,
                all,
                verbose: false,
            }))
        };
        assert_eq!(parse_args(args(&["--decode", "a.sub", "dir"])), decode(&["a.sub", "dir"], None, None, false));
        assert_eq!(
            parse_args(args(&["--freq", "315", "-d", "x.cu8", "--all", "--rate=250k"])),
            decode(&["x.cu8"], Some(315_000_000), Some(250_000), true)
        );
        assert_eq!(parse_args(args(&["--decode=a.sub", "b.sub"])), decode(&["a.sub", "b.sub"], None, None, false));
        assert!(parse_args(args(&["--decode"])).is_err());
        assert_eq!(
            parse_args(args(&["--keeloq-bf", "a.cu8", "b.cu8", "--type", "8", "--save"])),
            Ok(CliAction::KeeloqBf(headless::KeeloqBfOptions {
                paths: vec!["a.cu8".into(), "b.cu8".into()],
                types: vec![8],
                save: true,
                ..Default::default()
            }))
        );
        assert_eq!(
            parse_args(args(&["--keeloq-bf", "dir"])),
            Ok(CliAction::KeeloqBf(headless::KeeloqBfOptions { paths: vec!["dir".into()], types: vec![6, 7], ..Default::default() }))
        );
        assert!(parse_args(args(&["--keeloq-bf", "x", "--type", "5"])).is_err());
        assert!(parse_args(args(&["--keeloq-bf", "x", "--decode", "y"])).is_err());
        // Both searches at once is an argument error in either order (it ran the KeeLoq search alone).
        for a in [&["--keeloq-bf", "a.sub", "--jlr-recover", "b.sub"], &["--jlr-recover", "b.sub", "--keeloq-bf", "a.sub"]] {
            assert!(parse_args(args(a)).unwrap_err().contains("--jlr-recover"), "{a:?}");
        }
        // So is any other pair of jobs: the second one's files went into the first one's list and its
        // own work was dropped.
        let jobs = ["--decode", "--keeloq-bf", "--emit-next", "--jlr-recover", "--faac-seed-bf"];
        for a in jobs {
            assert!(parse_args(args(&[a, "x.sub"])).is_ok(), "{a}");
            for b in jobs.into_iter().filter(|&b| b != a) {
                let e = parse_args(args(&[a, "x.sub", b, "y.sub"])).unwrap_err();
                assert!(e.contains(a) && e.contains(b), "{a} {b}: {e}");
            }
        }
        // --emit-next's options with another job were ignored.
        for a in [["--keeloq-bf", "x.sub", "--count", "3"], ["--decode", "x.sub", "--button", "lock"], ["--faac-seed-bf", "x.sub", "-o", "y.sub"]] {
            assert!(parse_args(args(&a)).unwrap_err().contains("--emit-next"), "{a:?}");
        }
        assert!(parse_args(args(&["--save"])).is_err());
        assert!(parse_args(args(&["--show"])).is_err());
        assert!(parse_args(args(&["--all"])).is_err());
        assert!(parse_args(args(&["--iq", "x.cs8", "--decode", "y.sub"])).is_err());
    }

    /// Mistakes get a message that says what to do instead.
    #[test]
    fn argument_errors_explain_the_fix() {
        let err = |a: &[&str]| parse_args(args(a)).unwrap_err();
        // A rate the decoder refuses is rejected up front, with the range.
        let e = err(&["--decode", "x.cu8", "--rate", "150k"]);
        assert!(e.contains("150k") && e.contains("200k to 40M"), "{e}");
        assert!(parse_args(args(&["--decode", "x.cu8", "--rate", "200k"])).is_ok());
        // A bare file: how to open it.
        let e = err(&["rec.cu8"]);
        assert!(e.contains("kat --iq rec.cu8") && e.contains("kat --decode rec.cu8"), "{e}");
        let e = err(&["Garage.SUB"]);
        assert!(e.contains("kat --decode Garage.SUB") && e.contains(":load"), "{e}");
        // --iq only takes IQ recordings (a .sub used to fail inside the TUI).
        let e = err(&["--iq", "foo.sub"]);
        assert!(e.contains("not an IQ recording") && e.contains("kat --decode foo.sub"), "{e}");
        assert!(err(&["--iq", "notes.fob"]).contains(":load notes.fob"));
        assert_eq!(err(&["--bogus"]), "unknown option: --bogus");
        assert!(err(&["--freq", "x"]).contains("433.92"));
    }

    /// The short aliases and the exit status are in --help.
    #[test]
    fn usage_lists_aliases_and_exit_status() {
        for needle in ["-d, --decode", "-v, --verbose", "-h, --help", "-V, --version", "Exit status: 0", "200k to 40M", "--emit-next"] {
            assert!(USAGE.contains(needle), "{needle}");
        }
        assert_eq!(parse_args(args(&["-d", "a.sub", "-v"])).map(|a| matches!(a, CliAction::Decode(o) if o.verbose)), Ok(true));
    }

    /// `--emit-next` takes paths, a button name or code, a count and an output path, and rejects its
    /// options when they appear without it or with a conflicting mode.
    #[test]
    fn parses_emit_next_options() {
        let emit = |paths: &[&str], out: Option<&str>, button, count| {
            Ok(CliAction::EmitNext(headless::EmitNextOptions {
                paths: paths.iter().map(std::path::PathBuf::from).collect(),
                out: out.map(std::path::PathBuf::from),
                button,
                count,
                freq: None,
                rate: None,
            }))
        };
        assert_eq!(parse_args(args(&["--emit-next", "a.sub"])), emit(&["a.sub"], None, None, 1));
        assert_eq!(
            parse_args(args(&["--emit-next", "a.sub", "--button", "unlock", "--count", "3", "-o", "n.sub"])),
            emit(&["a.sub"], Some("n.sub"), Some(0x02), 3)
        );
        assert_eq!(parse_args(args(&["--emit-next=a.sub", "--button=0x0A"])), emit(&["a.sub"], None, Some(0x0A), 1));
        assert!(parse_args(args(&["--emit-next"])).is_err());
        assert!(parse_args(args(&["--emit-next", "a.sub", "--button", "wiggle"])).is_err());
        assert!(parse_args(args(&["--emit-next", "a.sub", "--count", "0"])).is_err());
        // The options need --emit-next, and the mode does not mix with --decode.
        assert!(parse_args(args(&["--out", "n.sub"])).unwrap_err().contains("--emit-next"));
        assert!(parse_args(args(&["--emit-next", "a.sub", "--decode", "b.sub"])).is_err());
    }

    #[cfg(unix)]
    #[test]
    fn sigterm_and_sighup_set_termination_flag() {
        extern "C" {
            fn raise(sig: std::ffi::c_int) -> std::ffi::c_int;
        }
        term_signal::install();
        for sig in [term_signal::SIGTERM, term_signal::SIGHUP] {
            term_signal::reset();
            assert!(!term_signal::requested());
            // SAFETY: signal handler is installed above and only performs an atomic store.
            assert_eq!(unsafe { raise(sig) }, 0);
            assert!(term_signal::requested(), "signal {sig} did not set termination flag");
        }
        term_signal::reset();
    }
}
