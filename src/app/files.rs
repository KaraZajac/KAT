//! Files the app writes and reads.
//!
//! - **Exports** (`.fob`, RAW `.sub`, Flipper key `.sub`): [App::export_path] puts the name in the
//!   export folder and never replaces a file (`_2`, `_3`, … before the extension,
//!   [crate::export::unique_path]); [App::report_export] ends with "Exported to <full path>", or
//!   reports why the write failed. A failed export (an unplugged Flipper SD card as the export
//!   folder, a read-only or full disk, a name the file system refuses) used to end KAT and lose
//!   the session's unsaved work; now it is a line in the status bar.
//! - **Imports** (the startup import, `:load`, the load browser): an [Importer] reads each `.sub`
//!   (key file or RAW, any case of the extension) or `.fob` file, and [import_summary] says what
//!   came of it: "Imported 15 captures from Kia3.sub", "Nothing imported from notes.fob: <why>",
//!   "Imported 12 captures from 3 files (1 failed: x.sub: <why>)". Read errors used to go to the
//!   log only, under an "Imported" message. A RAW file with damaged `RAW_Data` lines is imported as
//!   far as it reads, and the status line ends with what was skipped ([damage_note]).

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use super::App;
use crate::capture::{Capture, CaptureStatus, StoredLevelDuration};
use crate::export::flipper::{self, SubContent, SubFile};
use crate::protocols::{has_checksum, DecodedSignal, FlipperKey, ProtocolRegistry};
use crate::radio::LevelDuration;

/// Longest file name stem KAT suggests for an export: file systems take 255 bytes, and the stem
/// leaves room for a `_NN` suffix and the extension.
const MAX_STEM_BYTES: usize = 120;

/// A suggested export name every export folder accepts, a Flipper's FAT SD card included: the
/// characters FAT and Windows refuse (`< > : " / \ | ? *`, control characters) become `-`, and a
/// long name is cut (at a character boundary).
pub(super) fn safe_stem(name: &str) -> String {
    let mut out: String = name
        .trim()
        .chars()
        .map(|c| if c.is_control() || "<>:\"/\\|?*".contains(c) { '-' } else { c })
        .collect();
    if out.len() > MAX_STEM_BYTES {
        let cut = (0..=MAX_STEM_BYTES).rev().find(|&i| out.is_char_boundary(i)).unwrap_or(0);
        out.truncate(cut);
    }
    out
}

/// The file an export of the typed name writes in `dir`: `.ext` added unless already typed (in
/// any case), and a name no file has yet.
pub(super) fn export_file(dir: &Path, typed: &str, ext: &str) -> PathBuf {
    let typed = typed.trim();
    let suffix = format!(".{ext}");
    let has_ext = typed.len() > suffix.len()
        && typed.is_char_boundary(typed.len() - suffix.len())
        && typed[typed.len() - suffix.len()..].eq_ignore_ascii_case(&suffix);
    let name = if has_ext { typed.to_string() } else { format!("{typed}{suffix}") };
    crate::export::unique_path(&dir.join(name))
}

/// Whether the list already has this signal (same protocol, data, serial, button and counter).
/// Unknown signals (no protocol) are never duplicates, so they can be kept for research.
///
/// `data` is the first 64 bits of a frame: in a longer one (Honda V5's 135 bits, Ford V1,
/// Continental) they hold the fixed part only, so every later press of a button looked like the
/// first and was left out. The counter tells the presses apart. The rest of the frame
/// (`data_extra`) is not compared: in some protocols it changes with every repeat of one press
/// (Somfy Keytis), which would list a press several times.
pub(super) fn is_duplicate(captures: &[Capture], capture: &Capture) -> bool {
    captures.iter().any(|c| is_same_signal(c, capture))
}

fn is_same_signal(a: &Capture, b: &Capture) -> bool {
    a.protocol.is_some()
        && (&a.protocol, a.data, a.serial, a.button, a.counter) == (&b.protocol, b.data, b.serial, b.button, b.counter)
}

/// A repeat of a listed signal ([is_duplicate]) whose check holds, where the listed copy was damaged or cut short: the
/// listed capture becomes this copy. A press was shown by the first copy that was read, as failed although the next one
/// was whole. Its id, its time, its file and what the user wrote about it stay. (KAT's own transmission of the signal,
/// heard by another of its radios, is no copy of the remote's.)
pub(super) fn take_whole_copy(captures: &mut [Capture], copy: &Capture) {
    let Some(listed) = captures.iter_mut().rev().find(|c| is_same_signal(c, copy)) else { return };
    if listed.crc_valid || !copy.crc_valid || listed.own_tx.is_some() != copy.own_tx.is_some() {
        return;
    }
    let was = std::mem::replace(listed, copy.clone());
    (listed.id, listed.timestamp, listed.source_file) = (was.id, was.timestamp, was.source_file);
    (listed.year, listed.make, listed.model, listed.region, listed.command) = (was.year, was.make, was.model, was.region, was.command);
    listed.location = was.location.or(listed.location.take());
}

/// Every frame in a capture's pulses, by the path it was received on or, imported, by its preset's modulation.
fn frames_in(protocols: &mut ProtocolRegistry, capture: &Capture) -> Vec<(String, DecodedSignal)> {
    let pairs: Vec<LevelDuration> = capture.raw_pairs.iter().map(|p| LevelDuration::new(p.level, p.duration_us)).collect();
    let found = match capture.received_rf {
        Some(_) => protocols.process_signal_stream_path(&pairs, capture.frequency, capture.received_rf),
        None => protocols.process_signal_stream_rf(&pairs, capture.frequency, capture.rf_preset.as_ref().and_then(|p| p.rf())),
    };
    found.into_iter().map(|(name, d, _)| (name, d)).collect()
}

/// Read the captures of a saved session that failed their check once more. The KAT that saved them did not know the
/// checks this one knows (Kia Mobis, BMW FZV, Mazda V1 ...): good frames of theirs came back as failed.
pub(super) fn check_again(protocols: &mut ProtocolRegistry, captures: &mut [Capture]) {
    for c in captures.iter_mut().filter(|c| c.crc_checked() && !c.crc_valid && !c.raw_pairs.is_empty()) {
        let own = |name: &str, d: &DecodedSignal| {
            c.protocol.as_deref() == Some(name) && (d.data, d.serial, d.button, d.counter) == (c.data, c.serial, c.button, c.counter)
        };
        let whole = frames_in(protocols, c).into_iter().find(|(name, d)| d.crc_valid && own(name, d));
        if let Some((_, d)) = whole {
            set_decode(c, &d);
        }
    }
}

impl App {
    /// Where an export of the typed name goes ([export_file]) in the export folder, which is
    /// created if needed. Err: the message for the status line (the folder cannot be created).
    pub(super) fn export_path(&self, typed: &str, ext: &str) -> Result<PathBuf, String> {
        let dir = self.storage.export_dir();
        if typed.trim().is_empty() {
            return Err("File name cannot be empty".to_string());
        }
        // The reason first: a long path is cut off at the end of the status line.
        std::fs::create_dir_all(dir).map_err(|e| {
            format!(
                "Export failed: {e} (the export folder cannot be created; check export_directory in config.ini): {}",
                dir.display()
            )
        })?;
        Ok(export_file(dir, typed, ext))
    }

    /// Report an export of `path` in the status line: "Exported to <full path>", or why it failed.
    /// Returns whether it was written.
    pub(super) fn report_export(&mut self, path: &Path, result: anyhow::Result<()>) -> bool {
        match result {
            Ok(()) => {
                self.status_message = Some(format!("Exported to {}", path.display()));
                true
            }
            Err(e) => {
                tracing::warn!("Export to {:?} failed: {e:#}", path);
                self.last_error = Some(format!("Export failed: {e:#}: {}", path.display()));
                false
            }
        }
    }
}

/// What importing one file did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum FileImport {
    /// Captures added (one or more).
    Added(usize),
    /// Read, but nothing to add: why.
    Nothing(String),
    /// Not readable, or not a file KAT imports: why.
    Failed(String),
}

/// Imports files into the capture list (the parts of [App] it needs, so tests run it without a
/// radio or a config folder).
pub(super) struct Importer<'a> {
    pub protocols: &'a mut ProtocolRegistry,
    pub captures: &'a mut Vec<Capture>,
    pub next_id: &'a mut u32,
    /// Unknown signals are listed too (config `show_unknown_signals`).
    pub show_unknown: bool,
    /// A signal already in the list is not added again (config `ignore_duplicates`).
    pub ignore_duplicates: bool,
    /// `PSA [unchecked]` frames the files held, for `autobf` to list only if their key is found.
    pub unchecked: Vec<Capture>,
    /// For each capture's `source_file` (the path relative to it).
    pub import_dir: &'a Path,
    /// Notes on files that were read only in part ("x.sub: damaged file: …"), for the status line.
    pub notes: Vec<String>,
}

impl Importer<'_> {
    /// Import one file: its name (for the summary) and what came of it.
    pub fn import(&mut self, path: &Path) -> (String, FileImport) {
        let name = path.file_name().unwrap_or(path.as_os_str()).to_string_lossy().into_owned();
        let result = match std::fs::read_to_string(path) {
            Err(e) => FileImport::Failed(format!("cannot read it ({e})")),
            Ok(text) if crate::export::has_extension(path, "sub") => match flipper::parse_sub_content(&text) {
                Ok(SubContent::Key(key)) => self.import_key(path, &key),
                Ok(SubContent::Raw(sub)) => {
                    if let Some(damage) = &sub.damage {
                        tracing::warn!("Import {:?}: {damage}", path);
                        self.notes.push(format!("{name}: {damage}"));
                    }
                    self.import_raw(path, sub)
                }
                Err(e) => FileImport::Failed(format!("{e:#}")),
            },
            Ok(text) => self.import_fob(path, &text),
        };
        if let FileImport::Failed(why) = &result {
            tracing::warn!("Import {:?}: {why}", path);
        }
        (name, result)
    }

    /// Add `capture` unless the list has it (and duplicates are ignored); it gets the next id and
    /// its source file. Repeats within one file are merged before this, either way.
    fn add(&mut self, mut capture: Capture, path: &Path) -> bool {
        if self.ignore_duplicates && is_duplicate(self.captures, &capture) {
            take_whole_copy(self.captures, &capture);
            return false;
        }
        capture.id = *self.next_id;
        *self.next_id += 1;
        capture.source_file = Some(App::path_relative_to_import(path, self.import_dir));
        self.captures.push(capture);
        true
    }

    /// A Flipper key file, rebuilt by its protocol (`docs/flipper_key_files.md`).
    fn import_key(&mut self, path: &Path, key: &FlipperKey) -> FileImport {
        match flipper::capture_from_key(key, self.protocols, *self.next_id) {
            Ok(capture) => match self.add(capture, path) {
                true => FileImport::Added(1),
                false => FileImport::Nothing("its key is already in the list".to_string()),
            },
            Err(e) => FileImport::Failed(format!("{e:#}")),
        }
    }

    /// A RAW (or BinRAW) `.sub`: decoded as a stream (ProtoPirate's sub_decode), gated by the
    /// file's preset modulation (AM/FM) as Flipper-ARF does; one capture per distinct decode.
    fn import_raw(&mut self, path: &Path, sub: SubFile) -> FileImport {
        let pairs: Vec<LevelDuration> = sub.pairs.iter().map(|p| LevelDuration::new(p.level, p.duration_us)).collect();
        let rf = sub.preset.as_ref().and_then(|p| p.rf());
        let decodes = self.protocols.process_signal_stream_rf(&pairs, sub.frequency, rf);
        let decoded_any = !decodes.is_empty();
        // The same signal can decode at several stream positions (e.g. Ford V0 across bursts). The
        // counter is part of what makes it the same ([is_duplicate]): a file of several presses
        // of a long-frame remote lists every press. With each: whether a copy of it held its check.
        let mut seen: HashMap<(String, u64, Option<u32>, Option<u8>, Option<u16>), bool> = HashMap::new();
        let mut added = 0;
        for (protocol_name, decoded, segment) in decodes {
            let same = (protocol_name.clone(), decoded.data, decoded.serial, decoded.button, decoded.counter);
            let before = seen.get(&same).copied();
            if before.is_some_and(|whole| whole || !decoded.crc_valid) {
                continue;
            }
            seen.insert(same, decoded.crc_valid);
            let raw: Vec<StoredLevelDuration> =
                segment.iter().map(|p| StoredLevelDuration { level: p.level, duration_us: p.duration_us }).collect();
            let mut capture = Capture::from_pairs_with_rf(*self.next_id, sub.frequency, raw, None);
            capture.rf_preset = sub.preset.clone();
            capture.protocol = Some(protocol_name);
            set_decode(&mut capture, &decoded);
            if before.is_some() {
                take_whole_copy(self.captures, &capture);
                continue;
            }
            if capture.protocol.as_deref() == Some(crate::protocols::PSA_UNCHECKED_NAME) {
                capture.source_file = Some(App::path_relative_to_import(path, self.import_dir));
                self.unchecked.push(capture);
                continue;
            }
            added += usize::from(self.add(capture, path));
        }
        // Nothing decoded: the whole file as one unknown capture in research mode, as for a live
        // signal. (Decodes that were all in the list already add nothing: re-importing a file used
        // to add a spurious "Unknown" capture of all of it.)
        if !decoded_any {
            if !self.show_unknown {
                return FileImport::Nothing(
                    "no protocol decodes it, and unknown signals are not listed (show_unknown_signals = false)".to_string(),
                );
            }
            let mut capture = Capture::from_pairs_with_rf(*self.next_id, sub.frequency, sub.pairs, None);
            capture.rf_preset = sub.preset;
            added += usize::from(self.add(capture, path));
        }
        match added {
            0 => FileImport::Nothing("its signals are already in the list".to_string()),
            n => FileImport::Added(n),
        }
    }

    /// A `.fob` (or any other file: it is tried as one).
    fn import_fob(&mut self, path: &Path, text: &str) -> FileImport {
        let mut capture = match crate::export::fob::parse_fob(text, *self.next_id) {
            Ok(c) => c,
            Err(e) if crate::export::has_extension(path, "fob") => {
                return FileImport::Failed(format!("not a valid .fob file ({e})"));
            }
            Err(_) => return FileImport::Failed("not a .fob or .sub file".to_string()),
        };
        // Re-run the current decoders whenever raw pairs are present (same as .sub), so captures
        // exported by older KAT versions pick up today's decoders: renamed/retired protocols (Land
        // Rover V0 → Honda V2, Porsche Touareg → Porsche Cayenne), new encoders (Renault V1, Fiat
        // V1, VAG …) and their `data_extra`. If nothing decodes, the stored fields are kept as-is.
        if !capture.raw_pairs.is_empty() {
            let pairs: Vec<LevelDuration> =
                capture.raw_pairs.iter().map(|p| LevelDuration::new(p.level, p.duration_us)).collect();
            // Received by KAT (path: preferred, then all) or imported (preset: strict, as Flipper-ARF).
            let (path, rf) = (capture.received_rf, capture.rf_preset.as_ref().and_then(|p| p.rf()));
            let first = match path {
                Some(_) => self.protocols.process_signal_path(&pairs, capture.frequency, path),
                None => self.protocols.process_signal_rf(&pairs, capture.frequency, rf),
            };
            // That is the first frame any decoder reports. When it is not the remote's the file names,
            // that one may still be among all the frames, as the receiver lists them: a short frame
            // ahead of a Renault V1 one, which another decoder reads, renamed the capture. Nor may the
            // first be a damaged copy of a frame that another one holds whole.
            let of_the_file = |protocols: &ProtocolRegistry, name: &str, d: &DecodedSignal| {
                let canonical = |n: &str| crate::saved_fobs::canonical_name(protocols, n);
                capture.protocol.as_deref().is_none_or(|p| canonical(p) == canonical(name))
                    && (d.serial, d.data_count_bit) == (capture.serial, capture.data_count_bit)
            };
            let decoded = match first {
                Some((name, d)) if !of_the_file(self.protocols, &name, &d) || !d.crc_valid && has_checksum(&name) => {
                    let mut own = frames_in(self.protocols, &capture);
                    own.retain(|(n, d)| of_the_file(self.protocols, n, d));
                    let whole = own.iter().position(|(_, d)| d.crc_valid).unwrap_or(0);
                    if own.is_empty() { Some((name, d)) } else { Some(own.swap_remove(whole)) }
                }
                first => first,
            };
            if let Some((protocol_name, decoded)) = decoded {
                // A capture "Send next code" advanced keeps the frame it had reached: the file holds
                // that frame's fields, but its recording is the first press, which decodes to the
                // counter it started from, so the next send repeated a code the car had seen. Kept
                // only as the same remote's later press (protocol, serial, frame length, and a frame
                // the protocol counts as advanced): an older KAT's reading of the recording itself
                // still gives way to today's decoder.
                let stored = capture.decoded_signal();
                let later = capture.protocol.as_deref().is_some_and(|p| {
                    let canonical = |n: &str| crate::saved_fobs::canonical_name(self.protocols, n);
                    canonical(p) == canonical(&protocol_name)
                }) && stored.serial.is_some()
                    && stored.serial == decoded.serial
                    && stored.data_count_bit == decoded.data_count_bit
                    && super::tx::advances(self.protocols, &protocol_name, &decoded, &stored);
                // A Mitsubishi V0 press is a Kia V0 frame sent twice, and only the copy before it tells
                // the second one from Kia V0's: on its own, as a capture holds it, it reads as Kia V0.
                let second_copy = capture.protocol.as_deref() == Some("Mitsubishi V0")
                    && protocol_name == "Kia V0"
                    && (stored.data, stored.data_count_bit) == (decoded.data, decoded.data_count_bit);
                if !later && !second_copy {
                    capture.protocol = Some(protocol_name);
                    set_decode(&mut capture, &decoded);
                }
            }
        }
        super::key_files::fit_encoder_status(self.protocols, &mut capture);
        if !self.show_unknown && capture.protocol.is_none() {
            return FileImport::Nothing(
                "its signal is not decoded, and unknown signals are not listed (show_unknown_signals = false)".to_string(),
            );
        }
        // A .fob is added as saved (also when the list has the same signal), as before.
        *self.next_id += 1;
        capture.source_file = Some(App::path_relative_to_import(path, self.import_dir));
        self.captures.push(capture);
        FileImport::Added(1)
    }
}

/// A decode's fields on a capture.
pub(super) fn set_decode(capture: &mut Capture, decoded: &DecodedSignal) {
    capture.serial = decoded.serial;
    capture.button = decoded.button;
    capture.counter = decoded.counter;
    capture.crc_valid = decoded.crc_valid;
    capture.data = decoded.data;
    capture.data_count_bit = decoded.data_count_bit;
    capture.data_extra = decoded.extra;
    capture.status = if decoded.encoder_capable { CaptureStatus::EncoderCapable } else { CaptureStatus::Decoded };
}

/// The status line after importing files: (status message, error). One file: "Imported 15
/// captures from Kia3.sub", "Nothing imported from Kia3.sub: its signals are already in the list"
/// or the error "Nothing imported from notes.fob: <why>"; several: "Imported 12 captures from 3
/// files (1 failed: x.sub: <why>)" (an error when nothing was imported).
pub(super) fn import_summary(results: &[(String, FileImport)]) -> (Option<String>, Option<String>) {
    let captures = |n: usize| if n == 1 { "1 capture".to_string() } else { format!("{n} captures") };
    match results {
        [] => (None, None),
        [(name, FileImport::Added(n))] => (Some(format!("Imported {} from {name}", captures(*n))), None),
        [(name, FileImport::Nothing(why))] => (Some(format!("Nothing imported from {name}: {why}")), None),
        [(name, FileImport::Failed(why))] => (None, Some(format!("Nothing imported from {name}: {why}"))),
        _ => {
            let added: usize = results.iter().map(|(_, r)| if let FileImport::Added(n) = r { *n } else { 0 }).sum();
            let failed: Vec<String> = results
                .iter()
                .filter_map(|(name, r)| match r {
                    FileImport::Failed(why) => Some(format!("{name}: {why}")),
                    _ => None,
                })
                .collect();
            let files = results.len();
            let mut msg = if added > 0 {
                format!("Imported {} from {files} files", captures(added))
            } else {
                format!("Nothing imported from {files} files")
            };
            match failed.as_slice() {
                [] if added == 0 => msg.push_str(": their signals are already in the list, or not decoded"),
                [] => {}
                [one] => msg.push_str(&format!(" (1 failed: {one})")),
                [first, rest @ ..] => msg.push_str(&format!(" ({} failed: {first}; {} more in kat.log)", failed.len(), rest.len())),
            }
            if added == 0 && !failed.is_empty() {
                (None, Some(msg))
            } else {
                (Some(msg), None)
            }
        }
    }
}

/// What the status line adds for files that were read only in part ([Importer::notes]): the first
/// file's note, and how many more there are (all of them are in kat.log).
pub(super) fn damage_note(notes: &[String]) -> Option<String> {
    match notes {
        [] => None,
        [one] => Some(format!(" [{one}]")),
        [first, rest @ ..] => Some(format!(" [{first}; {} more damaged in kat.log]", rest.len())),
    }
}

/// A press with damaged copies, for the tests here and of the receiver.
#[cfg(test)]
pub(super) mod testing {
    use crate::capture::StoredLevelDuration;

    /// Copies of a BMW/Mini V3 frame (`CC`, the 64 bits of `data` and a check byte), 16.5 ms apart as the remote sends
    /// them. For each copy: its check byte, and how many bits of that came.
    pub fn press(data: u64, copies: &[(u8, u32)]) -> Vec<StoredLevelDuration> {
        let mut out: Vec<StoredLevelDuration> = Vec::new();
        let mut push = |level: bool, duration_us: u32| match out.last_mut() {
            Some(last) if last.level == level => last.duration_us += duration_us,
            _ => out.push(StoredLevelDuration { level, duration_us }),
        };
        for &(check, came) in copies {
            push(false, 500);
            push(true, 95);
            let (mut half, mut level) = (true, false);
            let bits = |v: u64, n: u32| (0..n).rev().map(move |i| v >> i & 1 == 1);
            for bit in bits(0xCC, 8).chain(bits(data, 64)).chain(bits(u64::from(check) >> (8 - came), came)) {
                if half || level != bit {
                    push(level, if half { 95 } else { 190 });
                    (half, level) = (false, !level);
                } else {
                    push(level, 95);
                    push(!level, 95);
                }
            }
            if level {
                push(true, 400);
            }
            push(false, 16_500);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A BMW E60's frame and its check byte.
    const E60: u64 = 0x080B_FBB3_760E_BAC0;
    const CHECK: u8 = 0x49;

    /// A press read from a file is shown by the copy that came in whole, wherever it stands; also when it is saved and
    /// opened again. What nobody read whole stays as it is.
    #[test]
    fn a_whole_copy_stands_for_the_damaged_ones() {
        crate::protocols::keys::load_keystore_from_embedded();
        let dir = scratch("copies");
        let shown = |copies: &[(u8, u32)]| {
            let raw: Vec<String> = testing::press(E60, copies).iter().map(|p| (i64::from(p.duration_us) * if p.level { 1 } else { -1 }).to_string()).collect();
            let head = "Filetype: Flipper SubGhz RAW File\nVersion: 1\nFrequency: 433920000\nPreset: FuriHalSubGhzPreset2FSKDev476Async\nProtocol: RAW";
            let sub = dir.join("press.sub");
            std::fs::write(&sub, format!("{head}\nRAW_Data: {}\n", raw.join(" "))).unwrap();
            let (mut reg, mut caps, mut next) = (ProtocolRegistry::new(), Vec::new(), 1u32);
            assert_eq!(importer(&mut reg, &mut caps, &mut next, true).import(&sub).1, FileImport::Added(1), "{copies:?}");
            assert_eq!((caps[0].id, caps[0].protocol.as_deref(), caps[0].data), (1, Some("BMW/Mini V3"), E60));
            assert!(caps[0].source_file.is_some());
            // The same signal from the list's own copies: one entry, and the next id is free.
            assert_eq!((caps.len(), next), (1, 2));
            // Saved with all its copies, as KAT up to 1.61 kept them, and opened again.
            let mut all = caps[0].clone();
            all.raw_pairs = testing::press(E60, copies);
            let fob = dir.join("press.fob");
            crate::export::fob::export_fob(&all, &fob, true, None).unwrap();
            assert_eq!(importer(&mut reg, &mut caps, &mut next, true).import(&fob).1, FileImport::Added(1));
            let status: Vec<String> = caps.iter().map(|c| c.crc_status().to_string()).collect();
            assert_eq!(status[0], status[1], "{copies:?}");
            status[0].clone()
        };
        assert_eq!(shown(&[(CHECK, 8), (CHECK, 8)]), "OK");
        assert_eq!(shown(&[(CHECK, 3), (CHECK, 7), (CHECK, 7)]), "OK", "the first was cut short");
        assert_eq!(shown(&[(CHECK ^ 8, 8), (CHECK, 8)]), "OK", "the first was damaged");
        assert_eq!(shown(&[(CHECK, 8), (CHECK ^ 8, 8)]), "OK", "the last was damaged");
        assert_eq!(shown(&[(CHECK, 3), (CHECK, 2)]), "-");
        assert_eq!(shown(&[(CHECK ^ 8, 8), (CHECK ^ 8, 8)]), "FAIL");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// What a copy brings to the listed capture, and what stays; KAT's own transmission brings nothing.
    #[test]
    fn a_whole_copy_takes_the_place_and_not_the_notes() {
        let capture = |id: u32, valid: bool, pulses: usize| {
            let raw = vec![StoredLevelDuration { level: true, duration_us: 100 }; pulses];
            let mut c = Capture::from_pairs_with_rf(id, 433_920_000, raw, None);
            (c.protocol, c.data, c.serial, c.crc_valid) = (Some("BMW/Mini V3".into()), E60, Some(0x0BFB), valid);
            c
        };
        let mut damaged = capture(3, false, 5);
        (damaged.make, damaged.command, damaged.source_file) = (Some("BMW".into()), Some("Lock".into()), Some("mine.sub".into()));
        let was = damaged.timestamp;
        let after = |copy: &Capture| {
            let mut caps = vec![damaged.clone(), capture(4, true, 1)];
            caps[1].data = 1;
            take_whole_copy(&mut caps, copy);
            assert_eq!((caps.len(), caps[1].data, caps[1].raw_pairs.len()), (2, 1, 1), "the other capture is left alone");
            caps.remove(0)
        };
        let c = after(&capture(9, true, 7));
        assert_eq!((c.crc_valid, c.raw_pairs.len(), c.id, c.timestamp), (true, 7, 3, was));
        assert_eq!((c.make.as_deref(), c.command.as_deref(), c.source_file.as_deref()), (Some("BMW"), Some("Lock"), Some("mine.sub")));
        assert_eq!(after(&capture(9, false, 7)).raw_pairs.len(), 5, "another damaged copy");
        let mut own = capture(9, true, 7);
        own.own_tx = Some("HackRF".into());
        assert_eq!((after(&own).crc_valid, after(&own).own_tx), (false, None), "KAT's own transmission");
    }

    /// Captures an older KAT saved as failed, because it knew no check of theirs, are read once more; a damaged one
    /// stays failed, and what was right is not touched.
    #[test]
    fn a_saved_session_is_checked_again() {
        crate::protocols::keys::load_keystore_from_embedded();
        let saved = |copies: &[(u8, u32)], extra: Option<u64>| {
            let mut c = Capture::from_pairs_with_rf(0, 433_920_000, testing::press(E60, copies), Some(crate::capture::RfModulation::FM));
            c.protocol = Some("BMW/Mini V3".into());
            (c.data, c.data_count_bit, c.serial, c.button, c.counter, c.data_extra) = (E60, 64, Some(0x0BFB), Some(8), Some(0xC0), extra);
            c
        };
        let mut caps = vec![saved(&[(CHECK, 8)], Some(1)), saved(&[(CHECK ^ 8, 8)], Some(1)), saved(&[(CHECK, 3)], None)];
        caps[0].command = Some("Lock".into());
        assert_eq!(caps.iter().map(Capture::crc_status).collect::<Vec<_>>(), ["FAIL", "FAIL", "-"]);
        check_again(&mut ProtocolRegistry::new(), &mut caps);
        assert_eq!(caps.iter().map(Capture::crc_status).collect::<Vec<_>>(), ["OK", "FAIL", "-"]);
        assert_eq!((caps[0].data, caps[0].serial, caps[0].command.as_deref()), (E60, Some(0x0BFB), Some("Lock")));
    }

    /// The recordings: every frame of the protocols whose check KAT learned last holds, and each press of a Mini's key
    /// whose file has damaged copies is listed as read.
    #[test]
    fn the_recordings_hold_their_checks() {
        crate::protocols::keys::load_keystore_from_embedded();
        for (file, protocol) in [
            ("bmw/more/bmw_fzv_40_open_clean.sub", "BMW FZV"),
            ("bmw/more/bmw_x20_trunk.sub", "BMW FZV"),
            ("bmw/more/mini_k1_20lock.sub", "BMW/Mini V3"),
            ("gates/more/ido_117_111_raw.sub", "iDo 117/111"),
            ("kia-hyundai/more/forte_315mhz_fm.sub", "Kia Forte"),
            ("kia-hyundai/more/kia_k7_433_92_fm.sub", "Kia Mobis"),
        ] {
            let src = Path::new("IMPORTS").join(file);
            if !src.exists() {
                eprintln!("Skip: {src:?} not found (run from crate root)");
                continue;
            }
            let (mut reg, mut caps, mut next) = (ProtocolRegistry::new(), Vec::new(), 1u32);
            assert!(matches!(importer(&mut reg, &mut caps, &mut next, true).import(&src).1, FileImport::Added(_)));
            let own: Vec<&Capture> = caps.iter().filter(|c| c.protocol.as_deref() == Some(protocol)).collect();
            assert!(!own.is_empty() && own.iter().all(|c| c.crc_status() == "OK"), "{file}: {:?}", own.iter().map(|c| (c.id, c.crc_status())).collect::<Vec<_>>());
        }
    }

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("kat-files-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// Suggested names stay plain file names a FAT card accepts, and are cut when long.
    #[test]
    fn suggested_names_are_safe_everywhere() {
        assert_eq!(safe_stem("2019_Kia: EU?_\"Rio\"*_Unlock"), "2019_Kia- EU-_-Rio--_Unlock");
        assert_eq!(safe_stem(" Honda/Acura\\x|y<z>\t"), "Honda-Acura-x-y-z-");
        let long = "é".repeat(100);
        let cut = safe_stem(&long);
        assert!(cut.len() <= MAX_STEM_BYTES && cut.chars().all(|c| c == 'é'), "{}", cut.len());
    }

    /// The typed name gets the extension once, in the folder, and never an existing file's name.
    #[test]
    fn export_files_never_replace_a_file() {
        let dir = scratch("export");
        let first = export_file(&dir, "Unknown_Unknown_Unknown_Unknown_Unknown", "sub");
        assert_eq!(first, dir.join("Unknown_Unknown_Unknown_Unknown_Unknown.sub"));
        std::fs::write(&first, "x").unwrap();
        assert_eq!(export_file(&dir, "Unknown_Unknown_Unknown_Unknown_Unknown", "sub"), dir.join("Unknown_Unknown_Unknown_Unknown_Unknown_2.sub"));
        assert_eq!(export_file(&dir, " mine.SUB ", "sub"), dir.join("mine.SUB"));
        assert_eq!(export_file(&dir, "fob_433.92", "fob"), dir.join("fob_433.92.fob"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn importer<'a>(reg: &'a mut ProtocolRegistry, caps: &'a mut Vec<Capture>, next: &'a mut u32, research: bool) -> Importer<'a> {
        Importer {
            protocols: reg,
            captures: caps,
            next_id: next,
            show_unknown: research,
            ignore_duplicates: true,
            import_dir: Path::new("IMPORTS"),
            unchecked: Vec::new(),
            notes: Vec::new(),
        }
    }

    /// A RAW `.sub` adds one capture per distinct decode; importing it again adds nothing (it used
    /// to add an "Unknown" capture of the whole file), also when its name says `.SUB`.
    #[test]
    fn reimporting_a_sub_adds_nothing() {
        crate::protocols::keys::load_keystore_from_embedded();
        let src = Path::new("IMPORTS/kia-hyundai/kia3_5cl_5op_5tr.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (run from crate root)");
            return;
        }
        let (mut reg, mut caps, mut next) = (ProtocolRegistry::new(), Vec::new(), 1u32);
        let mut imp = importer(&mut reg, &mut caps, &mut next, true);
        let (name, first) = imp.import(src);
        assert_eq!((name.as_str(), &first), ("kia3_5cl_5op_5tr.sub", &FileImport::Added(15)));
        let dir = scratch("upper");
        let upper = dir.join("Garage.SUB");
        std::fs::copy(src, &upper).unwrap();
        let (_, again) = imp.import(&upper);
        assert_eq!(again, FileImport::Nothing("its signals are already in the list".to_string()));
        assert_eq!(caps.len(), 15);
        assert!(caps.iter().all(|c| c.protocol.is_some()), "no Unknown capture of the whole file");
        assert_eq!(caps.iter().map(|c| c.id).collect::<Vec<_>>(), (1..=15).collect::<Vec<_>>());
        assert_eq!(caps[0].source_file.as_deref(), Some("kia-hyundai/kia3_5cl_5op_5tr.sub"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A `.fob` of a capture "Send next code" advanced imports at the frame it had reached: its
    /// recording is the first press, which decodes to the counter it started from (the import took
    /// that, and the next send repeated a code the car had seen). A capture never sent still takes
    /// today's decode of its recording.
    #[test]
    fn an_advanced_fob_keeps_its_rolling_code() {
        use super::super::tx::{advances, sent_frame, store_sent_frame};
        crate::protocols::keys::load_keystore_from_embedded();
        let src = Path::new("IMPORTS/kia-hyundai/kia3_5cl_5op_5tr.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (run from crate root)");
            return;
        }
        let (mut reg, mut caps, mut next) = (ProtocolRegistry::new(), Vec::new(), 1u32);
        importer(&mut reg, &mut caps, &mut next, true).import(src);
        let first = caps[0].clone();
        let protocol = first.protocol.clone().unwrap();
        // Three presses of "Send next code", kept on the capture as the app keeps them.
        let mut c = first.clone();
        for _ in 0..3 {
            let from = DecodedSignal { encoder_capable: true, ..c.decoded_signal() };
            let upload = reg.get(&protocol).unwrap().encode_next(&from).unwrap();
            let sent = sent_frame(&mut reg, &protocol, &from, None, &upload).unwrap();
            assert!(advances(&reg, &protocol, &from, &sent));
            store_sent_frame(&mut c, &sent);
        }
        assert_ne!(c.counter, first.counter);
        let dir = scratch("advanced-fob");
        let (advanced, original) = (dir.join("advanced.fob"), dir.join("original.fob"));
        crate::export::fob::export_fob(&c, &advanced, true, None).unwrap();
        crate::export::fob::export_fob(&first, &original, true, None).unwrap();
        let (mut again, mut next) = (Vec::new(), 100u32);
        let mut imp = importer(&mut reg, &mut again, &mut next, true);
        for p in [&advanced, &original] {
            let text = std::fs::read_to_string(p).unwrap();
            assert_eq!(imp.import_fob(p, &text), FileImport::Added(1));
        }
        assert_eq!(again[0].decoded_signal(), c.decoded_signal(), "the frame it had reached");
        assert_eq!(again[1].decoded_signal(), first.decoded_signal(), "never sent: its recording's decode");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A `.fob` reads as the remote it was saved from, whatever else its pulses hold and whatever was
    /// imported before it: this Renault V1 key's captures came back as "Renault/xHorse V4" (a short
    /// frame of another decoder's ahead of the remote's), when one had been read before in the session or
    /// not, and the second GateTX one of a session as Princeton.
    #[test]
    fn a_fob_reads_as_the_remote_it_was_saved_from() {
        crate::protocols::keys::load_keystore_from_embedded();
        let dir = scratch("own-decode");
        let mut reg = ProtocolRegistry::new();
        for rel in ["nissan/more/2014_nissan_almera_xhorse_5pnc_hold10s.sub", "gates/more/gate_tx_raw.sub"] {
            let src = Path::new("IMPORTS").join(rel);
            if !src.exists() {
                eprintln!("Skip: {src:?} not found (run from crate root)");
                continue;
            }
            let (mut caps, mut next) = (Vec::new(), 1u32);
            importer(&mut reg, &mut caps, &mut next, true).import(&src);
            assert!(!caps.is_empty(), "{rel}");
            // GateTX's frames are Princeton's too, and every other one of this recording is listed as
            // that: such a capture gives way to today's first reading, GateTX.
            let own = |c: &&Capture| c.protocol.as_deref() != Some("Princeton");
            assert!(caps.iter().any(|c| own(&c)), "{rel}");
            for (i, c) in caps.iter().chain(&caps).filter(own).enumerate() {
                let fob = dir.join(format!("{i}.fob"));
                crate::export::fob::export_fob(c, &fob, true, None).unwrap();
                let (mut again, mut next) = (Vec::new(), 100u32);
                let text = std::fs::read_to_string(&fob).unwrap();
                assert_eq!(importer(&mut reg, &mut again, &mut next, true).import_fob(&fob, &text), FileImport::Added(1));
                assert_eq!((&again[0].protocol, again[0].data), (&c.protocol, c.data), "{rel} capture {i}");
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Every press of a long-frame remote is listed. Honda V5's frame is 135 bits: `data`, its
    /// first 64, is the same for every press of a button, and only the first press of each was
    /// listed (4 captures of this file's 10: five presses, two frames each). Importing the file
    /// again still adds nothing.
    #[test]
    fn every_press_of_a_long_frame_remote_is_listed() {
        crate::protocols::keys::load_keystore_from_embedded();
        let src = Path::new("IMPORTS/honda/2019_honda_civic_ex_lock_x3_unlock_x2.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (run from crate root)");
            return;
        }
        let (mut reg, mut caps, mut next) = (ProtocolRegistry::new(), Vec::new(), 1u32);
        let mut imp = importer(&mut reg, &mut caps, &mut next, true);
        assert_eq!(imp.import(src).1, FileImport::Added(10));
        assert_eq!(imp.import(src).1, FileImport::Nothing("its signals are already in the list".to_string()));
        let counters: Vec<u16> = caps.iter().filter_map(|c| c.counter).collect();
        assert_eq!(counters, [0x4648, 0x4648, 0x4649, 0x4649, 0x464A, 0x464A, 0x464B, 0x464B, 0x464C, 0x464C]);
        // The same press is still one capture: equal but for the counter is not a duplicate,
        // equal with it is.
        let mut next_press = caps[0].clone();
        assert!(is_duplicate(&caps, &next_press));
        next_press.counter = Some(0x4700);
        assert!(!is_duplicate(&caps, &next_press));
    }

    /// With duplicates kept (`ignore_duplicates = false`), importing a file again adds its
    /// captures again; repeats within the file are still one capture each.
    #[test]
    fn kept_duplicates_import_again() {
        crate::protocols::keys::load_keystore_from_embedded();
        let src = Path::new("IMPORTS/kia-hyundai/kia3_5cl_5op_5tr.sub");
        if !src.exists() {
            eprintln!("Skip: {src:?} not found (run from crate root)");
            return;
        }
        let (mut reg, mut caps, mut next) = (ProtocolRegistry::new(), Vec::new(), 1u32);
        let mut imp = importer(&mut reg, &mut caps, &mut next, true);
        imp.ignore_duplicates = false;
        assert_eq!(imp.import(src).1, FileImport::Added(15));
        assert_eq!(imp.import(src).1, FileImport::Added(15));
        assert_eq!(caps.len(), 30);
        assert_eq!(caps[..15].iter().map(|c| c.data).collect::<Vec<_>>(), caps[15..].iter().map(|c| c.data).collect::<Vec<_>>());
    }

    /// Unreadable and unknown files, and undecodable signals without research mode, say why.
    #[test]
    fn failed_imports_say_why() {
        let dir = scratch("bad");
        let (mut reg, mut caps, mut next) = (ProtocolRegistry::new(), Vec::new(), 1u32);
        let notes = dir.join("notes.fob");
        std::fs::write(&notes, "hello").unwrap();
        let empty_raw = dir.join("empty.sub");
        std::fs::write(&empty_raw, "Filetype: Flipper SubGhz RAW File\nVersion: 1\nProtocol: RAW\n").unwrap();
        let noise = dir.join("noise.sub");
        std::fs::write(&noise, "Filetype: Flipper SubGhz RAW File\nFrequency: 433920000\nProtocol: RAW\nRAW_Data: 500 -500 500 -500\n").unwrap();
        let text = dir.join("x.txt");
        std::fs::write(&text, "x").unwrap();
        let mut imp = importer(&mut reg, &mut caps, &mut next, false);
        assert!(matches!(imp.import(&notes).1, FileImport::Failed(why) if why.starts_with("not a valid .fob file (")));
        assert!(matches!(imp.import(&empty_raw).1, FileImport::Failed(why) if why.contains("No RAW_Data")));
        assert!(matches!(imp.import(&dir.join("gone.sub")).1, FileImport::Failed(why) if why.starts_with("cannot read it (")));
        assert_eq!(imp.import(&text).1, FileImport::Failed("not a .fob or .sub file".to_string()));
        assert!(matches!(imp.import(&noise).1, FileImport::Nothing(why) if why.contains("show_unknown_signals = false")));
        // In research mode the undecoded file is one unknown capture.
        let mut imp = importer(&mut reg, &mut caps, &mut next, true);
        assert_eq!(imp.import(&noise).1, FileImport::Added(1));
        assert_eq!((caps.len(), caps[0].protocol.as_deref(), caps[0].raw_pairs.len()), (1, None, 4));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The status line names the count of captures and of files, and the failures.
    #[test]
    fn import_summary_counts_captures_and_files() {
        let r = |name: &str, f: FileImport| (name.to_string(), f);
        assert_eq!(import_summary(&[r("Kia3.sub", FileImport::Added(15))]), (Some("Imported 15 captures from Kia3.sub".into()), None));
        assert_eq!(import_summary(&[r("a.fob", FileImport::Added(1))]).0.unwrap(), "Imported 1 capture from a.fob");
        assert_eq!(
            import_summary(&[r("notes.fob", FileImport::Failed("not a valid .fob file (x)".into()))]),
            (None, Some("Nothing imported from notes.fob: not a valid .fob file (x)".into()))
        );
        assert_eq!(
            import_summary(&[r("Kia3.sub", FileImport::Nothing("its signals are already in the list".into()))]).0.unwrap(),
            "Nothing imported from Kia3.sub: its signals are already in the list"
        );
        let three = [
            r("a.sub", FileImport::Added(10)),
            r("b.fob", FileImport::Added(2)),
            r("x.sub", FileImport::Failed("No RAW_Data in .sub file".into())),
        ];
        assert_eq!(import_summary(&three), (Some("Imported 12 captures from 3 files (1 failed: x.sub: No RAW_Data in .sub file)".into()), None));
        let bad = [r("x.sub", FileImport::Failed("e1".into())), r("y.fob", FileImport::Failed("e2".into())), r("z.sub", FileImport::Failed("e3".into()))];
        assert_eq!(import_summary(&bad), (None, Some("Nothing imported from 3 files (3 failed: x.sub: e1; 2 more in kat.log)".into())));
        let dups = [r("a.sub", FileImport::Nothing("dup".into())), r("b.sub", FileImport::Nothing("dup".into()))];
        assert_eq!(import_summary(&dups).0.unwrap(), "Nothing imported from 2 files: their signals are already in the list, or not decoded");
        assert_eq!(import_summary(&[]), (None, None));
    }
}
