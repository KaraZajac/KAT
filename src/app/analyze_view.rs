//! The Analyze overlay for [`App`] (analysis: [`crate::analysis::signal`]).
//!
//! Opened from the signal menu ("Analyze") or with `:analyze [id]` (`:timing`, its name when it
//! compared pulse widths only, still works). The report is built once, a few milliseconds even for
//! a long capture, and laid out for the overlay's width when it is drawn.

use std::cell::{Ref, RefCell};

use crossterm::event::KeyCode;

use super::{App, InputMode};
use crate::analysis::signal::{self, KnownTiming, SignalReport, Source, Span, Tone};
use crate::capture::Capture;
use crate::protocols::{ProtocolRegistry, ProtocolTiming};
use crate::radio::preset::TxModulation;

/// The report is laid out no wider than this: its fields read badly as very long lines.
const MAX_REPORT_WIDTH: usize = 110;
/// Width the scroll limit is counted for until the first frame is drawn.
const NOMINAL_WIDTH: usize = 76;

/// An open Analyze overlay.
pub struct AnalyzeView {
    pub title: String,
    /// ID of the capture it is about (Left / Right move to the captures next to it).
    capture: u32,
    /// What the capture is (ID and protocol, frequency, time, radio or file), above the report.
    header: Vec<String>,
    report: SignalReport,
    /// The report laid out for one width: the renderer asks for it every frame.
    lines: RefCell<(usize, Vec<signal::Line>)>,
}

impl AnalyzeView {
    /// `header` says what the capture is, a few words each; it goes above the report.
    pub fn new(title: String, header: Vec<String>, report: SignalReport) -> Self {
        Self { title, capture: 0, header, report, lines: RefCell::new((0, Vec::new())) }
    }

    /// The overlay's lines for a text area `width` columns wide.
    pub fn lines(&self, width: usize) -> Ref<'_, [signal::Line]> {
        let stale = {
            let cached = self.lines.borrow();
            cached.0 != width || cached.1.is_empty()
        };
        if stale {
            let width = width.min(MAX_REPORT_WIDTH);
            let mut lines: Vec<signal::Line> =
                header_lines(&self.header, width).into_iter().map(|text| vec![Span { text, tone: Tone::Dim }]).collect();
            lines.push(Vec::new());
            lines.extend(self.report.render(width));
            *self.lines.borrow_mut() = (width, lines);
        }
        Ref::map(self.lines.borrow(), |cached| cached.1.as_slice())
    }
}

/// The header's parts on as few lines of `width` characters as they take, two spaces between the
/// parts (a part longer than a line is cut).
pub(super) fn header_lines(parts: &[String], width: usize) -> Vec<String> {
    let room = width.saturating_sub(1).max(1);
    let mut lines: Vec<String> = Vec::new();
    for part in parts.iter().filter(|p| !p.is_empty()) {
        let mut part = part.clone();
        if part.chars().count() > room {
            part = part.chars().take(room - 1).chain(['…']).collect();
        }
        match lines.last_mut() {
            Some(line) if line.chars().count() + 2 + part.chars().count() <= width => {
                line.push_str("  ");
                line.push_str(&part);
            }
            _ => lines.push(format!(" {part}")),
        }
    }
    lines
}

/// Where the capture's own frame ends in its pulses: decode them again and take the first frame of
/// the same protocol (and serial). Without one, the analysis takes the capture's end.
fn decoded_frame_end(protocols: &mut ProtocolRegistry, c: &Capture) -> Option<usize> {
    let proto = c.protocol.as_deref()?;
    let canonical = crate::saved_fobs::canonical_name(protocols, proto);
    let pairs: Vec<crate::radio::LevelDuration> =
        c.raw_pairs.iter().map(|p| crate::radio::LevelDuration::new(p.level, p.duration_us)).collect();
    let decodes = match c.received_rf {
        Some(path) => protocols.process_signal_stream_path_located(&pairs, c.frequency, Some(path)),
        None => {
            let rf = c.rf_preset.as_ref().and_then(|p| p.rf());
            protocols.process_signal_stream_rf_located(&pairs, c.frequency, rf)
        }
    };
    // Each frame's own place in the pulses (segments are not always end to end, see rx.rs).
    decodes.into_iter().find_map(|(name, d, at)| {
        let same = name == proto || crate::saved_fobs::canonical_name(protocols, &name) == canonical;
        (same && (c.serial.is_none() || d.serial == c.serial)).then_some(at.end)
    })
}

/// Timing definitions of a protocol (`ProtocolDecoder::timing()` first, then the other timings it
/// is sent with), resolving names like the saved-fob matcher does (legacy names, display suffixes,
/// the generic KeeLoq spelling). Empty for a name no decoder has.
fn protocol_timings(protocols: &ProtocolRegistry, name: &str) -> Vec<ProtocolTiming> {
    protocols
        .get(name)
        .or_else(|| protocols.get(&crate::saved_fobs::canonical_name(protocols, name)))
        .map(|d| std::iter::once(d.timing()).chain(d.timing_variants()).collect())
        .unwrap_or_default()
}

/// The "Heard at" line for a capture's GPS fix (Analyze header): latitude, longitude, accuracy
/// and source. KAT keeps this only in the save file; it is shown here, never sent anywhere.
fn location_line(g: &crate::capture::GpsFix) -> String {
    let mut s = format!("Heard at: {:.6}, {:.6}", g.latitude, g.longitude);
    if let Some(a) = g.accuracy_m {
        s.push_str(&format!(" (±{} m)", a.round() as i64));
    }
    if let Some(alt) = g.altitude_m {
        s.push_str(&format!(", {} m", alt.round() as i64));
    }
    s.push_str(&format!(" [{}]", g.source));
    s
}

/// The "Raw IQ" line for a capture's kept IQ (Analyze header): sample count, format and rate.
fn iq_line(q: &crate::capture::BurstIq) -> String {
    let bps = match q.format.as_str() {
        "cf32" => 8,
        "cs16" | "cu16" => 4,
        _ => 2,
    };
    let samples = q.samples.len() / bps.max(1);
    format!("Raw IQ: {} samples ({} @ {:.3} MS/s)", samples, q.format, q.sample_rate as f64 / 1e6)
}

/// Where a capture's pulses came from and what is known of the RF side (its sibling on the other
/// demodulator path is the list's to find: [`App::analysis_source`]).
fn source_of(c: &Capture) -> Source {
    let preset = c.rf_preset.as_ref();
    Source {
        frequency: c.frequency,
        path: c.received_rf.or_else(|| preset.and_then(|p| p.rf())),
        live: c.radio.is_some() || (c.source_file.is_none() && c.received_rf.is_some()),
        measured: c.measured,
        preset: preset.map(|p| p.label()),
        preset_deviation_hz: preset.and_then(|p| match p.modulation() {
            Some(TxModulation::Fsk { deviation_hz }) => Some(deviation_hz),
            _ => None,
        }),
        sibling: None,
    }
}

/// The signal report of a capture's pulses: against its protocol's timing when it is decoded, and
/// from its own frame's end. `known` is for the report's list of protocols with similar widths.
fn report_with(protocols: &mut ProtocolRegistry, c: &Capture, source: Source, known: &[KnownTiming]) -> SignalReport {
    let references = c.protocol.as_deref().map(|p| protocol_timings(protocols, p)).unwrap_or_default();
    let frame_end = decoded_frame_end(protocols, c);
    signal::analyze(&c.raw_pairs, source, c.protocol.as_deref(), &references, frame_end, known)
}

/// The signal report of a capture on its own (Compare reads its rows of bits).
pub(super) fn report_of(protocols: &mut ProtocolRegistry, c: &Capture) -> SignalReport {
    report_with(protocols, c, source_of(c), &[])
}

impl App {
    /// The open Analyze overlay.
    pub fn analyze_overlay(&self) -> Option<&AnalyzeView> {
        self.analyze_view.as_ref()
    }

    /// `a`: analyse the selected capture.
    pub fn analyze_selected(&mut self) {
        self.last_error = None;
        self.analyze_command(None);
    }

    /// `:analyze [ID]`: analyse the given capture, or the selected one.
    pub(super) fn analyze_command(&mut self, arg: Option<&str>) {
        let id = match arg {
            Some(s) => match s.trim().trim_start_matches('#').parse::<u32>() {
                Ok(id) => id,
                Err(_) => {
                    self.last_error = Some("Usage: :analyze [ID]".to_string());
                    return;
                }
            },
            None => match self.selected_capture.and_then(|i| self.captures.get(i)) {
                Some(c) => c.id,
                None => {
                    self.last_error = Some("No capture selected (usage: :analyze [ID])".to_string());
                    return;
                }
            },
        };
        self.open_analysis(id);
    }

    /// Every registered protocol's timing, for the report's list of protocols with similar widths.
    fn known_timings(&self) -> Vec<KnownTiming> {
        let mut known = Vec::new();
        for name in self.protocols.list_protocols() {
            let info = crate::protocols::info::lookup(name);
            for t in protocol_timings(&self.protocols, name) {
                known.push(KnownTiming {
                    name,
                    te_short: t.te_short,
                    te_long: t.te_long,
                    te_delta: t.te_delta,
                    coding: info.map(|i| i.encoding.to_string()).unwrap_or_default(),
                    rf: info.map(|i| i.rf.to_string()).unwrap_or_default(),
                });
            }
        }
        known
    }

    /// Where the capture's pulses came from and what is known of the RF side.
    fn analysis_source(&self, c: &Capture) -> Source {
        // The same burst on the other demodulator path, when it is still in the list.
        let sibling = c.on_air.and_then(|on| {
            self.captures
                .iter()
                .find(|o| {
                    o.id != c.id
                        && o.received_rf != c.received_rf
                        && o.on_air.is_some_and(|other| other.session == on.session && other.start_us == on.start_us)
                })
                .map(|o| o.id)
        });
        Source { sibling, ..source_of(c) }
    }

    /// Analyse capture `id` and open the overlay. The list selects that capture: the detail panel
    /// behind the overlay shows it, and closing the overlay leaves the list on the capture last
    /// looked at (after `:analyze ID` and after Left / Right alike).
    pub(super) fn open_analysis(&mut self, id: u32) {
        let Some((at, c)) = self.captures.iter().enumerate().find(|(_, c)| c.id == id) else {
            self.last_error = Some(format!("Capture #{:02} not found", id));
            return;
        };
        if c.raw_pairs.is_empty() {
            self.last_error = Some(format!("Capture #{:02} has no recorded pulses to analyze", id));
            return;
        }
        let (source, known) = (self.analysis_source(c), self.known_timings());
        let report = report_with(&mut self.protocols, c, source, &known);
        let from = match (&c.radio, &c.source_file) {
            (Some(radio), _) => radio.clone(),
            (None, Some(file)) => {
                std::path::Path::new(file).file_name().map_or(file.clone(), |f| f.to_string_lossy().into_owned())
            }
            (None, None) => String::new(),
        };
        let mut header = vec![
            format!("Signal #{:02}  {}", c.id, c.protocol_name()),
            format!("{} MHz", crate::radio::hopper::format_mhz(c.frequency)),
            c.timestamp_full(),
            from,
        ];
        // Where it was heard (a phone's GPS, or a recording's sidecar), and the burst's raw IQ,
        // when the capture carries them (saved in its .fob).
        if let Some(g) = &c.location {
            header.push(location_line(g));
        }
        if let Some(q) = &c.iq {
            header.push(iq_line(q));
        }
        let mut view = AnalyzeView::new(
            format!("Analyze: #{:02} {} ({})", c.id, c.protocol_name(), report.headline()),
            header,
            report,
        );
        view.capture = id;
        // (Under a filter that hides the capture, `:analyze ID` leaves the list where it is.)
        self.select_if_shown(at);
        self.overlay_scroll_max.set(view.lines(NOMINAL_WIDTH).len());
        self.analyze_view = Some(view);
        self.overlay_scroll = 0;
        self.input_mode = InputMode::Analyze;
    }

    pub(super) fn close_analyze_view(&mut self) {
        self.analyze_view = None;
        if self.input_mode == InputMode::Analyze {
            self.input_mode = InputMode::Normal;
            self.overlay_scroll = 0;
        }
    }

    /// Left / Right in the overlay: analyse the capture before / after this one in the list as
    /// shown (its filter and sort), the nearest that has pulses. `open_analysis` selects it.
    fn analyze_neighbour(&mut self, forward: bool) {
        let Some(id) = self.analyze_view.as_ref().map(|v| v.capture) else { return };
        let Some(at) = self.captures.iter().position(|c| c.id == id) else { return };
        let view = self.visible_captures();
        let has_pulses = |i: usize| !self.captures[i].raw_pairs.is_empty();
        if let Some(i) = super::list_view::neighbour(&view, at, forward, has_pulses) {
            self.open_analysis(self.captures[i].id);
        }
    }

    /// Keys of the overlay: scroll, close, and Left / Right to the captures next to this one.
    pub(super) fn analyze_view_key(&mut self, code: KeyCode) {
        if matches!(code, KeyCode::Esc | KeyCode::Enter | KeyCode::Char('q')) {
            self.close_analyze_view();
        } else if matches!(code, KeyCode::Left | KeyCode::Right) {
            self.analyze_neighbour(code == KeyCode::Right);
        } else if let Some(scroll) =
            super::input::overlay_scrolled(self.overlay_scroll, self.overlay_scroll_max.get(), self.overlay_page_rows.get(), code)
        {
            self.overlay_scroll = scroll;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The header's parts share lines while they fit, and a long file name is cut, not wrapped.
    #[test]
    fn the_header_takes_as_few_lines_as_it_needs() {
        let parts: Vec<String> =
            ["Signal #04  Unknown", "433.889 MHz", "2026-01-02 03:04:05 UTC+01:00", "", "a_recording.sub"]
                .map(String::from)
                .to_vec();
        assert_eq!(
            header_lines(&parts, 100),
            [" Signal #04  Unknown  433.889 MHz  2026-01-02 03:04:05 UTC+01:00  a_recording.sub"]
        );
        let narrow = header_lines(&parts, 54);
        assert_eq!(
            narrow,
            [" Signal #04  Unknown  433.889 MHz", " 2026-01-02 03:04:05 UTC+01:00  a_recording.sub"]
        );
        let long = vec!["x".repeat(80)];
        let cut = header_lines(&long, 54);
        assert_eq!(cut.len(), 1);
        assert!(cut[0].ends_with('…') && cut[0].chars().count() <= 54, "{cut:?}");
    }
}
