//! A Flipper Zero's radios in the app: `:flipper` (what its firmware and radios offer, in an
//! overlay), `:flipper ext` / `:flipper int` and the settings bar's CC1101 tab (which radio KAT
//! asks for; config `flipper_radio` sets it at start). The console side is
//! `radio/flipper_console.rs` ([crate::radio::FlipperProbe]).

use super::{App, InputMode, RadioDevice};
use crate::radio::{FlipperController, FlipperProbe, RadioChoice};

const NO_FLIPPER: &str = "No Flipper Zero among the radios (:radios looks for new ones)";
const USAGE: &str = "Usage: :flipper (what the Flipper's firmware and radios offer) | :flipper ext | :flipper int";

impl App {
    /// The Flipper the Flipper commands act on: the selected radio when it is one, else the first.
    fn flipper_index(&self) -> Option<usize> {
        let is_flipper = |i: usize| matches!(self.radios[i].device, RadioDevice::Flipper(_));
        self.selected_radio().filter(|&i| is_flipper(i)).or_else(|| (0..self.radios.len()).find(|&i| is_flipper(i)))
    }

    /// `:flipper`: probe the Flipper and show what it offers; `:flipper ext|int`: the radio KAT
    /// asks for.
    pub(super) fn cmd_flipper(&mut self, args: &[&str]) {
        match args {
            [] => self.probe_flipper(),
            [choice] => match RadioChoice::parse(choice) {
                Some(choice) => self.set_flipper_radio(choice),
                None => self.last_error = Some(USAGE.to_string()),
            },
            _ => self.last_error = Some(USAGE.to_string()),
        }
    }

    /// Probe the Flipper (connecting to it; receiving pauses) and open the overlay.
    fn probe_flipper(&mut self) {
        let Some(i) = self.flipper_index() else {
            self.last_error = Some(NO_FLIPPER.to_string());
            return;
        };
        let (name, port) = (self.radios[i].name.clone(), self.radios[i].found.port.clone());
        let RadioDevice::Flipper(f) = &mut self.radios[i].device else {
            return;
        };
        match f.probe() {
            Ok(probe) => {
                self.flipper_overview = overview(&name, port.as_deref(), &probe, f.radio(), f.devices());
                self.input_mode = InputMode::Flipper;
                self.overlay_scroll = 0;
            }
            Err(e) => self.last_error = Some(format!("{name}: {e:#}")),
        }
    }

    /// Ask the Flipper for `choice`: at once when KAT has its console open (receiving moves to
    /// it), else from its next use. The status line says what it uses.
    pub(super) fn set_flipper_radio(&mut self, choice: RadioChoice) {
        let Some(i) = self.flipper_index() else {
            self.last_error = Some(NO_FLIPPER.to_string());
            return;
        };
        let name = self.radios[i].name.clone();
        let RadioDevice::Flipper(f) = &mut self.radios[i].device else {
            return;
        };
        match f.set_radio(choice) {
            Ok(summary) => self.status_message = Some(format!("{name}: {summary}")),
            Err(e) => self.last_error = Some(format!("{name}: {e:#}")),
        }
    }

    /// The radio the selected Flipper asks for (the CC1101 tab's dropdown); built-in when the
    /// selected radio is no Flipper.
    pub(super) fn selected_flipper_choice(&self) -> RadioChoice {
        match self.selected().map(|r| &r.device) {
            Some(RadioDevice::Flipper(f)) => f.radio(),
            _ => RadioChoice::Internal,
        }
    }

    /// The CC1101 tab's value for the selected radio.
    pub fn flipper_radio_label(&self) -> String {
        match self.selected().map(|r| &r.device) {
            Some(RadioDevice::Flipper(f)) => radio_short(f),
            _ => String::new(),
        }
    }
}

/// The radio a Flipper uses, short (the CC1101 tab, the header): `int`; `ext` (asked for, not
/// checked yet, or used both ways); `ext TX` (sending on it, receiving on the built-in radio);
/// `int (no ext)` (asked for, not found or not usable).
pub(super) fn radio_short(f: &FlipperController) -> String {
    match f.radio() {
        RadioChoice::Internal => "int".to_string(),
        RadioChoice::External if !f.is_connected() => "ext".to_string(),
        RadioChoice::External => match f.devices() {
            (1, 1) => "ext".to_string(),
            (0, 1) => "ext TX".to_string(),
            _ => "int (no ext)".to_string(),
        },
    }
}

/// The `:flipper` overlay: the probe's lines, the radio asked for and what is in use.
fn overview(name: &str, port: Option<&str>, probe: &FlipperProbe, choice: RadioChoice, devices: (u8, u8)) -> String {
    let mut text = match port {
        Some(p) if !p.is_empty() => format!("{name} on {p}\n\n"),
        _ => format!("{name}\n\n"),
    };
    for line in probe.report() {
        text.push_str(&format!("  {line}\n"));
    }
    let radio = |d: u8| if d == 1 { "external CC1101" } else { "built-in radio" };
    text.push_str(&format!(
        "\n  Asked for: {} (the settings bar's CC1101 tab, :flipper ext / :flipper int; config flipper_radio)\n",
        choice.name()
    ));
    text.push_str(&format!("  In use: receiving on the {}, sending on the {}\n", radio(devices.0), radio(devices.1)));
    // Why the external radio asked for is not in use at all (no driver, no module, …).
    if choice == RadioChoice::External && devices == (0, 0) {
        text.push_str(&format!("  ({})\n", probe.summary(choice)));
    }
    text.push_str(
        "\n  KAT receives with the console's rx_raw and sends with tx_from_file. The radio set in the\n  \
         Flipper's own Sub-GHz app does not apply to them: each command takes its own.\n",
    );
    text
}
