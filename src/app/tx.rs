//! Transmit queue, per-transmission modulation and TX power (the app side of KAT's transmitter).
//!
//! Every transmission is queued with the modulation its capture calls for
//! ([crate::capture::Capture::tx_modulation]: the capture's own preset, its receive path, or its
//! protocol's preset) and sent with the TX power settings (`tx_vga_gain` / `tx_amp` in
//! `config.ini`, `:txpower`, the TX settings tab). The queue runs first in, first out, so
//! `:replay 1-5` goes out in the order given.
//!
//! **Rolling codes advance.** After a transmission the references keep what was sent:
//! Flipper-ARF and doctor-firmware build the upload from the signal (the encoder's `deserialize`
//! advances the counter and writes the new `Key` back into it) and, when TX stops, save it to its
//! file for every `SubGhzProtocolTypeDynamic` protocol (`subghz_txrx_tx_stop`: "if protocol
//! dynamic then we save the last upload"); ProtoPirate's emulate scene writes `Cnt` + 1 and the
//! pressed `Btn` into the loaded file on every press. So the next press sends the code after.
//! KAT does the same for its encoders ("Send next code", "Send button…", TX Lock … Panic and the
//! `:lock` … `:panic` commands): it decodes the frame it is about to send with the protocol's own
//! decoder ([sent_frame]) and, once the transmission went out, stores it on the capture (counter,
//! frame, button, encoder state; [store_sent_frame]), which the session autosave keeps. Only
//! rolling codes change ([advances]: the counter moved, or the protocol's own rolling state, such
//! as VW-1's register); fixed codes keep their capture, as the references' static protocols do.
//! Replay re-sends the recorded pulses and changes nothing.

use std::collections::VecDeque;

use anyhow::Result;

use super::{App, RadioState};
use crate::capture::Capture;
use crate::protocols::{DecodedSignal, ProtocolRegistry};
use crate::radio::devices::RadioKind;
use crate::radio::preset::TxModulation;
use crate::radio::tx::TxSettings;
use crate::radio::LevelDuration;

/// Highest HackRF TX VGA gain (dB).
pub const TX_VGA_MAX: u32 = 47;

/// TX power choices offered in the settings dropdown: (TX VGA dB, RF amp).
pub const TX_POWER_STEPS: [(u32, bool); 9] = [
    (47, true),
    (40, true),
    (30, true),
    (47, false),
    (40, false),
    (30, false),
    (20, false),
    (10, false),
    (0, false),
];

/// One queued transmission.
pub(super) struct PendingTransmit {
    pub(super) signal: Vec<LevelDuration>,
    pub(super) frequency: u32,
    pub(super) modulation: TxModulation,
    /// A rolling code from an encoder: the capture and the decode of the frame sent, stored on the
    /// capture once the transmission went out ([store_sent_frame]).
    pub(super) advance: Option<(u32, DecodedSignal)>,
}

/// `upload` on air, sent twice with a gap as the transmitter repeats it: adjacent pulses of the
/// same level are one pulse to a receiver (`merge`), as the protocol tests decode TX.
fn on_air(upload: &[LevelDuration], merge: bool) -> Vec<LevelDuration> {
    let gap = [LevelDuration::new(false, 20_000)];
    let mut stream: Vec<LevelDuration> = Vec::with_capacity(2 * upload.len() + 2);
    for p in upload.iter().chain(&gap).chain(upload).chain(&gap) {
        match stream.last_mut() {
            Some(last) if merge && last.level == p.level => last.duration_us = last.duration_us.saturating_add(p.duration_us),
            _ => stream.push(LevelDuration::new(p.level, p.duration_us)),
        }
    }
    stream
}

/// The frame `upload` carries, the encoder's output for a capture decoded as `from`, sent with
/// `button` (None: "Send next code", the captured button through `encode_next`): what the encoder
/// reports building ([crate::protocols::ProtocolDecoder::sent_signal] /
/// [crate::protocols::ProtocolDecoder::sent_signal_next], PSA), else the last frame `protocol`'s
/// own decoder reads from it with the capture's serial (the pulses merged as on air, then as they
/// are), completed with the encoder state the air does not carry ([with_context]). None when it
/// does not decode (a fixed code such as Revers RB2 or Marantec24 whose decoder rejects its own
/// upload, as in the references).
pub(super) fn sent_frame(
    registry: &mut ProtocolRegistry,
    protocol: &str,
    from: &DecodedSignal,
    button: Option<u8>,
    upload: &[LevelDuration],
) -> Option<DecodedSignal> {
    let reported = registry.get(protocol).and_then(|p| match button {
        Some(b) => p.sent_signal(from, b),
        None => p.sent_signal_next(from),
    });
    if let Some(sent) = reported {
        return Some(sent);
    }
    let sent = [true, false].into_iter().find_map(|merge| {
        registry
            .decode_with(protocol, &on_air(upload, merge))
            .into_iter()
            .rev()
            .find(|d| from.serial.is_none() || d.serial == from.serial)
    })?;
    Some(with_context(registry, protocol, from, sent))
}

/// Encoder state a frame does not carry on air stays the capture's (FAAC SLH's seed, in
/// `extra`); when the frame alone does not give the counter, the protocol reads it again with
/// that state through its key file (its `Seed` decrypts the hop), as a reference reloading the
/// saved file does.
fn with_context(registry: &ProtocolRegistry, protocol: &str, from: &DecodedSignal, sent: DecodedSignal) -> DecodedSignal {
    let sent = DecodedSignal { extra: sent.extra.or(from.extra), ..sent };
    if sent.counter.is_some() || from.counter.is_none() {
        return sent;
    }
    registry
        .get(protocol)
        .and_then(|p| p.to_flipper_key(&sent).and_then(|key| p.from_flipper_key(&key)))
        .filter(|d| d.serial == sent.serial)
        .unwrap_or(sent)
}

/// Whether the frame sent is the remote's next press, so its capture keeps it: what the protocol
/// says ([crate::protocols::ProtocolDecoder::advances]; for a rolling code, by default, its counter
/// moved). Fixed codes (whose "counter" is a DIP or channel field, if any) keep their capture, also
/// after "Send button…". A name the registry does not resolve keeps the counter rule.
pub(super) fn advances(registry: &ProtocolRegistry, protocol: &str, from: &DecodedSignal, sent: &DecodedSignal) -> bool {
    registry
        .get(protocol)
        .map_or_else(|| crate::protocols::counter_moved(from, sent), |p| p.advances(from, sent))
}

/// What an encoder transmission carries: a generic car command (0x01 Lock … 0x08 Panic, through
/// `encode`), one of the remote's own native buttons ("Send button…", through `encode_button`), or
/// the captured button's next code ("Send next code", through `encode_next`).
#[derive(Clone, Copy)]
pub(super) enum Encode {
    Command(u8),
    Native(u8),
    Next,
}

/// The encoder's upload for `how` at the bit clock `clock` (None: the protocol's nominal timing). The
/// two timings [`App::tx_encode_verified`] tries: the capture's measured clock first, then nominal as
/// a fallback when the first does not read back.
fn encode_at(registry: &ProtocolRegistry, protocol: &str, from: &DecodedSignal, how: Encode, repeat: Option<u32>, clock: Option<f32>) -> Option<Vec<LevelDuration>> {
    let p = registry.get(protocol)?;
    match how {
        Encode::Native(b) => crate::protocols::transmission_native(p, from, b, repeat, clock),
        Encode::Command(b) => crate::protocols::transmission(p, from, Some(b), repeat, clock),
        Encode::Next => crate::protocols::transmission(p, from, None, repeat, clock),
    }
}

/// Keep the frame sent on its capture, as the references save the last upload: counter, frame,
/// button and encoder state. The recording (raw pairs, which Replay sends), the protocol name,
/// frequency, preset and the user's metadata stay.
pub(super) fn store_sent_frame(capture: &mut Capture, sent: &DecodedSignal) {
    capture.serial = sent.serial.or(capture.serial);
    capture.button = sent.button.or(capture.button);
    capture.counter = sent.counter;
    capture.crc_valid = sent.crc_valid;
    capture.data = sent.data;
    capture.data_count_bit = sent.data_count_bit;
    capture.data_extra = sent.extra;
}

/// The transmit queue (first in, first out).
pub(super) type TransmitQueue = VecDeque<PendingTransmit>;

/// `capture` as its next press is encoded from: its own frame, or the last one queued for it that
/// has not gone out yet. Two presses queued before the first went out (`:lock 1 1`, Enter held in
/// "Send button…") were both encoded from the capture and sent one rolling code twice, which a car
/// ignores; each one now continues from the one queued before it. The capture itself still takes a
/// frame only once it went out ([store_sent_frame]).
pub(super) fn capture_as_queued(queue: &TransmitQueue, capture: &Capture) -> Capture {
    let mut c = capture.clone();
    let queued = queue.iter().rev().find_map(|t| t.advance.as_ref().filter(|(id, _)| *id == capture.id));
    if let Some((_, sent)) = queued {
        store_sent_frame(&mut c, sent);
    }
    c
}

/// "47 dB + amp" / "30 dB".
pub fn tx_power_label(vga_gain: u32, amp: bool) -> String {
    format!("{vga_gain} dB{}", if amp { " + amp" } else { "" })
}

/// Parse `:txpower` arguments into (gain, amp), keeping the current value of whatever is not
/// given: `<gain>`, `<gain> amp on|off`, `<gain> on|off`, `amp on|off`. None = usage error (the
/// gain range is checked when it is applied).
fn parse_txpower(args: &[&str], gain: u32, amp: bool) -> Option<(u32, bool)> {
    let mut words: Vec<String> = args.iter().map(|w| w.to_ascii_lowercase()).collect();
    let mut gain = gain;
    let mut amp = amp;
    if let Some(g) = words.first().and_then(|w| w.parse::<u32>().ok()) {
        gain = g;
        words.remove(0);
    }
    let words: Vec<&str> = words.iter().map(String::as_str).collect();
    match words.as_slice() {
        [] if !args.is_empty() => {}
        ["amp", v] | [v] => match *v {
            "on" | "1" | "true" => amp = true,
            "off" | "0" | "false" => amp = false,
            _ => return None,
        },
        _ => return None,
    }
    Some((gain, amp))
}

/// Why a transmission at `hz` is refused: outside the band KAT receives in (300–928 MHz, as `:freq`
/// and `default_frequency`). None: it may be sent.
pub(super) fn tx_band_refusal(hz: u32) -> Option<String> {
    let band = crate::storage::FREQUENCY_RANGE;
    (!band.contains(&hz)).then(|| {
        format!(
            "not sending at {} MHz: KAT transmits only between {} and {} MHz (is the capture's frequency right?)",
            crate::radio::hopper::format_mhz(hz),
            band.start() / 1_000_000,
            band.end() / 1_000_000
        )
    })
}

impl App {
    /// Queue a transmission; the main loop draws the TX state, then runs it.
    pub(super) fn queue_transmit(
        &mut self,
        signal: Vec<LevelDuration>,
        frequency: u32,
        modulation: TxModulation,
    ) {
        self.queue_transmit_advancing(signal, frequency, modulation, None);
    }

    /// The transmission for `how` (a command, a native button or the next code) from the capture `id`
    /// decoded as `from`, and the frame it carries ([sent_frame]): the upload re-timed to the capture's
    /// clock `clock`, with a safety net. If re-timing to an unreliable clock (measured off a noisy or
    /// part capture) leaves a frame the decoder no longer reads, the upload is rebuilt at the protocol's
    /// nominal timing, which it does read, and which is close to any real remote's. KAT-GUI's `tx.rs`
    /// and Mobile's `mobile_tx.rs` fall back the same way, so the three send the same codes. None when
    /// the encoder makes no frame at all.
    pub(super) fn tx_encode_verified(&mut self, id: u32, protocol: &str, from: &DecodedSignal, how: Encode, repeat: Option<u32>, clock: Option<f32>) -> Option<(Vec<LevelDuration>, Option<DecodedSignal>)> {
        let button = match how {
            Encode::Command(b) | Encode::Native(b) => Some(b),
            Encode::Next => None,
        };
        let upload = encode_at(&self.protocols, protocol, from, how, repeat, clock)?;
        let mut sent = sent_frame(&mut self.protocols, protocol, from, button, &upload);
        let mut out = upload;
        if sent.is_none() && clock.is_some() {
            if let Some(nominal) = encode_at(&self.protocols, protocol, from, how, repeat, None) {
                if let Some(s) = sent_frame(&mut self.protocols, protocol, from, button, &nominal) {
                    out = nominal;
                    sent = Some(s);
                }
            }
        }
        if sent.is_none() {
            tracing::warn!("{protocol}: the frame sent does not decode; capture {id} keeps its counter");
        }
        Some((out, sent))
    }

    /// The update the frame `sent` for capture `id` (encoded from `from`) brings once it went out: that
    /// frame, when it is the rolling code's next one (see the module docs), so the next press sends
    /// the one after.
    pub(super) fn tx_advance(&self, id: u32, protocol: &str, from: &DecodedSignal, sent: Option<DecodedSignal>) -> Option<(u32, DecodedSignal)> {
        sent.filter(|s| advances(&self.protocols, protocol, from, s)).map(|s| (id, s))
    }

    /// [Self::queue_transmit] with the capture update to apply once it went out ([Self::tx_advance]).
    pub(super) fn queue_transmit_advancing(
        &mut self,
        signal: Vec<LevelDuration>,
        frequency: u32,
        modulation: TxModulation,
        advance: Option<(u32, DecodedSignal)>,
    ) {
        self.pending_transmit_queue.push_back(PendingTransmit { signal, frequency, modulation, advance });
        if self.pending_transmit_restore.is_none() {
            if let Some(i) = self.tx_radio() {
                self.pending_transmit_restore = Some((i, self.radios[i].state));
                self.radios[i].state = RadioState::Transmitting;
            }
        }
    }

    /// Why nothing can be transmitted, if so: no radio, or none that transmits (an RTL-SDR is
    /// receive-only).
    pub(super) fn tx_unavailable(&self) -> Option<&'static str> {
        if self.radios.is_empty() {
            Some(super::radios::NO_RADIO)
        } else if self.tx_radio().is_none() {
            Some("Transmit not available – RTL-SDR is receive-only")
        } else {
            None
        }
    }

    /// Whether a transmission may be queued now; sets `last_error` when not: no radio, an
    /// RTL-SDR (receive-only), or the transmitting radio recording (transmitting stops its RX,
    /// which used to end the recording without the user stopping it).
    pub(super) fn transmit_allowed(&mut self) -> bool {
        let why = match (self.tx_unavailable(), self.tx_radio().map(|i| &self.radios[i])) {
            (Some(why), _) => why.to_string(),
            (None, Some(r)) if r.device.recording_status().is_some() => {
                if self.several_radios() {
                    format!("{} is recording and transmits — :record stop first (or :txradio)", r.name)
                } else {
                    "Recording in progress — :record stop first".to_string()
                }
            }
            (None, _) => return true,
        };
        self.last_error = Some(why);
        false
    }

    /// Settings for one transmission: its modulation at the current TX power.
    pub fn tx_settings(&self, modulation: TxModulation) -> TxSettings {
        TxSettings { modulation, vga_gain: self.tx_vga_gain, amp: self.tx_amp }
    }

    /// True if there are queued transmits (UI should draw then call run_one_pending_transmit).
    pub fn has_pending_transmit(&self) -> bool {
        !self.pending_transmit_queue.is_empty()
    }

    /// Run the oldest queued transmit; restores radio_state when the queue is empty. Call after
    /// drawing. A failed transmission is reported in the status line (it no longer ends KAT).
    pub fn run_one_pending_transmit(&mut self) -> Result<()> {
        let Some(tx) = self.pending_transmit_queue.pop_front() else {
            return Ok(());
        };
        let settings = self.tx_settings(tx.modulation);
        // The radio the queue started on (`:txradio` waits for the queue).
        let radio = self.pending_transmit_restore.map(|(i, _)| i).or(self.tx_radio());
        let start = chrono::Utc::now();
        let result = match (radio.and_then(|i| self.radios.get_mut(i)), tx_band_refusal(tx.frequency)) {
            // Never outside the band KAT receives in: a capture carries the frequency its file
            // named, and a typo (`Frequency: 43392000`) keyed the HackRF at 43 MHz, at full power.
            (Some(_), Some(why)) => Err(anyhow::anyhow!(why)),
            (Some(r), None) => r.device.transmit(&tx.signal, tx.frequency, &settings),
            (None, _) => Ok(()),
        };
        if let Some(i) = radio {
            // KAT's other radios hear it: their captures of it are marked (app/radios.rs).
            self.note_transmission(i, tx.frequency, start);
        }
        if self.pending_transmit_queue.is_empty() {
            if let Some((i, prev)) = self.pending_transmit_restore.take() {
                if let Some(r) = self.radios.get_mut(i) {
                    r.state = prev;
                }
            }
        }
        match result {
            // Sent: a rolling code's capture now holds the frame that went out.
            Ok(()) => {
                if let Some((id, sent)) = &tx.advance {
                    if let Some(c) = self.captures.iter_mut().find(|c| c.id == *id) {
                        store_sent_frame(c, sent);
                    }
                }
            }
            Err(e) => self.last_error = Some(format!("Transmit failed: {e:#}")),
        }
        Ok(())
    }

    /// Whether the TX power setting does anything: the radio that transmits is a HackRF (a
    /// Flipper sends at its own power). Without radios it is kept for one plugged in later.
    pub fn tx_power_applies(&self) -> bool {
        match self.tx_radio() {
            Some(i) => self.radios[i].kind() == RadioKind::HackRf,
            None => self.radios.is_empty(),
        }
    }

    /// "TX power: 47 dB + amp", and who it is for when the radio that transmits does not use it.
    fn tx_power_text(&self) -> String {
        let power = tx_power_label(self.tx_vga_gain, self.tx_amp);
        match self.tx_radio() {
            Some(i) if self.radios[i].kind() == RadioKind::Flipper => {
                format!("TX power: {power} (a HackRF's: {} sends at its own power)", self.radios[i].name)
            }
            _ => format!("TX power: {power}"),
        }
    }

    /// Set the TX power used for every transmission (VGA 0–47 dB, RF amp on/off).
    pub(super) fn set_tx_power(&mut self, vga_gain: u32, amp: bool) {
        if vga_gain > TX_VGA_MAX {
            self.last_error = Some(format!("TX VGA gain must be 0-{TX_VGA_MAX} dB"));
            return;
        }
        self.tx_vga_gain = vga_gain;
        self.tx_amp = amp;
        self.status_message = Some(self.tx_power_text());
    }

    /// `:txpower [<0-47>] [amp on|off]` (arguments after the command word). Without arguments it
    /// shows the current setting; `amp on|off` alone keeps the gain, a gain alone keeps the amp.
    pub(super) fn txpower_command(&mut self, args: &[&str]) {
        if args.is_empty() {
            self.status_message = Some(self.tx_power_text());
            return;
        }
        match parse_txpower(args, self.tx_vga_gain, self.tx_amp) {
            Some((gain, amp)) => self.set_tx_power(gain, amp),
            None => self.last_error = Some("Usage: :txpower <0-47> [amp on|off]".to_string()),
        }
    }

    /// Settings dropdown: index of the current TX power in [TX_POWER_STEPS]; None when it is not
    /// listed (`:txpower 35`): the dropdown then shows it as a row of its own. Falling back to 0
    /// made Enter apply the first step, the maximum (47 dB + amp).
    pub(super) fn tx_power_value_index(&self) -> Option<usize> {
        TX_POWER_STEPS
            .iter()
            .position(|&(g, a)| g == self.tx_vga_gain && a == self.tx_amp)
    }

    /// Settings dropdown: apply [TX_POWER_STEPS]\[index\].
    pub(super) fn apply_tx_power_value(&mut self, index: usize) {
        if let Some(&(gain, amp)) = TX_POWER_STEPS.get(index) {
            self.set_tx_power(gain, amp);
        }
    }

    /// Transmissions waiting in the queue.
    pub(super) fn queued_transmits(&self) -> usize {
        self.pending_transmit_queue.len()
    }

    /// Run the next queued transmission. The main loop calls this once per pass, after drawing,
    /// so the UI shows the progress and reads keys between transmissions (Esc cancels the rest);
    /// when the queue runs dry, the batch's summary ("Replayed 3 of 5 …") becomes the status.
    pub fn step_transmit_queue(&mut self) -> Result<()> {
        if !self.has_pending_transmit() {
            return Ok(());
        }
        self.run_one_pending_transmit()?;
        self.input.tx_done += 1;
        if !self.has_pending_transmit() {
            self.input.tx_done = 0;
            if let Some(summary) = self.input.tx_summary.take() {
                self.status_message = Some(summary);
            }
        }
        Ok(())
    }

    /// Esc while transmissions are queued: drop the ones not sent yet. False when none were queued.
    pub fn cancel_transmit_queue(&mut self) -> bool {
        let left = self.queued_transmits();
        if left == 0 {
            return false;
        }
        let done = self.input.tx_done;
        self.pending_transmit_queue.clear();
        // As run_one_pending_transmit does when the queue empties.
        if let Some((i, prev)) = self.pending_transmit_restore.take() {
            if let Some(r) = self.radios.get_mut(i) {
                r.state = prev;
            }
        }
        self.input.tx_done = 0;
        self.input.tx_summary = None;
        self.status_message = Some(format!("Transmit cancelled after {} of {}", done, done + left));
        true
    }

    /// "Transmitting 3/20… (Esc: cancel)" while two or more queued transmissions run, for
    /// [App::job_status].
    pub(super) fn tx_progress(&self) -> Option<String> {
        let left = self.queued_transmits();
        let total = self.input.tx_done + left;
        (left > 0 && total > 1)
            .then(|| format!("Transmitting {}/{}… (Esc: cancel)", self.input.tx_done + 1, total))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A transmission outside 300–928 MHz is refused (a `.sub` with a dropped digit keyed the
    /// HackRF at 43.392 MHz); the band's edges and the fob frequencies are sent.
    #[test]
    fn transmissions_stay_in_kats_band() {
        for hz in [43_392_000, 0, 299_999_999, 928_000_001, 2_400_000_000] {
            assert!(tx_band_refusal(hz).is_some(), "{hz}");
        }
        for hz in [300_000_000, 315_000_000, 433_920_000, 868_350_000, 915_000_000, 928_000_000] {
            assert_eq!(tx_band_refusal(hz), None, "{hz}");
        }
        assert!(tx_band_refusal(43_392_000).unwrap().contains("43.392 MHz"), "{:?}", tx_band_refusal(43_392_000));
    }

    #[test]
    fn txpower_arguments() {
        assert_eq!(parse_txpower(&["30"], 47, true), Some((30, true)));
        assert_eq!(parse_txpower(&["30", "amp", "off"], 47, true), Some((30, false)));
        assert_eq!(parse_txpower(&["0", "AMP", "ON"], 47, false), Some((0, true)));
        assert_eq!(parse_txpower(&["20", "off"], 47, true), Some((20, false)));
        assert_eq!(parse_txpower(&["amp", "off"], 40, true), Some((40, false)));
        assert_eq!(parse_txpower(&["99"], 47, true), Some((99, true)), "range checked when applied");
        for bad in [&["amp"][..], &["loud"], &["30", "amp"], &["30", "amp", "maybe"], &["30", "40"], &[]] {
            assert_eq!(parse_txpower(bad, 47, true), None, "{bad:?}");
        }
    }

    /// Press `button` `presses` times on `c` as the app does (encode from the capture, keep the
    /// frame sent when it advanced); the counters sent, or None at the first press that did not
    /// advance.
    fn press(reg: &mut ProtocolRegistry, c: &mut Capture, button: Option<u8>, presses: usize) -> Option<Vec<u16>> {
        let protocol = c.protocol.clone().unwrap();
        let mut counters = Vec::new();
        for _ in 0..presses {
            let from = DecodedSignal { encoder_capable: true, ..c.decoded_signal() };
            // as `transmission`: a chosen button through `encode`, "Send next code" through `encode_next`
            let upload = match button {
                Some(b) => reg.get(&protocol)?.encode(&from, b)?,
                None => reg.get(&protocol)?.encode_next(&from)?,
            };
            let sent = sent_frame(reg, &protocol, &from, button, &upload).filter(|s| advances(reg, &protocol, &from, s))?;
            assert_eq!(sent.serial, from.serial, "{protocol}");
            store_sent_frame(c, &sent);
            counters.push(sent.counter?);
        }
        Some(counters)
    }

    /// One decode per protocol and button of the recordings that KAT can send, from the golden lists
    /// (`imports_decode_golden`), which hold every field of every decode.
    fn recorded_remotes() -> Vec<(String, DecodedSignal)> {
        let mut seen = std::collections::HashSet::new();
        let mut out = Vec::new();
        for list in [kat_core::testing::IMPORTS_DECODES, kat_core::testing::IMPORTS_MORE_DECODES] {
            for line in list.lines() {
                // "<file> | <Hz> | <protocol> | data=…/71 extra=… sn=… btn=… cnt=… crc=0 tx=1"
                let columns: Vec<&str> = line.split(" | ").filter(|c| *c != "key").collect();
                let [_, _, protocol, fields] = columns[..] else { continue };
                let field = |name: &str| fields.split(' ').find_map(|f| f.strip_prefix(name)?.strip_prefix('='));
                let hex = |name: &str| field(name).and_then(|v| u64::from_str_radix(v, 16).ok());
                let (data, bits) = field("data").and_then(|v| v.split_once('/')).unwrap();
                let d = DecodedSignal {
                    serial: hex("sn").map(|v| v as u32),
                    button: hex("btn").map(|v| v as u8),
                    counter: hex("cnt").map(|v| v as u16),
                    crc_valid: field("crc") == Some("1"),
                    data: u64::from_str_radix(data, 16).unwrap(),
                    data_count_bit: bits.parse().unwrap(),
                    encoder_capable: field("tx") == Some("1"),
                    extra: hex("extra"),
                    protocol_display_name: Some(protocol.to_string()),
                };
                if d.encoder_capable && seen.insert((protocol.to_string(), d.button)) {
                    out.push((protocol.to_string(), d));
                }
            }
        }
        out
    }

    /// TX Lock, Unlock, Trunk and Panic send the button they name, for every remote in the recordings,
    /// or [crate::protocols::other_button] says which one it is instead: "TX Panic" on a captured
    /// Honda V2 Unlock sent an Unlock and reported a Panic.
    #[test]
    fn a_car_command_sends_its_button_or_says_so() {
        use crate::protocols::{frame_button_name, gate_buttons, hitag2_replay_only, is_keeloq_non_car, other_button, OtherButton, CAR_COMMANDS};
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = ProtocolRegistry::new();
        let (mut sent_as_asked, mut others, mut wrong) = (0, std::collections::BTreeSet::new(), Vec::new());
        for (protocol, d) in recorded_remotes() {
            let gate = gate_buttons::is_gate(&protocol) || is_keeloq_non_car(&protocol);
            if gate || hitag2_replay_only(&protocol, &d) || !reg.get(&protocol).is_some_and(|p| p.supports_encoding()) {
                continue;
            }
            for (code, asked) in CAR_COMMANDS {
                let Some(upload) = reg.get(&protocol).and_then(|p| p.encode(&d, code)) else { continue };
                let Some(sent) = sent_frame(&mut reg, &protocol, &d, Some(code), &upload) else { continue };
                let name = frame_button_name(&protocol, &sent);
                let says = |what: &str| name.is_some_and(|n| n.split(|c: char| !c.is_ascii_alphabetic()).any(|w| w == what));
                match other_button(&protocol, code, &d, &sent) {
                    // As asked: by its name (Kia V5 calls its Panic Horn), or by a code of the
                    // encoder's that no name contradicts (PSA's "Button 3" for Trunk).
                    None if says(asked) || (asked == "Panic" && says("Horn")) => sent_as_asked += 1,
                    None if name.is_none_or(|n| !["Lock", "Unlock", "Trunk", "Panic", "Start"].iter().any(|w| n.contains(w))) && sent.button != d.button => {}
                    Some(OtherButton::Named(n)) if Some(n) == name && !says(asked) => {
                        others.insert(format!("{protocol}: {asked} would send {n}"));
                    }
                    Some(OtherButton::Captured(button)) if button == d.button && !says(asked) => {}
                    other => wrong.push(format!("{protocol} button {:X?}: TX {asked} sends {:X?} ({name:?}), {other:?}", d.button, sent.button)),
                }
            }
        }
        assert!(wrong.is_empty(), "{} of them:\n{}", wrong.len(), wrong.join("\n"));
        assert!(sent_as_asked > 100, "{sent_as_asked}");
        assert!(others.contains("Fiat V0: Panic would send Unlock"), "{others:#?}");
    }

    /// "Send next code" / "Send button…": every remote type `:new` creates sends a new code on
    /// every press (it used to send the same frame again, so a new remote worked once), FAAC SLH
    /// keeping its seed; fixed codes keep their capture (Revers RB2 and Marantec24 do not decode
    /// their own upload, as in the references).
    #[test]
    fn rolling_codes_advance_on_every_press() {
        use crate::protocols::add_manually::{self, Rng, TYPES};
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = ProtocolRegistry::new();
        let mut rolling = 0;
        for ty in TYPES.iter().filter(|ty| add_manually::availability(ty).is_ok()) {
            let gen = add_manually::fill(ty, &mut Rng::seeded(1));
            let key = add_manually::generate(&gen, &mut Rng::seeded(1)).unwrap();
            let mut c = crate::export::flipper::capture_from_key(&key, &reg, 1).unwrap();
            let before = c.clone();
            let protocol = c.protocol.clone().unwrap();
            let info = crate::protocols::protocol_info(&protocol);
            // A dual-mode protocol (PPA: "Fixed Code / Rolling Code") is fixed for a frame with no
            // counter (its static kind) and rolling for one with a counter (its 56-bit kind).
            let fixed = info.is_some_and(|i| i.encryption == "Fixed Code")
                || (c.decoded_signal().counter.is_none() && info.is_some_and(|i| i.encryption.contains("Fixed Code")));
            match press(&mut reg, &mut c, None, 3) {
                Some(counters) => {
                    assert!(!fixed, "{}: a fixed code advanced", ty.name);
                    assert!(counters[0] != counters[1] && counters[1] != counters[2], "{}: {counters:X?}", ty.name);
                    assert_eq!(c.data_extra.is_some(), before.data_extra.is_some(), "{}: encoder state kept", ty.name);
                    rolling += 1;
                }
                None => {
                    assert!(fixed, "{}: did not advance", ty.name);
                    assert_eq!(c.decoded_signal(), before.decoded_signal(), "{}: a fixed code changed", ty.name);
                    // "Send button…" with any of its buttons does not change a fixed code either.
                    for b in crate::protocols::gate_buttons::tx_buttons(&protocol, &before.decoded_signal()) {
                        assert_eq!(press(&mut reg, &mut before.clone(), Some(b), 1), None, "{} button {b:#x}", ty.name);
                    }
                }
            }
        }
        assert!(rolling >= 20, "only {rolling} rolling types");
    }

    /// Car remotes (TX Lock … Panic, `:lock` …): IMPORTS key files advance on every press too.
    #[test]
    fn car_remotes_advance_on_every_press() {
        use crate::capture::ButtonCommand;
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = ProtocolRegistry::new();
        for file in ["kia-hyundai/hyu_v0_n1.sub", "kia-hyundai/hyu_v2_n1.sub", "kia-hyundai/hyu_v6_test.sub", "kia-hyundai/kia_v5_n3.sub", "vag/passat_b5_3bg.sub"] {
            let path = std::path::Path::new("IMPORTS").join(file);
            let Ok(crate::export::flipper::SubContent::Key(key)) = crate::export::flipper::read_sub(&path) else {
                eprintln!("Skip: {path:?} not found (run from crate root)");
                continue;
            };
            let mut c = crate::export::flipper::capture_from_key(&key, &reg, 1).unwrap();
            let start = c.counter;
            let lock = press(&mut reg, &mut c, Some(ButtonCommand::Lock.code()), 2).unwrap_or_else(|| panic!("{file}: Lock"));
            let unlock = press(&mut reg, &mut c, Some(ButtonCommand::Unlock.code()), 1).unwrap_or_else(|| panic!("{file}: Unlock"));
            let sent = [lock, unlock].concat();
            assert!(sent.windows(2).all(|w| w[0] != w[1]) && Some(sent[0]) != start, "{file}: {start:X?} → {sent:X?}");
        }
    }

    /// Presses queued before the first went out (`:lock 1 1`, Enter held in "Send button…") send
    /// successive codes: each is encoded from the frame queued before it, not from the capture
    /// (they all sent the same code, and a car ignores a code it has seen). The capture takes each
    /// frame only as it goes out, and other captures are not touched.
    #[test]
    fn queued_presses_send_successive_codes() {
        use crate::capture::ButtonCommand;
        crate::protocols::keys::load_keystore_from_embedded();
        let mut reg = ProtocolRegistry::new();
        let path = std::path::Path::new("IMPORTS/kia-hyundai/kia_v5_n3.sub");
        let Ok(crate::export::flipper::SubContent::Key(key)) = crate::export::flipper::read_sub(path) else {
            eprintln!("Skip: {path:?} not found (run from crate root)");
            return;
        };
        let mut c = crate::export::flipper::capture_from_key(&key, &reg, 7).unwrap();
        let before = c.clone();
        let protocol = c.protocol.clone().unwrap();
        let lock = ButtonCommand::Lock.code();
        let mut queue = TransmitQueue::new();
        let mut counters = Vec::new();
        for _ in 0..3 {
            let from = DecodedSignal { encoder_capable: true, ..capture_as_queued(&queue, &c).decoded_signal() };
            let upload = reg.get(&protocol).unwrap().encode(&from, lock).unwrap();
            let sent = sent_frame(&mut reg, &protocol, &from, Some(lock), &upload).filter(|s| advances(&reg, &protocol, &from, s)).unwrap();
            counters.push(sent.counter.unwrap());
            let advance = Some((c.id, sent));
            queue.push_back(PendingTransmit { signal: upload, frequency: c.frequency, modulation: TxModulation::Ook, advance });
        }
        assert!(counters.windows(2).all(|w| w[0] != w[1]), "{counters:X?}");
        assert_eq!(c.decoded_signal(), before.decoded_signal(), "nothing went out yet");
        let mut other = before.clone();
        other.id = 8;
        assert_eq!(capture_as_queued(&queue, &other).decoded_signal(), other.decoded_signal());
        // They go out in order; the capture ends on the last one, and continues from it.
        while let Some(t) = queue.pop_front() {
            store_sent_frame(&mut c, &t.advance.unwrap().1);
        }
        assert_eq!(c.counter, counters.last().copied());
        assert_eq!(capture_as_queued(&queue, &c).decoded_signal(), c.decoded_signal());
    }

    /// VW-1 counts no presses: its rolling state is the register (`extra`). Lock, Lock, Unlock from
    /// the recorded remote's first press send three successive register states and the capture keeps
    /// each one (in 1.17.0 it kept none, so every press sent the same first next code again).
    #[test]
    fn vw_1_advances_on_every_press() {
        use crate::capture::{ButtonCommand, StoredLevelDuration};
        let mut reg = ProtocolRegistry::new();
        let mut c = Capture::from_pairs(1, 433_930_000, vec![StoredLevelDuration { level: true, duration_us: 1500 }]);
        c.protocol = Some("VW-1".into());
        (c.serial, c.button, c.counter, c.data, c.data_count_bit, c.data_extra) =
            (Some(0x2AA9_3AC5), Some(2), None, 0x025A_E2FE_837C_EF6C, 60, Some(0x5A_E2FE));
        let mut kept = Vec::new();
        for button in [ButtonCommand::Lock, ButtonCommand::Lock, ButtonCommand::Unlock] {
            let from = DecodedSignal { encoder_capable: true, ..c.decoded_signal() };
            let upload = reg.get("VW-1").unwrap().encode(&from, button.code()).unwrap();
            let sent = sent_frame(&mut reg, "VW-1", &from, Some(button.code()), &upload).unwrap();
            assert!(advances(&reg, "VW-1", &from, &sent), "{button:?}");
            assert_eq!(sent.serial, Some(0x2AA9_3AC5));
            store_sent_frame(&mut c, &sent);
            kept.push((c.data_extra, c.button));
        }
        assert_eq!(kept, [(Some(0x7A_E29F), Some(2)), (Some(0x8A_FE37), Some(2)), (Some(0xE5_E1A8), Some(1))]);
        // the capture's own frame again (a replay) is not a new press
        let from = c.decoded_signal();
        assert!(!advances(&reg, "VW-1", &from, &from));
    }

    /// The capture keeps its recording (Replay), name, frequency and metadata; the fields become
    /// the frame sent.
    #[test]
    fn storing_the_frame_sent_keeps_the_recording() {
        use crate::capture::StoredLevelDuration;
        let mut c = Capture::from_pairs(4, 433_920_000, vec![StoredLevelDuration { level: true, duration_us: 400 }]);
        c.protocol = Some("KeeLoq (DoorHan)".into());
        c.make = Some("DoorHan".into());
        (c.serial, c.button, c.counter, c.data, c.data_extra) = (Some(0x123), Some(2), Some(7), 0xAA, Some(9));
        let sent = DecodedSignal {
            serial: Some(0x123),
            button: Some(4),
            counter: Some(8),
            crc_valid: true,
            data: 0xBB,
            data_count_bit: 66,
            encoder_capable: true,
            extra: Some(10),
            protocol_display_name: Some("KeeLoq".into()),
        };
        let reg = ProtocolRegistry::new();
        assert!(advances(&reg, "KeeLoq (DoorHan)", &c.decoded_signal(), &sent));
        store_sent_frame(&mut c, &sent);
        assert_eq!((c.serial, c.button, c.counter, c.data, c.data_count_bit, c.data_extra), (Some(0x123), Some(4), Some(8), 0xBB, 66, Some(10)));
        assert_eq!((c.id, c.frequency, c.raw_pairs.len()), (4, 433_920_000, 1));
        assert_eq!((c.protocol.as_deref(), c.make.as_deref()), (Some("KeeLoq (DoorHan)"), Some("DoorHan")));
        // A fixed code (no counter, or one that did not move) is not a new code.
        assert!(!advances(&reg, "KeeLoq (DoorHan)", &c.decoded_signal(), &DecodedSignal { counter: None, ..sent.clone() }));
        assert!(!advances(&reg, "KeeLoq (DoorHan)", &c.decoded_signal(), &sent));
        // A name the registry does not know keeps the counter rule.
        assert!(advances(&reg, "No Such Protocol", &DecodedSignal { counter: Some(7), ..sent.clone() }, &sent));
    }

    #[test]
    fn tx_power_steps_are_valid_and_labelled() {
        assert_eq!(TX_POWER_STEPS[0], (TX_VGA_MAX, true), "first entry = KAT ≤ 1.4 default");
        assert!(TX_POWER_STEPS.iter().all(|&(g, _)| g <= TX_VGA_MAX));
        assert_eq!(tx_power_label(47, true), "47 dB + amp");
        assert_eq!(tx_power_label(30, false), "30 dB");
    }

    /// `docs/transmit.md` documents every FM and AM/FM protocol with the presets KAT uses.
    #[test]
    fn transmit_doc_lists_every_fsk_protocol() {
        use crate::protocols::info::ALL;
        let doc = std::fs::read_to_string("docs/transmit.md").unwrap();
        let (mut fsk, mut both) = (0, 0);
        for info in ALL {
            let presets: Vec<&str> = info.presets.iter().map(|p| p.name).collect();
            match info.presets.iter().filter(|p| p.modulation().is_fsk()).count() {
                0 => continue,
                n if n == presets.len() => fsk += 1,
                _ => both += 1,
            }
            let row = doc
                .lines()
                .find(|l| l.starts_with(&format!("| {} |", info.name)))
                .unwrap_or_else(|| panic!("docs/transmit.md: no row for {}", info.name));
            assert!(row.contains(&format!("| {} |", presets.join(" + "))), "{}: {row}", info.name);
        }
        assert!(fsk > 10 && both > 0, "{fsk} FM, {both} AM/FM");
    }
}
