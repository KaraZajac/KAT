//! HT680 remote control (Holtek HT680 PWM fixed code) — KAT's own decoder.
//!
//! Port of rtl_433's `src/devices/ht680.c` (Igor Polovnikov, GPL-2.0+). The HT680 is a Holtek
//! x1527-family encoder with **tri-state** address/data pins, broadly the PT2262 air format but with
//! a fixed frame shape. KAT's stock `Holtek`/`Holtek_HT12X`/`Princeton` decoders do not read it (its
//! 41-symbol frame fits none of their lengths), so this is a decode-only KAT-own addition. Built and
//! validated against rtl_433's own reference captures (`HT680_remote/gfile00{1,2}.cu8`, id 0xEAA3A).
//!
//! **Air format** (AM, OOK PWM): each symbol is one HIGH pulse — short (~200–260 µs) = bit 1, long
//! (~600–663 µs) = bit 0 — followed by a complementary gap keeping a ~1.1 ms period. A frame is 41
//! symbols: a 5-bit sync `10101` then 36 data bits = 18 tri-state positions, 2 bits each
//! (`00`=0, `10`=Z/open, `11`=1, `01` invalid). Frames repeat behind a ~13 ms gap.
//!
//! **Decoder**: collect symbols between ~13 ms reset gaps; a frame of exactly 41 symbols whose first
//! 5 bits are `10101` and whose HT680 "always-open" bits hold (A4/A5, AD10, AD13, AD16/AD17 = Z) is
//! reported. The 36 data bits are kept as `data` (MSB first); `serial` is the 20-bit address
//! `(data >> 16)` and `button` a 4-bit pressed bitmap (b1=1, b2=2, b3=4, b4=8; a button is pressed
//! when its tri-state pair is `11`). No checksum (the sync + fixed-open bits are the false-positive
//! defence), so `HT680` is in `NO_CHECKSUM`. Decode-only: it writes no key file (the `own` list).

use super::info::prelude::*;
use super::{DecodedSignal, ProtocolDecoder, ProtocolTiming};
use crate::radio::demodulator::LevelDuration;

/// Metadata (see `info.rs`).
pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: NAME,
    decoder: NAME,
    aliases: &[],
    name_prefix: None,
    encoding: Coding::Pwm,
    rf: Rf::AM,
    encryption: "Fixed Code",
    make: "Holtek",
    category: Category::Gate,
    buttons: None,
    presets: &[&AM650],
};

const NAME: &str = "HT680";
/// A full frame: 5 sync bits + 36 data bits.
const FRAME_BITS: u32 = 41;
/// The data payload KAT keeps (18 tri-state positions, 2 bits each).
const DATA_BITS: usize = 36;
/// The 5-bit sync that opens every frame.
const SYNC: u64 = 0b10101;

const TE_SHORT: u32 = 200;
const TE_LONG: u32 = 600;
const TE_DELTA: u32 = 200;
/// A HIGH pulse this long or shorter is a short pulse (bit 1); longer, up to [`PULSE_MAX`], is a long
/// pulse (bit 0). Outside [`PULSE_MIN`]..=[`PULSE_MAX`] the pulse is noise and aborts the frame.
const PULSE_MIN: u32 = 80;
const PULSE_SPLIT: u32 = 430;
const PULSE_MAX: u32 = 1100;
/// A LOW longer than this ends the frame (intra-frame gaps are ≤ ~920 µs, the reset ~13 ms).
const FRAME_END_GAP: u32 = 1500;
/// A LOW shorter than this does not separate symbols: the demodulator split one pulse, so the HIGH
/// time on either side of it belongs to the same symbol (HT680's real gaps are ≥ ~430 µs).
const GLITCH_GAP: u32 = 250;

/// short pulse → bit 1, long pulse → bit 0 (rtl_433's PWM convention); noise → None.
fn classify(duration: u32) -> Option<u64> {
    if (PULSE_MIN..=PULSE_SPLIT).contains(&duration) {
        Some(1)
    } else if (PULSE_SPLIT + 1..=PULSE_MAX).contains(&duration) {
        Some(0)
    } else {
        None
    }
}

/// The HT680 "always-open" bits (rtl_433's four fixed-bit checks): the frame's own structure.
fn valid(data: u64) -> bool {
    let b1 = (data >> 20) as u8;
    let b2 = (data >> 12) as u8;
    let b3 = (data >> 4) as u8;
    let b4 = ((data & 0xF) << 4) as u8;
    (b1 & 0xF0) == 0xA0 && (b2 & 0x0C) == 0x08 && (b3 & 0x30) == 0x20 && (b4 & 0xF0) == 0xA0
}

/// The decode for a 36-bit payload: 20-bit address + a 4-bit pressed-button bitmap.
fn decoded(data: u64) -> DecodedSignal {
    let address = ((data >> 16) & 0xF_FFFF) as u32;
    let b2 = (data >> 12) as u8;
    let b3 = (data >> 4) as u8;
    let pressed = |pair: u8| (pair & 0x3) == 0b11;
    let button = (pressed(b3) as u8)
        | ((pressed(b3 >> 2) as u8) << 1)
        | ((pressed(b3 >> 6) as u8) << 2)
        | ((pressed(b2) as u8) << 3);
    DecodedSignal {
        serial: Some(address),
        button: Some(button),
        counter: None,
        crc_valid: false,
        data,
        data_count_bit: DATA_BITS,
        encoder_capable: false,
        extra: None,
        protocol_display_name: None,
    }
}

/// A completed 41-bit frame → a decode, if the sync and the fixed-open bits hold.
fn parse(acc: u64) -> Option<DecodedSignal> {
    if (acc >> DATA_BITS) & 0x1F != SYNC {
        return None;
    }
    let data = acc & ((1u64 << DATA_BITS) - 1);
    valid(data).then(|| decoded(data))
}

/// HT680 decoder (KAT's own; see the module docs).
pub struct Ht680Decoder {
    /// The bits collected in the current frame (low [`FRAME_BITS`] bits once full).
    acc: u64,
    /// How many symbols seen since the last reset gap.
    count: u32,
    /// HIGH time accumulated for the symbol in progress (summed across any demodulator pulse split).
    pending_high: u32,
}

impl Ht680Decoder {
    pub fn new() -> Self {
        Self {
            acc: 0,
            count: 0,
            pending_high: 0,
        }
    }

    /// Close the symbol whose HIGH time is in `pending_high`: classify it to a bit, or abort the
    /// frame if the pulse is neither a short nor a long one.
    fn finish_symbol(&mut self) {
        let pulse = std::mem::take(&mut self.pending_high);
        if pulse == 0 {
            return;
        }
        match classify(pulse) {
            Some(bit) => {
                if self.count < FRAME_BITS {
                    self.acc = self.acc << 1 | bit;
                }
                self.count = self.count.saturating_add(1);
            }
            None => {
                self.acc = 0;
                self.count = 0;
            }
        }
    }
}

impl Default for Ht680Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolDecoder for Ht680Decoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming {
            te_short: TE_SHORT,
            te_long: TE_LONG,
            te_delta: TE_DELTA,
            min_count_bit: DATA_BITS,
        }
    }

    fn supported_frequencies(&self) -> &[u32] {
        super::ANY_FREQUENCY
    }

    fn reset(&mut self) {
        self.acc = 0;
        self.count = 0;
        self.pending_high = 0;
    }

    fn feed(&mut self, level: bool, duration: u32) -> Option<DecodedSignal> {
        if level {
            // HIGH: accumulate into the symbol in progress (summed across any demodulator split).
            self.pending_high = self.pending_high.saturating_add(duration);
            None
        } else if duration < GLITCH_GAP {
            // A gap too short to separate symbols: a split pulse, so keep accumulating it.
            None
        } else if duration <= FRAME_END_GAP {
            // A normal inter-symbol gap closes the current symbol.
            self.finish_symbol();
            None
        } else {
            // The ~13 ms reset gap closes the last symbol and ends the frame.
            self.finish_symbol();
            let out = (self.count == FRAME_BITS).then(|| parse(self.acc)).flatten();
            self.acc = 0;
            self.count = 0;
            out
        }
    }

    fn supports_encoding(&self) -> bool {
        false
    }

    fn encode(&self, _decoded: &DecodedSignal, _button: u8) -> Option<Vec<LevelDuration>> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::super::g1_common::test_support::feed_all;
    use super::*;

    /// Build the 41-symbol wire for a 36-bit payload: sync `10101` + the 18 tri-state pairs, each
    /// symbol a short-pulse/long-gap (bit 1) or long-pulse/short-gap (bit 0), then the reset gap.
    fn frame(data: u64) -> Vec<LevelDuration> {
        let acc = SYNC << DATA_BITS | (data & ((1u64 << DATA_BITS) - 1));
        let mut out = Vec::new();
        for i in (0..FRAME_BITS).rev() {
            if (acc >> i) & 1 == 1 {
                out.push(LevelDuration::new(true, 260));
                out.push(LevelDuration::new(false, 850));
            } else {
                out.push(LevelDuration::new(true, 663));
                out.push(LevelDuration::new(false, 434));
            }
        }
        out.push(LevelDuration::new(false, 13000));
        out
    }

    /// The rtl_433 reference capture `HT680_remote/gfile001.cu8`: id 0xEAA3A, buttons 1 and 3.
    const GFILE001: u64 = 0xE_AA3A_8EBA;

    #[test]
    fn reference_frame_fields() {
        // tristate "1ZZZZZ01ZZZ01ZZ1ZZ" → 36 bits → address 0xEAA3A, buttons 1 and 3 pressed.
        let d = decoded(GFILE001);
        assert_eq!(d.serial, Some(0xEAA3A));
        assert_eq!(d.button, Some(0b0101)); // b1 + b3
        assert_eq!(d.data_count_bit, 36);
        assert!(!d.crc_valid && !d.encoder_capable);
        assert!(valid(GFILE001));
    }

    #[test]
    fn decodes_a_frame_from_the_wire() {
        let got = feed_all(&mut Ht680Decoder::new(), &frame(GFILE001));
        assert_eq!(got.len(), 1);
        assert_eq!(
            (got[0].data, got[0].serial, got[0].button),
            (GFILE001, Some(0xEAA3A), Some(0b0101))
        );
    }

    #[test]
    fn repeats_each_report() {
        let mut wire = frame(GFILE001);
        wire.extend_from_slice(&frame(GFILE001));
        let got = feed_all(&mut Ht680Decoder::new(), &wire);
        assert_eq!(got.len(), 2);
        assert!(got.iter().all(|d| d.data == GFILE001));
    }

    #[test]
    fn rejects_bad_sync_and_fixed_bits() {
        // Wrong sync: top 5 bits not 10101.
        assert!(parse(0b11111 << DATA_BITS | GFILE001).is_none());
        // A payload that fails the HT680 always-open bits (clear b1's top nibble: data bits 24..27).
        let bad = GFILE001 & !(0xFu64 << 24);
        assert!(!valid(bad));
        assert!(parse(SYNC << DATA_BITS | bad).is_none());
    }

    #[test]
    fn out_of_range_pulse_aborts_the_frame() {
        let mut wire = frame(GFILE001);
        // A pulse too long to be either symbol (e.g. two merged by a dropped gap) aborts the frame.
        let i = wire.iter().position(|p| p.level).unwrap();
        wire[i].duration_us = 2000;
        assert!(feed_all(&mut Ht680Decoder::new(), &wire).is_empty());
    }

    #[test]
    fn merges_a_demodulator_split_pulse() {
        // The AM demod can split one long pulse into two with a tiny gap between; the decoder must
        // sum them back into one symbol. Splice such a split into an otherwise clean frame.
        let mut wire = frame(GFILE001);
        let i = wire.iter().position(|p| p.level && p.duration_us > 500).unwrap();
        let long = wire[i].duration_us;
        wire.splice(
            i..=i,
            [
                LevelDuration::new(true, 300),
                LevelDuration::new(false, 100),
                LevelDuration::new(true, long - 300),
            ],
        );
        let got = feed_all(&mut Ht680Decoder::new(), &wire);
        assert_eq!(got.iter().map(|d| d.data).collect::<Vec<_>>(), [GFILE001]);
    }

    #[test]
    fn jittered_frame_still_decodes() {
        let mut wire = frame(GFILE001);
        for (i, p) in wire.iter_mut().enumerate() {
            let j = if i % 2 == 0 { 20 } else { -20i32 };
            p.duration_us = (p.duration_us as i32 + j).max(1) as u32;
        }
        let got = feed_all(&mut Ht680Decoder::new(), &wire);
        assert_eq!(got.iter().map(|d| d.data).collect::<Vec<_>>(), [GFILE001]);
    }
}
