//! PPA: the remotes of PPA gate and garage-door operators (PPA, Brazil), of two kinds: a static
//! remote that repeats one 28-bit code, and a rolling remote whose press is that code followed by a
//! faster 28-bit word carrying an 11-bit press counter under a per-remote mask.
//!
//! Reference: Unleashed `lib/subghz/protocols/ppa.c` (xMasterX, 2026-12-11: commit cc8e73869 and
//! its fix 84fe9144e; read at dev c7fd9ffef), merged into RogueMaster the same day. Its "Add
//! Manually" types "PPA" and "PPA Static" are ported in `add_manually.rs` ([create_data]).
//!
//! **Air format**: PWM, each bit a LOW then a HIGH — 0 = LOW te + HIGH 2·te, 1 = LOW 2·te + HIGH te
//! (`subghz_protocol_ppa_append_frame`). A frame is a gap (LOW), a pilot HIGH of te, then 28 bits MSB
//! first. Two speeds: SLOW, te 500 µs and a 12 260 µs gap; FAST, te 250 µs and a 6 280 µs gap.
//!
//! **Words**: SLOW = serial (22 bits) | button (2) | 0x5; FAST = payload (24) | 0x8. The low nibble
//! (the C's "anti" marker, 0x5 / 0x8) is the only check: there is no checksum (`NO_CHECKSUM`,
//! `crc_valid` false). A static remote sends its SLOW word over and over (the encoder: 8 frames);
//! a rolling remote sends 4 SLOW frames, then 3 FAST ones.
//!
//! **Counter** (rolling): payload = base(serial) XOR L(n), where L maps the 11-bit press counter `n`
//! linearly over GF(2) to 24 bits (`ppa_linear_mask`: the XOR of a basis vector per set bit) and
//! base(serial) is a per-remote mask (`ppa_base_mask`): two serials have their own (0x23F7A0,
//! 0x1D21BC), every other one a CRC-8 (poly 0x31) derivation of the serial's three bytes. The counter
//! is read back with a left inverse of L on the low 16 bits of payload XOR base (`ppa_solve_counter`),
//! and the remote's origin, payload XOR L(n), is kept: a remote whose mask is not the derived one
//! (its payload is then not in base + image(L)) reads a counter that is not its own, but its next
//! press is still payload XOR L(n) XOR L(n + 1), its own sequence ("preserves any unknown remote's
//! coset across TX").
//!
//! **Decoder** (`subghz_protocol_decoder_ppa_feed`): a LOW of at least 4 500 µs ends the frame in
//! progress and opens the next; a frame counts only when it holds exactly 28 bits. A SLOW frame needs
//! a gap of at least 8 500 µs before its pilot (350..=700 µs); a FAST frame a shorter one, a pilot of
//! 150..350 µs and a SLOW word earlier in the press. Bit windows: SLOW, the LOW+HIGH period within
//! 220 µs of 1 500 and the two halves within 200 / 220 µs of te / 2·te; FAST, 130 µs of 750 and
//! 120 / 130 µs. A SLOW word with the 0x5 marker counts its identical repeats (another word starts
//! the count again); a FAST word with the 0x8 marker reports the press, 56 bits (the last SLOW word
//! << 28 | the FAST word), once. A static remote is reported at its 7th identical SLOW frame, or at
//! a gap over 20 ms (the end of the press) after 5 or 6 of them, when no FAST frame came; a gap over
//! 40 ms forgets the press. Each report is followed by the receiver's reset, and the C then opens the
//! next frame (`last_gap`, `PPADecoderStepPilot`) after its callback: KAT keeps that state through
//! the registry's reset (`just_emitted`), as on a Flipper. So a rolling press is reported once (its
//! later FAST frames follow no SLOW word any more), and a held static button once every 7 frames.
//!
//! **KAT fields**: `data` = the C's `generic.data` (the 28-bit SLOW word, or SLOW << 28 | FAST),
//! `data_count_bit` = 28 or 56, `serial` = the 22-bit serial, `button` = the 2-bit code, `counter`
//! = the counter read (rolling) or None (static: the C's `cnt = 0`, "Static").
//!
//! **Encoder** (`subghz_protocol_encoder_ppa_get_upload`): the button is the requested one (0..=3)
//! or the captured one. Static: the SLOW word rebuilt from serial and button, 8 frames at the SLOW
//! speed. Rolling: counter + 1 (11 bits: 0x7FF → 0), payload = origin XOR L(counter), then 4 SLOW and
//! 3 FAST frames. Each frame starts with its gap (the upload with a LOW). `encoder.repeat` = 1 (a
//! key file's `Repeat` line read): `encode` returns the one upload.
//!
//! **Key file** (`subghz_protocol_decoder_common_serialize`): `Protocol: PPA`, `Bit: 28` or `56`,
//! `Key` (8 bytes, `data`); the C's deserialize takes those two bit counts only, and checks no marker.

use super::common::{crc8, DecodedSignal};
use super::flipper_key::FlipperKey;
use super::g5_common::{key8, next_counter, push};
use super::{ProtocolDecoder, ProtocolTiming};
use crate::duration_diff;
use crate::radio::demodulator::LevelDuration;

use super::info::prelude::*;

/// Metadata (see `info.rs`).
pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: "PPA",
    decoder: "PPA",
    aliases: &[],
    name_prefix: None,
    encoding: Coding::Pwm,
    rf: Rf::AM,
    encryption: "Fixed Code / Rolling Code",
    make: "PPA",
    category: Category::Gate,
    buttons: None,
    presets: &[&AM650],
};

const NAME: &str = "PPA";
const FRAME_BITS: usize = 28;
pub(super) const STATIC_BITS: usize = 28;
pub(super) const ROLLING_BITS: usize = 56;
const TE_SLOW: u32 = 500;
const TE_FAST: u32 = 250;
const GAP_SLOW: u32 = 12_260;
const GAP_FAST: u32 = 6_280;
/// A LOW this long ends a frame.
const GAP_FAST_MIN: u32 = 4_500;
/// The gap a SLOW frame needs before its pilot (a FAST frame's is shorter).
const GAP_SLOW_MIN: u32 = 8_500;
/// A gap past this ends the press (a static remote with 5 or 6 frames is reported there).
const GAP_BURST_END: u32 = 20_000;
/// A gap past this forgets the press.
const GAP_RESET: u32 = 40_000;
const SLOW_REPEATS: usize = 4;
const FAST_REPEATS: usize = 3;
const STATIC_REPEATS: usize = 8;
const STATIC_MIN_REP: u8 = 5;
const STATIC_LIVE: u8 = 7;
const ANTI_SLOW: u32 = 0x5;
const ANTI_FAST: u32 = 0x8;
const BTN_MASK: u8 = 0x3;
const CNT_MASK: u32 = 0x7FF;
const PAYLOAD_MASK: u32 = 0xFF_FFFF;
const WORD_MASK: u32 = 0xFFF_FFFF;
/// `SUBGHZ_PROTOCOL_PPA_SERIAL_MASK`: 22 bits.
pub(super) const SERIAL_MASK: u32 = 0x3F_FFFF;
/// The remote's four buttons (the 2-bit code; the C's custom buttons reach all four).
pub(super) const BUTTONS: [u8; 4] = [0x0, 0x1, 0x2, 0x3];

/// `ppa_v_basis`: L of each counter bit.
const V_BASIS: [u32; 11] =
    [0xCCA3E6, 0xA7E18C, 0x8258B9, 0xC1ACDC, 0xB17E11, 0x0997F7, 0x4D6305, 0x7F81FC, 0xFE7001, 0x2E10FF, 0x9788FF];

/// `ppa_v_inv`: left-inverse rows over GF(2), parity(L(c) & row i) = bit i of c (on L's low 16 bits).
const V_INV: [u16; 11] = [0x025C, 0x012E, 0x01EE, 0x018E, 0x03E2, 0x02D4, 0x016A, 0x01CC, 0x0139, 0x0B08, 0x0B82];

/// `ppa_linear_mask`: L(cnt).
fn linear_mask(cnt: u16) -> u32 {
    (0..11).filter(|&i| (cnt >> i) & 1 == 1).fold(0, |mask, i| mask ^ V_BASIS[i])
}

/// `ppa_solve_counter`: the counter whose L matches `diff` (its low 16 bits).
fn solve_counter(diff: u32) -> u16 {
    let low16 = diff as u16;
    (0..11).filter(|&i| (low16 & V_INV[i]).count_ones() % 2 == 1).fold(0, |cnt, i| cnt | (1 << i))
}

/// `ppa_base_mask`: the remote's payload at counter 0.
fn base_mask(serial: u32) -> u32 {
    let serial = serial & SERIAL_MASK;
    match serial {
        0x23_F7A0 => return 0x17_3279,
        0x1D_21BC => return 0x69_C3EF,
        _ => {}
    }
    let sb = [(serial >> 16) as u8, (serial >> 8) as u8, serial as u8];
    let c0 = crc8(&sb, 0x31, 0x00);
    let b0 = sb[2] ^ c0 ^ 0x20;
    let b1 = crc8(&[sb[1], c0], 0x31, 0x00);
    let b2 = crc8(&[sb[2], c0], 0x31, 0x00) ^ 0xE2;
    (u32::from(b2) << 16) | (u32::from(b1) << 8) | u32::from(b0)
}

/// `ppa_pack_slow`.
fn pack_slow(serial: u32, btn: u8) -> u32 {
    ((serial & SERIAL_MASK) << 6) | (u32::from(btn & BTN_MASK) << 4) | ANTI_SLOW
}

/// `ppa_pack_rolling`.
fn pack_rolling(serial: u32, btn: u8, payload: u32) -> u64 {
    let fast = ((payload & PAYLOAD_MASK) << 4) | ANTI_FAST;
    (u64::from(pack_slow(serial, btn)) << FRAME_BITS) | u64::from(fast)
}

/// What `subghz_protocol_ppa_check_remote_controller` reads from a 28- or 56-bit frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Fields {
    serial: u32,
    btn: u8,
    /// None for a static frame.
    cnt: Option<u16>,
    /// The remote's payload at counter 0 (rolling; 0 for a static frame).
    origin: u32,
}

fn fields(data: u64, bits: usize) -> Option<Fields> {
    let slow = match bits {
        STATIC_BITS => data as u32 & WORD_MASK,
        ROLLING_BITS => (data >> FRAME_BITS) as u32 & WORD_MASK,
        _ => return None,
    };
    let serial = (slow >> 6) & SERIAL_MASK;
    let btn = (slow >> 4) as u8 & BTN_MASK;
    if bits == STATIC_BITS {
        return Some(Fields { serial, btn, cnt: None, origin: 0 });
    }
    let payload = ((data as u32 & WORD_MASK) >> 4) & PAYLOAD_MASK;
    let cnt = solve_counter(payload ^ base_mask(serial));
    Some(Fields { serial, btn, cnt: Some(cnt), origin: (payload ^ linear_mask(cnt)) & PAYLOAD_MASK })
}

fn signal(data: u64, bits: usize) -> Option<DecodedSignal> {
    let f = fields(data, bits)?;
    Some(DecodedSignal {
        serial: Some(f.serial),
        button: Some(f.btn),
        counter: f.cnt,
        crc_valid: false,
        data,
        data_count_bit: bits,
        encoder_capable: true,
        extra: None,
        protocol_display_name: None,
    })
}

/// `subghz_protocol_ppa_create_data` (Unleashed's "Add Manually" type "PPA"): a rolling frame of
/// `serial` (22 bits), `btn` and counter `cnt` (11 bits, not advanced), from the derived mask.
pub(super) fn create_data(serial: u32, btn: u8, cnt: u16) -> FlipperKey {
    let serial = serial & SERIAL_MASK;
    let payload = (base_mask(serial) ^ linear_mask(cnt & CNT_MASK as u16)) & PAYLOAD_MASK;
    FlipperKey::for_protocol(NAME, ROLLING_BITS, pack_rolling(serial, btn, payload))
}

/// `subghz_gen_info.c`'s "PPA Static": the static word of a 22-bit serial, button 1.
pub(super) fn static_key(serial: u32) -> u64 {
    u64::from(((serial & SERIAL_MASK) << 6) | 0x15)
}

/// `subghz_protocol_ppa_append_frame`: the gap, the pilot, then the 28 bits.
fn push_frame(out: &mut Vec<LevelDuration>, word: u32, te: u32, gap: u32) {
    push(out, false, gap);
    push(out, true, te);
    for bit in (0..FRAME_BITS).rev() {
        let (low, high) = if (word >> bit) & 1 == 1 { (2 * te, te) } else { (te, 2 * te) };
        push(out, false, low);
        push(out, true, high);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Reset,
    Pilot,
    SaveLow,
    CheckHigh,
}

pub struct PpaDecoder {
    step: Step,
    decode_data: u64,
    decode_count_bit: usize,
    te_last: u32,
    last_slow: u32,
    last_gap: u32,
    slow_repeats: u8,
    is_fast: bool,
    rolling_seen: bool,
    fast_emitted: bool,
    static_emitted: bool,
    /// The last `feed` reported a frame: the C opened the next frame after its callback, which
    /// the registry's reset that follows the report must not undo.
    just_emitted: bool,
}

impl PpaDecoder {
    pub fn new() -> Self {
        Self {
            step: Step::Reset,
            decode_data: 0,
            decode_count_bit: 0,
            te_last: 0,
            last_slow: 0,
            last_gap: 0,
            slow_repeats: 0,
            is_fast: false,
            rolling_seen: false,
            fast_emitted: false,
            static_emitted: false,
            just_emitted: false,
        }
    }

    /// `subghz_protocol_decoder_ppa_reset` (the press state; the bits in progress are left, as in
    /// the C, and start again at the next pilot).
    fn clear(&mut self) {
        self.step = Step::Reset;
        self.last_slow = 0;
        self.last_gap = 0;
        self.slow_repeats = 0;
        self.is_fast = false;
        self.rolling_seen = false;
        self.fast_emitted = false;
        self.static_emitted = false;
    }

    /// The frame that ended at a gap: counted, and maybe reported.
    fn frame_done(&mut self) -> Option<DecodedSignal> {
        if self.step != Step::SaveLow || self.decode_count_bit != FRAME_BITS {
            return None;
        }
        let word = self.decode_data as u32 & WORD_MASK;
        if !self.is_fast {
            if word & 0xF != ANTI_SLOW {
                return None;
            }
            if self.slow_repeats > 0 && word == self.last_slow {
                self.slow_repeats = self.slow_repeats.saturating_add(1);
            } else {
                self.last_slow = word;
                self.slow_repeats = 1;
                self.rolling_seen = false;
                self.static_emitted = false;
            }
            self.fast_emitted = false;
            // A rolling press turns FAST after 4 SLOW frames: 7 identical ones with no FAST frame
            // is a static remote.
            if !self.rolling_seen && self.slow_repeats >= STATIC_LIVE {
                self.static_emitted = true;
                return signal(u64::from(self.last_slow), STATIC_BITS);
            }
        } else if word & 0xF == ANTI_FAST && self.slow_repeats > 0 {
            self.rolling_seen = true;
            if !self.fast_emitted {
                self.fast_emitted = true;
                return signal((u64::from(self.last_slow) << FRAME_BITS) | u64::from(word), ROLLING_BITS);
            }
        }
        None
    }
}

impl Default for PpaDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolDecoder for PpaDecoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming { te_short: TE_SLOW, te_long: TE_SLOW * 2, te_delta: 220, min_count_bit: FRAME_BITS }
    }

    fn supported_frequencies(&self) -> &[u32] {
        super::ANY_FREQUENCY
    }

    /// The registry's reset after a report keeps the frame the C opened after its callback.
    fn reset(&mut self) {
        if std::mem::take(&mut self.just_emitted) {
            return;
        }
        self.clear();
    }

    fn feed(&mut self, level: bool, duration: u32) -> Option<DecodedSignal> {
        self.just_emitted = false;
        if !level && duration >= GAP_FAST_MIN {
            let mut out = self.frame_done();
            if out.is_none() && duration > GAP_BURST_END {
                if !self.rolling_seen && !self.static_emitted && self.slow_repeats >= STATIC_MIN_REP {
                    self.static_emitted = true;
                    out = signal(u64::from(self.last_slow), STATIC_BITS);
                }
                if out.is_none() && duration > GAP_RESET {
                    self.slow_repeats = 0;
                    self.rolling_seen = false;
                    self.fast_emitted = false;
                    self.static_emitted = false;
                }
            }
            if out.is_some() {
                // The callback resets the receiver (`clear`); the rest of the C's gap branch then
                // runs on the cleared state and changes nothing but the two lines below.
                self.clear();
                self.just_emitted = true;
            }
            self.last_gap = duration;
            self.step = Step::Pilot;
            return out;
        }
        match self.step {
            Step::Reset => {}
            Step::Pilot => {
                if level && self.last_gap >= GAP_SLOW_MIN && (350..=700).contains(&duration) {
                    self.is_fast = false;
                    self.decode_data = 0;
                    self.decode_count_bit = 0;
                    self.step = Step::SaveLow;
                } else if level && self.last_gap < GAP_SLOW_MIN && self.slow_repeats > 0 && (150..350).contains(&duration) {
                    self.is_fast = true;
                    self.decode_data = 0;
                    self.decode_count_bit = 0;
                    self.step = Step::SaveLow;
                } else {
                    self.step = Step::Reset;
                }
            }
            Step::SaveLow => {
                if !level && self.decode_count_bit < FRAME_BITS {
                    self.te_last = duration;
                    self.step = Step::CheckHigh;
                } else {
                    self.step = Step::Reset;
                }
            }
            Step::CheckHigh => {
                if !level {
                    self.step = Step::Reset;
                    return None;
                }
                let (te, period_delta, short_delta, long_delta) =
                    if self.is_fast { (TE_FAST, 130, 120, 130) } else { (TE_SLOW, 220, 200, 220) };
                let low = self.te_last;
                let bit = if duration_diff!(low.saturating_add(duration), te * 3) >= period_delta {
                    None
                } else if duration_diff!(low, te) < short_delta && duration_diff!(duration, te * 2) < long_delta {
                    Some(0)
                } else if duration_diff!(low, te * 2) < long_delta && duration_diff!(duration, te) < short_delta {
                    Some(1)
                } else {
                    None
                };
                match bit {
                    Some(bit) => {
                        self.decode_data = (self.decode_data << 1) | bit;
                        self.decode_count_bit += 1;
                        self.step = Step::SaveLow;
                    }
                    None => self.step = Step::Reset,
                }
            }
        }
        None
    }

    fn supports_encoding(&self) -> bool {
        true
    }

    fn encode(&self, decoded: &DecodedSignal, button: u8) -> Option<Vec<LevelDuration>> {
        let f = fields(decoded.data, decoded.data_count_bit)?;
        let btn = if button <= BTN_MASK { button } else { f.btn };
        let mut out = Vec::with_capacity(STATIC_REPEATS * (2 + 2 * FRAME_BITS));
        match f.cnt {
            None => {
                let slow = pack_slow(f.serial, btn);
                for _ in 0..STATIC_REPEATS {
                    push_frame(&mut out, slow, TE_SLOW, GAP_SLOW);
                }
            }
            Some(cnt) => {
                let cnt = next_counter(u32::from(cnt), CNT_MASK) as u16;
                let data = pack_rolling(f.serial, btn, f.origin ^ linear_mask(cnt));
                let (slow, fast) = ((data >> FRAME_BITS) as u32 & WORD_MASK, data as u32 & WORD_MASK);
                for _ in 0..SLOW_REPEATS {
                    push_frame(&mut out, slow, TE_SLOW, GAP_SLOW);
                }
                for _ in 0..FAST_REPEATS {
                    push_frame(&mut out, fast, TE_FAST, GAP_FAST);
                }
            }
        }
        Some(out)
    }

    fn from_flipper_key(&self, key: &FlipperKey) -> Option<DecodedSignal> {
        // `subghz_protocol_ppa_deserialize_key`: Bit 28 or 56, and Key.
        if key.bits != STATIC_BITS && key.bits != ROLLING_BITS {
            return None;
        }
        signal(key8(key)?, key.bits)
    }

    fn to_flipper_key(&self, decoded: &DecodedSignal) -> Option<FlipperKey> {
        fields(decoded.data, decoded.data_count_bit)?;
        Some(FlipperKey::new(NAME, decoded.data_count_bit, decoded.data, 0, ""))
    }
}

/// A key file for a random frame (oracle driver fixtures): static or rolling; for a rolling one the
/// derived mask, one of the reference's two own masks, or a random origin (a remote of unknown mask);
/// any button and counter (0x7FF, the wrap, among them).
#[cfg(test)]
pub(super) fn fixture_key(r: u64) -> FlipperKey {
    let serial = match (r >> 56) & 0xF {
        0 => 0x23_F7A0,
        1 => 0x1D_21BC,
        _ => (r >> 8) as u32 & SERIAL_MASK,
    };
    let btn = (r >> 30) as u8 & BTN_MASK;
    let cnt = if (r >> 40) & 0x7 == 0 { 0x7FF } else { (r >> 44) as u16 & 0x7FF };
    let data = match r & 0x7 {
        0 | 1 => u64::from(pack_slow(serial, btn)),
        2 => pack_rolling(serial, btn, (r >> 32) as u32 & PAYLOAD_MASK),
        _ => pack_rolling(serial, btn, base_mask(serial) ^ linear_mask(cnt)),
    };
    let bits = if r & 0x7 < 2 { STATIC_BITS } else { ROLLING_BITS };
    FlipperKey::new(NAME, bits, data, 0, "")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocols::ProtocolRegistry;

    fn decode_all(signal: &[LevelDuration]) -> Vec<DecodedSignal> {
        let mut dec = PpaDecoder::new();
        let mut out = Vec::new();
        for ld in signal {
            if let Some(d) = dec.feed(ld.level, ld.duration_us) {
                // As the receiver after a report.
                dec.reset();
                out.push(d);
            }
        }
        out
    }

    /// A press as a remote sends it: its frames, then the pause after it.
    fn press(upload: Vec<LevelDuration>) -> Vec<LevelDuration> {
        let mut s = upload;
        s.push(LevelDuration::new(false, 50_000));
        s
    }

    fn rolling(serial: u32, btn: u8, cnt: u16) -> DecodedSignal {
        signal(pack_rolling(serial, btn, base_mask(serial) ^ linear_mask(cnt)), ROLLING_BITS).unwrap()
    }

    #[test]
    fn the_counter_reads_back_through_the_left_inverse() {
        for cnt in 0..=0x7FFu16 {
            assert_eq!(solve_counter(linear_mask(cnt)), cnt, "{cnt:#x}");
        }
        // L is linear: L(a ^ b) = L(a) ^ L(b).
        assert_eq!(linear_mask(0x155 ^ 0x2AA), linear_mask(0x155) ^ linear_mask(0x2AA));
        assert_eq!(linear_mask(0), 0);
    }

    #[test]
    fn base_masks() {
        assert_eq!(base_mask(0x23_F7A0), 0x17_3279);
        assert_eq!(base_mask(0x1D_21BC), 0x69_C3EF);
        // Only the low 22 bits count.
        assert_eq!(base_mask(0xFFC0_0000 | 0x23_F7A0), 0x17_3279);
        // The CRC-8 derivation, worked by hand for serial 0x000001: c0 = crc8(00 00 01) = 0x31,
        // b0 = 01 ^ 31 ^ 20 = 0x10, b1 = crc8(00 31), b2 = crc8(01 31) ^ E2.
        let c0 = crc8(&[0, 0, 1], 0x31, 0);
        assert_eq!(c0, 0x31);
        let want = (u32::from(crc8(&[1, c0], 0x31, 0) ^ 0xE2) << 16) | (u32::from(crc8(&[0, c0], 0x31, 0)) << 8) | 0x10;
        assert_eq!(base_mask(1), want);
    }

    #[test]
    fn frame_fields() {
        let d = rolling(0x2A_5A5A, 0x2, 0x123);
        assert_eq!((d.serial, d.button, d.counter, d.data_count_bit), (Some(0x2A_5A5A), Some(0x2), Some(0x123), 56));
        assert_eq!((d.data >> FRAME_BITS) & 0xF, u64::from(ANTI_SLOW));
        assert_eq!(d.data & 0xF, u64::from(ANTI_FAST));
        assert!(!d.crc_valid && d.encoder_capable && d.extra.is_none());
        let s = signal(u64::from(pack_slow(0x0F_00F0, 0x3)), STATIC_BITS).unwrap();
        assert_eq!((s.serial, s.button, s.counter, s.data), (Some(0x0F_00F0), Some(0x3), None, 0x3C0_3C35));
        assert!(signal(0, 40).is_none());
    }

    #[test]
    fn decodes_a_rolling_press_once() {
        let dec = PpaDecoder::new();
        let captured = rolling(0x12_3456, 0x1, 0x0FF);
        let upload = dec.encode(&captured, 0x1).unwrap();
        let got = decode_all(&press(upload));
        assert_eq!(got.len(), 1, "{got:?}");
        assert_eq!((got[0].serial, got[0].button, got[0].counter), (Some(0x12_3456), Some(0x1), Some(0x100)));
        assert_eq!(got[0].data, rolling(0x12_3456, 0x1, 0x100).data);
    }

    #[test]
    fn decodes_a_static_press_at_its_seventh_frame_or_at_the_press_end() {
        let dec = PpaDecoder::new();
        let captured = signal(u64::from(pack_slow(0x3F_FFFF, 0x2)), STATIC_BITS).unwrap();
        // Eight frames: reported at the 7th (the 8th starts a new count, too short to report).
        let got = decode_all(&press(dec.encode(&captured, 0x2).unwrap()));
        assert_eq!(got.len(), 1);
        assert_eq!((got[0].serial, got[0].button, got[0].counter, got[0].data_count_bit), (Some(0x3F_FFFF), Some(0x2), None, 28));
        // Five frames and the pause: reported at the pause; four: not at all.
        let frame_levels = 2 + 2 * FRAME_BITS;
        let wire = dec.encode(&captured, 0x2).unwrap();
        assert_eq!(decode_all(&press(wire[..5 * frame_levels].to_vec())).len(), 1);
        assert_eq!(decode_all(&press(wire[..4 * frame_levels].to_vec())).len(), 0);
        // Without the pause after it, five frames are never reported (no gap ends the press).
        assert_eq!(decode_all(&wire[..5 * frame_levels]).len(), 0);
    }

    #[test]
    fn rejects_bad_frames() {
        let dec = PpaDecoder::new();
        let captured = rolling(0x05_0505, 0x3, 0x7);
        let wire = dec.encode(&captured, 0x3).unwrap();
        let frame_levels = 2 + 2 * FRAME_BITS;
        // FAST frames alone (no SLOW word before them): nothing.
        assert!(decode_all(&press(wire[SLOW_REPEATS * frame_levels..].to_vec())).is_empty());
        // A pulse out of the windows in every FAST frame: the press is not reported.
        let mut bad = wire.clone();
        for k in 0..FAST_REPEATS {
            bad[(SLOW_REPEATS + k) * frame_levels + 10].duration_us = 1500;
        }
        assert!(decode_all(&press(bad)).is_empty());
        // A wrong marker in the FAST word: not reported; in the SLOW word: no press to report.
        let data = captured.data;
        for flipped in [data ^ 0x1, data ^ 1 << FRAME_BITS] {
            let d = DecodedSignal { data: flipped, ..captured.clone() };
            let mut w = Vec::new();
            let (slow, fast) = ((flipped >> FRAME_BITS) as u32 & WORD_MASK, flipped as u32 & WORD_MASK);
            for _ in 0..SLOW_REPEATS {
                push_frame(&mut w, slow, TE_SLOW, GAP_SLOW);
            }
            for _ in 0..FAST_REPEATS {
                push_frame(&mut w, fast, TE_FAST, GAP_FAST);
            }
            assert!(decode_all(&press(w)).is_empty(), "{:#x}", d.data);
        }
    }

    #[test]
    fn encode_next_press_and_buttons() {
        let dec = PpaDecoder::new();
        let captured = rolling(0x23_F7A0, 0x1, 0x010);
        for (button, want) in [(0x1u8, 0x1u8), (0x0, 0x0), (0x2, 0x2), (0x3, 0x3), (0x4, 0x1), (0xFF, 0x1)] {
            let wire = dec.encode(&captured, button).unwrap();
            assert_eq!(wire.len(), (SLOW_REPEATS + FAST_REPEATS) * (2 + 2 * FRAME_BITS));
            let got = decode_all(&press(wire));
            assert_eq!(got.len(), 1, "button {button:#x}");
            assert_eq!(got[0].data, rolling(0x23_F7A0, want, 0x011).data);
        }
        // The counter wraps 0x7FF → 0.
        let got = decode_all(&press(dec.encode(&rolling(0x00_0001, 0x2, 0x7FF), 0x2).unwrap()));
        assert_eq!(got[0].counter, Some(0));
        // A remote of unknown mask keeps its own sequence: its origin moves on by L(n) ^ L(n + 1).
        let unknown = signal(pack_rolling(0x11_2233, 0x0, 0xABCDEF), ROLLING_BITS).unwrap();
        let next = decode_all(&press(dec.encode(&unknown, 0x0).unwrap()));
        let n = unknown.counter.unwrap();
        let want = 0xABCDEF ^ linear_mask(n) ^ linear_mask(n + 1);
        assert_eq!(next[0].data, pack_rolling(0x11_2233, 0x0, want));
        // A static remote: its word again, any button.
        let s = signal(u64::from(pack_slow(0x00_0ABC, 0x0)), STATIC_BITS).unwrap();
        let got = decode_all(&press(dec.encode(&s, 0x3).unwrap()));
        assert_eq!((got[0].data, got[0].button), (u64::from(pack_slow(0x00_0ABC, 0x3)), Some(0x3)));
        // Not a PPA frame.
        assert!(dec.encode(&DecodedSignal::new(1, 64), 0).is_none());
    }

    #[test]
    fn upload_timing() {
        let mut s = Vec::new();
        push_frame(&mut s, 0x800_0005, TE_SLOW, GAP_SLOW);
        assert_eq!(s.len(), 2 + 2 * FRAME_BITS);
        let at = |i: usize| (s[i].level, s[i].duration_us);
        // The gap, the pilot, then bit 27 (a 1: LOW 2te, HIGH te) and bit 26 (a 0: LOW te, HIGH 2te).
        assert_eq!([at(0), at(1), at(2), at(3), at(4), at(5)], [(false, 12_260), (true, 500), (false, 1000), (true, 500), (false, 500), (true, 1000)]);
        let mut f = Vec::new();
        push_frame(&mut f, 0x8, TE_FAST, GAP_FAST);
        assert_eq!((f[0].duration_us, f[1].duration_us, f[2].duration_us), (6_280, 250, 250));
    }

    #[test]
    fn key_file_round_trip() {
        let dec = PpaDecoder::new();
        for r in [0x0000_0000_0000_0003u64, 0x0123_4567_89AB_CDE0, 0x1000_0000_0000_0002] {
            let key = fixture_key(r);
            let text = key.to_text();
            assert!(text.contains("Protocol: PPA\nBit: "), "{text}");
            let d = dec.from_flipper_key(&FlipperKey::parse(&text).unwrap()).unwrap();
            assert_eq!(dec.to_flipper_key(&d).unwrap().to_text(), text);
        }
        let text = fixture_key(3).to_text();
        assert!(dec.from_flipper_key(&FlipperKey::parse(&text.replace("Bit: 56", "Bit: 57")).unwrap()).is_none());
        let reg = ProtocolRegistry::new();
        assert_eq!(reg.decode_key(&fixture_key(3)).map(|(n, _)| n), Some(NAME.to_string()));
    }

    /// Unleashed's "Add Manually": the counter and button as given, the derived mask.
    #[test]
    fn create_data_makes_a_frame_at_the_given_counter() {
        let key = create_data(0xFF12_3456, 0x01, 0x01);
        let d = PpaDecoder::new().from_flipper_key(&key).unwrap();
        assert_eq!((d.serial, d.button, d.counter, d.data_count_bit), (Some(0x12_3456), Some(0x01), Some(0x01), 56));
        let s = PpaDecoder::new().from_flipper_key(&FlipperKey::for_protocol(NAME, STATIC_BITS, static_key(0x12_3456))).unwrap();
        assert_eq!((s.serial, s.button, s.counter), (Some(0x12_3456), Some(0x01), None));
    }

    /// Its uploads, through the whole registry at every test frequency, decode only as PPA.
    #[test]
    fn registry_attributes_ppa_uploads_to_ppa() {
        let dec = PpaDecoder::new();
        for r in [0x0000_0000_0000_0003u64, 0x0123_4567_89AB_CDE0, 0x1000_0000_0000_0002, 0xFEDC_BA98_7654_3215, 0x5EED_0000_1111_0001] {
            let d = dec.from_flipper_key(&fixture_key(r)).unwrap();
            let wire = press(dec.encode(&d, d.button.unwrap()).unwrap());
            for freq in crate::protocols::test_frequencies(crate::protocols::ANY_FREQUENCY) {
                let names: Vec<String> =
                    ProtocolRegistry::new().process_signal_stream(&wire, freq).into_iter().map(|(n, _, _)| n).collect();
                assert!(names == [NAME], "{r:#x} @ {freq}: {names:?}");
            }
        }
    }
}
