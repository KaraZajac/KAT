//! FoxFW v2.1.1's shared replay encoder, for the rtl_433-derived fixed codes that KAT sends as FoxFW
//! does: `applications/main/subghz/protocols_ext/enc_recon_manchester.c`, its `inv_pwm` and
//! `markw_pwm` shapes (`recon_man_build`). FoxFW registers it, under the name `"*"`, for AstroStart
//! 2000, Audiovox PRO and Compustar, among others; it sends a key file's frame back as it is (no
//! counter, no button change).
//!
//! The frame is the key file's `Key`, its low `Bit` bits, most significant first
//! (`recon_frame_bit` without a `Data` line). One upload is built with `recon_push`, which merges a
//! level into the one before it; FoxFW's transmitter then sends the upload `encoder.repeat` times
//! (3, or the key file's `Repeat`), the copies back to back, unmerged.

use super::g5_common::push;
use crate::radio::demodulator::LevelDuration;

/// How one protocol's frame is drawn (a row of the C's `recon_man_specs`).
#[derive(Debug, Clone, Copy)]
pub(super) enum Shape {
    /// `inv_pwm`: every bit a HIGH of `te_short` and a LOW of `te_long` (1) or `te_short` (0), then a
    /// closing HIGH of `te_short`.
    InvertedPwm,
    /// `markw_pwm`: an optional sync HIGH, then each bit as a HIGH of `te_short` (1) or `te_long` (0),
    /// separated by LOWs of `sep` (the C's `sep_us`, or `te_short` when 0).
    MarkWidth { sync_hi: u32, sep: u32 },
}

/// One row of `recon_man_specs` (the fields these shapes read; no header bits, not inverted).
#[derive(Debug, Clone, Copy)]
pub(super) struct Spec {
    pub te_short: u32,
    pub te_long: u32,
    pub gap: u32,
    pub shape: Shape,
}

/// `RECON_MAN_REPEAT_DEFAULT`.
pub(super) const REPEAT: usize = 3;

/// One upload of `key`'s low `bits` bits (`recon_man_build`).
pub(super) fn upload(spec: &Spec, key: u64, bits: usize) -> Vec<LevelDuration> {
    let bit = |idx: usize| (key >> (bits - 1 - idx)) & 1 == 1;
    let mut out = Vec::with_capacity(2 * bits + 4);
    push(&mut out, false, spec.gap);
    match spec.shape {
        Shape::InvertedPwm => {
            for idx in 0..bits {
                push(&mut out, true, spec.te_short);
                push(&mut out, false, if bit(idx) { spec.te_long } else { spec.te_short });
            }
            push(&mut out, true, spec.te_short);
        }
        Shape::MarkWidth { sync_hi, sep } => {
            let sep = if sep == 0 { spec.te_short } else { sep };
            if sync_hi != 0 {
                push(&mut out, true, sync_hi);
                push(&mut out, false, sep);
            }
            for idx in 0..bits {
                push(&mut out, true, if bit(idx) { spec.te_short } else { spec.te_long });
                if idx + 1 < bits {
                    push(&mut out, false, sep);
                }
            }
        }
    }
    push(&mut out, false, spec.gap);
    out
}

/// The transmission: [REPEAT] uploads back to back, as FoxFW's transmitter yields them.
pub(super) fn transmission(spec: &Spec, key: u64, bits: usize) -> Vec<LevelDuration> {
    upload(spec, key, bits).repeat(REPEAT)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tuples(v: &[LevelDuration]) -> Vec<(bool, u32)> {
        v.iter().map(|l| (l.level, l.duration_us)).collect()
    }

    #[test]
    fn shapes() {
        let inv = Spec { te_short: 300, te_long: 500, gap: 2000, shape: Shape::InvertedPwm };
        assert_eq!(
            tuples(&upload(&inv, 0b10, 2)),
            [(false, 2000), (true, 300), (false, 500), (true, 300), (false, 300), (true, 300), (false, 2000)]
        );
        let mark = Spec { te_short: 400, te_long: 800, gap: 2000, shape: Shape::MarkWidth { sync_hi: 1300, sep: 0 } };
        assert_eq!(
            tuples(&upload(&mark, 0b10, 2)),
            [(false, 2000), (true, 1300), (false, 400), (true, 400), (false, 400), (true, 800), (false, 2000)]
        );
        // The copies stay apart where they meet (LOW gap, LOW gap).
        let t = transmission(&inv, 0b1, 1);
        assert_eq!(t.len(), 3 * upload(&inv, 0b1, 1).len());
    }
}
