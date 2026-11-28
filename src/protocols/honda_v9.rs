//! Honda V9 protocol decoder (**decode only**)
//!
//! Ported from FoxFW `lib/subghz/protocols/honda_v9.c` and `honda_v9.h` as of FoxFW v2.1.1
//! (2026-11-22), which replaced the earlier 112-bit frame with a 136-bit one checked by a CRC-8 (KAT
//! followed in 1.33.0); no other reference carries it. FoxFW v2.1.1 sends a saved frame back
//! unchanged through its shared replay encoder (`enc_recon_manchester`); KAT does not build Honda V9
//! frames (a recorded capture can still be replayed).
//!
//! **Air format** (FSK, captured as OOK in the source; 315 / 433.92 MHz): Manchester with te
//! 63 / 126 µs, tolerance 25 µs (inclusive). Every pulse is stored as half-bit samples of its
//! level (a short pulse is 1 sample, a long one 2, at most 512 samples). A pulse of neither width
//! ends the burst: with at least 36 samples the burst is decoded and the buffer cleared.
//!
//! **Decoder** (`man_decode`): the first run of alternating samples must be at least 20 long;
//! if it reaches 110 samples (55 preamble cycles) the data starts at sample 110, otherwise at
//! the end of the alternating run (skipping a further run of equal samples). Pairs of samples are
//! then read as Manchester bits, `(0, 1)` = 1 and `(1, 0)` = 0 in normal polarity, the reverse in
//! inverted polarity, until two equal samples, or 136 bits. At least 64 bits must be read and 134
//! are needed to go on. Both polarities are tried (normal first); the first that gives a frame
//! wins.
//!
//! **Frame** (17 bytes, MSB first): `hdr = d[0] >> 4`, `serial = d[1] << 12 | d[2] << 4 |
//! d[3] >> 4` (20 bits), `flags = d[3] & 0xF`, `fingerprint = d[4..8]`, the command byte `d[8]`
//! (0x42 Lock, 0x44 Unlock), `counter = d[12] << 8 | d[13]`, and a CRC-8 in `d[16]`: polynomial
//! 0x2F, initial 0, final XOR 0x0C, over `d[0..16]`. A frame of 134 to 136 bits carries 6 to 8 CRC
//! bits; their top bits must match the CRC's (`crc >> (8 - n) == d[16] >> (8 - n)`, n = bits − 128).
//! Emission also needs a serial that is neither 0 nor 0xFFFFF and a fingerprint that is neither 0
//! nor 0xFFFFFFFF.
//!
//! **KAT fields**: `data` = `d[0..8]` big-endian (the C `generic.data`), `extra` = `d[8..16]` (the C
//! `tail`), `data_count_bit` = the bits read (134..136), `serial`, `button` = `d[8]`, `counter`,
//! `crc_valid` true. `d[16]` is the CRC's top bits (the rest zero, as the C's buffer), so it follows
//! from the other bytes and the bit count. Key files as the C writes them: Protocol "Honda V9", Bit
//! (134..136), Key, Serial, Btn, Cnt, Fingerprint, CRC, TailHi, TailLo, and `Data` (the 17 frame
//! bytes). KAT loads 134- to 136-bit files (FoxFW's own loader takes `Bit: 134` only, so it cannot
//! reopen its 135- and 136-bit saves); the frame must pass the CRC.
//!
//! No capture of this protocol exists in the test corpus: the port is validated against the C
//! with synthetic pulse sequences only.

use super::info::prelude::*;
use super::{DecodedSignal, FlipperKey, ProtocolDecoder, ProtocolTiming};
use crate::radio::demodulator::LevelDuration;

/// Metadata (see `info.rs`): the C's `SubGhzProtocolFlag_433 | 315 | AM | FM`.
pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: NAME,
    decoder: NAME,
    aliases: &[],
    name_prefix: None,
    encoding: Coding::Manchester,
    rf: Rf::Both,
    encryption: "Rolling Code",
    make: "Honda/Acura",
    category: Category::Vehicle,
    buttons: Some(native_buttons),
    presets: &[&HONDA1, &AM650],
};

/// The command byte, as FoxFW's display names it (`honda_v9_btn_name`; its "Cmd" for any other
/// command is KAT's "Other").
fn native_buttons(_name: &str, code: u8) -> Option<&'static str> {
    Some(match code {
        0x42 => "Lock",
        0x44 => "Unlock",
        _ => "Other",
    })
}

const NAME: &str = "Honda V9";
const TS: u32 = 63;
const TL: u32 = 126;
const TD: u32 = 25;
const MIN_PRE: usize = 20;
const PRE_CYC: usize = 55;
const FRAME_BITS: usize = 136;
/// The C's `HV9_MIN_ACCEPT`: frames of 134..=136 bits count.
const MIN_ACCEPT: usize = 134;
const MIN_BITS: usize = 64;
const FRAME_BYTES: usize = 17;
const HB_CAP: usize = 512;

/// Honda V9 decoder (matches SubGhzProtocolDecoderHondaV9).
pub struct HondaV9Decoder {
    /// Half-bit samples, one entry per sample (0 or 1).
    hb: Vec<u8>,
}

/// `honda_v9_classify`: 1 short, 2 long, 0 neither.
fn classify(dur: u32) -> u8 {
    if dur.abs_diff(TS) <= TD {
        1
    } else if dur.abs_diff(TL) <= TD {
        2
    } else {
        0
    }
}

/// `honda_v9_man_decode`: the decoded bytes and the bit count (0 on failure).
fn man_decode(hb: &[u8], invert: bool) -> (usize, [u8; FRAME_BYTES + 2]) {
    let mut decoded = [0u8; FRAME_BYTES + 2];
    let n = hb.len();
    let mut alt_end = 1;
    while alt_end < n && hb[alt_end] != hb[alt_end - 1] {
        alt_end += 1;
    }
    if alt_end == n || alt_end < MIN_PRE {
        return (0, decoded);
    }
    let mut i;
    if alt_end >= PRE_CYC * 2 {
        i = PRE_CYC * 2;
    } else {
        i = alt_end;
        while i + 1 < n && hb[i] == hb[i + 1] {
            i += 1;
        }
    }
    let mut bit_count = 0;
    while i + 1 < n && bit_count < FRAME_BITS {
        let (h0, h1) = (hb[i], hb[i + 1]);
        if h0 == h1 {
            break;
        }
        let bit = if !invert { h0 == 0 && h1 == 1 } else { h0 == 1 && h1 == 0 };
        if bit {
            decoded[bit_count >> 3] |= 1 << (7 - (bit_count & 7));
        }
        bit_count += 1;
        i += 2;
    }
    if bit_count < MIN_BITS {
        return (0, decoded);
    }
    (bit_count, decoded)
}

/// `honda_v9_crc8`: polynomial 0x2F, initial 0, final XOR 0x0C.
fn crc8(data: &[u8]) -> u8 {
    let mut c = 0u8;
    for &b in data {
        c ^= b;
        for _ in 0..8 {
            c = if c & 0x80 != 0 { (c << 1) ^ 0x2F } else { c << 1 };
        }
    }
    c ^ 0x0C
}

/// The 17 frame bytes of a decode: `data`, `extra` and the CRC byte as received (its top
/// `bits − 128` bits; the rest zero).
fn frame_of(data: u64, tail: u64, bits: usize) -> Option<[u8; FRAME_BYTES]> {
    if !(MIN_ACCEPT..=FRAME_BITS).contains(&bits) {
        return None;
    }
    let mut d = [0u8; FRAME_BYTES];
    d[..8].copy_from_slice(&data.to_be_bytes());
    d[8..16].copy_from_slice(&tail.to_be_bytes());
    let shift = 8 - (bits - 128);
    d[16] = (crc8(&d[..16]) >> shift) << shift;
    Some(d)
}

/// The decode of a frame of `bits` bits, or None where the C's `try_polarity` would not emit it.
fn fields(d: &[u8], bits: usize) -> Option<DecodedSignal> {
    if !(MIN_ACCEPT..=FRAME_BITS).contains(&bits) || d.len() < FRAME_BYTES {
        return None;
    }
    let shift = 8 - (bits - 128);
    if crc8(&d[..16]) >> shift != d[16] >> shift {
        return None;
    }
    let serial = (u32::from(d[1]) << 12) | (u32::from(d[2]) << 4) | u32::from(d[3] >> 4);
    let fingerprint = u32::from_be_bytes([d[4], d[5], d[6], d[7]]);
    if serial == 0 || serial == 0x000F_FFFF || fingerprint == 0 || fingerprint == 0xFFFF_FFFF {
        return None;
    }
    Some(DecodedSignal {
        serial: Some(serial),
        button: Some(d[8]),
        counter: Some(u16::from_be_bytes([d[12], d[13]])),
        crc_valid: true,
        data: u64::from_be_bytes(d[..8].try_into().expect("8 bytes")),
        data_count_bit: bits,
        encoder_capable: false,
        extra: Some(u64::from_be_bytes(d[8..16].try_into().expect("8 bytes"))),
        protocol_display_name: None,
    })
}

impl HondaV9Decoder {
    pub fn new() -> Self {
        Self { hb: Vec::with_capacity(HB_CAP) }
    }

    /// `honda_v9_try_polarity`.
    fn try_polarity(&self, invert: bool) -> Option<DecodedSignal> {
        let (bit_count, d) = man_decode(&self.hb, invert);
        fields(&d, bit_count)
    }

    /// `honda_v9_try_decode`.
    fn try_decode(&self) -> Option<DecodedSignal> {
        if self.hb.len() < MIN_PRE + 16 {
            return None;
        }
        self.try_polarity(false).or_else(|| self.try_polarity(true))
    }
}

impl Default for HondaV9Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolDecoder for HondaV9Decoder {
    fn name(&self) -> &'static str {
        NAME
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming { te_short: TS, te_long: TL, te_delta: TD, min_count_bit: MIN_ACCEPT }
    }

    fn supported_frequencies(&self) -> &[u32] {
        &[315_000_000, 433_920_000]
    }

    fn reset(&mut self) {
        self.hb.clear();
    }

    fn feed(&mut self, level: bool, duration: u32) -> Option<DecodedSignal> {
        let lvl = u8::from(level);
        match classify(duration) {
            1 => {
                if self.hb.len() < HB_CAP {
                    self.hb.push(lvl);
                }
                None
            }
            2 => {
                if self.hb.len() + 2 <= HB_CAP {
                    self.hb.push(lvl);
                    self.hb.push(lvl);
                }
                None
            }
            _ => {
                let out = if self.hb.len() >= MIN_PRE + 16 { self.try_decode() } else { None };
                self.hb.clear();
                out
            }
        }
    }

    fn supports_encoding(&self) -> bool {
        false
    }

    fn encode(&self, _decoded: &DecodedSignal, _button: u8) -> Option<Vec<LevelDuration>> {
        None
    }

    /// `subghz_protocol_decoder_honda_v9_deserialize`, for 134..136 bits: the 17 frame bytes from
    /// `Data` (its first 8 equal to `Key`), else from Key, TailHi / TailLo and CRC; the frame must
    /// pass the CRC.
    fn from_flipper_key(&self, key: &FlipperKey) -> Option<DecodedSignal> {
        if !(MIN_ACCEPT..=FRAME_BITS).contains(&key.bits) {
            return None;
        }
        let k = key.key_u64()?;
        let d: [u8; FRAME_BYTES] = match key.hex_bytes_field("Data") {
            Some(bytes) => {
                let d: [u8; FRAME_BYTES] = bytes.try_into().ok()?;
                (d[..8] == k.to_be_bytes()).then_some(d)?
            }
            None => {
                let tail = (u64::from(key.u32_field("TailHi")?) << 32) | u64::from(key.u32_field("TailLo")?);
                let mut d = [0u8; FRAME_BYTES];
                d[..8].copy_from_slice(&k.to_be_bytes());
                d[8..16].copy_from_slice(&tail.to_be_bytes());
                d[16] = u8::try_from(key.u32_field("CRC")?).ok()?;
                d
            }
        };
        fields(&d, key.bits)
    }

    /// `subghz_protocol_decoder_honda_v9_serialize`.
    fn to_flipper_key(&self, decoded: &DecodedSignal) -> Option<FlipperKey> {
        let tail = decoded.extra?;
        let d = frame_of(decoded.data, tail, decoded.data_count_bit)?;
        let mut key = FlipperKey::for_protocol(NAME, decoded.data_count_bit, decoded.data);
        key.push_u32("Serial", decoded.serial?);
        key.push_u32("Btn", decoded.button?.into());
        key.push_u32("Cnt", decoded.counter?.into());
        key.push_u32("Fingerprint", decoded.data as u32);
        key.push_u32("CRC", d[16].into());
        key.push_u32("TailHi", (tail >> 32) as u32);
        key.push_u32("TailLo", tail as u32);
        key.push_hex_bytes("Data", &d);
        Some(key)
    }
}

#[cfg(test)]
mod tests {
    use super::super::honda_synth::{bits_of, decode, dump, halves_to_pulses, Pulse};
    use super::*;

    const PRESET: &str = "FuriHalSubGhzPresetOok650Async";

    /// 17 frame bytes for made-up fields: header nibble 0xA, serial (20 bits), flags 3,
    /// fingerprint, the command byte, filler, the counter at d[12..14], filler, and the CRC-8.
    fn frame(command: u8, serial: u32, fingerprint: u32, counter: u16) -> [u8; 17] {
        let mut d = [0u8; 17];
        d[0] = 0xA0 | ((serial >> 16) as u8 & 0x0F);
        d[1] = (serial >> 12) as u8;
        d[2] = (serial >> 4) as u8;
        d[3] = (((serial & 0xF) as u8) << 4) | 0x3;
        d[4..8].copy_from_slice(&fingerprint.to_be_bytes());
        d[8] = command;
        d[9..12].copy_from_slice(&[0x5A, 0x6B, 0x7C]);
        d[12..14].copy_from_slice(&counter.to_be_bytes());
        d[14..16].copy_from_slice(&[0x11, 0x22]);
        d[16] = crc8(&d[..16]);
        d
    }

    /// Half-bit samples: `cycles` preamble cycles (low, high), then the first `nbits` of the frame as
    /// Manchester pairs ((0,1) = 1, or inverted), then a closing gap.
    fn burst(d: &[u8; 17], cycles: usize, invert: bool, nbits: usize) -> Vec<Pulse> {
        let mut data_halves: Vec<bool> = Vec::new();
        for b in bits_of(d).into_iter().take(nbits) {
            let one = b != invert;
            data_halves.extend(if one { [false, true] } else { [true, false] });
        }
        // The preamble alternates and ends on the level the data starts with, so that the first
        // equal pair of samples (where the C finds the data) is the preamble / data junction.
        let len = 2 * cycles;
        let first = data_halves[0];
        let mut h: Vec<bool> = (0..len).map(|k| if (len - 1 - k).is_multiple_of(2) { first } else { !first }).collect();
        h.extend(data_halves);
        let mut p = halves_to_pulses(&h, 63);
        p.push((false, 9000));
        p
    }

    #[test]
    fn honda_v9_decodes_synthetic_frames_in_both_polarities() {
        let d = frame(0x42, 0x9_ABCD, 0x1234_5678, 0x0BEE);
        for (name, invert, cycles) in [("normal_55", false, 55), ("inverted_55", true, 55), ("normal_30", false, 30)] {
            let pulses = burst(&d, cycles, invert, 136);
            dump(&format!("honda_v9_{name}"), &pulses, PRESET);
            let got = decode(&mut HondaV9Decoder::new(), &pulses);
            assert_eq!(got.len(), 1, "{name}");
            let g = &got[0];
            assert_eq!((g.serial, g.button, g.counter), (Some(0x9_ABCD), Some(0x42), Some(0x0BEE)), "{name}");
            assert_eq!((g.data_count_bit, g.crc_valid), (136, true), "{name}");
            assert_eq!(g.data, u64::from_be_bytes(d[..8].try_into().unwrap()), "{name}");
            assert_eq!(g.extra, Some(u64::from_be_bytes(d[8..16].try_into().unwrap())), "{name}");
        }
        assert_eq!((native_buttons(NAME, 0x42), native_buttons(NAME, 0x44), native_buttons(NAME, 0x41)), (Some("Lock"), Some("Unlock"), Some("Other")));
    }

    /// 134 and 135 bits carry the CRC's top 6 and 7 bits; 133 is too few.
    #[test]
    fn honda_v9_short_crc_frames() {
        let d = frame(0x44, 0x1_2345, 0xCAFE_F00D, 7);
        for bits in [134, 135] {
            let p = burst(&d, 55, false, bits);
            dump(&format!("honda_v9_{bits}bits"), &p, PRESET);
            let got = decode(&mut HondaV9Decoder::new(), &p);
            assert_eq!(got.len(), 1, "{bits}");
            assert_eq!((got[0].data_count_bit, got[0].button, got[0].counter), (bits, Some(0x44), Some(7)), "{bits}");
        }
        let p = burst(&d, 55, false, 133);
        dump("honda_v9_133bits", &p, PRESET);
        assert!(decode(&mut HondaV9Decoder::new(), &p).is_empty());
    }

    #[test]
    fn honda_v9_crc_and_gating() {
        let d = frame(0x42, 0x9_ABCD, 0x1234_5678, 0x0BEE);
        // A CRC bit or a data bit off: dropped (no tolerance any more).
        for (name, byte, mask) in [("crc_bit", 16, 0x80u8), ("crc_low_bit", 16, 0x01), ("data_bit", 10, 0x08)] {
            let mut bad = d;
            bad[byte] ^= mask;
            let p = burst(&bad, 55, false, 136);
            dump(&format!("honda_v9_bad_{name}"), &p, PRESET);
            assert!(decode(&mut HondaV9Decoder::new(), &p).is_empty(), "{name}");
        }
        // A 134-bit frame does not send the CRC's low 2 bits, so they do not matter.
        let mut low = d;
        low[16] ^= 0x03;
        assert_eq!(decode(&mut HondaV9Decoder::new(), &burst(&low, 55, false, 134)).len(), 1);
        for (name, f) in [("serial", frame(0x42, 0, 0x1234_5678, 1)), ("fingerprint", frame(0x42, 0x9_ABCD, 0, 1))] {
            let p = burst(&f, 55, false, 136);
            dump(&format!("honda_v9_bad_{name}"), &p, PRESET);
            assert!(decode(&mut HondaV9Decoder::new(), &p).is_empty(), "{name}");
        }
        // 5 preamble cycles are under the 20 alternating samples the decoder needs.
        let p = burst(&d, 5, false, 136);
        dump("honda_v9_short_preamble", &p, PRESET);
        assert!(decode(&mut HondaV9Decoder::new(), &p).is_empty());
    }

    #[test]
    fn honda_v9_key_files() {
        use crate::protocols::flipper_key::testing::assert_round_trip;
        let dec = HondaV9Decoder::new();
        let d = frame(0x44, 0x1_2345, 0xDEAD_BEEF, 7);
        for bits in [136, 134] {
            let p = burst(&d, 55, false, bits);
            let got = decode(&mut HondaV9Decoder::new(), &p).pop().unwrap();
            let text = assert_round_trip(&dec, &got);
            assert!(text.contains(&format!("Protocol: Honda V9\nBit: {bits}\n")), "{text}");
            assert!(text.contains("Btn: 68\nCnt: 7\nFingerprint: 3735928559\n"), "{text}");
            let data_line = format!("Data: {}", frame_of(got.data, got.extra.unwrap(), bits).unwrap().iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" "));
            assert!(text.contains(&data_line), "{text}");
            // A file without Data (Key, TailHi, TailLo and CRC only) loads the same frame.
            let key = FlipperKey::parse(&text).unwrap();
            let mut no_data = FlipperKey::for_protocol(NAME, bits, key.key);
            for f in ["TailHi", "TailLo", "CRC"] {
                no_data.push(f, key.field(f).unwrap());
            }
            assert_eq!(dec.from_flipper_key(&no_data).map(|x| (x.data, x.extra)), Some((got.data, got.extra)));
        }
        // Data that does not start with Key, a failing CRC, and the 1.32.0 112-bit files: refused.
        let text = assert_round_trip(&dec, &decode(&mut HondaV9Decoder::new(), &burst(&d, 55, false, 136)).pop().unwrap());
        let key_line = text.lines().find(|l| l.starts_with("Key: ")).unwrap().to_string();
        let flipped = key_line.replacen("A1", "A0", 1);
        assert!(dec.from_flipper_key(&FlipperKey::parse(&text.replace(&key_line, &flipped)).unwrap()).is_none());
        let crc_line = text.lines().find(|l| l.starts_with("Data: ")).unwrap().to_string();
        let bad_crc = format!("{} {:02X}", &crc_line[..crc_line.len() - 3], d[16] ^ 0x80);
        assert!(dec.from_flipper_key(&FlipperKey::parse(&text.replace(&crc_line, &bad_crc)).unwrap()).is_none());
        assert!(dec.from_flipper_key(&FlipperKey::parse(&text.replace("Bit: 136", "Bit: 112")).unwrap()).is_none());
        assert!(dec.from_flipper_key(&FlipperKey::parse(&text.replace("Bit: 136", "Bit: 133")).unwrap()).is_none());
    }
}
