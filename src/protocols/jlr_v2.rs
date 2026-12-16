//! JLR V2 protocol decoder: the remote-keyless-entry frame of Jaguar Land Rover's newer key fobs, in
//! its two forms. KAT's own decoder, worked out from Flipper recordings (`docs/jlr_v2.md`):
//!
//! - **Type `27`, an open key** — the button, counter and ID in the clear, masked with the ID: a 2023
//!   Land Rover Defender (L663) ID49 (HITAG Pro) key, four files, 250 presses. Decoded in full and
//!   re-encoded (the next press).
//! - **Type `24`, a locked key** — the same envelope around an encrypted 8-byte payload: a 2021 Range
//!   Rover Velar UWB key (HITAG Pro, its transponder locked), five files, 100 presses of five
//!   buttons. Reported as "JLR V2 (encrypted)", decode-only: only the folded ID travels in the clear.
//!
//! Which form a key sends follows, on a working assumption from a key specialist's experience,
//! whether its transponder is open (unlocked, or an aftermarket key) or locked. One key of each has
//! been recorded, each with its own sync bytes, so the decoder accepts exactly those two headers.
//!
//! A doctor-firmware fork has a first decoder of the cleartext frame,
//! `lib/subghz/protocols/ford_v1_jlr_v2.c` (whatthefxck/doctor-firmware 526a33be, "jlr v2 test",
//! 2026-12-13); KAT takes its display name. That decoder reads the header, the CRC, the button and
//! the ID as KAT does, but shows the counter still masked (its "lin" value undoes 3 of the mask's
//! bits and runs backwards every 32 presses) and skips the repeat and release frames (it wants a
//! 50-pulse preamble).
//!
//! # Air format
//!
//! The Ford V1 family's ([super::ford_v1]): 2-FSK (KAT's F4 preset, ±14.28 kHz), Manchester with a
//! ~63.4 µs half-bit (7.9 kbit/s), `HL` = 1, CRC-16/CCITT. A press sends its frame twice (the
//! flags byte's bit 3 marks the second send), each after a ~97 ms 1010… wake-up preamble and a
//! ~2 ms constant level; while the button is held a repeat pair follows (bit 0), and on release a
//! release pair (button 0, counter bit 0 set). Those have a short preamble only. In a Flipper
//! recording the second send of each pair arrives polarity-inverted (likely another channel,
//! heard on the CC1101's image frequency), so KAT reads both polarities.
//!
//! # Frame (18 bytes, MSB first)
//!
//! | Bytes | Open key (type `27`) | Locked key (type `24`) |
//! |-------|----------------------|------------------------|
//! | 0–2   | `D3 74 54` sync | `D3 2C F4` sync |
//! | 3     | `0E` length: 14 bytes follow | the same |
//! | 4     | `27` type (the older JLR keyless frame, KAT's "Ford V1 (JLR)", has `26` here) | `24` type |
//! | 5     | flags: `40`, `+08` second send, `+01` repeat (button held) | the same (and one `80`: the first send of a held press) |
//! | 6–7   | the fob ID folded, ID[0..2] XOR ID[2..4] (as in the older frame) | the same |
//! | 8     | button XOR ID[0]: `01` Lock, `02` Unlock, `04` Trunk, `00` release | encrypted payload, 8 bytes |
//! | 9     | `04` XOR ID[1] on the one key recorded (a constant, or the counter's high byte) | (encrypted) |
//! | 10–11 | 16-bit counter XOR ID[2..4]: +2 a press, bit 0 set on the release frames | (encrypted) |
//! | 12–15 | the fob ID: the key's ID49 transponder ID | (encrypted) |
//! | 16–17 | CRC-16/XMODEM (polynomial 0x1021, start 0) over bytes 4–15 | the same |
//!
//! The open key sends its payload masked with the fob's ID, and the ID is in the same frame. The
//! XOR reading of bytes 10–11 is certain (the mask equals the ID on every counter bit the carries
//! show); for bytes 8 and 9 it is the consistent reading, but one key cannot tell it from fixed
//! bytes, because its ID starts with `80`. The locked key's payload behaves as a real 64-bit
//! cipher: its 100 presses span all 64 dimensions (the open key's span 12) and a press flips 32
//! bits on average. It may be the older JLR fobs' AES-128 Feistel ([super::jlr]) under a
//! full-strength key: none of the 2015–2018 modules' weak keys deciphers it.
//!
//! # DecodedSignal
//!
//! Open key: `serial` = the ID (bytes 12–15), `button` = byte 8 XOR ID[0] (0 is "Release"),
//! `counter` = the unmasked counter halved (presses; its bit 0, the release flag, is dropped).
//! Locked key: `serial` = the folded ID (bytes 6–7; the full ID is encrypted), no `button` or
//! `counter`, `protocol_display_name` = "JLR V2 (encrypted)", `encoder_capable` = false.
//! Both: `crc_valid` = true (a frame is only reported when its CRC holds), `data` = bytes 8–15 (the
//! press), `extra` = bytes 4–7 and the CRC (type, flags, folded ID, CRC; 48 bits), `data_count_bit`
//! = 144. The two sends of a press and its repeats differ only in `extra`, so the app lists them as
//! one capture; an open key's release is its own (button 0).
//!
//! Emission is gated on one of the two 40-bit headers and the CRC-16, so no other protocol's frame
//! and no noise decodes.
//!
//! # Encoder
//!
//! For the open key. Nothing in its frame is secret, so [`encode`](JlrV2Decoder::encode) rebuilds
//! the press at counter + 1 from the captured fields — re-masking the button and counter with the
//! ID and refreshing the CRC — and sends it as the fob does (flags `40` then `48`, each behind the
//! preamble). It preserves the type byte and the aux byte (byte 9) from the capture, so a fob that
//! puts other values there round-trips. The counter advances by one press, so `--emit-next` and
//! "Send next code" build a frame the car has not seen. Replay of the recorded press also works.
//! Whether a car acts on a forged next-counter frame on its own is a question for a test on a
//! car, not a KAT one; `docs/jlr_v2.md` has the standing on transmitting these. A locked key's
//! frame is never re-encoded: its payload needs a key KAT does not have.

use super::{burst, DecodedSignal, ProtocolDecoder, ProtocolTiming};
use crate::radio::demodulator::LevelDuration;

use super::info::prelude::*;

/// Metadata (see `info.rs`).
pub(super) const INFO: ProtocolInfo = ProtocolInfo {
    name: "JLR V2",
    decoder: "JLR V2",
    // "JLR V2 (encrypted)", a locked key's frame: an alias so `ProtocolRegistry::get` (via `by_name`)
    // resolves the display name to this decoder, as the key-file round trip needs …
    aliases: &[ENCRYPTED_NAME],
    // … and `name_prefix` so `info::lookup` gives it this entry's RF/coding/presets.
    name_prefix: Some("JLR V2"),
    encoding: Coding::Manchester,
    rf: Rf::FM,
    encryption: "Rolling Code (plaintext counter)",
    make: "Land Rover",
    category: Category::Vehicle,
    buttons: Some(native_buttons),
    presets: &[&F4],
};

/// 1/2/4 are KAT's generic codes; 0 is the release frame.
fn native_buttons(_name: &str, code: u8) -> Option<&'static str> {
    (code == 0).then_some("Release")
}

/// Nominal half-bit, as measured on the recordings (63.4 µs).
const HALF_US: u32 = 63;
/// How far a pulse may be from one or two half-bits ([burst::BurstReader]): 33–93 µs is one,
/// 96–156 µs two; anything else (the 2 ms level after the wake-up preamble, a gap, receiver noise)
/// ends the burst.
const TOL_US: u32 = 30;
const FRAME_BYTES: usize = 18;
const FRAME_BITS: usize = FRAME_BYTES * 8;
/// Sync, length and type — the frame's first 40 bits — of an open key's cleartext frame (type `27`).
const HEADER_OPEN: [u8; 5] = [0xD3, 0x74, 0x54, 0x0E, 0x27];
/// … and of a locked key's encrypted frame (type `24`). Each sync is accepted only with the type it
/// was recorded with.
const HEADER_LOCKED: [u8; 5] = [0xD3, 0x2C, 0xF4, 0x0E, 0x24];
/// The type byte (byte 4) of the cleartext form, the only one KAT reads in full and re-encodes.
const TYPE_OPEN: u8 = 0x27;
/// The display name of a locked key's frame (decode-only).
pub(crate) const ENCRYPTED_NAME: &str = "JLR V2 (encrypted)";
/// The longest burst kept, in half-bits (a frame is 288; in-band noise can keep a burst going).
const MAX_HALVES: usize = 4096;

/// The two sends of a press: the first (flags `40`), then the same frame again (flags `48`). The
/// fob sends both behind a wake-up preamble; a receiver acts on either (`docs/jlr_v2.md`). (The
/// second send arriving polarity-inverted in a recording is a receiver image artifact, not the
/// fob, so both are built in normal polarity.)
const PRESS_FLAGS: [u8; 2] = [0x40, 0x48];
/// Encoder waveform (measured on the recordings): a wake-up preamble of ~370 pairs of a 126 µs
/// (two half-bit) square wave, a 2.04 ms HIGH sync, then the frame in 63 µs Manchester, then a gap.
const ENC_PREAMBLE_PAIRS: usize = 370;
const ENC_PREAMBLE_US: u32 = 2 * HALF_US;
const ENC_SYNC_US: u32 = 2_040;
const ENC_GAP_US: u32 = 2_000;

/// CRC-16/XMODEM: polynomial 0x1021, start 0, no reflection, no final XOR.
fn crc16(data: &[u8]) -> u16 {
    data.iter().fold(0u16, |mut crc, &b| {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
        crc
    })
}

/// JLR V2 decoder: reads each burst whole ([burst::BurstReader]) and looks for a frame of either form
/// in it, in either polarity.
pub struct JlrV2Decoder {
    reader: burst::BurstReader,
}

impl JlrV2Decoder {
    pub fn new() -> Self {
        Self { reader: burst::BurstReader::new(HALF_US, TOL_US, MAX_HALVES) }
    }

    /// The first frame in a burst's half-bits whose CRC holds: both Manchester phases, both
    /// polarities, either header anywhere.
    fn frame_in(halves: &[bool]) -> Option<DecodedSignal> {
        if halves.len() < 2 * FRAME_BITS {
            return None;
        }
        let headers = [HEADER_OPEN, HEADER_LOCKED]
            .map(|h| burst::pattern(h.iter().fold(0u64, |a, &b| (a << 8) | u64::from(b)), 8 * h.len()));
        for phase in 0..2 {
            for inverted in [false, true] {
                let bits = burst::bits(halves, phase, inverted);
                for at in (0..bits.len()).filter(|&at| headers.iter().any(|h| burst::matches(&bits, at, h))) {
                    let Some(frame) = burst::take(&bits, at, FRAME_BITS) else { continue };
                    let mut b = [0u8; FRAME_BYTES];
                    for (k, chunk) in frame.chunks(8).enumerate() {
                        b[k] = burst::number(chunk) as u8;
                    }
                    if crc16(&b[4..16]) == u16::from_be_bytes([b[16], b[17]]) {
                        return Some(Self::signal(&b));
                    }
                }
            }
        }
        None
    }

    /// The fields of a CRC-checked frame (see the module comment).
    fn signal(b: &[u8; FRAME_BYTES]) -> DecodedSignal {
        let data = b[8..16].iter().fold(0u64, |a, &x| (a << 8) | u64::from(x));
        let extra = Some(b[4..8].iter().chain(&b[16..18]).fold(0u64, |a, &x| (a << 8) | u64::from(x)));
        if b[4] != TYPE_OPEN {
            // A locked key's frame: button, counter and ID are encrypted in bytes 8–15; only the ID
            // folded to 16 bits (bytes 6–7) travels in the clear, so it stands in for the serial (as
            // for "Ford V1 (JLR)" without a key). Nothing can be re-encoded: decode-only.
            return DecodedSignal {
                serial: Some(u32::from(u16::from_be_bytes([b[6], b[7]]))),
                button: None,
                counter: None,
                crc_valid: true,
                data,
                data_count_bit: FRAME_BITS,
                encoder_capable: false,
                extra,
                protocol_display_name: Some(ENCRYPTED_NAME.to_string()),
            };
        }
        let id = [b[12], b[13], b[14], b[15]];
        let counter = u16::from_be_bytes([b[10] ^ id[2], b[11] ^ id[3]]) >> 1;
        let button = b[8] ^ id[0];
        DecodedSignal {
            serial: Some(u32::from_be_bytes(id)),
            button: Some(button),
            counter: Some(counter),
            crc_valid: true,
            data,
            data_count_bit: FRAME_BITS,
            // A press (and its held repeats) re-encodes to the next code; a release (button 0) does
            // not — resending "button let go" with a fresh counter does nothing, so it is read-only.
            encoder_capable: button != 0,
            extra,
            protocol_display_name: None,
        }
    }

    /// Assemble an 18-byte frame: the fixed header, the preserved type byte, the flags, the folded
    /// ID, the masked button and counter, the ID, and a fresh CRC. `typ` is byte 4 (`27`) and `aux`
    /// is byte 9 (`04 ^ ID[1]` on the recorded fob); both are kept from the captured frame so a fob
    /// that puts other values there round-trips. `ctr16` is the 16-bit counter field (presses << 1,
    /// bit 0 the release flag), before the ID mask.
    fn assemble(id: [u8; 4], typ: u8, flags: u8, aux: u8, button: u8, ctr16: u16) -> [u8; FRAME_BYTES] {
        let mut b = [0u8; FRAME_BYTES];
        b[..4].copy_from_slice(&HEADER_OPEN[..4]); // D3 74 54 0E
        b[4] = typ;
        b[5] = flags;
        b[6] = id[0] ^ id[2];
        b[7] = id[1] ^ id[3];
        b[8] = button ^ id[0];
        b[9] = aux;
        b[10] = (ctr16 >> 8) as u8 ^ id[2];
        b[11] = ctr16 as u8 ^ id[3];
        b[12..16].copy_from_slice(&id);
        let crc = crc16(&b[4..16]);
        b[16..18].copy_from_slice(&crc.to_be_bytes());
        b
    }

    /// Append one send of `frame` to `signal`: the preamble, the sync, the Manchester frame and the
    /// gap. Adjacent half-bits of one level merge, as on air.
    fn build_burst(signal: &mut Vec<LevelDuration>, frame: &[u8; FRAME_BYTES]) {
        for _ in 0..ENC_PREAMBLE_PAIRS {
            Self::add(signal, true, ENC_PREAMBLE_US);
            Self::add(signal, false, ENC_PREAMBLE_US);
        }
        Self::add(signal, true, ENC_SYNC_US);
        Self::add(signal, false, HALF_US);
        for &byte in frame {
            for i in (0..8).rev() {
                let bit = (byte >> i) & 1 != 0;
                Self::add(signal, bit, HALF_US);
                Self::add(signal, !bit, HALF_US);
            }
        }
        Self::add(signal, false, ENC_GAP_US);
    }

    /// Push a level, merging into the previous pulse when it is the same level (the on-air form).
    fn add(signal: &mut Vec<LevelDuration>, level: bool, duration: u32) {
        match signal.last_mut() {
            Some(last) if last.level == level => last.duration_us += duration,
            _ => signal.push(LevelDuration::new(level, duration)),
        }
    }
}

impl Default for JlrV2Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ProtocolDecoder for JlrV2Decoder {
    fn name(&self) -> &'static str {
        "JLR V2"
    }

    fn timing(&self) -> ProtocolTiming {
        ProtocolTiming { te_short: HALF_US, te_long: 2 * HALF_US + 1, te_delta: TOL_US, min_count_bit: FRAME_BITS }
    }

    fn supported_frequencies(&self) -> &[u32] {
        &[315_000_000, 433_920_000]
    }

    fn reset(&mut self) {
        self.reader.reset();
    }

    fn feed(&mut self, level: bool, duration_us: u32) -> Option<DecodedSignal> {
        self.reader.feed(level, duration_us).and_then(|halves| Self::frame_in(&halves))
    }

    /// The input ended: a frame still in the burst (a recording that stops right after it).
    fn flush(&mut self) -> Option<DecodedSignal> {
        self.reader.flush().and_then(|halves| Self::frame_in(&halves))
    }

    fn supports_encoding(&self) -> bool {
        true
    }

    /// An open key's next press: counter + 1, re-masked and re-CRC'd, sent as the fob does (flags
    /// `40` then `48`). `button` is a KAT generic code (0x01 Lock / 0x02 Unlock / 0x04 Trunk), which
    /// is also the fob's native code; 0 keeps the captured button. Nothing here is secret, so this
    /// builds a frame the car has not seen — see `docs/jlr_v2.md` on transmitting it. A locked key's
    /// frame (type `24`) is refused: its payload is encrypted.
    fn encode(&self, decoded: &DecodedSignal, button: u8) -> Option<Vec<LevelDuration>> {
        if decoded.data_count_bit != FRAME_BITS {
            return None;
        }
        let typ = (decoded.extra? >> 40) as u8;
        if typ != TYPE_OPEN {
            return None;
        }
        let id = decoded.serial?.to_be_bytes();
        let aux = (decoded.data >> 48) as u8;
        let btn = if button == 0 { decoded.button.unwrap_or(0) } else { button };
        let ctr16 = decoded.counter?.wrapping_add(1) << 1;
        let mut signal = Vec::new();
        for flags in PRESS_FLAGS {
            Self::build_burst(&mut signal, &Self::assemble(id, typ, flags, aux, btn, ctr16));
        }
        Some(signal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID: u32 = 0xA5C3_5A3C; // made up: not a real key's

    /// A frame as the fob builds it (the module comment's layout), via the encoder's own
    /// [`JlrV2Decoder::assemble`] so a mistake there shows in these tests too.
    fn frame(id: u32, button: u8, counter: u16, release: bool, second: bool, repeat: bool) -> [u8; FRAME_BYTES] {
        let i = id.to_be_bytes();
        let flags = 0x40 | if second { 0x08 } else { 0 } | u8::from(repeat);
        let ctr16 = (counter << 1) | u16::from(release);
        JlrV2Decoder::assemble(i, 0x27, flags, 0x04 ^ i[1], button, ctr16)
    }

    /// The pulses of one send: an optional wake-up preamble (`wake` 1010… pairs of 127 µs and the
    /// 2 ms level), a short 1010… preamble, the frame in Manchester, then silence. Adjacent equal
    /// half-bits merge into one pulse, as on air — the frame's last half-bit merges into the silence
    /// when both are LOW. `invert` flips every level (a second send as a Flipper hears it).
    fn send(bytes: &[u8; FRAME_BYTES], wake: usize, invert: bool) -> Vec<LevelDuration> {
        let mut levels: Vec<(bool, u32)> = vec![(false, 20_000)];
        for _ in 0..wake {
            levels.push((true, 2 * HALF_US));
            levels.push((false, 2 * HALF_US));
        }
        if wake > 0 {
            levels.push((true, 2_040));
        }
        let mut bits: Vec<bool> = (0..12).map(|k| k % 2 == 0).collect();
        bits.extend((0..FRAME_BITS).map(|k| bytes[k / 8] >> (7 - k % 8) & 1 == 1));
        for bit in bits {
            levels.push((bit, HALF_US));
            levels.push((!bit, HALF_US));
        }
        levels.push((false, 20_000));
        let mut out: Vec<LevelDuration> = Vec::new();
        for (level, d) in levels {
            match out.last_mut() {
                Some(last) if last.level == (level ^ invert) => last.duration_us += d,
                _ => out.push(LevelDuration::new(level ^ invert, d)),
            }
        }
        out
    }

    fn decode(pulses: &[LevelDuration]) -> Vec<DecodedSignal> {
        let mut d = JlrV2Decoder::new();
        let mut out: Vec<DecodedSignal> = pulses.iter().filter_map(|p| d.feed(p.level, p.duration_us)).collect();
        out.extend(d.flush());
        out
    }

    #[test]
    fn crc_is_xmodem() {
        assert_eq!(crc16(b"123456789"), 0x31C3);
    }

    /// The example in `docs/jlr_v2.md` (a made-up ID): both sends, byte for byte, and what KAT reads.
    #[test]
    fn the_documented_example() {
        let first = frame(0x8A31_C6E5, 0x01, 12_488, false, false, false);
        let second = frame(0x8A31_C6E5, 0x01, 12_488, false, true, false);
        let hex = |b: &[u8]| b.iter().map(|x| format!("{x:02X}")).collect::<Vec<_>>().join(" ");
        assert_eq!(hex(&first), "D3 74 54 0E 27 40 4C D4 8B 35 A7 75 8A 31 C6 E5 D2 E3");
        assert_eq!(hex(&second), "D3 74 54 0E 27 48 4C D4 8B 35 A7 75 8A 31 C6 E5 70 6D");
        let d = &decode(&send(&first, 380, false))[0];
        assert_eq!((d.serial, d.button, d.counter), (Some(0x8A31_C6E5), Some(0x01), Some(12_488)));
    }

    #[test]
    fn reads_a_press() {
        let b = frame(ID, 0x01, 12_488, false, false, false);
        let got = decode(&send(&b, 380, false));
        assert_eq!(got.len(), 1, "{got:?}");
        let d = &got[0];
        assert_eq!((d.serial, d.button, d.counter, d.crc_valid), (Some(ID), Some(0x01), Some(12_488), true));
        assert_eq!(d.data, u64::from_be_bytes(b[8..16].try_into().unwrap()));
        assert_eq!(d.extra, Some(u64::from_be_bytes([0, 0, b[4], b[5], b[6], b[7], b[16], b[17]])));
        assert_eq!((d.data_count_bit, d.encoder_capable), (FRAME_BITS, true));
    }

    #[test]
    fn the_second_send_is_inverted_and_is_the_same_press() {
        let first = decode(&send(&frame(ID, 0x02, 300, false, false, false), 380, false));
        let second = decode(&send(&frame(ID, 0x02, 300, false, true, false), 380, true));
        assert_eq!((first.len(), second.len()), (1, 1));
        let (a, b) = (&first[0], &second[0]);
        assert_eq!((a.serial, a.button, a.counter, a.data), (b.serial, b.button, b.counter, b.data), "one press");
        assert_eq!(b.extra.unwrap() >> 32 & 0xFF, 0x48, "the flags byte marks the second send");
        assert_ne!(a.extra, b.extra);
    }

    #[test]
    fn repeats_and_releases_decode_without_the_wake_up_preamble() {
        let held = decode(&send(&frame(ID, 0x04, 77, false, false, true), 0, false));
        let release = decode(&send(&frame(ID, 0x00, 77, true, false, false), 0, false));
        assert_eq!((held[0].button, held[0].counter), (Some(0x04), Some(77)));
        assert_eq!((release[0].button, release[0].counter), (Some(0x00), Some(77)), "release: button 0, the press's counter");
        assert_eq!(INFO.button_name("JLR V2", 0), Some("Release"));
        assert_eq!(INFO.button_name("JLR V2", 0x01), None, "1/2/4 use KAT's generic names");
    }

    /// The counter is masked with the ID's low 16 bits: every carry through a masked bit must still
    /// read as +1 (the doctor-firmware fork's "lin" counter runs backwards at these).
    #[test]
    fn the_counter_unmasks_across_every_carry() {
        for id in [ID, 0x80F0_98CE, 0xFFFF_FFFF, 0] {
            for c in [0u16, 1, 7, 8, 15, 16, 31, 32, 63, 64, 127, 128, 255, 256, 12_488, 32_767] {
                let got = decode(&send(&frame(id, 0x01, c, false, false, false), 0, false));
                assert_eq!(got.len(), 1, "id {id:08X} counter {c}");
                assert_eq!((got[0].serial, got[0].counter), (Some(id), Some(c)), "id {id:08X}");
            }
        }
    }

    #[test]
    fn a_bad_frame_is_not_reported() {
        // One payload bit flipped after the CRC was made.
        let mut b = frame(ID, 0x01, 500, false, false, false);
        b[10] ^= 0x10;
        assert!(decode(&send(&b, 0, false)).is_empty(), "CRC");
        // The older JLR frame's type byte (26) under the same sync.
        let mut b = frame(ID, 0x01, 500, false, false, false);
        b[4] = 0x26;
        let crc = crc16(&b[4..16]);
        b[16..18].copy_from_slice(&crc.to_be_bytes());
        assert!(decode(&send(&b, 0, false)).is_empty(), "header");
        // A frame cut short.
        let good = send(&frame(ID, 0x01, 500, false, false, false), 0, false);
        assert!(decode(&good[..good.len() - 12]).is_empty(), "truncated");
    }

    #[test]
    fn noise_and_preambles_do_not_decode() {
        let noise: Vec<LevelDuration> = (0..20_000u32).map(|i| LevelDuration::new(i % 2 == 0, 30 + (i * 37 % 150))).collect();
        assert!(decode(&noise).is_empty());
        let preamble: Vec<LevelDuration> = (0..5_000).map(|i| LevelDuration::new(i % 2 == 0, 127)).collect();
        assert!(decode(&preamble).is_empty());
    }

    /// A press as the whole registry sees it: only JLR V2 reads it, every send of it, in either
    /// polarity, with the release last.
    #[test]
    fn the_registry_reads_a_whole_press_as_jlr_v2_only() {
        let mut pulses = Vec::new();
        pulses.extend(send(&frame(ID, 0x01, 4_000, false, false, false), 380, false));
        pulses.extend(send(&frame(ID, 0x01, 4_000, false, true, false), 380, true));
        pulses.extend(send(&frame(ID, 0x01, 4_000, false, false, true), 0, false));
        pulses.extend(send(&frame(ID, 0x01, 4_000, false, true, true), 0, true));
        pulses.extend(send(&frame(ID, 0x00, 4_000, true, false, false), 0, false));
        pulses.extend(send(&frame(ID, 0x00, 4_000, true, true, false), 0, true));
        let got = super::super::ProtocolRegistry::new().process_signal_stream(&pulses, 433_920_000);
        let names: Vec<&str> = got.iter().map(|(n, _, _)| n.as_str()).collect();
        assert_eq!(names, ["JLR V2"; 6], "{names:?}");
        let buttons: Vec<Option<u8>> = got.iter().map(|(_, d, _)| d.button).collect();
        assert_eq!(buttons, [Some(1), Some(1), Some(1), Some(1), Some(0), Some(0)]);
        assert!(got.iter().all(|(_, d, _)| d.counter == Some(4_000) && d.serial == Some(ID)));
    }

    fn encode(decoded: &DecodedSignal, button: u8) -> Vec<LevelDuration> {
        JlrV2Decoder::new().encode(decoded, button).expect("encodes")
    }

    #[test]
    fn encode_builds_the_next_press() {
        let cur = decode(&send(&frame(ID, 0x01, 4_000, false, false, false), 100, false))[0].clone();
        // Button 0 keeps the captured button (Lock); the counter advances one press.
        let back = decode(&encode(&cur, 0));
        assert_eq!(back.len(), 2, "two sends: {back:?}");
        assert!(back.iter().all(|d| d.serial == Some(ID) && d.button == Some(0x01) && d.counter == Some(4_001) && d.crc_valid));
        // The two sends are flags 40 then 48; same press.
        let flags: Vec<u8> = back.iter().map(|d| (d.extra.unwrap() >> 32) as u8).collect();
        assert_eq!(flags, [0x40, 0x48]);
        // A chosen button (Unlock) rides the same next counter.
        let unlock = decode(&encode(&cur, 0x02));
        assert!(unlock.iter().all(|d| d.button == Some(0x02) && d.counter == Some(4_001)));
    }

    #[test]
    fn the_encoded_press_decodes_back_through_the_registry_as_jlr_v2() {
        let cur = decode(&send(&frame(ID, 0x04, 1_234, false, false, false), 100, false))[0].clone();
        let up = encode(&cur, 0); // keep Trunk
        let got = super::super::ProtocolRegistry::new().process_signal_stream(&up, 433_920_000);
        assert_eq!(got.len(), 2, "{got:?}");
        assert!(got.iter().all(|(n, d, _)| n == "JLR V2" && d.button == Some(0x04) && d.counter == Some(1_235) && d.crc_valid));
    }

    const FOLD: u16 = 0x5A17; // made up: not a real key's
    const PAYLOAD: [u8; 8] = [0x6B, 0x0E, 0xD2, 0x91, 0x3C, 0xA4, 0x58, 0xF7]; // stands in for ciphertext

    /// A locked key's frame (type `24`): its header, the flags, the folded ID, an 8-byte payload
    /// standing in for the encrypted one, and a fresh CRC.
    fn locked(fold: u16, flags: u8, payload: [u8; 8]) -> [u8; FRAME_BYTES] {
        let mut b = [0u8; FRAME_BYTES];
        b[..5].copy_from_slice(&HEADER_LOCKED);
        b[5] = flags;
        b[6..8].copy_from_slice(&fold.to_be_bytes());
        b[8..16].copy_from_slice(&payload);
        let crc = crc16(&b[4..16]);
        b[16..18].copy_from_slice(&crc.to_be_bytes());
        b
    }

    #[test]
    fn reads_a_locked_keys_encrypted_frame() {
        let b = locked(FOLD, 0x40, PAYLOAD);
        let got = decode(&send(&b, 380, false));
        assert_eq!(got.len(), 1, "{got:?}");
        let d = &got[0];
        assert_eq!(d.protocol_display_name.as_deref(), Some("JLR V2 (encrypted)"));
        // The folded ID stands in for the serial; button and counter are inside the encryption.
        assert_eq!((d.serial, d.button, d.counter, d.crc_valid), (Some(u32::from(FOLD)), None, None, true));
        assert_eq!(d.data, u64::from_be_bytes(PAYLOAD));
        assert_eq!(d.extra, Some(u64::from_be_bytes([0, 0, b[4], b[5], b[6], b[7], b[16], b[17]])));
        assert_eq!((d.data_count_bit, d.encoder_capable), (FRAME_BITS, false));
    }

    /// The second send (flags `48`, heard inverted) and a held repeat (`41`) carry the press's
    /// payload, so the app lists them as one capture — and none of them re-encodes.
    #[test]
    fn a_locked_press_is_one_capture_and_never_encodes() {
        let first = decode(&send(&locked(FOLD, 0x40, PAYLOAD), 380, false));
        let second = decode(&send(&locked(FOLD, 0x48, PAYLOAD), 380, true));
        let held = decode(&send(&locked(FOLD, 0x41, PAYLOAD), 0, false));
        assert_eq!((first.len(), second.len(), held.len()), (1, 1, 1));
        for d in [&first[0], &second[0], &held[0]] {
            assert_eq!((d.serial, d.data), (first[0].serial, first[0].data), "one press");
            assert!(!d.encoder_capable);
            assert!(JlrV2Decoder::new().encode(d, 0).is_none(), "no next code without the key");
            assert!(JlrV2Decoder::new().encode(d, 0x02).is_none(), "nor for another button");
        }
    }

    /// Each sync is accepted only with the type it was recorded with — open `D3 74 54` with `27`,
    /// locked `D3 2C F4` with `24` — so a mixed header, a frame no key has been seen to send, is not
    /// reported even with a good CRC.
    #[test]
    fn each_sync_goes_with_its_own_type() {
        let mut open_sync = frame(ID, 0x01, 500, false, false, false);
        open_sync[4] = 0x24;
        let crc = crc16(&open_sync[4..16]);
        open_sync[16..18].copy_from_slice(&crc.to_be_bytes());
        assert!(decode(&send(&open_sync, 0, false)).is_empty(), "D3 74 54 + 24");
        let mut locked_sync = locked(FOLD, 0x40, PAYLOAD);
        locked_sync[4] = TYPE_OPEN;
        let crc = crc16(&locked_sync[4..16]);
        locked_sync[16..18].copy_from_slice(&crc.to_be_bytes());
        assert!(decode(&send(&locked_sync, 0, false)).is_empty(), "D3 2C F4 + 27");
    }

    /// A locked press as the whole registry sees it: only JLR V2 reads it, listed under its display
    /// name, and that name resolves back to this decoder and its metadata (the key-file round trip
    /// and the app's RF/preset lookups need both).
    #[test]
    fn the_registry_reads_a_locked_press_as_jlr_v2_encrypted() {
        let mut pulses = Vec::new();
        pulses.extend(send(&locked(FOLD, 0x40, PAYLOAD), 380, false));
        pulses.extend(send(&locked(FOLD, 0x48, PAYLOAD), 380, true));
        let mut reg = super::super::ProtocolRegistry::new();
        let got = reg.process_signal_stream(&pulses, 433_920_000);
        let names: Vec<&str> = got.iter().map(|(n, _, _)| n.as_str()).collect();
        assert_eq!(names, [ENCRYPTED_NAME; 2], "{names:?}");
        assert_eq!(reg.get(ENCRYPTED_NAME).map(|d| d.name()), Some("JLR V2"));
        assert_eq!(super::super::info::lookup(ENCRYPTED_NAME).map(|i| i.name), Some("JLR V2"));
        // What the IMPORTS key-file round trip does with a decode listed under this name: the name
        // resolves to a decoder, and a key file — if the decoder writes one — reloads to the same
        // decode under the same name.
        let (name, d) = (&got[0].0, &got[0].1);
        let dec = reg.get(name).expect("the display name resolves");
        if let Some((text, back)) = super::super::flipper_key::testing::round_trip(dec, d) {
            assert_eq!(&back, d, "key file round trip");
            let reloaded = reg.decode_key(&super::super::FlipperKey::parse(&text).unwrap());
            assert_eq!(reloaded.as_ref().map(|(n, x)| (n.as_str(), x)), Some((name.as_str(), d)));
        }
    }

    /// Every real frame, rebuilt byte-for-byte by the encoder's [`JlrV2Decoder::assemble`] from the
    /// fields on air (flags, counter with its release bit, button, type and aux), and every press
    /// re-encoded at counter + 1 and read back. Proves the encoder matches the fob and round-trips.
    #[test]
    #[ignore = "reads local recordings kept out of git"]
    fn defender_encoder_reproduces_every_frame() {
        let dir = std::path::Path::new("REFERENCES/testers/2026-12-13_land_rover_defender");
        if !dir.is_dir() {
            eprintln!("Skip: recordings not present");
            return;
        }
        // Reconstruct the 18 captured bytes from a decode (header fixed, extra = bytes 4-7 + CRC).
        let captured = |d: &DecodedSignal| -> [u8; FRAME_BYTES] {
            let (data, extra) = (d.data.to_be_bytes(), d.extra.unwrap());
            let mut b = [0u8; FRAME_BYTES];
            b[..4].copy_from_slice(&HEADER_OPEN[..4]);
            for (k, shift) in (4..8).zip([40, 32, 24, 16]) {
                b[k] = (extra >> shift) as u8;
            }
            b[8..16].copy_from_slice(&data);
            b[16] = (extra >> 8) as u8;
            b[17] = extra as u8;
            b
        };
        let mut total = 0;
        for file in ["Cl-2", "Op-2", "Tr-2", "Cl_200"] {
            let text = std::fs::read_to_string(dir.join(format!("{file}.sub"))).unwrap();
            let pulses: Vec<LevelDuration> = text
                .lines()
                .filter_map(|l| l.strip_prefix("RAW_Data:"))
                .flat_map(|l| l.split_whitespace().map(|v| v.parse::<i64>().unwrap()).collect::<Vec<_>>())
                .map(|v| LevelDuration::new(v > 0, v.unsigned_abs() as u32))
                .collect();
            let frames = decode(&pulses);
            for d in &frames {
                let cb = captured(d);
                let id = [cb[12], cb[13], cb[14], cb[15]];
                let ctr16 = u16::from_be_bytes([cb[10] ^ id[2], cb[11] ^ id[3]]);
                let rebuilt = JlrV2Decoder::assemble(id, cb[4], cb[5], cb[9], cb[8] ^ id[0], ctr16);
                assert_eq!(rebuilt, cb, "{file}: encoder frame != captured frame");
            }
            // Re-encode the first press of the file and read it back one press on.
            let first = frames.iter().find(|d| d.button != Some(0)).unwrap();
            let back = decode(&encode(first, 0));
            assert!(
                back.iter().all(|d| d.serial == first.serial && d.button == first.button && d.counter == Some(first.counter.unwrap() + 1)),
                "{file}: re-encoded press did not read back as counter + 1"
            );
            total += frames.len();
        }
        eprintln!("rebuilt {total} captured frames byte-for-byte");
    }

    /// The user's recordings of a 2023 Defender key (`REFERENCES/testers/2026-12-13_land_rover_defender`,
    /// git-ignored): every press reads, one ID throughout, the counter +1 a press within each file,
    /// and each file's button. Masked: no ID is printed.
    #[test]
    #[ignore = "reads local recordings kept out of git"]
    fn defender_recordings() {
        use std::collections::BTreeSet;
        let dir = std::path::Path::new("REFERENCES/testers/2026-12-13_land_rover_defender");
        if !dir.is_dir() {
            eprintln!("Skip: recordings not present");
            return;
        }
        let mut ids = BTreeSet::new();
        for (file, button, presses) in [("Cl-2", 0x01, 10), ("Op-2", 0x02, 10), ("Tr-2", 0x04, 10), ("Cl_200", 0x01, 220)] {
            let text = std::fs::read_to_string(dir.join(format!("{file}.sub"))).unwrap();
            let pulses: Vec<LevelDuration> = text
                .lines()
                .filter_map(|l| l.strip_prefix("RAW_Data:"))
                .flat_map(|l| l.split_whitespace().map(|v| v.parse::<i64>().unwrap()).collect::<Vec<_>>())
                .map(|v| LevelDuration::new(v > 0, v.unsigned_abs() as u32))
                .collect();
            let got = decode(&pulses);
            ids.extend(got.iter().map(|d| d.serial));
            let mut counters: Vec<u16> = got.iter().filter(|d| d.button == Some(button)).filter_map(|d| d.counter).collect();
            counters.dedup();
            let releases = got.iter().filter(|d| d.button == Some(0)).count();
            eprintln!("{file}: {} frames, {} presses, {releases} release frames", got.len(), counters.len());
            assert!(got.iter().all(|d| d.button == Some(button) || d.button == Some(0)), "{file}: buttons");
            assert_eq!(counters.len(), presses, "{file}: presses");
            assert!(counters.windows(2).all(|w| w[1] == w[0] + 1), "{file}: the counter steps by one a press");
        }
        assert_eq!(ids.len(), 1, "one key throughout");
    }

    /// The specialist's recordings of a 2021 Range Rover Velar UWB key, a locked key
    /// (`REFERENCES/testers/2026-12-16_range_rover_velar_uwb`, git-ignored): every frame reads as
    /// "JLR V2 (encrypted)", one folded ID throughout, 20 presses of each of the five buttons, and
    /// none re-encodes. Masked: nothing of the key is printed.
    #[test]
    #[ignore = "reads local recordings kept out of git"]
    fn velar_recordings() {
        use std::collections::BTreeSet;
        let dir = std::path::Path::new("REFERENCES/testers/2026-12-16_range_rover_velar_uwb");
        if !dir.is_dir() {
            eprintln!("Skip: recordings not present");
            return;
        }
        let mut folds = BTreeSet::new();
        for file in ["Jlrv2_uwb_op", "Jlr2_uwb_cl", "Jlrv2_uwb_tr", "Jlrv2_uwb_pa", "Jlrv2_uwb_li"] {
            let text = std::fs::read_to_string(dir.join(format!("{file}.sub"))).unwrap();
            let pulses: Vec<LevelDuration> = text
                .lines()
                .filter_map(|l| l.strip_prefix("RAW_Data:"))
                .flat_map(|l| l.split_whitespace().map(|v| v.parse::<i64>().unwrap()).collect::<Vec<_>>())
                .map(|v| LevelDuration::new(v > 0, v.unsigned_abs() as u32))
                .collect();
            let got = decode(&pulses);
            assert!(
                got.iter().all(|d| d.protocol_display_name.as_deref() == Some(ENCRYPTED_NAME) && !d.encoder_capable),
                "{file}: every frame is the encrypted form, decode-only"
            );
            folds.extend(got.iter().map(|d| d.serial));
            let presses: BTreeSet<u64> = got.iter().map(|d| d.data).collect();
            eprintln!("{file}: {} frames, {} presses", got.len(), presses.len());
            assert_eq!(presses.len(), 20, "{file}: presses");
        }
        assert_eq!(folds.len(), 1, "one key throughout");
    }
}
