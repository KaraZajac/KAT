//! KeeLoq manufacturer-key recovery for "magic serial" remotes — Flipper-ARF's KeeLoq Decrypt
//! ("BF2") scenes, with the search the reference leaves to a companion app done here.
//!
//! # The reference
//!
//! Flipper-ARF's `subghz_scene_keeloq_bf2.c` takes two saved KeeLoq captures of one remote (same
//! serial, different hop codes; "Serial mismatch!" / "Same hop code!" otherwise) and a learning
//! type — Auto (6 → 7 → 8), 6 (Magic Serial 1), 7 (Magic Serial 2) or 8 (Magic Serial 3).
//! `subghz_scene_keeloq_decrypt.c` then sends {type, fix, hop, hop2, serial} over Bluetooth to a
//! companion app that searches 2^32 keys (`KL_TOTAL_KEYS`) and answers with the manufacturer key,
//! its type and the counter; the Flipper adds every key it reports to the user keystore as
//! `BF_<serial>` (seven hex digits) and re-saves the capture with that `Manufacture` and `Cnt`.
//! The companion app is neither in Flipper-ARF nor published, so KAT runs the search itself, on
//! every CPU core.
//!
//! # The search
//!
//! For the magic-serial learning types the device key is the remote's `fix` combined with part of
//! the manufacturer key (`keeloq_magic_serial_type{1,2,3}_learning`, which the decoder uses), so
//! only that part is unknown:
//!
//! | type | device key | unknown | candidates |
//! |---|---|---|---|
//! | 6, Magic Serial 1 | man[31:0], serial bytes, their sum | man[31:0] | 2^32 |
//! | 7, Magic Serial 2 | man[31:0], fix byte-swapped | man[31:0] | 2^32 |
//! | 8, Magic Serial 3 | man[63:24], serial[23:0] | man[63:24] | 2^40 |
//!
//! All candidates are tried. The keystore's own type 6/7 keys (KGB/Subaru, Magic_2) have zero
//! upper halves, as recovered keys do; its type 8 keys (Magic_3, Magic_4) use all 40 bits, so
//! type 8 needs the 2^40 search — about 256 times as long — and is not part of Auto (types 6 and
//! 7). ARF's scene computes the same 32-bit search for every type.
//!
//! Each candidate decrypts the first capture's hop code — 64 candidates per pass, bitsliced — and
//! must give that frame's button (4 bits) and discriminator `serial & 0x3FF` (10 bits; the `disc`
//! ARF's scene prepares). Survivors must decrypt every other capture the same way, with distinct
//! counters within ±[`COUNTER_WINDOW`] of the first. False keys: ~0.1 per 2^32 search from two
//! captures, ~0 from three; a 2^40 search from two would leave ~30, so type 8 needs three
//! captures. Candidates come back closest counters first.

use std::ops::{BitAnd, BitOr, BitXor, Not, Range};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::Mutex;

use super::key_search::{ENGINE_CPU, ENGINE_GPU, ENGINE_GPU_STARTING};

use super::keeloq_common::{
    keeloq_decrypt, keeloq_magic_serial_type1_learning, keeloq_magic_serial_type2_learning,
    keeloq_magic_serial_type3_learning, learning_types as lt,
};

/// The decoder's name for a KeeLoq frame no key decrypts.
pub const UNKNOWN_NAME: &str = super::keeloq::UNKNOWN_NAME;

/// Decode a KeeLoq frame (`DecodedSignal::data`) with the current keystore, e.g. after a key was
/// added: the decoder's own result, named "KeeLoq (<manufacturer>)".
pub fn decode_frame(data: u64) -> Option<super::DecodedSignal> {
    super::keeloq::KeeloqDecoder::parse_data(data)
}

/// Learning types tried by "Auto": the two whose search is 2^32.
pub const AUTO_TYPES: [u32; 2] = [lt::MAGIC_SERIAL_TYPE_1, lt::MAGIC_SERIAL_TYPE_2];

/// Counters of the other captures must lie within this distance of the first capture's.
pub const COUNTER_WINDOW: u16 = 256;

/// Candidates per unit of work handed to a thread (progress and cancel granularity).
const UNIT: u64 = 1 << 20;

/// One received KeeLoq frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Button (4 bits) and serial (28 bits), sent in clear.
    pub fix: u32,
    /// The encrypted hop code.
    pub hop: u32,
}

impl Frame {
    /// The frame of a KeeLoq decode's `data` (the received 64-bit key).
    pub fn from_data(data: u64) -> Self {
        let (fix, hop) = super::keeloq::fix_hop(data);
        Self { fix, hop }
    }

    pub fn serial(&self) -> u32 {
        self.fix & 0x0FFF_FFFF
    }

    /// The hop plaintext's button and discriminator check (`serial & 0x3FF`).
    fn accepts(&self, plain: u32) -> bool {
        plain >> 28 == self.fix >> 28 && (plain >> 16) & 0x3FF == self.fix & 0x3FF
    }
}

/// A manufacturer key that decrypts every capture.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Candidate {
    /// KeeLoq learning type (6, 7 or 8).
    pub learning: u32,
    /// The manufacturer key, as the keystore stores it.
    pub man_key: u64,
    /// Each capture's counter, in the order given.
    pub counters: Vec<u16>,
}

impl Candidate {
    /// Largest counter distance from the first capture (smaller = more plausible).
    pub fn spread(&self) -> u16 {
        self.counters.iter().map(|&c| counter_distance(c, self.counters[0])).max().unwrap_or(0)
    }
}

/// Shared state of a running search: cancel flag and progress.
#[derive(Default)]
pub struct Control {
    pub cancel: AtomicBool,
    /// Candidates tried so far.
    pub tested: AtomicU64,
    /// Candidates to try in total (set by [`search`]).
    pub total: AtomicU64,
    /// What the search runs on, for its progress line ([`super::key_search`]).
    pub engine: AtomicU8,
    /// `tested` when the CPU took over from a GPU that failed or stopped answering: the progress
    /// line says the CPU goes on from there.
    pub cpu_from: AtomicU64,
}

/// What a GPU did with a learning type's range ([`crate::gpu::keeloq::filter`]).
#[cfg_attr(not(feature = "gpu"), allow(dead_code))]
#[derive(Debug, PartialEq, Eq)]
pub enum GpuFilter {
    /// None of it (no usable GPU, or a range too small to be worth it): the CPU searches it all.
    Declined,
    /// It searched the range up to `upto` — to its end, or to where it was cancelled, failed or
    /// stopped answering — and kept `mans` there, a superset of the keys there. The CPU searches
    /// the rest; `handover` is its engine for the progress line
    /// ([`super::key_search::ENGINE_CPU_GPU_FAILED`] or `…_STALLED`), `None` when the GPU finished
    /// or was cancelled.
    Kept { mans: Vec<u64>, upto: u64, handover: Option<u8> },
}

#[derive(Debug)]
pub enum Outcome {
    /// Keys that decrypt every capture, closest counters first.
    Found(Vec<Candidate>),
    NotFound,
    Cancelled,
}

/// Candidates of a learning type (2^32 for types 6 and 7, 2^40 for type 8).
pub fn space(learning: u32) -> u64 {
    1 << layout(learning).1
}

/// Check the captures and types before a search; the error is a user-facing message.
pub fn check_input(frames: &[Frame], learnings: &[u32]) -> Result<(), String> {
    if frames.len() < 2 {
        return Err("needs two captures of the same remote (different presses)".into());
    }
    if frames.iter().any(|f| f.serial() != frames[0].serial()) {
        return Err("the captures are from different remotes (serial mismatch)".into());
    }
    for (i, f) in frames.iter().enumerate() {
        if frames[..i].iter().any(|g| g.hop == f.hop) {
            return Err("two captures have the same hop code (the same press)".into());
        }
    }
    if learnings.is_empty() {
        return Err("no learning type".into());
    }
    for &l in learnings {
        if ![lt::MAGIC_SERIAL_TYPE_1, lt::MAGIC_SERIAL_TYPE_2, lt::MAGIC_SERIAL_TYPE_3].contains(&l) {
            return Err(format!("type {l} is not a magic-serial type (6, 7 or 8)"));
        }
        if l == lt::MAGIC_SERIAL_TYPE_3 && frames.len() < 3 {
            return Err("type 8 needs three captures of the same remote".into());
        }
    }
    Ok(())
}

/// Whether `found`, from `presses` captures, is the remote's key: the only one that fits, and from three
/// presses or more. Two presses fit a wrong key about once in eight searches of a type ([`search`]), and
/// a remote of another learning type has no right one: a lone fit from two is as likely to be wrong.
/// Such a key was saved to the user's keystore and reported as recovered.
pub fn confirmed(found: &[Candidate], presses: usize) -> bool {
    found.len() == 1 && presses >= 3
}

/// Search the learning types for keys that decrypt every capture, closest counters first.
///
/// With three or more captures a hit is almost certainly the true key, so the search stops at the
/// first type that yields one. With only two, a wrong key passes [`verify`] about once per 2^35
/// candidates (~0.125 expected over a 2^32 type; the module doc derives this), so stopping at the
/// first type can return a false key and never search the remote's real type. Two captures therefore
/// search *every* requested type and return all candidates together, and the caller asks for a third
/// capture before it saves one ([`confirmed`]).
///
/// Keys found before a cancel are kept, as the HiTag2, PSA and JLR searches do.
pub fn search(frames: &[Frame], learnings: &[u32], ctl: &Control) -> Outcome {
    if check_input(frames, learnings).is_err() {
        return Outcome::NotFound;
    }
    ctl.total.store(learnings.iter().map(|&l| space(l)).sum(), Ordering::Relaxed);
    search_within(frames, learnings, |l| 0..space(l), ctl)
}

/// [`search`] over a chosen range per type (the whole space in production; a window in tests).
fn search_within(frames: &[Frame], learnings: &[u32], range_of: impl Fn(u32) -> Range<u64>, ctl: &Control) -> Outcome {
    let confident = frames.len() >= 3;
    let mut found: Vec<Candidate> = Vec::new();
    for &learning in learnings {
        found.extend(search_range(frames, learning, range_of(learning), ctl));
        if ctl.cancel.load(Ordering::Relaxed) {
            return outcome(found, true);
        }
        // Enough captures: the first type with a hit is the answer. Two captures keep going, so a
        // true key on a later type is not hidden behind a false one on an earlier type.
        if confident && !found.is_empty() {
            break;
        }
    }
    outcome(found, false)
}

/// The outcome of a search from its candidates and whether it was cancelled: closest counters
/// first, and keys found before a cancel are kept (the HiTag2, PSA and JLR searches do the same).
fn outcome(mut found: Vec<Candidate>, cancelled: bool) -> Outcome {
    found.sort_by_key(|c| (c.spread(), c.man_key));
    match (found.is_empty(), cancelled) {
        (false, _) => Outcome::Found(found),
        (true, true) => Outcome::Cancelled,
        (true, false) => Outcome::NotFound,
    }
}

/// Try the candidates `range` of one learning type on all cores, on the GPU when there is one. A
/// candidate is the unknown part of the manufacturer key (see the module doc); the result is sorted
/// closest counters first.
pub fn search_range(frames: &[Frame], learning: u32, range: Range<u64>, ctl: &Control) -> Vec<Candidate> {
    #[cfg(feature = "gpu")]
    {
        let gpu = |range: Range<u64>| crate::gpu::keeloq::filter(frames, learning, range, ctl);
        search_range_using(frames, learning, range, ctl, Some(&gpu))
    }
    #[cfg(not(feature = "gpu"))]
    search_range_using(frames, learning, range, ctl, None)
}

/// [`search_range`] with the GPU given (`None`: the CPU only; a fake GPU in the tests). The GPU
/// keeps the candidates that pass every frame's button/discriminator check (a superset), and
/// `verify` finalises them, so the result is identical to the CPU scan. A GPU that declines takes
/// none of the range; one that fails or stops answering partway hands the rest to the CPU, from
/// where its trusted reads got to.
fn search_range_using(
    frames: &[Frame],
    learning: u32,
    range: Range<u64>,
    ctl: &Control,
    gpu: Option<&dyn Fn(Range<u64>) -> GpuFilter>,
) -> Vec<Candidate> {
    let mut found: Vec<Candidate> = Vec::new();
    let mut range = range;
    if let Some(gpu) = gpu {
        let tested_before = ctl.tested.load(Ordering::Relaxed);
        match gpu(range.clone()) {
            GpuFilter::Declined => {
                // One that failed on its first dispatch may have counted some of the range: the CPU
                // scan below redoes all of it, so drop that (the bar would pass 100 %).
                ctl.tested.store(tested_before, Ordering::Relaxed);
                if matches!(ctl.engine.load(Ordering::Relaxed), ENGINE_GPU | ENGINE_GPU_STARTING) {
                    ctl.engine.store(ENGINE_CPU, Ordering::Relaxed);
                }
            }
            GpuFilter::Kept { mans, upto, handover } => {
                found = mans
                    .into_iter()
                    .filter_map(|man| verify(frames, learning, man).map(|counters| Candidate { learning, man_key: man, counters }))
                    .collect();
                // The bar goes back to where the GPU's trusted reads got to (it counted reads it
                // did not get to trust), and the CPU goes on from there.
                let upto = upto.clamp(range.start, range.end.max(range.start));
                let done = tested_before + (upto - range.start);
                ctl.tested.store(done, Ordering::Relaxed);
                if let Some(engine) = handover {
                    ctl.engine.store(engine, Ordering::Relaxed);
                    ctl.cpu_from.store(done, Ordering::Relaxed);
                }
                range = upto..range.end;
            }
        }
    }
    found.extend(cpu_range(frames, learning, range, ctl));
    found.sort_by_key(|c| (c.spread(), c.man_key));
    found
}

/// The CPU scan of [`search_range`]: the candidates `range` of one learning type on all cores.
fn cpu_range(frames: &[Frame], learning: u32, range: Range<u64>, ctl: &Control) -> Vec<Candidate> {
    let (shift, width) = layout(learning);
    let end = range.end.min(1 << width);
    if range.start >= end {
        return Vec::new();
    }
    let first = frames[0];
    let known = device_key(learning, first.fix, 0);
    let next = AtomicU64::new(range.start & !(X4::COUNT - 1));
    let found = Mutex::new(Vec::new());
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let job = Scan { frames, learning, known, shift, width, start: range.start, found: &found };
    let avx2 = has_avx2();
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| loop {
                if ctl.cancel.load(Ordering::Relaxed) {
                    break;
                }
                let unit = next.fetch_add(UNIT, Ordering::Relaxed);
                if unit >= end {
                    break;
                }
                let unit_end = (unit + UNIT).min(end);
                job.run(unit, unit_end, avx2);
                ctl.tested.fetch_add(unit_end - unit.max(range.start), Ordering::Relaxed);
            });
        }
    });
    found.into_inner().unwrap()
}

/// (shift, width) of the unknown part of the manufacturer key.
pub(crate) fn layout(learning: u32) -> (u32, u32) {
    if learning == lt::MAGIC_SERIAL_TYPE_3 {
        (24, 40)
    } else {
        (0, 32)
    }
}

/// The device key the decoder derives for this learning type, frame and manufacturer key.
pub fn device_key(learning: u32, fix: u32, man: u64) -> u64 {
    match learning {
        lt::MAGIC_SERIAL_TYPE_1 => keeloq_magic_serial_type1_learning(fix, man),
        lt::MAGIC_SERIAL_TYPE_2 => keeloq_magic_serial_type2_learning(fix, man),
        _ => keeloq_magic_serial_type3_learning(fix, man),
    }
}

/// Every capture decrypts with a valid button and discriminator; distinct counters near the first.
fn verify(frames: &[Frame], learning: u32, man: u64) -> Option<Vec<u16>> {
    let mut counters: Vec<u16> = Vec::with_capacity(frames.len());
    for f in frames {
        let plain = keeloq_decrypt(f.hop, device_key(learning, f.fix, man));
        let counter = plain as u16;
        if !f.accepts(plain)
            || counters.contains(&counter)
            || counters.first().is_some_and(|&c0| counter_distance(counter, c0) > COUNTER_WINDOW)
        {
            return None;
        }
        counters.push(counter);
    }
    Some(counters)
}

/// Distance between two 16-bit counters, either direction, with wraparound.
pub fn counter_distance(a: u16, b: u16) -> u16 {
    let d = a.wrapping_sub(b);
    d.min(d.wrapping_neg())
}

/// One unit of work: candidates `from..to` of one learning type against the captures.
struct Scan<'a> {
    frames: &'a [Frame],
    learning: u32,
    /// Device-key bits that don't depend on the candidate (from the first capture's fix).
    known: u64,
    shift: u32,
    width: u32,
    /// Start of the requested range (candidates below it are skipped).
    start: u64,
    found: &'a Mutex<Vec<Candidate>>,
}

impl Scan<'_> {
    fn run(&self, from: u64, to: u64, avx2: bool) {
        #[cfg(target_arch = "x86_64")]
        if avx2 {
            // SAFETY: `avx2` comes from `has_avx2()`, i.e. the CPU supports AVX2.
            return unsafe { self.run_avx2(from, to) };
        }
        let _ = avx2;
        self.run_lanes::<X4>(from, to);
    }

    /// The same loop compiled for AVX2 (the generic code is inlined into it).
    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2")]
    unsafe fn run_avx2(&self, from: u64, to: u64) {
        self.run_lanes::<X4>(from, to);
    }

    #[inline(always)]
    fn run_lanes<W: Lanes>(&self, from: u64, to: u64) {
        let first = self.frames[0];
        let mut base = from & !(W::COUNT - 1);
        while base < to {
            let keys = key_words::<W>(self.known, self.shift, self.width, base);
            let plain = decrypt_lanes(first.hop, &keys);
            let hits = pass_mask(&plain, first.fix);
            if hits.any() {
                for lane in hits.set_lanes() {
                    let candidate = base + u64::from(lane);
                    if candidate < self.start.max(from) || candidate >= to {
                        continue;
                    }
                    let man = candidate << self.shift;
                    if let Some(counters) = verify(self.frames, self.learning, man) {
                        self.found.lock().unwrap().push(Candidate { learning: self.learning, man_key: man, counters });
                    }
                }
            }
            base += W::COUNT;
        }
    }
}

/// Whether this CPU runs the AVX2 build of the search loop.
fn has_avx2() -> bool {
    #[cfg(target_arch = "x86_64")]
    {
        std::is_x86_feature_detected!("avx2")
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        false
    }
}

/// A bitsliced word: bit `j` of every word belongs to candidate lane `j`.
trait Lanes:
    Copy + BitAnd<Output = Self> + BitOr<Output = Self> + BitXor<Output = Self> + Not<Output = Self>
{
    /// Lanes per word (a power of two).
    const COUNT: u64;
    fn splat(bit: bool) -> Self;
    /// Lane `j` holds bit `i` of `j`, for `2^i < COUNT`.
    fn index_bit(i: u32) -> Self;
    fn any(self) -> bool;
    /// The set lanes, ascending.
    fn set_lanes(self) -> Vec<u32>;
}

/// Lane `j` of a word holds bit `i` of `j`, for the six bits of a 64-lane word.
const LANE_BITS: [u64; 6] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

impl Lanes for u64 {
    const COUNT: u64 = 64;
    #[inline(always)]
    fn splat(bit: bool) -> Self {
        if bit {
            !0
        } else {
            0
        }
    }
    #[inline(always)]
    fn index_bit(i: u32) -> Self {
        LANE_BITS[i as usize]
    }
    #[inline(always)]
    fn any(self) -> bool {
        self != 0
    }
    fn set_lanes(self) -> Vec<u32> {
        (0..64).filter(|&j| (self >> j) & 1 == 1).collect()
    }
}

/// 256 lanes in four 64-bit words (one AVX2 register; two NEON/SSE2 registers): lane `j` is bit
/// `j % 64` of word `j / 64`.
#[derive(Clone, Copy)]
#[repr(align(32))]
struct X4([u64; 4]);

macro_rules! x4_op {
    ($tr:ident, $f:ident, $op:tt) => {
        impl $tr for X4 {
            type Output = X4;
            #[inline(always)]
            fn $f(self, o: X4) -> X4 {
                X4([self.0[0] $op o.0[0], self.0[1] $op o.0[1], self.0[2] $op o.0[2], self.0[3] $op o.0[3]])
            }
        }
    };
}
x4_op!(BitAnd, bitand, &);
x4_op!(BitOr, bitor, |);
x4_op!(BitXor, bitxor, ^);

impl Not for X4 {
    type Output = X4;
    #[inline(always)]
    fn not(self) -> X4 {
        X4([!self.0[0], !self.0[1], !self.0[2], !self.0[3]])
    }
}

impl Lanes for X4 {
    const COUNT: u64 = 256;
    #[inline(always)]
    fn splat(bit: bool) -> Self {
        X4([u64::splat(bit); 4])
    }
    #[inline(always)]
    fn index_bit(i: u32) -> Self {
        match i {
            0..=5 => X4([LANE_BITS[i as usize]; 4]),
            6 => X4([0, !0, 0, !0]),
            _ => X4([0, 0, !0, !0]),
        }
    }
    #[inline(always)]
    fn any(self) -> bool {
        (self.0[0] | self.0[1] | self.0[2] | self.0[3]) != 0
    }
    fn set_lanes(self) -> Vec<u32> {
        (0..4u32).flat_map(|w| self.0[w as usize].set_lanes().into_iter().map(move |j| w * 64 + j)).collect()
    }
}

/// The 64 device-key bits of candidates `base..base + W::COUNT` (`base` a multiple of the lane
/// count), one word per key bit.
#[inline(always)]
fn key_words<W: Lanes>(known: u64, shift: u32, width: u32, base: u64) -> [W; 64] {
    let index_bits = W::COUNT.trailing_zeros();
    let mut k = [W::splat(false); 64];
    for (i, word) in k.iter_mut().enumerate() {
        let i = i as u32;
        *word = if (shift..shift + index_bits).contains(&i) {
            W::index_bit(i - shift)
        } else if (shift..shift + width).contains(&i) {
            W::splat((base >> (i - shift)) & 1 == 1)
        } else {
            W::splat((known >> i) & 1 == 1)
        };
    }
    k
}

/// The KeeLoq NLF (0x3A5C742E, inputs x0, x8, x19, x25, x30) on all lanes, from its algebraic
/// normal form a⊕b⊕ab⊕bc⊕ad⊕cd⊕ae⊕abe⊕ce⊕ace⊕bde⊕cde = P ⊕ e·Q.
#[inline(always)]
fn nlf<W: Lanes>(a: W, b: W, c: W, d: W, e: W) -> W {
    let p = (a | b) ^ (b & c) ^ (d & (a ^ c));
    let q = (a & !b) ^ (c & !a) ^ (d & (b ^ c));
    p ^ (e & q)
}

/// One decryption round. Logical state bit `i` lives in `s[(H + i) % 32]`; the shift left moves
/// `H` down by one, so the new bit 0 takes the slot of the old bit 31.
macro_rules! round {
    ($s:ident, $k:ident, $r:expr, $h:literal) => {{
        let n = $s[($h + 31) % 32]
            ^ $s[($h + 15) % 32]
            ^ $k[15usize.wrapping_sub($r) & 63]
            ^ nlf($s[$h % 32], $s[($h + 8) % 32], $s[($h + 19) % 32], $s[($h + 25) % 32], $s[($h + 30) % 32]);
        $s[($h + 31) % 32] = n;
    }};
}

/// Rounds `r0..r0 + 16` starting at `H` = 0 (ending at `H` = 16).
#[inline(always)]
fn rounds_from_0<W: Lanes>(s: &mut [W; 32], k: &[W; 64], r0: usize) {
    round!(s, k, r0, 0);
    round!(s, k, r0 + 1, 31);
    round!(s, k, r0 + 2, 30);
    round!(s, k, r0 + 3, 29);
    round!(s, k, r0 + 4, 28);
    round!(s, k, r0 + 5, 27);
    round!(s, k, r0 + 6, 26);
    round!(s, k, r0 + 7, 25);
    round!(s, k, r0 + 8, 24);
    round!(s, k, r0 + 9, 23);
    round!(s, k, r0 + 10, 22);
    round!(s, k, r0 + 11, 21);
    round!(s, k, r0 + 12, 20);
    round!(s, k, r0 + 13, 19);
    round!(s, k, r0 + 14, 18);
    round!(s, k, r0 + 15, 17);
}

/// Rounds `r0..r0 + 16` starting at `H` = 16 (ending at `H` = 0).
#[inline(always)]
fn rounds_from_16<W: Lanes>(s: &mut [W; 32], k: &[W; 64], r0: usize) {
    round!(s, k, r0, 16);
    round!(s, k, r0 + 1, 15);
    round!(s, k, r0 + 2, 14);
    round!(s, k, r0 + 3, 13);
    round!(s, k, r0 + 4, 12);
    round!(s, k, r0 + 5, 11);
    round!(s, k, r0 + 6, 10);
    round!(s, k, r0 + 7, 9);
    round!(s, k, r0 + 8, 8);
    round!(s, k, r0 + 9, 7);
    round!(s, k, r0 + 10, 6);
    round!(s, k, r0 + 11, 5);
    round!(s, k, r0 + 12, 4);
    round!(s, k, r0 + 13, 3);
    round!(s, k, r0 + 14, 2);
    round!(s, k, r0 + 15, 1);
}

/// KeeLoq decryption (`keeloq_decrypt`, 528 rounds) of `hop` under every lane's key: the
/// plaintext's 32 bits, one word per bit.
#[inline(always)]
fn decrypt_lanes<W: Lanes>(hop: u32, k: &[W; 64]) -> [W; 32] {
    let mut s = [W::splat(false); 32];
    for (i, word) in s.iter_mut().enumerate() {
        *word = W::splat((hop >> i) & 1 == 1);
    }
    for block in 0..16 {
        rounds_from_0(&mut s, k, block * 32);
        rounds_from_16(&mut s, k, block * 32 + 16);
    }
    rounds_from_0(&mut s, k, 512);
    let mut out = [W::splat(false); 32];
    for (i, word) in out.iter_mut().enumerate() {
        *word = s[(16 + i) % 32];
    }
    out
}

/// Lanes whose plaintext has the frame's button (bits 28..32) and discriminator (bits 16..26).
#[inline(always)]
fn pass_mask<W: Lanes>(plain: &[W; 32], fix: u32) -> W {
    let want = |word: W, bit: u32| if bit & 1 == 1 { word } else { !word };
    let mut m = W::splat(true);
    for (i, &word) in plain.iter().enumerate().skip(16) {
        let i = i as u32;
        let bit = match i {
            16..=25 => fix >> (i - 16),
            28..=31 => fix >> i,
            _ => continue,
        };
        m = m & want(word, bit);
    }
    m
}

#[cfg(test)]
mod tests {
    use super::super::keeloq_common::{keeloq_encrypt, keeloq_keystore};
    use super::super::key_search::{ENGINE_CPU_GPU_FAILED, ENGINE_CPU_GPU_STALLED};
    use super::*;

    /// A frame the remote would send: `plain` = button, discriminator (serial & 0x3FF), counter.
    fn press(learning: u32, man: u64, fix: u32, counter: u16) -> Frame {
        let plain = (fix >> 28) << 28 | (fix & 0x3FF) << 16 | u32::from(counter);
        Frame { fix, hop: keeloq_encrypt(plain, device_key(learning, fix, man)) }
    }

    fn rng(seed: &mut u64) -> u64 {
        *seed ^= *seed << 13;
        *seed ^= *seed >> 7;
        *seed ^= *seed << 17;
        *seed
    }

    #[test]
    fn nlf_matches_the_table() {
        for m in 0..32u64 {
            let bit = |i: u32| if (m >> i) & 1 == 1 { !0 } else { 0 };
            let want = if (0x3A5C_742Eu32 >> m) & 1 == 1 { !0 } else { 0 };
            assert_eq!(nlf(bit(0), bit(1), bit(2), bit(3), bit(4)), want, "input {m}");
        }
    }

    /// Every lane of the bitsliced decryption equals the scalar one, for both word types and all
    /// three layouts.
    fn check_lanes<W: Lanes>(lane_bit: impl Fn(&W, u64) -> bool) {
        let mut seed = 0x1234_5678_9ABC_DEF1u64;
        for learning in [lt::MAGIC_SERIAL_TYPE_1, lt::MAGIC_SERIAL_TYPE_2, lt::MAGIC_SERIAL_TYPE_3] {
            let (shift, width) = layout(learning);
            for _ in 0..4 {
                let fix = rng(&mut seed) as u32;
                let hop = rng(&mut seed) as u32;
                let base = (rng(&mut seed) & ((1 << width) - 1)) & !(W::COUNT - 1);
                let keys = key_words::<W>(device_key(learning, fix, 0), shift, width, base);
                let plain = decrypt_lanes(hop, &keys);
                for lane in 0..W::COUNT {
                    let key = device_key(learning, fix, (base + lane) << shift);
                    let lane_plain = (0..32).fold(0u32, |p, i| p | u32::from(lane_bit(&plain[i], lane)) << i);
                    assert_eq!(lane_plain, keeloq_decrypt(hop, key), "type {learning} lane {lane}");
                }
            }
        }
    }

    #[test]
    fn bitsliced_decrypt_matches_scalar() {
        check_lanes::<u64>(|w, lane| (w >> lane) & 1 == 1);
        check_lanes::<X4>(|w, lane| (w.0[(lane / 64) as usize] >> (lane % 64)) & 1 == 1);
    }

    /// Two presses of a type 6 and a type 7 remote: the search over a window around the key finds
    /// exactly that key, with the presses' counters.
    #[test]
    fn finds_magic_serial_1_and_2_keys() {
        for (learning, man) in [(lt::MAGIC_SERIAL_TYPE_1, 0x6D2A_91C3u64), (lt::MAGIC_SERIAL_TYPE_2, 0x0F31_77E4)] {
            let fix = 0x20C4_9A51; // button 2, serial 0x0C49A51
            let frames = [press(learning, man, fix, 0x0412), press(learning, man, fix | 0x4000_0000, 0x0413)];
            let ctl = Control::default();
            let found = search_range(&frames, learning, man - 5000..man + 5000, &ctl);
            assert_eq!(found, vec![Candidate { learning, man_key: man, counters: vec![0x0412, 0x0413] }]);
            assert_eq!(ctl.tested.load(Ordering::Relaxed), 10_000);
        }
    }

    /// Two captures search every requested type and merge the hits (a false key on type 6 must not
    /// hide the true key on type 7); three or more stop at the first type with a hit. Keys found
    /// before a cancel are kept. Uses narrow windows around planted keys so the search is quick.
    #[test]
    fn two_captures_search_all_types_and_cancel_keeps_hits() {
        let fix = 0x20C4_9A51; // button 2, serial 0x0C49A51
        let (m6, m7) = (0x6D2A_91C3u64, 0x0F31_77E4u64);
        let window = |m: u64, l: u32| press_frames(l, m, fix);
        let range_of = |l: u32| if l == lt::MAGIC_SERIAL_TYPE_1 { m6 - 2000..m6 + 2000 } else { m7 - 2000..m7 + 2000 };

        // Two captures of a type-7 remote: both types are searched, so the type-7 key is found
        // (search() alone would have stopped at type 6).
        let two7 = window(m7, lt::MAGIC_SERIAL_TYPE_2);
        let Outcome::Found(got) = search_within(&two7, &AUTO_TYPES, range_of, &Control::default()) else {
            panic!("type-7 key not found across both types");
        };
        assert!(got.iter().any(|c| c.learning == lt::MAGIC_SERIAL_TYPE_2 && c.man_key == m7));

        // Three captures of a type-6 remote stop at type 6: the type-7 window is not searched.
        let three6 = [press(lt::MAGIC_SERIAL_TYPE_1, m6, fix, 1), press(lt::MAGIC_SERIAL_TYPE_1, m6, fix | 0x4000_0000, 2), press(lt::MAGIC_SERIAL_TYPE_1, m6, fix | 0x8000_0000, 3)];
        let Outcome::Found(got) = search_within(&three6, &AUTO_TYPES, range_of, &Control::default()) else {
            panic!("type-6 key not found");
        };
        assert!(got.iter().all(|c| c.learning == lt::MAGIC_SERIAL_TYPE_1), "type 7 should not be searched: {got:?}");

        // A cancel after a hit keeps it (it used to be discarded).
        let ctl = Control::default();
        let one = search_range(&two7, lt::MAGIC_SERIAL_TYPE_2, range_of(lt::MAGIC_SERIAL_TYPE_2), &ctl);
        assert!(!one.is_empty());
        assert!(!confirmed(&one, 2), "two presses: as likely a wrong key as the remote's");
        assert!(confirmed(&one, 3) && !confirmed(&[one[0].clone(), one[0].clone()], 3) && !confirmed(&[], 3));
        assert!(matches!(outcome(one, true), Outcome::Found(_)));
        assert!(matches!(outcome(Vec::new(), true), Outcome::Cancelled));
        assert!(matches!(outcome(Vec::new(), false), Outcome::NotFound));
    }

    /// Two presses of one remote (counters one apart), the second with a flipped high serial bit as
    /// the other tests use.
    fn press_frames(learning: u32, man: u64, fix: u32) -> [Frame; 2] {
        [press(learning, man, fix, 0x0412), press(learning, man, fix | 0x4000_0000, 0x0413)]
    }

    /// A GPU that hands over partway: the keys it kept are verified, and the CPU goes on from
    /// where its trusted reads got to (below there, a key the GPU did not keep is not searched
    /// again). The bar never counts a candidate twice, and the progress line's "CPU from" is where
    /// the CPU took over.
    #[test]
    fn the_cpu_goes_on_where_the_gpu_stopped() {
        let (learning, man, fix) = (lt::MAGIC_SERIAL_TYPE_1, 0x6D2A_91C3u64, 0x20C4_9A51);
        let frames = press_frames(learning, man, fix);
        let range = man - 3000..man + 3000;
        let want = vec![Candidate { learning, man_key: man, counters: vec![0x0412, 0x0413] }];
        let run = |answer: GpuFilter| {
            let ctl = Control::default();
            let answer = std::cell::RefCell::new(Some(answer));
            let gpu = |_: Range<u64>| answer.borrow_mut().take().expect("asked once");
            let found = search_range_using(&frames, learning, range.clone(), &ctl, Some(&gpu));
            let load = |a: &AtomicU64| a.load(Ordering::Relaxed);
            (found, ctl.engine.load(Ordering::Relaxed), load(&ctl.cpu_from), load(&ctl.tested))
        };
        // Trusted below the key: the CPU finds it.
        let stalled = GpuFilter::Kept { mans: Vec::new(), upto: man - 1000, handover: Some(ENGINE_CPU_GPU_STALLED) };
        assert_eq!(run(stalled), (want.clone(), ENGINE_CPU_GPU_STALLED, 2000, 6000));
        // The GPU kept the key before it failed: verified (a false survivor is dropped), and the
        // CPU goes on past it.
        let failed = GpuFilter::Kept { mans: vec![man, man + 1], upto: man + 1000, handover: Some(ENGINE_CPU_GPU_FAILED) };
        assert_eq!(run(failed), (want.clone(), ENGINE_CPU_GPU_FAILED, 4000, 6000));
        // Trusted past the key, with nothing kept there: not searched again.
        let blind = GpuFilter::Kept { mans: Vec::new(), upto: man + 1, handover: Some(ENGINE_CPU_GPU_FAILED) };
        assert_eq!(run(blind).0, Vec::new());
        // Declined: all of it on the CPU.
        assert_eq!(run(GpuFilter::Declined), (want.clone(), ENGINE_CPU, 0, 6000));
        // Finished: nothing left for the CPU.
        let all = run(GpuFilter::Kept { mans: vec![man], upto: man + 3000, handover: None });
        assert_eq!((all.0, all.3), (want, 6000));
    }

    /// The hand-over end to end: a fake GPU (dispatches of 512 candidates, keeping those that
    /// verify, or none) through the real watcher and sweep, failing or hanging at one dispatch. A
    /// key kept before that is the GPU's find; the CPU goes on from the last trusted read, which
    /// is the one before the last read the GPU answered, and finds a key from there.
    #[cfg(feature = "gpu")]
    #[test]
    fn a_failing_gpu_hands_the_rest_to_the_cpu() {
        use crate::gpu::keeloq::filter_with;
        use crate::gpu::watch::{sweep, Chunks, Shared, Sweep, TEST_WATCHDOG};
        use std::time::{Duration, Instant};

        /// The fake GPU's dispatch (counted from 1) that fails, or never finishes.
        #[derive(Clone, Copy)]
        enum Fault {
            Fails(usize),
            Hangs(usize),
        }
        let (learning, man, fix) = (lt::MAGIC_SERIAL_TYPE_1, 0x6D2A_91C3u64, 0x20C4_9A51);
        let frames = press_frames(learning, man, fix);
        let range = man - 3000..man + 3000;
        // Dispatches start on a multiple of 32 below the range: the key's is the sixth, and the
        // first `m` dispatches cover this much of the range.
        let aligned = range.start / 32 * 32;
        assert_eq!((man - aligned) / 512, 5);
        let covered = |m: u64| aligned + m * 512 - range.start;
        let want = vec![Candidate { learning, man_key: man, counters: vec![0x0412, 0x0413] }];
        let fake = |blind: bool, fault: Fault| {
            let swept = range.clone();
            move |shared: &Shared| -> Result<bool, ()> {
                let mut count = 0;
                let dispatch = |from: u64, n: u64| {
                    count += 1;
                    match fault {
                        Fault::Fails(at) if at == count => return Err(()),
                        Fault::Hangs(at) if at == count => {
                            while !shared.stop.load(Ordering::Relaxed) {
                                std::thread::sleep(Duration::from_millis(2));
                            }
                            return Ok(None);
                        }
                        _ => {}
                    }
                    let kept = (from..from + n).filter(|&c| !blind && verify(&frames, learning, c).is_some());
                    Ok(Some(kept.collect()))
                };
                let chunks = Chunks { first: 512, max: 512, quantum: 32 };
                Ok(sweep(swept, chunks, shared, false, dispatch, || Ok(()))? == Sweep::Done)
            }
        };
        let search = |blind: bool, fault: Fault| {
            let ctl = Control::default();
            let gpu = |range: Range<u64>| filter_with(fake(blind, fault), learning, range, &ctl, TEST_WATCHDOG);
            let started = Instant::now();
            let found = search_range_using(&frames, learning, range.clone(), &ctl, Some(&gpu));
            let load = |a: &AtomicU64| a.load(Ordering::Relaxed);
            (found, ctl.engine.load(Ordering::Relaxed), load(&ctl.cpu_from), load(&ctl.tested), started.elapsed())
        };

        // The GPU keeps the key at dispatch 6 and fails at 8: reads 1–7, 1–6 trusted.
        let (found, engine, from, tested, _) = search(false, Fault::Fails(8));
        assert_eq!((found, engine, from, tested), (want.clone(), ENGINE_CPU_GPU_FAILED, covered(6), 6000));
        // It fails at dispatch 4: 1–2 trusted; the CPU goes on from there and finds the key.
        let (found, engine, from, tested, _) = search(false, Fault::Fails(4));
        assert_eq!((found, engine, from, tested), (want.clone(), ENGINE_CPU_GPU_FAILED, covered(2), 6000));
        // It hangs at dispatch 4: given up within the stall limit, with the same trust.
        let (found, engine, from, tested, took) = search(false, Fault::Hangs(4));
        assert_eq!((found, engine, from, tested), (want.clone(), ENGINE_CPU_GPU_STALLED, covered(2), 6000));
        assert!(took < TEST_WATCHDOG.stall + Duration::from_secs(2), "{took:?}");
        // A GPU blind to the key, failing at dispatch 8: the key's dispatch is trusted, so the CPU,
        // going on from dispatch 7, does not see it...
        let (found, _, from, tested, _) = search(true, Fault::Fails(8));
        assert_eq!((found, from, tested), (Vec::new(), covered(6), 6000));
        // ...but failing at dispatch 7, the GPU never answered after reading dispatch 6, which the
        // CPU then reads again, and finds the key.
        let (found, _, from, _, _) = search(true, Fault::Fails(7));
        assert_eq!((found, from), (want, covered(5)));
    }

    /// The GPU filter (feature `gpu`) and the CPU scan return the same candidate for a planted key:
    /// a narrow window stays on the CPU, a window ≥ the GPU threshold runs the kernel. Needs a GPU,
    /// so it is ignored (CI has none); run with `cargo test --features gpu -- --ignored gpu_search`.
    #[cfg(feature = "gpu")]
    #[test]
    #[ignore]
    fn gpu_search_matches_cpu() {
        if !crate::gpu::available() {
            eprintln!("no GPU available; skipping gpu_search_matches_cpu");
            return;
        }
        for (learning, man) in [(lt::MAGIC_SERIAL_TYPE_1, 0x4123_4567u64), (lt::MAGIC_SERIAL_TYPE_2, 0x5EDC_BA98)] {
            let fix = 0x20C4_9A51; // button 2, serial 0x0C49A51
            let frames = [press(learning, man, fix, 0x0412), press(learning, man, fix | 0x4000_0000, 0x0413)];
            let want = vec![Candidate { learning, man_key: man, counters: vec![0x0412, 0x0413] }];
            // Narrow window (< MIN_RANGE): the CPU path.
            let cpu = search_range(&frames, learning, man - 1000..man + 1000, &Control::default());
            // Window ≥ 2^24 (MIN_RANGE): the GPU kernel filters, the CPU verify finalises.
            let gpu = search_range(&frames, learning, (man - (1 << 23))..(man + (1 << 23)), &Control::default());
            assert_eq!(cpu, want, "type {learning} cpu");
            assert_eq!(gpu, want, "type {learning} gpu");
        }
    }

    /// Type 8 (2^40) on the GPU: the real HCS200 Magic_3 key over a window ≥ MIN_RANGE matches the
    /// CPU over a narrow one. Ignored (needs a GPU).
    #[cfg(feature = "gpu")]
    #[test]
    #[ignore]
    fn gpu_search_type8_matches_cpu() {
        if !crate::gpu::available() {
            eprintln!("no GPU available; skipping gpu_search_type8_matches_cpu");
            return;
        }
        let magic3 = keeloq_keystore().iter().find(|k| k.name == "Magic_3").expect("Magic_3").key;
        let frames: Vec<Frame> =
            [0x1DB4_F14A_8490_B004u64, 0x28C9_83D1_8490_B002, 0xEF48_E816_8490_B009].map(Frame::from_data).into();
        let unknown = magic3 >> 24;
        let cpu = search_range(&frames, lt::MAGIC_SERIAL_TYPE_3, unknown - 3000..unknown + 3000, &Control::default());
        let gpu = search_range(&frames, lt::MAGIC_SERIAL_TYPE_3, (unknown - (1 << 23))..(unknown + (1 << 23)), &Control::default());
        assert_eq!(cpu.len(), 1, "cpu");
        assert_eq!(cpu, gpu, "gpu vs cpu");
        assert_eq!(gpu[0].man_key, magic3);
    }

    /// GPU throughput over a 2^30-candidate type-8 window; prints keys/s and the 2^40 ETA. Ignored.
    #[cfg(feature = "gpu")]
    #[test]
    #[ignore]
    fn gpu_type8_throughput() {
        if !crate::gpu::available() {
            eprintln!("no GPU available; skipping gpu_type8_throughput");
            return;
        }
        let frames: Vec<Frame> =
            [0x1DB4_F14A_8490_B004u64, 0x28C9_83D1_8490_B002, 0xEF48_E816_8490_B009].map(Frame::from_data).into();
        let w: u64 = 1 << 30;
        let ctl = Control::default();
        let t = std::time::Instant::now();
        let _ = search_range(&frames, lt::MAGIC_SERIAL_TYPE_3, 0..w, &ctl);
        let s = t.elapsed().as_secs_f64();
        eprintln!(
            "gpu type8 ({}): {w} candidates in {s:.2} s = {:.0} M/s; full 2^40 ETA {:.0} s",
            crate::gpu::description().unwrap_or_default(),
            w as f64 / s / 1e6,
            (1u64 << 40) as f64 / (w as f64 / s)
        );
    }

    /// The real HCS200 remote of rtl_433's test recordings (Microchip/HCS200/01, serial D0921), whose
    /// key is the keystore's Magic_3 (type 8): three presses recover exactly that key.
    #[test]
    fn finds_the_real_hcs200_magic_3_key() {
        let magic3 = keeloq_keystore().iter().find(|k| k.name == "Magic_3").expect("Magic_3").key;
        // KAT's `data` of g001 (BTN1, counter ABE), g006 (BTN2, AC4) and g012 (BTN3, ACA).
        let frames: Vec<Frame> =
            [0x1DB4_F14A_8490_B004u64, 0x28C9_83D1_8490_B002, 0xEF48_E816_8490_B009].map(Frame::from_data).into();
        check_input(&frames, &[lt::MAGIC_SERIAL_TYPE_3]).unwrap();
        let unknown = magic3 >> 24;
        let found = search_range(&frames, lt::MAGIC_SERIAL_TYPE_3, unknown - 3000..unknown + 3000, &Control::default());
        assert_eq!(found.len(), 1);
        assert_eq!((found[0].man_key, found[0].counters.clone()), (magic3, vec![0x0ABE, 0x0AC4, 0x0ACA]));
    }

    #[test]
    fn rejects_bad_input() {
        let a = Frame { fix: 0x1000_0001, hop: 1 };
        let b = Frame { fix: 0x2000_0001, hop: 2 };
        assert!(check_input(&[a], &AUTO_TYPES).is_err());
        assert!(check_input(&[a, Frame { fix: 2, hop: 2 }], &AUTO_TYPES).is_err());
        assert!(check_input(&[a, Frame { hop: 1, ..b }], &AUTO_TYPES).is_err());
        assert!(check_input(&[a, b], &[lt::MAGIC_SERIAL_TYPE_3]).is_err());
        assert!(check_input(&[a, b], &[5]).is_err());
        assert!(check_input(&[a, b], &AUTO_TYPES).is_ok());
    }

    #[test]
    fn counter_distance_wraps() {
        assert_eq!(counter_distance(5, 3), 2);
        assert_eq!(counter_distance(3, 5), 2);
        assert_eq!(counter_distance(0xFFFF, 1), 2);
    }

    /// Full 2^32 searches (release build: `cargo test --release keeloq_bf -- --ignored --nocapture`):
    /// each finds the key of a random type 6 / 7 remote, and reports the rate.
    #[test]
    #[ignore]
    fn full_search_finds_random_keys() {
        let mut seed = 0xC0FF_EE12_3456_789Au64;
        for learning in AUTO_TYPES {
            let man = rng(&mut seed) & 0xFFFF_FFFF;
            let fix = (rng(&mut seed) as u32 & 0x0FFF_FFFF) | 0x1000_0000;
            let frames = [press(learning, man, fix, 0x2201), press(learning, man, fix, 0x2203)];
            let ctl = Control::default();
            let t = std::time::Instant::now();
            let outcome = search(&frames, &[learning], &ctl);
            let secs = t.elapsed().as_secs_f64();
            eprintln!("type {learning}: {:.1} s, {:.0} M keys/s, {outcome:?}", secs, space(learning) as f64 / secs / 1e6);
            let Outcome::Found(found) = outcome else { panic!("type {learning}: not found") };
            assert_eq!(found[0].man_key, man);
        }
    }
}
