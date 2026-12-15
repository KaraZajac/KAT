// KAT HiTag2 Hell recovery kernel, OpenCL C (cargo feature `opencl`). The same search as
// hitag2.wgsl, line for line: bitsliced find_state + emulated-48-bit verify, one work item per
// (candidate, i1), emitting the candidate indices that yield a state verifying any request; the CPU
// finalises the lowest one. Kept bit-exact with the WGSL kernel and with
// src/protocols/hitag2_hell.rs (the known-frames tests run both backends).
//
// Differences from the WGSL, none of them in the arithmetic:
// - The state array's helpers are macros, so every index into s[] is a constant and a compiler can
//   keep it in registers (a pointer argument can push it out to private memory).
// - WGSL's `ks[32]` keystream-mask array is gone; KSV(k) recomputes each mask from the scalar
//   `hop` at its use. The 32 private words it held were spilling on an Adreno (KAT-Mobile #15).
// - The search loops say `#pragma unroll 1`: unrolled, their bodies multiply many times over, and a
//   compiler tuned for graphics may try (Adreno's, the reason this backend exists).
// - OpenCL C does not zero-initialise private arrays as WGSL does, so s[] is cleared by its
//   initialiser (a loop over a variable index would itself push s[] out of registers).
// - reverseBits has no OpenCL built-in: rev32 below.

#define CAPH 4096u
#define MASK_HI 0xFFFFu

typedef struct {
  uint uid, cnt, btn, has_second, s_hop, s_cnt, s_btn, full_nonce;
} Req;

uint bit48(uint2 s, uint n) {
  if (n < 32u) { return (s.x >> n) & 1u; }
  return (s.y >> (n - 32u)) & 1u;
}
uint2 shr1(uint2 s) { return (uint2)((s.x >> 1) | (s.y << 31), (s.y >> 1) & MASK_HI); }
uint2 shl1(uint2 s) { return (uint2)(s.x << 1, ((s.y << 1) | (s.x >> 31)) & MASK_HI); }
uint i4(uint2 s, uint a, uint b, uint c, uint d) {
  return (bit48(s, a) << 3) | (bit48(s, b) << 2) | (bit48(s, c) << 1) | bit48(s, d);
}
uint f20(uint2 s) {
  uint s0 = (0x3C65u >> i4(s, 2u, 3u, 5u, 6u)) & 1u;
  uint s1 = (0x0EE5u >> i4(s, 8u, 12u, 14u, 15u)) & 1u;
  uint s2 = (0x0EE5u >> i4(s, 17u, 21u, 23u, 26u)) & 1u;
  uint s3 = (0x0EE5u >> i4(s, 28u, 29u, 31u, 33u)) & 1u;
  uint s4 = (0x3C65u >> i4(s, 34u, 43u, 44u, 46u)) & 1u;
  return (0x0DD3929Bu >> ((s0 << 4) | (s1 << 3) | (s2 << 2) | (s3 << 1) | s4)) & 1u;
}
uint2 lfsr(uint2 s) {
  uint fb = bit48(s,0u)^bit48(s,2u)^bit48(s,3u)^bit48(s,6u)^bit48(s,7u)^bit48(s,8u)^bit48(s,16u)
          ^ bit48(s,22u)^bit48(s,23u)^bit48(s,26u)^bit48(s,30u)^bit48(s,41u)^bit48(s,42u)^bit48(s,43u)
          ^ bit48(s,46u)^bit48(s,47u);
  uint2 r = shr1(s);
  return (uint2)(r.x, r.y | (fb << 15));   // feedback into bit 47
}
uint2 lfsr_inv(uint2 s, uint poly_lo, uint poly_hi) {
  uint parity = (popcount(s.x & poly_lo) + popcount(s.y & poly_hi)) & 1u;
  uint2 sl = shl1(s);
  return (uint2)(sl.x | parity, sl.y);      // (state << 1) | parity
}
uint2 finish_state(uint2 raw, uint poly_lo, uint poly_hi) {
  return lfsr_inv(lfsr_inv(raw, poly_lo, poly_hi), poly_lo, poly_hi);
}
uint rev32(uint x) {
  x = ((x >> 1) & 0x55555555u) | ((x & 0x55555555u) << 1);
  x = ((x >> 2) & 0x33333333u) | ((x & 0x33333333u) << 2);
  x = ((x >> 4) & 0x0F0F0F0Fu) | ((x & 0x0F0F0F0Fu) << 4);
  x = ((x >> 8) & 0x00FF00FFu) | ((x & 0x00FF00FFu) << 8);
  return (x >> 16) | (x << 16);
}
uint rev16(uint x) { return rev32(x & 0xFFFFu) >> 16; }

// init(key, uid, cnt, btn): the register after 32 init rounds.
uint2 init_state(uint2 key, uint uid, uint cnt, uint btn) {
  uint nonce = (cnt << 4) | (btn & 0xFu);
  uint2 st = (uint2)(0u, 0u);
  for (uint i = 32u; i < 48u; i++) { st = shl1(st); st.x = st.x | bit48(key, i); }
  for (uint i = 0u; i < 32u; i++) { st = shl1(st); st.x = st.x | ((uid >> i) & 1u); }
  for (uint i = 0u; i < 32u; i++) {
    uint nonce_bit = f20(st) ^ ((nonce >> (31u - i)) & 1u);
    uint inj = (nonce_bit ^ ((key.x >> (31u - i)) & 1u)) & 1u;   // key bits 0..31 live in key.x
    st = shr1(st);
    st.y = st.y | (inj << 15);
  }
  return st;
}
uint keystream(uint2 state) {
  uint2 st = state;
  uint c = 0u;
  for (uint i = 0u; i < 32u; i++) { c = (c << 1) | f20(st); st = lfsr(st); }
  return c;
}
uint authenticator(uint2 key, uint uid, uint cnt, uint btn) {
  return keystream(init_state(key, uid, cnt, btn));
}

// equiv_key(init, uid, cnt, btn): the key leaving the register at `init` after init rounds.
uint2 equiv_key(uint2 init_reg, uint uid, uint cnt, uint btn, uint full_nonce) {
  uint key_hi16 = rev16(init_reg.x & 0xFFFFu);       // init & 0xFFFF, reversed
  uint2 st = (uint2)(0u, 0u);
  for (uint i = 32u; i < 48u; i++) { st = shl1(st); st.x = st.x | ((key_hi16 >> (i - 32u)) & 1u); }
  for (uint i = 0u; i < 32u; i++) { st = shl1(st); st.x = st.x | ((uid >> i) & 1u); }
  uint nonce = (cnt << 4) | (btn & 0xFu);
  uint key_lo = 0u;
  for (uint i = 0u; i < 32u; i++) {
    uint inj = bit48(init_reg, 16u + i);
    uint f = f20(st);
    uint nbit = 0u;
    if (full_nonce == 1u || i >= 18u) { nbit = (nonce >> (31u - i)) & 1u; }
    key_lo = key_lo | (((inj ^ f ^ nbit) & 1u) << (31u - i));
    st = shr1(st);
    st.y = st.y | (inj << 15);
  }
  return (uint2)(key_lo, key_hi16 & MASK_HI);
}

uint splat(uint b) { return b == 1u ? 0xFFFFFFFFu : 0u; }
uint f_a(uint a, uint b, uint c, uint d) { return ~(((a | b) & c) ^ (a | d) ^ b); }
uint f_b(uint a, uint b, uint c, uint d) { return ~(((d | c) & (a ^ b)) ^ (d | a | b)); }
uint f_c(uint a, uint b, uint c, uint d, uint e) {
  return ~((((((c ^ e) | d) & a) ^ b) & (c ^ b)) ^ (((d ^ e) | a) & ((d ^ b) | c)));
}
#define G0(t) f_a(s[(t)+2], s[(t)+3], s[(t)+5], s[(t)+6])
#define G1(t) f_b(s[(t)+8], s[(t)+12], s[(t)+14], s[(t)+15])
#define G2(t) f_b(s[(t)+17], s[(t)+21], s[(t)+23], s[(t)+26])
#define G3(t) f_b(s[(t)+28], s[(t)+29], s[(t)+31], s[(t)+33])
#define G4(t) f_a(s[(t)+34], s[(t)+43], s[(t)+44], s[(t)+46])
#define FC(t) f_c(G0(t), G1(t), G2(t), G3(t), G4(t))
#define LFSR_BS(i) (s[(i)] ^ s[(i)+2] ^ s[(i)+3] ^ s[(i)+6] ^ s[(i)+7] ^ s[(i)+8] ^ s[(i)+16] \
                    ^ s[(i)+22] ^ s[(i)+23] ^ s[(i)+26] ^ s[(i)+30] ^ s[(i)+41] ^ s[(i)+42] \
                    ^ s[(i)+43] ^ s[(i)+46] ^ s[(i)+47])
uint guess(uint v, uint k) { return splat((v >> k) & 1u); }

void try_emit(uint2 raw, uint cand_index, uint hop, uint poly_lo, uint poly_hi, uint n_reqs,
              __global const Req *reqs, volatile __global uint *out) {
  uint2 init_reg = finish_state(raw, poly_lo, poly_hi);
  for (uint ri = 0u; ri < n_reqs; ri++) {
    Req rq = reqs[ri];
    uint uids[2] = { rq.uid, ~rq.uid };
    for (uint u = 0u; u < 2u; u++) {
      uint uid = uids[u];
      uint2 key = equiv_key(init_reg, uid, rq.cnt, rq.btn, rq.full_nonce);
      if (authenticator(key, uid, rq.cnt, rq.btn) != hop) { continue; }
      if (rq.has_second == 1u && authenticator(key, uid, rq.s_cnt, rq.s_btn) != rq.s_hop) { continue; }
      uint slot = atomic_inc(&out[0]);     // out[0] is the count, out[1 + i] the hits
      if (slot < CAPH) { out[1u + slot] = cand_index; }
      return;
    }
  }
}

// KSV(k) = splat(hop bit 31-k == 1 ? 0 : 1): the keystream-bit mask, computed from the scalar
// `hop` at each use rather than held in a 32-word array `ks[]` as hitag2.wgsl does. `hop` is a
// loop-invariant kernel argument the compiler keeps in a register, so this is a shift and a select;
// the array it replaces was 32 private words that an Adreno spills to slow private memory.
#define KSV(k) ((((hop) >> (31u - (k))) & 1u) == 1u ? 0u : 0xFFFFFFFFu)
#define SC(i, b) s[i] = splat((candidate >> (b)) & 1u)
#define SH(i, b) s[i] = splat((cand_hi >> (b)) & 1u)
#define LO(j) lo = lo | (((s[2 + (j)] >> lane) & 1u) << (j))
#define HI(j) hi = hi | (((s[34 + (j)] >> lane) & 1u) << (j))
// Filters 18..31, each after the LFSR bit it needs: s[64 + k - 18] = LFSR_BS(k - 2).
#define TAIL(k) s[64 + (k) - 18] = LFSR_BS((k) - 2); \
                if (ok) { r = r & (FC(k) ^ KSV(k)); ok = r != 0u; }

__kernel void hitag2_hell(uint n_cands, uint hop, uint poly_lo, uint poly_hi, uint n_reqs,
                          uint base_idx, __global const uint *cands, __global const Req *reqs,
                          volatile __global uint *out) {
  uint t = (uint)get_global_id(0);
  uint total = n_cands * 1024u;
  if (t >= total) { return; }
  uint cand_index = t / 1024u;
  uint i1 = t % 1024u;
  uint candidate = cands[cand_index * 2u];
  uint cand_hi = cands[cand_index * 2u + 1u];

  uint s[80] = {0};   // as WGSL's zero-initialisation; an aggregate initialiser keeps the offsets constant
  SC(2,0); SC(3,1); SC(4,2); SC(5,3); SC(6,4); SC(7,5); SC(8,6); SC(9,7); SC(10,8); SC(11,9);
  SC(12,10); SC(13,11); SC(14,12); SC(15,13); SC(16,14); SC(17,15); SC(18,16); SC(19,17);
  SC(20,18); SC(21,19); SC(22,20); SC(23,21); SC(24,22); SC(25,23); SC(26,24); SC(27,25);
  SC(28,26); SC(29,27); SC(30,28); SC(31,29); SC(32,30); SC(33,31);
  SH(34,0); SH(35,1); SH(36,2); SH(37,3); SH(38,4); SH(39,5); SH(40,6); SH(41,7); SH(42,8);
  SH(43,9); SH(44,10); SH(45,11); SH(46,12); SH(47,13);
  s[4] = 0xAAAAAAAAu; s[7] = 0xCCCCCCCCu; s[9] = 0xF0F0F0F0u; s[13] = 0xFF00FF00u; s[16] = 0xFFFF0000u;
  s[18] = guess(i1, 0u); s[22] = guess(i1, 1u); s[24] = guess(i1, 2u); s[27] = guess(i1, 3u); s[30] = guess(i1, 4u);
  s[32] = guess(i1, 5u); s[35] = guess(i1, 6u); s[45] = guess(i1, 7u); s[47] = guess(i1, 8u); s[48] = guess(i1, 9u);

  uint results1 = FC(1) ^ KSV(1);
  if (results1 == 0u) { return; }
  // hoisted sub-filters (candidate/lane/i1 only)
  uint filter2_0 = G0(2); uint filter2_3 = G3(2);
  uint filter3_0 = G0(3); uint filter5_2 = G2(5); uint filter6_2 = G2(6); uint filter7_2 = G2(7);
  uint filter9_1 = G1(9); uint filter9_2 = G2(9); uint filter10_0 = G0(10); uint filter11_0 = G0(11);
  uint filter12_0 = G0(12); uint filter14_1 = G1(14); uint filter15_1 = G1(15); uint filter15_3 = G3(15); uint filter16_1 = G1(16);

  #pragma unroll 1
  for (uint i2 = 0u; i2 < 32u; i2++) {
    s[10] = guess(i2,0u); s[19] = guess(i2,1u); s[25] = guess(i2,2u); s[36] = guess(i2,3u); s[49] = guess(i2,4u);
    uint filter2 = f_c(filter2_0, G1(2), G2(2), filter2_3, G4(2));
    uint results2 = results1 & (filter2 ^ KSV(2));
    if (results2 == 0u) { continue; }
    s[50] = LFSR_BS(2);
    uint filter3_3 = G3(3); uint filter4_0 = G0(4); uint filter4_1 = G1(4); uint filter4_2 = G2(4);
    uint filter7_0 = G0(7); uint filter7_1 = G1(7); uint filter8_2 = G2(8); uint filter10_1 = G1(10);
    uint filter10_2 = G2(10); uint filter11_1 = G1(11); uint filter13_0 = G0(13); uint filter13_1 = G1(13);
    uint filter16_0 = G0(16); uint filter16_3 = G3(16); uint filter17_1 = G1(17); uint filter17_3 = G3(17);
    #pragma unroll 1
    for (uint i3 = 0u; i3 < 8u; i3++) {
      s[11] = guess(i3,0u); s[20] = guess(i3,1u); s[37] = guess(i3,2u);
      uint filter3 = f_c(filter3_0, G1(3), G2(3), filter3_3, G4(3));
      uint results3 = results2 & (filter3 ^ KSV(3));
      if (results3 == 0u) { continue; }
      s[51] = LFSR_BS(3); s[52] = LFSR_BS(4); s[53] = LFSR_BS(5); s[54] = LFSR_BS(6); s[55] = LFSR_BS(7);
      uint filter4_3 = G3(4); uint filter5_0 = G0(5); uint filter5_1 = G1(5); uint filter6_0 = G0(6);
      uint filter6_1 = G1(6); uint filter8_0 = G0(8); uint filter8_1 = G1(8); uint filter9_0 = G0(9);
      uint filter9_4 = G4(9); uint filter11_2 = G2(11); uint filter12_1 = G1(12); uint filter14_0 = G0(14);
      uint filter15_0 = G0(15); uint filter17_0 = G0(17);
      #pragma unroll 1
      for (uint i4 = 0u; i4 < 2u; i4++) {
        s[38] = guess(i4,0u);
        uint filter4 = f_c(filter4_0, filter4_1, filter4_2, filter4_3, G4(4));
        uint results4 = results3 & (filter4 ^ KSV(4));
        if (results4 == 0u) { continue; }
        s[56] = LFSR_BS(8);
        uint filter5_3 = G3(5); uint filter10_4 = G4(10); uint filter12_2 = G2(12);
        #pragma unroll 1
        for (uint i5 = 0u; i5 < 2u; i5++) {
          s[39] = guess(i5,0u);
          uint filter5 = f_c(filter5_0, filter5_1, filter5_2, filter5_3, G4(5));
          uint results5 = results4 & (filter5 ^ KSV(5));
          if (results5 == 0u) { continue; }
          s[57] = LFSR_BS(9);
          uint filter6_3 = G3(6); uint filter11_4 = G4(11); uint filter13_2 = G2(13);
          #pragma unroll 1
          for (uint i6 = 0u; i6 < 2u; i6++) {
            s[40] = guess(i6,0u);
            uint filter6 = f_c(filter6_0, filter6_1, filter6_2, filter6_3, G4(6));
            uint results6 = results5 & (filter6 ^ KSV(6));
            if (results6 == 0u) { continue; }
            s[58] = LFSR_BS(10);
            uint filter7_3 = G3(7); uint filter12_4 = G4(12); uint filter14_2 = G2(14); uint filter17_2 = G2(17);
            #pragma unroll 1
            for (uint i7 = 0u; i7 < 2u; i7++) {
              s[41] = guess(i7,0u);
              uint filter7 = f_c(filter7_0, filter7_1, filter7_2, filter7_3, G4(7));
              uint results7 = results6 & (filter7 ^ KSV(7));
              if (results7 == 0u) { continue; }
              s[59] = LFSR_BS(11);
              uint filter8_3 = G3(8);
              uint filter10 = f_c(filter10_0, filter10_1, filter10_2, G3(10), filter10_4);
              uint filter12 = f_c(filter12_0, filter12_1, filter12_2, G3(12), filter12_4);
              uint filter13_4 = G4(13); uint filter15_2 = G2(15);
              #pragma unroll 1
              for (uint i8 = 0u; i8 < 2u; i8++) {
                s[42] = guess(i8,0u);
                uint filter8 = f_c(filter8_0, filter8_1, filter8_2, filter8_3, G4(8));
                uint r = results7 & (filter8 ^ KSV(8));
                if (r == 0u) { continue; }
                uint filter9 = f_c(filter9_0, filter9_1, filter9_2, G3(9), filter9_4);
                r = r & (filter9 ^ KSV(9)); if (r == 0u) { continue; }
                r = r & (filter10 ^ KSV(10)); if (r == 0u) { continue; }
                uint filter11 = f_c(filter11_0, filter11_1, filter11_2, G3(11), filter11_4);
                r = r & (filter11 ^ KSV(11)); if (r == 0u) { continue; }
                r = r & (filter12 ^ KSV(12)); if (r == 0u) { continue; }
                uint filter13 = f_c(filter13_0, filter13_1, filter13_2, G3(13), filter13_4);
                r = r & (filter13 ^ KSV(13)); if (r == 0u) { continue; }
                s[60] = LFSR_BS(12);
                uint filter14 = f_c(filter14_0, filter14_1, filter14_2, G3(14), G4(14));
                r = r & (filter14 ^ KSV(14)); if (r == 0u) { continue; }
                s[61] = LFSR_BS(13);
                uint filter15 = f_c(filter15_0, filter15_1, filter15_2, filter15_3, G4(15));
                r = r & (filter15 ^ KSV(15)); if (r == 0u) { continue; }
                s[62] = LFSR_BS(14);
                uint filter16 = f_c(filter16_0, filter16_1, G2(16), filter16_3, G4(16));
                r = r & (filter16 ^ KSV(16)); if (r == 0u) { continue; }
                s[63] = LFSR_BS(15);
                uint filter17 = f_c(filter17_0, filter17_1, filter17_2, filter17_3, G4(17));
                r = r & (filter17 ^ KSV(17)); if (r == 0u) { continue; }
                bool ok = true;
                TAIL(18) TAIL(19) TAIL(20) TAIL(21) TAIL(22) TAIL(23) TAIL(24)
                TAIL(25) TAIL(26) TAIL(27) TAIL(28) TAIL(29) TAIL(30) TAIL(31)
                if (ok) {
                  #pragma unroll 1
                  for (uint lane = 0u; lane < 32u; lane++) {
                    if (((r >> lane) & 1u) == 1u) {
                      uint lo = 0u; uint hi = 0u;
                      LO(0); LO(1); LO(2); LO(3); LO(4); LO(5); LO(6); LO(7); LO(8); LO(9); LO(10);
                      LO(11); LO(12); LO(13); LO(14); LO(15); LO(16); LO(17); LO(18); LO(19); LO(20);
                      LO(21); LO(22); LO(23); LO(24); LO(25); LO(26); LO(27); LO(28); LO(29); LO(30); LO(31);
                      HI(0); HI(1); HI(2); HI(3); HI(4); HI(5); HI(6); HI(7); HI(8); HI(9); HI(10);
                      HI(11); HI(12); HI(13); HI(14); HI(15);
                      try_emit((uint2)(lo, hi), base_idx + cand_index, hop, poly_lo, poly_hi, n_reqs, reqs, out);
                    }
                  }
                }
              }
            }
          }
        }
      }
    }
  }
}
