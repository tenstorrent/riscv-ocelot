// ---------------------------------------------------------------------------
// crypto_ref_pkg -- architectural reference model for the Zvk* vector-crypto
// ops of the Caracal crypto HXI coprocessor testbench.
//
// Natural layout only (element i of a register group at bit i*SEW of the
// concatenated group), no lane shuffle, no dependence on the DUT packages.
// Per-element-group math is Marian's Sail-derived golden code (vendored in
// crypto_ref_tables.svh / crypto_ref_helpers.svh); the decode/geometry,
// floor-truncation and undisturbed-merge semantics follow crypto-hxi.rst.
// ---------------------------------------------------------------------------
package crypto_ref_pkg;

  typedef enum bit { DEC = 1'b0, ENC = 1'b1 }                  enc_sel_e;
  typedef enum bit { VS = 0, VV = 1 }                          vec_scal_enc_e;
  typedef enum bit { SHA2_COMP_HIGH = 0, SHA2_COMP_LOW = 1 }   sha_2_comp_e;

  `include "crypto_ref_tables.svh"
  `include "crypto_ref_helpers.svh"

  // Op list (M1). Order mirrors the wrapper's ara_op_e but is private to the TB.
  typedef enum int {
    T_AESK1 = 0, T_AESK2, T_AESDF_VV, T_AESDM_VV, T_AESEF_VV, T_AESEM_VV,
    T_AESDF_VS, T_AESDM_VS, T_AESEF_VS, T_AESEM_VS, T_AESZ_VS, T_GMUL, T_GHSH,
    T_SHA2CH, T_SHA2CL, T_SHA2MS, T_SM4K, T_SM4R_VV, T_SM4R_VS, T_SM3ME, T_SM3C,
    T_RAW
  } cop_e;
  localparam int N_COPS = 21;

  function automatic string cop_name(cop_e op);
    case (op)
      T_AESK1: return "vaeskf1.vi";   T_AESK2: return "vaeskf2.vi";
      T_AESDF_VV: return "vaesdf.vv"; T_AESDM_VV: return "vaesdm.vv";
      T_AESEF_VV: return "vaesef.vv"; T_AESEM_VV: return "vaesem.vv";
      T_AESDF_VS: return "vaesdf.vs"; T_AESDM_VS: return "vaesdm.vs";
      T_AESEF_VS: return "vaesef.vs"; T_AESEM_VS: return "vaesem.vs";
      T_AESZ_VS: return "vaesz.vs";   T_GMUL: return "vgmul.vv";
      T_GHSH: return "vghsh.vv";      T_SHA2CH: return "vsha2ch.vv";
      T_SHA2CL: return "vsha2cl.vv";  T_SHA2MS: return "vsha2ms.vv";
      T_SM4K: return "vsm4k.vi";      T_SM4R_VV: return "vsm4r.vv";
      T_SM4R_VS: return "vsm4r.vs";   T_SM3ME: return "vsm3me.vv";
      T_SM3C: return "vsm3c.vi";      default: return "raw";
    endcase
  endfunction

  function automatic bit [5:0] cop_f6(cop_e op);
    case (op)
      T_AESDF_VV, T_AESDM_VV, T_AESEF_VV, T_AESEM_VV, T_GMUL, T_SM4R_VV: return 6'b101000;
      T_AESDF_VS, T_AESDM_VS, T_AESEF_VS, T_AESEM_VS, T_AESZ_VS, T_SM4R_VS: return 6'b101001;
      T_AESK1: return 6'b100010;   T_AESK2: return 6'b101010;
      T_GHSH: return 6'b101100;    T_SHA2MS: return 6'b101101;
      T_SHA2CH: return 6'b101110;  T_SHA2CL: return 6'b101111;
      T_SM3ME: return 6'b100000;   T_SM3C: return 6'b101011;
      T_SM4K: return 6'b100001;    default: return 6'b0;
    endcase
  endfunction

  // fixed vs1-field selector (ops whose vs1 slot is an opcode selector)
  function automatic bit [4:0] cop_vs1sel(cop_e op);
    case (op)
      T_AESDM_VV, T_AESDM_VS: return 5'b00000;
      T_AESDF_VV, T_AESDF_VS: return 5'b00001;
      T_AESEM_VV, T_AESEM_VS: return 5'b00010;
      T_AESEF_VV, T_AESEF_VS: return 5'b00011;
      T_AESZ_VS:              return 5'b00111;
      T_GMUL:                 return 5'b10001;
      T_SM4R_VV, T_SM4R_VS:   return 5'b10000;
      default:                return 5'b0;
    endcase
  endfunction

  function automatic bit cop_has_vs1reg(cop_e op);   // vs1 field is a real source register
    return (op == T_GHSH) || (op == T_SHA2CH) || (op == T_SHA2CL) || (op == T_SHA2MS) || (op == T_SM3ME);
  endfunction
  function automatic bit cop_has_uimm(cop_e op);     // vs1 field is a 5-bit immediate
    return (op == T_AESK1) || (op == T_AESK2) || (op == T_SM3C) || (op == T_SM4K);
  endfunction
  function automatic bit cop_is_vs(cop_e op);        // vs2 is a single register (EG0 reused)
    return (op == T_AESDF_VS) || (op == T_AESDM_VS) || (op == T_AESEF_VS) || (op == T_AESEM_VS) ||
           (op == T_AESZ_VS) || (op == T_SM4R_VS);
  endfunction
  function automatic bit cop_vd_src(cop_e op);       // unit reads old vd as a source
    return !((op == T_AESK1) || (op == T_SM3ME) || (op == T_SM4K));
  endfunction
  function automatic int cop_egs(cop_e op);
    return (op == T_SM3ME || op == T_SM3C) ? 8 : 4;
  endfunction
  function automatic bit cop_legal_sew(cop_e op, int sew);   // sew = vsew field (2=32b, 3=64b)
    if (op == T_SHA2CH || op == T_SHA2CL || op == T_SHA2MS) return (sew == 2) || (sew == 3);
    return sew == 2;
  endfunction
  function automatic int cop_uimm_max(cop_e op);
    case (op)
      T_AESK1, T_AESK2: return 15;   // adjusted per spec for out-of-range
      T_SM4K: return 7;
      T_SM3C: return 31;
      default: return 0;
    endcase
  endfunction

  function automatic logic [31:0] cop_encode(cop_e op, int vd, int vs2, int vs1_or_uimm);
    bit [4:0] f1;
    f1 = cop_has_vs1reg(op) || cop_has_uimm(op) ? 5'(vs1_or_uimm) : cop_vs1sel(op);
    return {cop_f6(op), 1'b1, 5'(vs2), f1, 3'b010, 5'(vd), 7'h77};
  endfunction

  function automatic logic [127:0] bswap128(logic [127:0] x);
    logic [127:0] r;
    for (int i = 0; i < 16; i++) r[i*8 +: 8] = x[(15-i)*8 +: 8];
    return r;
  endfunction

  // ------------------------------------------------------------------------
  // One element group
  // ------------------------------------------------------------------------
  function automatic logic [255:0] eg_compute(cop_e op, int sew, logic [255:0] vd,
                                              logic [255:0] k, logic [255:0] v1, int uimm);
    logic [255:0] out;
    bit [3:0][31:0] state, rkey, sb, sr, mix, ark, cur, rkb;
    bit [31:0] w0, w1, w2, w3;
    bit [3:0] rnd;
    out = '0;
    state = vd[127:0];
    rkey  = k[127:0];
    case (op)
      T_AESZ_VS: out[127:0] = state ^ rkey;
      T_AESEM_VV, T_AESEM_VS: begin
        sb = aes_subword_fwd(state); sr = aes_shift_rows(sb, ENC);
        mix = aes_mix_columns(sr, ENC); out[127:0] = mix ^ rkey;
      end
      T_AESEF_VV, T_AESEF_VS: begin
        sb = aes_subword_fwd(state); sr = aes_shift_rows(sb, ENC); out[127:0] = sr ^ rkey;
      end
      T_AESDM_VV, T_AESDM_VS: begin
        sr = aes_shift_rows(state, DEC); sb = aes_subword_inv(sr); ark = sb ^ rkey;
        out[127:0] = aes_mix_columns(ark, DEC);
      end
      T_AESDF_VV, T_AESDF_VS: begin
        sr = aes_shift_rows(state, DEC); sb = aes_subword_inv(sr); out[127:0] = sb ^ rkey;
      end
      T_AESK1: begin
        bit [3:0] r;
        bit [3:0][31:0] t;
        rnd = uimm[3:0];
        if (rnd > 10 || rnd == 0) rnd[3] = ~rnd[3];
        r = rnd - 4'd1;
        cur = k[127:0];
        t = aes_subword_fwd({96'b0, aes_rotword(cur[3])});
        w0 = t[0] ^ aes_decode_rcon(r) ^ cur[0];
        w1 = w0 ^ cur[1]; w2 = w1 ^ cur[2]; w3 = w2 ^ cur[3];
        out[127:0] = {w3, w2, w1, w0};
      end
      T_AESK2: begin
        bit [3:0][31:0] t;
        rnd = uimm[3:0];
        if (rnd < 2 || rnd > 14) rnd[3] = ~rnd[3];
        cur = k[127:0];
        rkb = vd[127:0];
        if (rnd[0]) begin
          t = aes_subword_fwd({96'b0, cur[3]});
          w0 = t[0] ^ rkb[0];
        end else begin
          t = aes_subword_fwd({96'b0, aes_rotword(cur[3])});
          w0 = t[0] ^ aes_decode_rcon(4'((rnd >> 1) - 1)) ^ rkb[0];
        end
        w1 = w0 ^ rkb[1]; w2 = w1 ^ rkb[2]; w3 = w2 ^ rkb[3];
        out[127:0] = {w3, w2, w1, w0};
      end
      T_GMUL: out[127:0] = ghash_mul(vd[127:0], k[127:0]);
      T_GHSH: out[127:0] = ghash_mul(vd[127:0] ^ v1[127:0], k[127:0]);
      T_SM4K: begin
        bit [31:0] B, S, rk0, rk1, rk2, rk3, rk4, rk5, rk6, rk7;
        bit [2:0] r3;
        r3 = uimm[2:0];
        {rk3, rk2, rk1, rk0} = k[127:0];
        B = rk1 ^ rk2 ^ rk3 ^ sm_constant_key({r3, 2'b00});
        S = sm_subword_fwd(B); rk4 = sm_round_key(rk0, S);
        B = rk2 ^ rk3 ^ rk4 ^ sm_constant_key({r3, 2'b00} + 5'd1);
        S = sm_subword_fwd(B); rk5 = sm_round_key(rk1, S);
        B = rk3 ^ rk4 ^ rk5 ^ sm_constant_key({r3, 2'b00} + 5'd2);
        S = sm_subword_fwd(B); rk6 = sm_round_key(rk2, S);
        B = rk4 ^ rk5 ^ rk6 ^ sm_constant_key({r3, 2'b00} + 5'd3);
        S = sm_subword_fwd(B); rk7 = sm_round_key(rk3, S);
        out[127:0] = {rk7, rk6, rk5, rk4};
      end
      T_SM4R_VV, T_SM4R_VS: begin
        bit [31:0] B, S, rk0, rk1, rk2, rk3, x0, x1, x2, x3, x4, x5, x6, x7;
        {rk3, rk2, rk1, rk0} = k[127:0];
        {x3, x2, x1, x0}     = vd[127:0];
        B = x1 ^ x2 ^ x3 ^ rk0; S = sm_subword_fwd(B); x4 = sm_round(x0, S);
        B = x2 ^ x3 ^ x4 ^ rk1; S = sm_subword_fwd(B); x5 = sm_round(x1, S);
        B = x3 ^ x4 ^ x5 ^ rk2; S = sm_subword_fwd(B); x6 = sm_round(x2, S);
        B = x4 ^ x5 ^ x6 ^ rk3; S = sm_subword_fwd(B); x7 = sm_round(x3, S);
        out[127:0] = {x7, x6, x5, x4};
      end
      T_SM3ME: out = sm3_me(k, v1);
      T_SM3C:  out = sm3_c(vd, k, 6'(uimm));
      T_SHA2CH, T_SHA2CL: out = (sew == 2) ? sha2c32(vd, k, v1, op == T_SHA2CL)
                                           : sha2c64(vd, k, v1, op == T_SHA2CL);
      T_SHA2MS: out = (sew == 2) ? sha2ms32(vd, k, v1) : sha2ms64(vd, k, v1);
      default: out = vd;
    endcase
    return out;
  endfunction

  function automatic logic [127:0] ghash_mul(logic [127:0] yv, logic [127:0] hv);
    bit [127:0] Y, H, Z;
    bit red;
    Y = brev8_128(yv);
    H = brev8_128(hv);
    Z = '0;
    for (int b = 0; b < 128; b++) begin
      if (Y[b]) Z ^= H;
      red = H[127];
      H = H << 1;
      if (red) H ^= 128'h87;
    end
    return brev8_128(Z);
  endfunction

  function automatic logic [255:0] sm3_me(logic [255:0] vs2, logic [255:0] vs1);
    bit [23:0][31:0] w;
    bit [15:0][31:0] r;
    bit [23:0][31:0] o;
    logic [255:0] res;
    w[7:0]  = vs1;
    w[15:8] = vs2;
    for (int i = 0; i < 16; i++) r[i] = sm_rev8(w[i]);
    for (int i = 0; i < 16; i++) w[i] = r[i];
    w[16] = sm_zvksh_w(w[0], w[7],  w[13], w[3],  w[10]);
    w[17] = sm_zvksh_w(w[1], w[8],  w[14], w[4],  w[11]);
    w[18] = sm_zvksh_w(w[2], w[9],  w[15], w[5],  w[12]);
    w[19] = sm_zvksh_w(w[3], w[10], w[16], w[6],  w[13]);
    w[20] = sm_zvksh_w(w[4], w[11], w[17], w[7],  w[14]);
    w[21] = sm_zvksh_w(w[5], w[12], w[18], w[8],  w[15]);
    w[22] = sm_zvksh_w(w[6], w[13], w[19], w[9],  w[16]);
    w[23] = sm_zvksh_w(w[7], w[14], w[20], w[10], w[17]);
    for (int i = 0; i < 8; i++) res[i*32 +: 32] = sm_rev8(w[16+i]);
    return res;
  endfunction

  function automatic logic [255:0] sm3_c(logic [255:0] vd, logic [255:0] vs2, bit [5:0] rnd);
    bit [31:0] Hi, Gi, Fi, Ei, Di, Ci, Bi, Ai, u_w7, u_w6, w5i, w4i, u_w3, u_w2, w1i, w0i;
    bit [31:0] H, G, F, E, D, C, B, A, w5, w4, w1, w0, x0, x1, ss1, ss2, tt1, tt2;
    bit [31:0] A1, C1, E1, G1, A2, C2, E2, G2;
    int j;
    {Hi, Gi, Fi, Ei, Di, Ci, Bi, Ai} = vd;
    {u_w7, u_w6, w5i, w4i, u_w3, u_w2, w1i, w0i} = vs2;
    H = sm_rev8(Hi); G = sm_rev8(Gi); F = sm_rev8(Fi); E = sm_rev8(Ei);
    D = sm_rev8(Di); C = sm_rev8(Ci); B = sm_rev8(Bi); A = sm_rev8(Ai);
    w5 = sm_rev8(w5i); w4 = sm_rev8(w4i); w1 = sm_rev8(w1i); w0 = sm_rev8(w0i);
    x0 = w0 ^ w4; x1 = w1 ^ w5;
    j = 2 * rnd;
    ss1 = sm_ROL32(sm_ROL32(A, 12) + E + sm_ROL32(sm_t_j(j), j % 32), 7);
    ss2 = ss1 ^ sm_ROL32(A, 12);
    tt1 = sm_ff_j(A, B, C, j) + D + ss2 + x0;
    tt2 = sm_gg_j(E, F, G, j) + H + ss1 + w0;
    D = C; C1 = sm_ROL32(B, 9); B = A; A1 = tt1; H = G; G1 = sm_ROL32(F, 19); F = E; E1 = sm_p_0(tt2);
    j = 2 * rnd + 1;
    ss1 = sm_ROL32(sm_ROL32(A1, 12) + E1 + sm_ROL32(sm_t_j(j), j % 32), 7);
    ss2 = ss1 ^ sm_ROL32(A1, 12);
    tt1 = sm_ff_j(A1, B, C1, j) + D + ss2 + x1;
    tt2 = sm_gg_j(E1, F, G1, j) + H + ss1 + w1;
    D = C1; C2 = sm_ROL32(B, 9); B = A1; A2 = tt1; H = G1; G2 = sm_ROL32(F, 19); F = E1; E2 = sm_p_0(tt2);
    return {sm_rev8(G1), sm_rev8(G2), sm_rev8(E1), sm_rev8(E2),
            sm_rev8(C1), sm_rev8(C2), sm_rev8(A1), sm_rev8(A2)};
  endfunction

  function automatic logic [255:0] sha2c32(logic [255:0] vd, logic [255:0] vs2, logic [255:0] vs1, bit low);
    bit [31:0] a, b, c, d, e, f, g, h, W0, W1, T1, T2;
    bit [3:0][31:0] msp;
    bit [63:0] t64;
    {a, b, e, f} = vs2[127:0];
    {c, d, g, h} = vd[127:0];
    msp = vs1[127:0];
    {W1, W0} = low ? msp[1:0] : msp[3:2];
    for (int r = 0; r < 2; r++) begin
      t64 = sum1({32'b0, e}, 32); T1 = t64[31:0];
      t64 = ch({32'b0, e}, {32'b0, f}, {32'b0, g}); T1 = h + T1 + t64[31:0] + (r == 0 ? W0 : W1);
      t64 = sum0({32'b0, a}, 32); T2 = t64[31:0];
      t64 = maj({32'b0, a}, {32'b0, b}, {32'b0, c}); T2 = T2 + t64[31:0];
      h = g; g = f; f = e; e = d + T1; d = c; c = b; b = a; a = T1 + T2;
    end
    return {128'b0, a, b, e, f};
  endfunction

  function automatic logic [255:0] sha2c64(logic [255:0] vd, logic [255:0] vs2, logic [255:0] vs1, bit low);
    bit [63:0] a, b, c, d, e, f, g, h, W0, W1, T1, T2;
    bit [3:0][63:0] msp;
    {a, b, e, f} = vs2;
    {c, d, g, h} = vd;
    msp = vs1;
    {W1, W0} = low ? msp[1:0] : msp[3:2];
    for (int r = 0; r < 2; r++) begin
      T1 = h + sum1(e, 64) + ch(e, f, g) + (r == 0 ? W0 : W1);
      T2 = sum0(a, 64) + maj(a, b, c);
      h = g; g = f; f = e; e = d + T1; d = c; c = b; b = a; a = T1 + T2;
    end
    return {a, b, e, f};
  endfunction

  function automatic logic [255:0] sha2ms32(logic [255:0] vd, logic [255:0] vs2, logic [255:0] vs1);
    bit [19:0][31:0] W;
    bit [63:0] t64;
    logic [255:0] res;
    {W[3], W[2], W[1], W[0]}     = vd[127:0];
    {W[11], W[10], W[9], W[4]}   = vs2[127:0];
    {W[15], W[14], W[13], W[12]} = vs1[127:0];
    for (int i = 0; i < 4; i++) begin
      bit [31:0] s1, s0;
      t64 = sig1({32'b0, W[14+i]}, 32); s1 = t64[31:0];
      t64 = sig0({32'b0, W[1+i]},  32); s0 = t64[31:0];
      W[16+i] = s1 + W[9+i] + s0 + W[i];
    end
    res = '0;
    res[127:0] = {W[19], W[18], W[17], W[16]};
    return res;
  endfunction

  function automatic logic [255:0] sha2ms64(logic [255:0] vd, logic [255:0] vs2, logic [255:0] vs1);
    bit [19:0][63:0] W;
    {W[3], W[2], W[1], W[0]}     = vd;
    {W[11], W[10], W[9], W[4]}   = vs2;
    {W[15], W[14], W[13], W[12]} = vs1;
    for (int i = 0; i < 4; i++)
      W[16+i] = sig1(W[14+i], 64) + W[9+i] + sig0(W[1+i], 64) + W[i];
    return {W[19], W[18], W[17], W[16]};
  endfunction

  // ------------------------------------------------------------------------
  // Geometry (decode-level derivation, independent of the RTL)
  // ------------------------------------------------------------------------
  typedef struct {
    int  em;        // registers in the vd group
    int  egs;
    int  eg_len;
    int  argb;
    int  m0, m1, nb;
    bit  degen;     // eg_len==0, illegal sew/lmul, or group overrun -> copy of old vd
  } geo_t;

  function automatic geo_t calc_geo(cop_e op, int sew, int vlmul, int vl, int vstart);
    geo_t g;
    int vlf, vsf, nel, b0;
    g.egs = cop_egs(op);
    g.em  = vlmul[2] ? 1 : (1 << vlmul[1:0]);
    vlf = vl & ~(g.egs - 1);
    vsf = vstart & ~(g.egs - 1);
    nel = vlf - vsf;
    g.eg_len = (nel > 0) ? nel / g.egs : 0;
    g.argb = g.egs << sew;
    b0 = vsf << sew;
    g.m0 = 0; g.m1 = 0; g.nb = 0;
    if (g.eg_len > 0) begin
      g.m0 = b0 >> 5;
      g.m1 = (b0 + g.eg_len * g.argb - 1) >> 5;
      g.nb = g.m1 - g.m0 + 1;
    end
    g.degen = (g.eg_len == 0) || !cop_legal_sew(op, sew) || (g.argb == 32 && vlmul[2]) ||
              (g.m1 >= g.em);
    return g;
  endfunction

  // Whole-group execution. All group vectors are natural layout, register k at [k*256 +: 256].
  // vs2 for .vs forms is register 0 of the vector (EG0 reused).
  function automatic logic [2047:0] ref_exec(cop_e op, int sew, int vlmul, int vl, int vstart, int uimm,
                                             logic [2047:0] vd_old, logic [2047:0] vs2, logic [2047:0] vs1);
    geo_t g;
    logic [2047:0] res;
    int egw, i0, i1;
    logic [255:0] kk, v1, st, o;
    g = calc_geo(op, sew, vlmul, vl, vstart);
    res = vd_old;
    if (!g.degen) begin
      egw = g.argb * 8;
      i0 = (vstart & ~(g.egs - 1)) / g.egs;
      i1 = (vl & ~(g.egs - 1)) / g.egs;
      for (int i = i0; i < i1; i++) begin
        st = '0; kk = '0; v1 = '0;
        for (int b = 0; b < egw; b++) begin
          st[b] = vd_old[i*egw + b];
          v1[b] = vs1[i*egw + b];
          kk[b] = cop_is_vs(op) ? vs2[b] : vs2[i*egw + b];
        end
        o = eg_compute(op, sew, st, kk, v1, uimm);
        for (int b = 0; b < egw; b++) res[i*egw + b] = o[b];
      end
    end
    return res;
  endfunction

  // ------------------------------------------------------------------------
  // Known-answer self tests of the reference model itself. Returns #failures.
  // ------------------------------------------------------------------------
  function automatic int ref_selftest();
    int fails = 0;
    logic [255:0] rk [0:10];
    logic [255:0] st, rkg, cur, X, H, Y, len;
    logic [127:0] exp128;

    // AES-128 FIPS-197 appendix B
    rk[0] = {128'b0, bswap128(128'h2b7e151628aed2a6abf7158809cf4f3c)};
    for (int r = 1; r <= 10; r++) rk[r] = eg_compute(T_AESK1, 2, '0, rk[r-1], '0, r);
    st = {128'b0, bswap128(128'h3243f6a8885a308d313198a2e0370734)};
    st = eg_compute(T_AESZ_VS, 2, st, rk[0], '0, 0);
    for (int r = 1; r <= 9; r++) st = eg_compute(T_AESEM_VV, 2, st, rk[r], '0, 0);
    st = eg_compute(T_AESEF_VV, 2, st, rk[10], '0, 0);
    exp128 = bswap128(128'h3925841d02dc09fbdc118597196a0b32);
    if (st[127:0] !== exp128) begin fails++; $display("[KAT] AES-128 encrypt FAIL got %h", st[127:0]); end
    else $display("[KAT] AES-128 encrypt PASS");
    // AES-128 decrypt via vaesz / vaesdm / vaesdf (inverse cipher order)
    begin
      logic [255:0] d;
      d = {128'b0, bswap128(128'h3925841d02dc09fbdc118597196a0b32)};
      d = eg_compute(T_AESZ_VS, 2, d, rk[10], '0, 0);
      for (int r = 9; r >= 1; r--) d = eg_compute(T_AESDM_VV, 2, d, rk[r], '0, 0);
      d = eg_compute(T_AESDF_VV, 2, d, rk[0], '0, 0);
      if (d[127:0] !== bswap128(128'h3243f6a8885a308d313198a2e0370734)) begin
        fails++; $display("[KAT] AES-128 decrypt FAIL got %h", d[127:0]);
      end else $display("[KAT] AES-128 decrypt PASS");
    end

    // AES-256 key expansion (FIPS-197 A.3), vaeskf2: vd = RK(i-2), vs2 = RK(i-1)
    begin
      logic [255:0] k0, k1, o;
      k0 = {128'b0, 32'h0c0d0e0f, 32'h08090a0b, 32'h04050607, 32'h00010203};
      k0[127:0] = bswap128(128'h000102030405060708090a0b0c0d0e0f);
      k1 = '0; k1[127:0] = bswap128(128'h101112131415161718191a1b1c1d1e1f);
      o = eg_compute(T_AESK2, 2, k0, k1, '0, 2);
      if (o[127:0] !== bswap128(128'ha573c29fa176c498a97fce93a572c09c)) begin
        fails++; $display("[KAT] AES-256 kf2 rnd2 FAIL got %h", bswap128(o[127:0]));
      end else $display("[KAT] AES-256 kf2 rnd2 PASS");
      o = eg_compute(T_AESK2, 2, k1, o, '0, 3);
      if (o[127:0] !== bswap128(128'h1651a8cd0244beda1a5da4c10640bade)) begin
        fails++; $display("[KAT] AES-256 kf2 rnd3 FAIL got %h", bswap128(o[127:0]));
      end else $display("[KAT] AES-256 kf2 rnd3 PASS");
    end

    // SM4 GB/T 32907 example 1
    begin
      logic [31:0] fk [0:3];
      logic [255:0] kg, sg, rkg_[0:7];
      fk[0] = 32'ha3b1bac6; fk[1] = 32'h56aa3350; fk[2] = 32'h677d9197; fk[3] = 32'hb27022dc;
      kg = '0;
      kg[127:0] = {32'h76543210 ^ fk[3], 32'hfedcba98 ^ fk[2], 32'h89abcdef ^ fk[1], 32'h01234567 ^ fk[0]};
      cur = kg;
      for (int g = 0; g < 8; g++) begin
        cur = eg_compute(T_SM4K, 2, '0, cur, '0, g);
        rkg_[g] = cur;
      end
      sg = '0;
      sg[127:0] = {32'h76543210, 32'hfedcba98, 32'h89abcdef, 32'h01234567};
      for (int g = 0; g < 8; g++) sg = eg_compute(T_SM4R_VV, 2, sg, rkg_[g], '0, 0);
      if (sg[127:0] !== 128'h681edf34d206965e86b3e94f536e4246) begin
        fails++; $display("[KAT] SM4 encrypt FAIL got %h", sg[127:0]);
      end else $display("[KAT] SM4 encrypt PASS");
    end

    // GHASH (GCM test case 2): X1 = C.H, then (X1 ^ len).H
    begin
      logic [255:0] hh, cc, yy;
      hh = {128'b0, bswap128(128'h66e94bd4ef8a2c3b884cfa59ca342b2e)};
      cc = {128'b0, bswap128(128'h0388dace60b6a392f328c2b971b2fe78)};
      len = {128'b0, bswap128(128'h00000000000000000000000000000080)};
      yy = eg_compute(T_GHSH, 2, '0, hh, cc, 0);
      if (yy[127:0] !== bswap128(128'h5e2ec746917062882c85b0685353deb7)) begin
        fails++; $display("[KAT] GHASH step1 FAIL got %h", bswap128(yy[127:0]));
      end else $display("[KAT] GHASH step1 PASS");
      yy = eg_compute(T_GHSH, 2, yy, hh, len, 0);
      if (yy[127:0] !== bswap128(128'hf38cbb1ad69223dcc3457ae5b6b0f885)) begin
        fails++; $display("[KAT] GHASH step2 FAIL got %h", bswap128(yy[127:0]));
      end else $display("[KAT] GHASH step2 PASS");
      // vgmul == vghsh with X = 0
      yy = eg_compute(T_GMUL, 2, cc, hh, '0, 0);
      if (yy[127:0] !== bswap128(128'h5e2ec746917062882c85b0685353deb7)) begin
        fails++; $display("[KAT] vgmul FAIL");
      end else $display("[KAT] vgmul PASS");
    end
    return fails;
  endfunction

endpackage
