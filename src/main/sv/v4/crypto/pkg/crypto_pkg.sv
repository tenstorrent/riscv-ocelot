/*************************************************************************
 *
 * Tenstorrent CONFIDENTIAL
 * __________________
 *
 *  Tenstorrent Inc.
 *  All Rights Reserved.
 *
 * NOTICE:  All information contained herein is, and remains
 * the property of Tenstorrent Inc.  The intellectual
 * and technical concepts contained
 * herein are proprietary to Tenstorrent Inc.
 * and may be covered by U.S., Canadian and Foreign Patents,
 * patents in process, and are protected by trade secret or copyright law.
 * Dissemination of this information or reproduction of this material
 * is strictly forbidden unless prior written permission is obtained
 * from Tenstorrent Inc.
 */
/*
  File Name: crypto_pkg.sv
  Description:
    Trimmed package for the vendored Marian crypto_unit (spec crypto-hxi.rst D1, A0.1).
    Replaces ara_pkg, rvv_pkg and riscv_pkg. Only what the crypto_unit tree reads is
    kept; the symbols keep their Marian names so the vendored RTL stays diffable.
      * ELEN=64, VLEN=256, NrVInsn=4 (Marian: 8), CryptoInsnQueueDepth=4, 4 lanes.
      * ara_op_e: the 21 crypto ops, original relative order (range tests depend on it).
      * pe_req_t: only the fields the unit reads.
      * shuffle_index: NrLanes==4 table only (the argument is kept for signature parity).
    Also the wrapper-only types cry_ctl_t / cry_ord_t.
 */

package crypto_pkg;

  //////////////////
  //  Parameters  //
  //////////////////

  localparam int unsigned ELEN    = 64;
  localparam int unsigned ELENB   = ELEN / 8;
  localparam int unsigned VLEN    = 256;
  localparam int unsigned VLENB   = VLEN / 8;
  localparam int unsigned MAXVLEN = VLEN * 8;
  localparam int unsigned MAXVL   = VLEN;      // SEW=8, LMUL=8

  localparam int unsigned NrVInsn              = 4;  // Marian: 8
  localparam int unsigned CryptoInsnQueueDepth = 4;
  localparam int unsigned NR_LANES             = 4;  // Marian: `NR_LANES macro

  //////////////////
  //  Definitions //
  //////////////////

  typedef logic [$clog2(MAXVL+1)-1:0] vlen_t;
  typedef logic [$clog2(NrVInsn)-1:0] vid_t;
  typedef logic [ELEN-1:0]            elen_t;

  // Element width (rvv_pkg)
  typedef enum logic [2:0] {
    EW8    = 3'b000,
    EW16   = 3'b001,
    EW32   = 3'b010,
    EW64   = 3'b011,
    EW128  = 3'b100,
    EW256  = 3'b101,
    EW512  = 3'b110,
    EW1024 = 3'b111
  } vew_e;

  // Length multiplier (rvv_pkg)
  typedef enum logic [2:0] {
    LMUL_1    = 3'b000,
    LMUL_2    = 3'b001,
    LMUL_4    = 3'b010,
    LMUL_8    = 3'b011,
    LMUL_RSVD = 3'b100,
    LMUL_1_8  = 3'b101,
    LMUL_1_4  = 3'b110,
    LMUL_1_2  = 3'b111
  } vlmul_e;

  typedef struct packed {
    logic   vill;
    logic   vma;
    logic   vta;
    vew_e   vsew;
    vlmul_e vlmul;
  } vtype_t;

  // Only the crypto filter value is kept; the unit compares pe_req_i.vfu with it.
  typedef enum logic {
    VFU_None       = 1'b0,
    VFU_CryptoUnit = 1'b1
  } vfu_e;

  // The 21 crypto ops. ORDER IS FIXED (A0.1): the unit uses range tests such as
  // [VAESK1:VSM4R_VS], [VAESDF_VV:VGMUL], [VGHSH:VSHA2MS].
  typedef enum logic [7:0] {
    // AES Key expansion
    VAESK1, VAESK2,
    // AES Encrypt/Decrypt (vec-vec)
    VAESDF_VV, VAESDM_VV, VAESEF_VV, VAESEM_VV,
    // AES Encrypt/Decrypt (vec-scalar)
    VAESDF_VS, VAESDM_VS, VAESEF_VS, VAESEM_VS, VAESZ_VS,
    // AES GCM
    VGMUL, VGHSH,
    // SHA-2
    VSHA2CH, VSHA2CL, VSHA2MS,
    // SM4 key expansion
    VSM4K,
    // SM4 (vec-vec)
    VSM4R_VV,
    // SM4 (vec-scalar)
    VSM4R_VS,
    // SM3
    VSM3ME, VSM3C
  } ara_op_e;

  // PE request: only the fields the crypto_unit reads (ara_pkg::pe_req_t, trimmed).
  typedef struct packed {
    vid_t            id;         // instruction id (= wrapper slot)
    vfu_e            vfu;        // filter, constant VFU_CryptoUnit
    ara_op_e         op;
    logic      [4:0] vs1;
    logic      [4:0] vs2;
    logic      [4:0] vd;
    elen_t           scalar_op;
    vlen_t           vl;         // wrapper passes the REMAINING count (vl_f - vstart_f)
    vlen_t           vstart;     // wrapper passes vstart floored to EGS
    vtype_t          vtype;
  } pe_req_t;

  typedef struct packed {
    logic [NrVInsn-1:0] vinsn_done;
  } pe_resp_t;

  ///////////////////////////////////
  // Crypto Unit Types + Constants //
  ///////////////////////////////////

  // number of bytes within an operand request to/from VRF (one 32 B beat)
  localparam integer unsigned OperandBytes = (ELEN * NR_LANES) / 8;

  // number of input operands used by crypto unit (vs2, vd, vs1)
  localparam integer unsigned NumOperands  = 3;

  // labels used for Element Group Widths
  localparam int unsigned EGW128 = 'd128;
  localparam int unsigned EGW256 = 'd256;

  // byte width of each argument within the crypto unit
  localparam int unsigned CryptoArgWidthBytes = EGW256/8;

  // EGS for crypto ops
  localparam int unsigned CryptoEGS_4 = 4;
  localparam int unsigned CryptoEGS_8 = 8;

  typedef logic [$clog2(OperandBytes):0]        operand_byte_count_t;
  typedef logic [$clog2(CryptoArgWidthBytes):0] arg_byte_count_t;
  typedef logic [$clog2(MAXVL/4):0]             eg_len_t;

  typedef struct packed {
    vid_t            id;
    ara_op_e         op;
    logic      [4:0] vs1;
    logic      [4:0] vs2;
    logic      [4:0] vd;
    elen_t           scalar_op;
    vlen_t           vl;
    vlen_t           vstart;
    eg_len_t         eg_len;
    vtype_t          vtype;
  } pe_crypto_req_t;

  typedef struct packed {
    logic [EGW256-1:0] vs2;
    logic [EGW256-1:0] vd;
    logic [EGW256-1:0] vs1;
    logic [       7:0] scalar;
  } operand_buff_t;

  typedef logic [OperandBytes-1:0][7:0] operand_bytes_t;
  typedef logic [  (EGW256/8)-1:0][7:0] result_bytes_t;

  typedef enum logic [1:0] {
    VS2 = 0,
    VD  = 1,
    VS1 = 2
  } operand_e;

  //////////////////////////////////////////////////
  // Wrapper-only types (tt_crypto_cii_wrapper_top) //
  //////////////////////////////////////////////////

  // Source stream kind of one src-request lane, recorded in the ordering FIFO.
  typedef enum logic [1:0] {
    CK_NONE = 2'd0,
    CK_VS2  = 2'd1,
    CK_VS1  = 2'd2,
    CK_VDM  = 2'd3   // old-vd (STALE_VD) member
  } cry_kind_e;

  // Decoded control for one crypto op (S_DEC output, op-table payload).
  typedef struct packed {
    logic        unk;       // unrecognized encoding (error + copy path)
    logic        bypass;    // not pushed to the unit: old-vd copy of every member
    ara_op_e     op;
    logic        has_vs1;   // a VS1 stream is pulled
    logic        vs_form;   // .vs : single vs2 beat (member 0)
    logic        vd_src;    // old vd is also streamed into the unit (vd operand)
    vew_e        vsew;
    logic [4:0]  vd;
    logic [4:0]  vs2;
    logic [4:0]  vs1;
    logic [7:0]  scalar;    // low byte of scalar_op (insn[19:15] zero-extended)
    vlen_t       nelem;     // vl_f - vstart_f : what the unit sees as vl
    vlen_t       vstart_f;  // vstart floored to EGS
    logic [3:0]  em;        // members in the dest group, 1..8
    logic [3:0]  m0;        // first touched member (== em when bypass)
    logic [3:0]  m1;        // last touched member
    logic [3:0]  nb;        // touched members (beats per streamed operand), 0 when bypass
  } cry_ctl_t;

  // One entry per Src-Request beat: tells S_DRAIN what each returned lane is.
  typedef struct packed {
    logic [$clog2(NrVInsn)-1:0] slot;
    cry_kind_e [2:0]            kind;     // lane 0..2
    logic      [2:0]            to_unit;  // VDM lane also feeds the unit vd operand
  } cry_ord_t;

  /////////////////////////
  // Function definitions //
  /////////////////////////

  // Find the starting address of a vector register vid (VLENB/NrLanes/8 == 1 at VLEN=256)
  function automatic logic [63:0] vaddr(logic [4:0] vid, int NrLanes);
    vaddr = vid * (VLENB / NrLanes / 8);
  endfunction: vaddr

  // Byte shuffle of the 4-lane Ara layout (SLEN=64). Marian's table for NrLanes==4;
  // other lane counts are not supported, NrLanes is kept for signature parity only.
  function automatic vlen_t shuffle_index(vlen_t byte_idx, int NrLanes, vew_e ew);
    unique case (ew)
      EW64: begin
        automatic vlen_t [31:0] idx;
        idx[31] = 31; idx[30] = 30; idx[29] = 29; idx[28] = 28;
        idx[27] = 27; idx[26] = 26; idx[25] = 25; idx[24] = 24;
        idx[23] = 23; idx[22] = 22; idx[21] = 21; idx[20] = 20;
        idx[19] = 19; idx[18] = 18; idx[17] = 17; idx[16] = 16;
        idx[15] = 15; idx[14] = 14; idx[13] = 13; idx[12] = 12;
        idx[11] = 11; idx[10] = 10; idx[09] = 09; idx[08] = 08;
        idx[07] = 07; idx[06] = 06; idx[05] = 05; idx[04] = 04;
        idx[03] = 03; idx[02] = 02; idx[01] = 01; idx[00] = 00;
        return idx[byte_idx[4:0]];
      end
      EW32: begin
        automatic vlen_t [31:0] idx;
        idx[31] = 31; idx[30] = 30; idx[29] = 29; idx[28] = 28;
        idx[27] = 23; idx[26] = 22; idx[25] = 21; idx[24] = 20;
        idx[23] = 15; idx[22] = 14; idx[21] = 13; idx[20] = 12;
        idx[19] = 07; idx[18] = 06; idx[17] = 05; idx[16] = 04;
        idx[15] = 27; idx[14] = 26; idx[13] = 25; idx[12] = 24;
        idx[11] = 19; idx[10] = 18; idx[09] = 17; idx[08] = 16;
        idx[07] = 11; idx[06] = 10; idx[05] = 09; idx[04] = 08;
        idx[03] = 03; idx[02] = 02; idx[01] = 01; idx[00] = 00;
        return idx[byte_idx[4:0]];
      end
      EW16: begin
        automatic vlen_t [31:0] idx;
        idx[31] = 31; idx[30] = 30; idx[29] = 23; idx[28] = 22;
        idx[27] = 15; idx[26] = 14; idx[25] = 07; idx[24] = 06;
        idx[23] = 27; idx[22] = 26; idx[21] = 19; idx[20] = 18;
        idx[19] = 11; idx[18] = 10; idx[17] = 03; idx[16] = 02;
        idx[15] = 29; idx[14] = 28; idx[13] = 21; idx[12] = 20;
        idx[11] = 13; idx[10] = 12; idx[09] = 05; idx[08] = 04;
        idx[07] = 25; idx[06] = 24; idx[05] = 17; idx[04] = 16;
        idx[03] = 09; idx[02] = 08; idx[01] = 01; idx[00] = 00;
        return idx[byte_idx[4:0]];
      end
      EW8: begin
        automatic vlen_t [31:0] idx;
        idx[31] = 31; idx[30] = 23; idx[29] = 15; idx[28] = 07;
        idx[27] = 27; idx[26] = 19; idx[25] = 11; idx[24] = 03;
        idx[23] = 29; idx[22] = 21; idx[21] = 13; idx[20] = 05;
        idx[19] = 25; idx[18] = 17; idx[17] = 09; idx[16] = 01;
        idx[15] = 30; idx[14] = 22; idx[13] = 14; idx[12] = 06;
        idx[11] = 26; idx[10] = 18; idx[09] = 10; idx[08] = 02;
        idx[07] = 28; idx[06] = 20; idx[05] = 12; idx[04] = 04;
        idx[03] = 24; idx[02] = 16; idx[01] = 08; idx[00] = 00;
        return idx[byte_idx[4:0]];
      end
      default: begin
        automatic vlen_t [31:0] idx;
        idx[31] = 31; idx[30] = 30; idx[29] = 29; idx[28] = 28;
        idx[27] = 27; idx[26] = 26; idx[25] = 25; idx[24] = 24;
        idx[23] = 23; idx[22] = 22; idx[21] = 21; idx[20] = 20;
        idx[19] = 19; idx[18] = 18; idx[17] = 17; idx[16] = 16;
        idx[15] = 15; idx[14] = 14; idx[13] = 13; idx[12] = 12;
        idx[11] = 11; idx[10] = 10; idx[09] = 09; idx[08] = 08;
        idx[07] = 07; idx[06] = 06; idx[05] = 05; idx[04] = 04;
        idx[03] = 03; idx[02] = 02; idx[01] = 01; idx[00] = 00;
        return idx[byte_idx[4:0]];
      end
    endcase
  endfunction: shuffle_index

endpackage : crypto_pkg
