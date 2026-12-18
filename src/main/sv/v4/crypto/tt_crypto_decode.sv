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
  File Name: tt_crypto_decode.sv
  Description: Combinational decode of one Zvk* instruction into cry_ctl_t (spec crypto-decode).
 */

module tt_crypto_decode
  import crypto_pkg::*;
(
  input  logic [31:0]  insn,
  input  logic [2:0]   vsew_i,
  input  logic [2:0]   vlmul_i,
  input  logic [8:0]   vl_i,
  input  logic [8:0]   vstart_i,
  output cry_ctl_t     ctl_o
);

  logic [5:0] funct6;
  logic [4:0] vs1f;
  logic       recog, egs8, sew_ok, frac;
  logic [3:0] em;
  logic [8:0] vl_f, vs_f, nelem;
  logic [12:0] b0, bend;
  logic [12:0] m0_w, m1_w;
  logic       degenerate;
  ara_op_e    op;
  logic       found;
  logic       has_vs1, vs_form, vd_src;

  assign funct6 = insn[31:26];
  assign vs1f   = insn[19:15];
  assign recog  = (insn[6:0] == 7'h77) && (insn[14:12] == 3'b010) && insn[25];

  always_comb begin
    op      = VAESK1;
    found   = 1'b0;
    has_vs1 = 1'b0;
    vs_form = 1'b0;
    vd_src  = 1'b1;
    egs8    = 1'b0;
    if (recog) begin
      found = 1'b1;
      unique case (funct6)
        6'b101000: begin
          unique case (vs1f)
            5'b00000: op = VAESDM_VV;
            5'b00001: op = VAESDF_VV;
            5'b00010: op = VAESEM_VV;
            5'b00011: op = VAESEF_VV;
            5'b10001: op = VGMUL;
            5'b10000: op = VSM4R_VV;
            default:  found = 1'b0;
          endcase
        end
        6'b101001: begin
          vs_form = 1'b1;
          unique case (vs1f)
            5'b00000: op = VAESDM_VS;
            5'b00001: op = VAESDF_VS;
            5'b00010: op = VAESEM_VS;
            5'b00011: op = VAESEF_VS;
            5'b00111: op = VAESZ_VS;
            5'b10000: op = VSM4R_VS;
            default:  found = 1'b0;
          endcase
        end
        6'b100010: begin op = VAESK1; vd_src = 1'b0; end
        6'b101010: op = VAESK2;
        6'b101100: begin op = VGHSH;   has_vs1 = 1'b1; end
        6'b101101: begin op = VSHA2MS; has_vs1 = 1'b1; end
        6'b101110: begin op = VSHA2CH; has_vs1 = 1'b1; end
        6'b101111: begin op = VSHA2CL; has_vs1 = 1'b1; end
        6'b100000: begin op = VSM3ME;  has_vs1 = 1'b1; vd_src = 1'b0; egs8 = 1'b1; end
        6'b101011: begin op = VSM3C;   egs8 = 1'b1; end
        6'b100001: begin op = VSM4K;   vd_src = 1'b0; end
        default:   found = 1'b0;
      endcase
    end
    if (!found) begin
      has_vs1 = 1'b0;
      vs_form = 1'b0;
      vd_src  = 1'b0;
      egs8    = 1'b0;
    end
  end

  assign frac   = vlmul_i[2];
  assign em     = frac ? 4'd1 : (4'd1 << vlmul_i[1:0]);
  assign sew_ok = ((op == VSHA2CH) || (op == VSHA2CL) || (op == VSHA2MS)) ?
                    ((vsew_i == 3'(EW32)) || (vsew_i == 3'(EW64))) : (vsew_i == 3'(EW32));

  always_comb begin
    vl_f  = egs8 ? (vl_i & 9'h1F8) : (vl_i & 9'h1FC);
    vs_f  = egs8 ? (vstart_i & 9'h1F8) : (vstart_i & 9'h1FC);
    nelem = (vl_f > vs_f) ? (vl_f - vs_f) : 9'd0;
    b0    = 13'(vs_f) << vsew_i;
    bend  = 13'(vl_f) << vsew_i;
    m0_w  = b0 >> 5;
    m1_w  = (bend - 13'd1) >> 5;
  end

  // argB==32 B (SHA2 SEW64, SM3) needs a whole register: fractional LMUL is degenerate
  logic arg32;
  assign arg32      = egs8 || (vsew_i == 3'(EW64));
  assign degenerate = (nelem == 9'd0) || !sew_ok || (arg32 && frac) || (m1_w >= 13'(em));

  always_comb begin
    ctl_o          = '0;
    ctl_o.unk      = !found;
    ctl_o.bypass   = !found || degenerate;
    ctl_o.op       = op;
    ctl_o.has_vs1  = found && has_vs1;
    ctl_o.vs_form  = found && vs_form;
    ctl_o.vd_src   = found && vd_src;
    ctl_o.vsew     = vew_e'(vsew_i);
    ctl_o.vd       = insn[11:7];
    ctl_o.vs2      = insn[24:20];
    ctl_o.vs1      = insn[19:15];
    ctl_o.scalar   = {3'b000, insn[19:15]};
    ctl_o.nelem    = nelem;
    ctl_o.vstart_f = vs_f;
    ctl_o.em       = em;
    if (ctl_o.bypass) begin
      ctl_o.m0 = em;
      ctl_o.m1 = em - 4'd1;
      ctl_o.nb = 4'd0;
    end else begin
      ctl_o.m0 = m0_w[3:0];
      ctl_o.m1 = m1_w[3:0];
      ctl_o.nb = m1_w[3:0] - m0_w[3:0] + 4'd1;
    end
  end

endmodule
