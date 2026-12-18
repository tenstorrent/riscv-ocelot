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
  File Name: tt_crypto_steer.sv
  Description: S_DRAIN: delivers returned Src-Data beats to the unit operand registers and the old-vd ring in request order.
 */

module tt_crypto_steer
  import crypto_pkg::*;
(
  input  logic                         clk,
  input  logic                         reset_n,

  input  logic                         dat_empty_i,
  input  logic [2:0][VLEN-1:0]         dat_data_i,
  output logic                         dat_pop_o,
  input  logic                         ord_empty_i,
  input  cry_ord_t                     ord_data_i,
  output logic                         ord_pop_o,

  input  vew_e [NrVInsn-1:0]           slot_vsew_i,
  input  logic [NrVInsn-1:0]           slot_vs_form_i,

  output elen_t [NR_LANES-1:0][2:0]    opnd_data_o,
  output logic  [NR_LANES-1:0][2:0]    opnd_valid_o,
  input  logic  [NR_LANES-1:0][2:0]    opnd_ready_i,

  output logic                         ring_push_o,
  output logic [VLEN-1:0]              ring_data_o,
  input  logic                         ring_ready_i,

  output logic                         beat_done_o
);

  `include "tt_crypto_lane_perm.svh"

  logic       dq_valid;
  logic [2:0] dq_pend;
  cry_ord_t   dq_meta;
  logic       dq_done;

  logic [2:0] is_vs2, is_vs1, is_vdm;
  logic [2:0] fire;
  logic [2:0] vdm_first;
  logic       sel_vs2, sel_vs1, sel_vdm, vdm_to_unit;
  logic [VLEN-1:0] vs2_nat, vs1_nat, vdm_nat;
  logic [2:0] cur_vsew;
  logic       cur_vsform;
  logic       v_vs2, v_vs1, v_vd;

  assign cur_vsew   = 3'(slot_vsew_i[dq_meta.slot]);
  assign cur_vsform = slot_vs_form_i[dq_meta.slot];

  always_comb begin
    for (int i = 0; i < 3; i++) begin
      is_vs2[i] = dq_valid && dq_pend[i] && (dq_meta.kind[i] == CK_VS2);
      is_vs1[i] = dq_valid && dq_pend[i] && (dq_meta.kind[i] == CK_VS1);
      is_vdm[i] = dq_valid && dq_pend[i] && (dq_meta.kind[i] == CK_VDM);
    end
    vdm_first = is_vdm & (~is_vdm + 3'd1);
    sel_vs2 = |is_vs2;
    sel_vs1 = |is_vs1;
    sel_vdm = |is_vdm;
    vs2_nat = '0;
    vs1_nat = '0;
    vdm_nat = '0;
    vdm_to_unit = 1'b0;
    for (int i = 0; i < 3; i++) begin
      if (is_vs2[i])    vs2_nat = dat_data_i[i];
      if (is_vs1[i])    vs1_nat = dat_data_i[i];
      if (vdm_first[i]) begin
        vdm_nat     = dat_data_i[i];
        vdm_to_unit = dq_meta.to_unit[i];
      end
    end
    if (cur_vsform) vs2_nat = {vs2_nat[127:0], vs2_nat[127:0]};

    v_vs2 = sel_vs2;
    v_vs1 = sel_vs1;
    v_vd  = sel_vdm && vdm_to_unit && ring_ready_i;

    fire = '0;
    for (int i = 0; i < 3; i++) begin
      fire[i] = (is_vs2[i] && opnd_ready_i[0][0]) ||
                (is_vs1[i] && opnd_ready_i[0][2]) ||
                (vdm_first[i] && ring_ready_i && (!vdm_to_unit || opnd_ready_i[0][1]));
    end
  end

  assign ring_push_o = |(fire & is_vdm);
  assign ring_data_o = vdm_nat;

  logic [NR_LANES-1:0][ELEN-1:0] ln_vs2, ln_vd, ln_vs1;

  always_comb begin
    ln_vs2 = cry_nat2lane(cur_vsew, vs2_nat);
    ln_vd  = cry_nat2lane(cur_vsew, vdm_nat);
    ln_vs1 = cry_nat2lane(cur_vsew, vs1_nat);
    for (int l = 0; l < NR_LANES; l++) begin
      opnd_data_o[l][0]  = ln_vs2[l];
      opnd_data_o[l][1]  = ln_vd[l];
      opnd_data_o[l][2]  = ln_vs1[l];
      opnd_valid_o[l][0] = v_vs2;
      opnd_valid_o[l][1] = v_vd;
      opnd_valid_o[l][2] = v_vs1;
    end
  end

  assign dq_done   = dq_valid && ((dq_pend & ~fire) == 3'b000);
  assign dat_pop_o = !dat_empty_i && !ord_empty_i && (!dq_valid || dq_done);
  assign ord_pop_o = dat_pop_o;
  assign beat_done_o = dq_done;

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      dq_valid <= 1'b0;
      dq_pend  <= '0;
      dq_meta  <= '0;
    end else begin
      if (dat_pop_o) begin
        dq_valid <= 1'b1;
        dq_meta  <= ord_data_i;
        for (int i = 0; i < 3; i++) dq_pend[i] <= (ord_data_i.kind[i] != CK_NONE);
      end else begin
        dq_pend <= dq_pend & ~fire;
        if (dq_done) dq_valid <= 1'b0;
      end
    end
  end

endmodule
