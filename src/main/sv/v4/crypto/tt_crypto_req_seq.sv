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
  File Name: tt_crypto_req_seq.sv
  Description: S_REQ: walks the Src-Request program of one op, one beat per cycle, with credit and outstanding bounds.
 */

`include "tt_cii_caracal_pkg.svh"

module tt_crypto_req_seq
  import crypto_pkg::*;
  import tt_cii_caracal_pkg::*;
(
  input  logic                    clk,
  input  logic                    reset_n,

  input  logic                    ld_valid,
  output logic                    ld_ready,
  input  logic [$clog2(NrVInsn)-1:0] ld_slot,
  input  cii_caracal_tag_t        ld_tag,
  input  cry_ctl_t                ld_ctl,

  input  logic                    req_credit_i,
  input  logic                    beat_done_i,
  output logic                    req_valid_o,
  output cii_caracal_src_req_t [3:0] req_data_o,
  output logic                    ord_push_o,
  output cry_ord_t                ord_data_o
);

  localparam int unsigned OUTSTANDING_MAX = CII_N_DAT_CREDITS;

  logic                       q_valid;
  logic [$clog2(NrVInsn)-1:0] q_slot;
  cii_caracal_tag_t           q_tag;
  cry_ctl_t                   q_ctl;
  logic [1:0]                 q_phase;
  logic [3:0]                 q_mp, q_j;

  logic [$clog2(CII_N_REQ_CREDITS+1)-1:0] req_credit_cnt;
  logic [$clog2(OUTSTANDING_MAX+1)-1:0]   outstanding;

  localparam logic [1:0] PH_A = 2'd0, PH_B = 2'd1, PH_C = 2'd2;

  logic req_send, is_last;
  logic a_more, c_more, post_b_c;

  assign req_send = q_valid && (req_credit_cnt != '0) && (outstanding != OUTSTANDING_MAX);

  assign a_more   = (q_mp + 4'd3) < q_ctl.m0;
  assign c_more   = (q_mp + 4'd3) < q_ctl.em;
  assign post_b_c = (q_ctl.m1 + 4'd1) < q_ctl.em;

  always_comb begin
    unique case (q_phase)
      PH_A:    is_last = !a_more && (q_ctl.nb == 4'd0) && !post_b_c;
      PH_B:    is_last = ((q_j + 4'd1) >= q_ctl.nb) && !post_b_c;
      default: is_last = !c_more;
    endcase
  end

  assign ld_ready = !q_valid || (req_send && is_last);

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      q_valid <= 1'b0;
      q_slot  <= '0;
      q_tag   <= '0;
      q_ctl   <= '0;
      q_phase <= PH_A;
      q_mp    <= '0;
      q_j     <= '0;
    end else begin
      if (ld_valid && ld_ready) begin
        q_valid <= 1'b1;
        q_slot  <= ld_slot;
        q_tag   <= ld_tag;
        q_ctl   <= ld_ctl;
        q_j     <= '0;
        if (ld_ctl.m0 != 4'd0) begin
          q_phase <= PH_A;
          q_mp    <= '0;
        end else if (ld_ctl.nb != 4'd0) begin
          q_phase <= PH_B;
          q_mp    <= '0;
        end else begin
          q_phase <= PH_C;
          q_mp    <= ld_ctl.m1 + 4'd1;
        end
      end else if (req_send) begin
        if (is_last) begin
          q_valid <= 1'b0;
        end else begin
          unique case (q_phase)
            PH_A: begin
              if (a_more) q_mp <= q_mp + 4'd3;
              else if (q_ctl.nb != 4'd0) begin q_phase <= PH_B; q_j <= '0; end
              else begin q_phase <= PH_C; q_mp <= q_ctl.m1 + 4'd1; end
            end
            PH_B: begin
              if ((q_j + 4'd1) < q_ctl.nb) q_j <= q_j + 4'd1;
              else begin q_phase <= PH_C; q_mp <= q_ctl.m1 + 4'd1; end
            end
            default: q_mp <= q_mp + 4'd3;
          endcase
        end
      end
    end
  end

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      req_credit_cnt <= CII_N_REQ_CREDITS;
      outstanding    <= '0;
    end else begin
      if (req_credit_i && !req_send && req_credit_cnt != CII_N_REQ_CREDITS)
        req_credit_cnt <= req_credit_cnt + 1'b1;
      else if (!req_credit_i && req_send)
        req_credit_cnt <= req_credit_cnt - 1'b1;

      if (req_send && !beat_done_i)      outstanding <= outstanding + 1'b1;
      else if (!req_send && beat_done_i) outstanding <= outstanding - 1'b1;
    end
  end

  always_comb begin
    logic [3:0] mem;
    logic [3:0] lim;
    req_data_o = '0;
    ord_data_o = '0;
    ord_data_o.slot = q_slot;
    for (int i = 0; i < 4; i++) begin
      req_data_o[i].tag            = q_tag;
      req_data_o[i].rsp_src_id     = 3'(CII_SRC_NONE);
      req_data_o[i].rsp_src_offset = '0;
    end
    if (q_phase == PH_B) begin
      mem = q_ctl.m0 + q_j;
      if (!q_ctl.vs_form || (q_j == 4'd0)) begin
        req_data_o[0].rsp_src_id     = 3'(CII_SRC_VS2);
        req_data_o[0].rsp_src_offset = q_ctl.vs_form ? '0 : mem[CII_MEMBER_W-1:0];
        ord_data_o.kind[0]           = CK_VS2;
      end
      req_data_o[1].rsp_src_id     = 3'(CII_SRC_STALE_VD);
      req_data_o[1].rsp_src_offset = mem[CII_MEMBER_W-1:0];
      ord_data_o.kind[1]           = CK_VDM;
      ord_data_o.to_unit[1]        = q_ctl.vd_src;
      if (q_ctl.has_vs1) begin
        req_data_o[2].rsp_src_id     = 3'(CII_SRC_VS1);
        req_data_o[2].rsp_src_offset = mem[CII_MEMBER_W-1:0];
        ord_data_o.kind[2]           = CK_VS1;
      end
    end else begin
      lim = (q_phase == PH_A) ? q_ctl.m0 : q_ctl.em;
      for (int i = 0; i < 3; i++) begin
        mem = q_mp + 4'(i);
        if (mem < lim) begin
          req_data_o[i].rsp_src_id     = 3'(CII_SRC_STALE_VD);
          req_data_o[i].rsp_src_offset = mem[CII_MEMBER_W-1:0];
          ord_data_o.kind[i]           = CK_VDM;
        end
      end
    end
  end

  assign req_valid_o = req_send;
  assign ord_push_o  = req_send;

endmodule
