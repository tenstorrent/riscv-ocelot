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
  File Name: tt_crypto_wb_seq.sv
  Description: S_WB: walks the head op member by member, merges old vd under unit byte strobes, drives the Writeback beat register.
 */

`include "tt_cii_caracal_pkg.svh"

module tt_crypto_wb_seq
  import crypto_pkg::*;
  import tt_cii_caracal_pkg::*;
(
  input  logic                         clk,
  input  logic                         reset_n,

  input  logic [NrVInsn-1:0]           live_i,
  input  cry_ctl_t [NrVInsn-1:0]       ctl_i,
  input  cii_caracal_tag_t [NrVInsn-1:0] tag_i,

  input  logic                         ring_valid_i,
  input  logic [VLEN-1:0]              ring_data_i,
  output logic                         ring_pop_o,

  input  logic                         rb_valid_i,
  input  logic [VLEN-1:0]              rb_data_i,
  input  logic [VLENB-1:0]             rb_be_i,
  input  vid_t                         rb_slot_i,
  input  logic [2:0]                   rb_member_i,
  output logic                         rb_pop_o,

  input  logic                         wb_credit_i,
  output logic                         wb_valid_o,
  output cii_caracal_result_t          wb_beat_o,

  output logic                         free_o,
  output vid_t                         free_slot_o
);

  vid_t       wh;
  logic [3:0] wm;
  cry_ctl_t   h_ctl;
  logic       touched, last_m, can_go, wb_load;
  logic [VLEN-1:0] merged;
  logic [$clog2(CII_N_WB_CREDITS+1)-1:0] wb_credit_cnt;

  assign h_ctl   = ctl_i[wh];
  assign touched = !h_ctl.bypass && (wm >= h_ctl.m0) && (wm <= h_ctl.m1);
  assign last_m  = (wm == (h_ctl.em - 4'd1));
  assign can_go  = live_i[wh] && ring_valid_i && (!touched || rb_valid_i) &&
                   (wb_credit_cnt != '0);
  assign wb_load = can_go;

  always_comb begin
    for (int b = 0; b < VLENB; b++) begin
      merged[8*b +: 8] = (touched && rb_be_i[b]) ? rb_data_i[8*b +: 8] : ring_data_i[8*b +: 8];
    end
  end

  assign ring_pop_o  = wb_load;
  assign rb_pop_o    = wb_load && touched;
  assign free_o      = wb_load && last_m;
  assign free_slot_o = wh;

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      wh         <= '0;
      wm         <= '0;
      wb_valid_o <= 1'b0;
      wb_beat_o  <= '0;
    end else begin
      wb_valid_o <= wb_load;
      if (wb_load) begin
        wb_beat_o.inst_tag               <= tag_i[wh];
        wb_beat_o.wb_data                <= merged;
        wb_beat_o.wb_dst_offset          <= wm[CII_MEMBER_W-1:0];
        wb_beat_o.wb_wr_en               <= 1'b1;
        wb_beat_o.wb_status.last         <= last_m;
        wb_beat_o.wb_status.dst_kind     <= 2'(CII_DST_VEC);
        wb_beat_o.wb_status.vxsat        <= 1'b0;
        wb_beat_o.wb_status.fflags       <= 5'd0;
        if (last_m) begin
          wm <= '0;
          wh <= wh + 1'b1;
        end else begin
          wm <= wm + 4'd1;
        end
      end
    end
  end

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      wb_credit_cnt <= CII_N_WB_CREDITS;
    end else begin
      if (wb_credit_i && !wb_load && wb_credit_cnt != CII_N_WB_CREDITS)
        wb_credit_cnt <= wb_credit_cnt + 1'b1;
      else if (!wb_credit_i && wb_load)
        wb_credit_cnt <= wb_credit_cnt - 1'b1;
    end
  end

endmodule
