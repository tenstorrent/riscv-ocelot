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
  File Name: tt_crypto_rbuf.sv
  Description: Single-entry capture of a unit result beat, converted lane layout to natural layout.
 */

module tt_crypto_rbuf
  import crypto_pkg::*;
(
  input  logic                          clk,
  input  logic                          reset_n,

  input  logic [NR_LANES-1:0]           res_req_i,
  input  vid_t [NR_LANES-1:0]           res_id_i,
  input  logic [NR_LANES-1:0][5:0]      res_addr_i,
  input  elen_t [NR_LANES-1:0]          res_wdata_i,
  input  logic [NR_LANES-1:0][ELENB-1:0] res_be_i,
  output logic [NR_LANES-1:0]           res_gnt_o,

  input  logic [4:0]                    res_vd_i,
  input  vew_e                          res_vsew_i,

  input  logic                          pop_i,
  output logic                          valid_o,
  output logic [VLEN-1:0]               data_o,
  output logic [VLENB-1:0]              be_o,
  output vid_t                          slot_o,
  output logic [2:0]                    member_o
);

  `include "tt_crypto_lane_perm.svh"

  logic       rb_valid;
  logic [5:0] member_w;

  assign res_gnt_o = {NR_LANES{!rb_valid}};
  assign member_w  = res_addr_i[0] - {1'b0, res_vd_i};

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      rb_valid <= 1'b0;
      data_o   <= '0;
      be_o     <= '0;
      slot_o   <= '0;
      member_o <= '0;
    end else begin
      if (res_req_i[0] && !rb_valid) begin
        rb_valid <= 1'b1;
        data_o   <= cry_lane2nat(3'(res_vsew_i), res_wdata_i);
        be_o     <= cry_lane2nat_be(3'(res_vsew_i), res_be_i);
        slot_o   <= res_id_i[0];
        member_o <= member_w[2:0];
      end else if (pop_i) begin
        rb_valid <= 1'b0;
      end
    end
  end

  assign valid_o = rb_valid;

endmodule
