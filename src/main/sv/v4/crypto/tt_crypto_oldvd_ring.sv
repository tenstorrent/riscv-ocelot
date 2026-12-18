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
  File Name: tt_crypto_oldvd_ring.sv
  Description: Old-vd member FIFO (natural layout, request order) feeding the S_WB merge.
 */

module tt_crypto_oldvd_ring
  import crypto_pkg::*;
#(
  parameter int unsigned RING_DEPTH = 4
) (
  input  logic            clk,
  input  logic            reset_n,
  input  logic            push_i,
  input  logic [VLEN-1:0] push_data_i,
  output logic            ready_o,
  input  logic            pop_i,
  output logic            valid_o,
  output logic [VLEN-1:0] head_data_o
);

  logic full, empty;

  fifo_v3 #(
    .FALL_THROUGH (1'b0),
    .DEPTH        (RING_DEPTH),
    .DATA_WIDTH   (VLEN)
  ) u_fifo (
    .clk_i      (clk),
    .rst_ni     (reset_n),
    .flush_i    (1'b0),
    .testmode_i (1'b0),
    .full_o     (full),
    .empty_o    (empty),
    .usage_o    (),
    .data_i     (push_data_i),
    .push_i     (push_i),
    .data_o     (head_data_o),
    .pop_i      (pop_i)
  );

  assign ready_o = !full;
  assign valid_o = !empty;

endmodule
