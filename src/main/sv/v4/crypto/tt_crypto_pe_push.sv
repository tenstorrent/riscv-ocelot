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
  File Name: tt_crypto_pe_push.sv
  Description: S_EX: turns queued slots into one-cycle-high pe_req pulses with a low cycle between pushes.
 */

module tt_crypto_pe_push
  import crypto_pkg::*;
(
  input  logic                         clk,
  input  logic                         reset_n,
  input  logic                         enq_i,
  input  logic [$clog2(NrVInsn)-1:0]   enq_slot_i,
  output logic                         pe_req_valid_o,
  output logic [$clog2(NrVInsn)-1:0]   pe_slot_o
);

  logic [$clog2(NrVInsn)-1:0] q_head;
  logic                       q_empty, q_full, do_pop;

  fifo_v3 #(
    .FALL_THROUGH (1'b0),
    .DEPTH        (NrVInsn),
    .DATA_WIDTH   ($clog2(NrVInsn))
  ) u_pushq (
    .clk_i      (clk),
    .rst_ni     (reset_n),
    .flush_i    (1'b0),
    .testmode_i (1'b0),
    .full_o     (q_full),
    .empty_o    (q_empty),
    .usage_o    (),
    .data_i     (enq_slot_i),
    .push_i     (enq_i),
    .data_o     (q_head),
    .pop_i      (do_pop)
  );

  assign do_pop = !q_empty && !pe_req_valid_o;

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      pe_req_valid_o <= 1'b0;
      pe_slot_o      <= '0;
    end else begin
      pe_req_valid_o <= do_pop;
      if (do_pop) pe_slot_o <= q_head;
    end
  end

endmodule
