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
  File Name: tt_crypto_cii_wrapper_top.sv
  Description: HXI port-1 crypto coprocessor wrapper: TT-CII front end around the vendored Marian crypto_unit (spec crypto-hxi.rst).
 */

`include "tt_cii_caracal_pkg.svh"

module tt_crypto_cii_wrapper_top
  import tt_cii_caracal_pkg::*;
#(
  parameter VLEN        = 256,
  parameter bit ENABLE_ZVKB = 1'b0,
  parameter int RING_DEPTH  = 4
) (
  input  logic clk,
  input  logic reset_n,

  tt_cii_interface.coprocessor cii_intf,

  output logic              debug_wb_vec_valid,
  output logic [VLEN*8-1:0] debug_wb_vec_wdata,
  output logic [7:0]        debug_wb_vec_wmask
);

  localparam int unsigned NSLOT   = crypto_pkg::NrVInsn;
  localparam int unsigned SLOT_W  = $clog2(NSLOT);
  localparam int unsigned RING_D  = RING_DEPTH;

  if (VLEN != CII_VLEN) begin : g_vlen_check
    $error("tt_crypto_cii_wrapper_top: VLEN (%0d) must equal CII_VLEN (%0d)", VLEN, CII_VLEN);
  end

  // ---------------- S_FETCH ----------------
  type(cii_intf.iss_data) iss_fifo_data;
  type(cii_intf.dat_data) dat_fifo_data;
  logic iss_fifo_empty, dat_fifo_empty;

  logic                 f_valid;
  logic                 fetch_iss_pop, fetch_fire;

  // ---------------- S_DEC ----------------
  crypto_pkg::cry_ctl_t dec_ctl;
  logic                 d_valid;
  cii_caracal_tag_t     d_tag;
  crypto_pkg::cry_ctl_t d_ctl;
  logic                 d_fire, ld_ready, ld_valid;

  // ---------------- op table ----------------
  crypto_pkg::cry_ctl_t [NSLOT-1:0] otab_ctl;
  cii_caracal_tag_t     [NSLOT-1:0] otab_tag;
  logic                 [NSLOT-1:0] otab_live;
  crypto_pkg::vew_e     [NSLOT-1:0] slot_vsew;
  logic                 [NSLOT-1:0] slot_vs_form;
  logic [SLOT_W-1:0]    alloc_ptr;
  logic [$clog2(NSLOT+1)-1:0] inflight;
  logic                 free_en;
  logic [SLOT_W-1:0]    free_slot;

  // ---------------- S_REQ ----------------
  logic                 req_valid;
  cii_caracal_src_req_t [3:0] req_lane;
  logic                 ord_push, ord_pop, ord_empty, ord_full;
  crypto_pkg::cry_ord_t ord_push_data, ord_head;
  logic                 beat_done;

  // ---------------- S_DRAIN ----------------
  logic                 dat_pop;
  logic [2:0][VLEN-1:0] dat_lane;
  crypto_pkg::elen_t [crypto_pkg::NR_LANES-1:0][2:0] opnd_data;
  logic              [crypto_pkg::NR_LANES-1:0][2:0] opnd_valid, opnd_ready;
  logic                 ring_push, ring_ready, ring_valid, ring_pop;
  logic [VLEN-1:0]      ring_wdata, ring_head;

  // ---------------- S_EX ----------------
  logic                 pe_req_valid, pe_req_ready;
  logic [SLOT_W-1:0]    pe_slot;
  crypto_pkg::pe_req_t  pe_req;
  crypto_pkg::pe_resp_t pe_resp;
  logic [crypto_pkg::NR_LANES-1:0]                           res_req, res_gnt;
  crypto_pkg::vid_t [crypto_pkg::NR_LANES-1:0]               res_id;
  logic [crypto_pkg::NR_LANES-1:0][5:0]                      res_addr;
  crypto_pkg::elen_t [crypto_pkg::NR_LANES-1:0]              res_wdata;
  logic [crypto_pkg::NR_LANES-1:0][crypto_pkg::ELENB-1:0]    res_be;

  // ---------------- S_WB ----------------
  logic                 rb_valid, rb_pop;
  logic [VLEN-1:0]      rb_data;
  logic [crypto_pkg::VLENB-1:0] rb_be;
  crypto_pkg::vid_t     rb_slot;
  logic [2:0]           rb_member;
  logic                 wb_valid;
  cii_caracal_result_t  wb_beat;

  for (genvar s = 0; s < NSLOT; s++) begin : g_slot_views
    assign slot_vsew[s]    = otab_ctl[s].vsew;
    assign slot_vs_form[s] = otab_ctl[s].vs_form;
  end

  // ---------------- input FIFOs ----------------
  tt_cii_fifo #(
    .T     (type(cii_intf.iss_data)),
    .DEPTH (CII_N_ISS_CREDITS)
  ) u_iss_fifo (
    .clk       (clk),
    .rst_n     (reset_n),
    .push      (cii_intf.iss_valid),
    .push_data (cii_intf.iss_data),
    .pop       (fetch_iss_pop),
    .pop_data  (iss_fifo_data),
    .full      (),
    .empty     (iss_fifo_empty)
  );

  tt_cii_fifo #(
    .T     (type(cii_intf.dat_data)),
    .DEPTH (CII_N_DAT_CREDITS)
  ) u_dat_fifo (
    .clk       (clk),
    .rst_n     (reset_n),
    .push      (cii_intf.dat_valid),
    .push_data (cii_intf.dat_data),
    .pop       (dat_pop),
    .pop_data  (dat_fifo_data),
    .full      (),
    .empty     (dat_fifo_empty)
  );

  // ---------------- S_FETCH ----------------
  assign fetch_fire    = f_valid && (!d_valid || d_fire);
  assign fetch_iss_pop = !iss_fifo_empty && (!f_valid || fetch_fire);
  assign cii_intf.iss_credit = fetch_iss_pop;

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n)                f_valid <= 1'b0;
    else if (fetch_iss_pop)      f_valid <= 1'b1;
    else if (fetch_fire)         f_valid <= 1'b0;
  end

  // ---------------- S_DEC ----------------
  tt_crypto_decode u_dec (
    .insn     (iss_fifo_data[0].instr.insn),
    .vsew_i   (iss_fifo_data[0].instr.vtype.vsew),
    .vlmul_i  (iss_fifo_data[0].instr.vtype.vlmul),
    .vl_i     (iss_fifo_data[0].instr.vl),
    .vstart_i (iss_fifo_data[0].instr.vstart),
    .ctl_o    (dec_ctl)
  );

  assign ld_valid = d_valid && (inflight != ($clog2(NSLOT+1))'(NSLOT));
  assign d_fire   = ld_valid && ld_ready;

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      d_valid <= 1'b0;
      d_tag   <= '0;
      d_ctl   <= '0;
    end else begin
      if (fetch_fire) begin
        d_valid <= 1'b1;
        d_tag   <= iss_fifo_data[0].tag;
        d_ctl   <= dec_ctl;
      end else if (d_fire) begin
        d_valid <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      alloc_ptr <= '0;
      inflight  <= '0;
      otab_live <= '0;
      otab_ctl  <= '0;
      otab_tag  <= '0;
    end else begin
      if (d_fire) begin
        otab_ctl[alloc_ptr]  <= d_ctl;
        otab_tag[alloc_ptr]  <= d_tag;
        otab_live[alloc_ptr] <= 1'b1;
        alloc_ptr            <= alloc_ptr + 1'b1;
      end
      if (free_en) otab_live[free_slot] <= 1'b0;
      if (d_fire && !free_en)      inflight <= inflight + 1'b1;
      else if (!d_fire && free_en) inflight <= inflight - 1'b1;
    end
  end

  // ---------------- S_REQ ----------------
  tt_crypto_req_seq u_req (
    .clk          (clk),
    .reset_n      (reset_n),
    .ld_valid     (ld_valid),
    .ld_ready     (ld_ready),
    .ld_slot      (alloc_ptr),
    .ld_tag       (d_tag),
    .ld_ctl       (d_ctl),
    .req_credit_i (cii_intf.req_credit),
    .beat_done_i  (beat_done),
    .req_valid_o  (req_valid),
    .req_data_o   (req_lane),
    .ord_push_o   (ord_push),
    .ord_data_o   (ord_push_data)
  );

  assign cii_intf.req_valid = req_valid;
  for (genvar i = 0; i < CII_NUM_SRC_REQ; i++) begin : g_req_lane
    assign cii_intf.req_data[i] = req_lane[i];
  end

  fifo_v3 #(
    .FALL_THROUGH (1'b0),
    .DEPTH        (CII_N_DAT_CREDITS),
    .dtype        (crypto_pkg::cry_ord_t)
  ) u_ord_fifo (
    .clk_i      (clk),
    .rst_ni     (reset_n),
    .flush_i    (1'b0),
    .testmode_i (1'b0),
    .full_o     (ord_full),
    .empty_o    (ord_empty),
    .usage_o    (),
    .data_i     (ord_push_data),
    .push_i     (ord_push),
    .data_o     (ord_head),
    .pop_i      (ord_pop)
  );

  // ---------------- S_DRAIN ----------------
  for (genvar i = 0; i < 3; i++) begin : g_dat_lane
    assign dat_lane[i] = dat_fifo_data[i].rsp_dat;
  end

  tt_crypto_steer u_steer (
    .clk          (clk),
    .reset_n      (reset_n),
    .dat_empty_i  (dat_fifo_empty),
    .dat_data_i   (dat_lane),
    .dat_pop_o    (dat_pop),
    .ord_empty_i  (ord_empty),
    .ord_data_i   (ord_head),
    .ord_pop_o    (ord_pop),
    .slot_vsew_i  (slot_vsew),
    .slot_vs_form_i (slot_vs_form),
    .opnd_data_o  (opnd_data),
    .opnd_valid_o (opnd_valid),
    .opnd_ready_i (opnd_ready),
    .ring_push_o  (ring_push),
    .ring_data_o  (ring_wdata),
    .ring_ready_i (ring_ready),
    .beat_done_o  (beat_done)
  );

  assign cii_intf.dat_credit = dat_pop;

  // ---------------- S_EX ----------------
  tt_crypto_pe_push u_push (
    .clk            (clk),
    .reset_n        (reset_n),
    .enq_i          (d_fire && !d_ctl.bypass),
    .enq_slot_i     (alloc_ptr),
    .pe_req_valid_o (pe_req_valid),
    .pe_slot_o      (pe_slot)
  );

  always_comb begin
    pe_req           = '0;
    pe_req.id        = crypto_pkg::vid_t'(pe_slot);
    pe_req.vfu       = crypto_pkg::VFU_CryptoUnit;
    pe_req.op        = otab_ctl[pe_slot].op;
    pe_req.vs1       = otab_ctl[pe_slot].vs1;
    pe_req.vs2       = otab_ctl[pe_slot].vs2;
    pe_req.vd        = otab_ctl[pe_slot].vd;
    pe_req.scalar_op = crypto_pkg::elen_t'(otab_ctl[pe_slot].scalar);
    pe_req.vl        = otab_ctl[pe_slot].nelem;
    pe_req.vstart    = otab_ctl[pe_slot].vstart_f;
    pe_req.vtype.vsew = otab_ctl[pe_slot].vsew;
  end

  crypto_unit #(
    .NrLanes (crypto_pkg::NR_LANES),
    .vaddr_t (logic [5:0])
  ) u_unit (
    .clk_i                     (clk),
    .rst_ni                    (reset_n),
    .pe_req_i                  (pe_req),
    .pe_req_valid_i            (pe_req_valid),
    .pe_vinsn_running_i        ('0),
    .pe_req_ready_o            (pe_req_ready),
    .pe_resp_o                 (pe_resp),
    .crypto_operand_i          (opnd_data),
    .crypto_operand_valid_i    (opnd_valid),
    .crypto_operand_ready_o    (opnd_ready),
    .crypto_result_req_o       (res_req),
    .crypto_result_id_o        (res_id),
    .crypto_result_addr_o      (res_addr),
    .crypto_result_wdata_o     (res_wdata),
    .crypto_result_be_o        (res_be),
    .crypto_result_gnt_i       (res_gnt),
    .crypto_result_final_gnt_i ('0)
  );

  // ---------------- S_WB ----------------
  tt_crypto_oldvd_ring #(.RING_DEPTH(RING_D)) u_ring (
    .clk         (clk),
    .reset_n     (reset_n),
    .push_i      (ring_push),
    .push_data_i (ring_wdata),
    .ready_o     (ring_ready),
    .pop_i       (ring_pop),
    .valid_o     (ring_valid),
    .head_data_o (ring_head)
  );

  tt_crypto_rbuf u_rbuf (
    .clk        (clk),
    .reset_n    (reset_n),
    .res_req_i  (res_req),
    .res_id_i   (res_id),
    .res_addr_i (res_addr),
    .res_wdata_i(res_wdata),
    .res_be_i   (res_be),
    .res_gnt_o  (res_gnt),
    .res_vd_i   (otab_ctl[res_id[0]].vd),
    .res_vsew_i (otab_ctl[res_id[0]].vsew),
    .pop_i      (rb_pop),
    .valid_o    (rb_valid),
    .data_o     (rb_data),
    .be_o       (rb_be),
    .slot_o     (rb_slot),
    .member_o   (rb_member)
  );

  tt_crypto_wb_seq u_wb (
    .clk          (clk),
    .reset_n      (reset_n),
    .live_i       (otab_live),
    .ctl_i        (otab_ctl),
    .tag_i        (otab_tag),
    .ring_valid_i (ring_valid),
    .ring_data_i  (ring_head),
    .ring_pop_o   (ring_pop),
    .rb_valid_i   (rb_valid),
    .rb_data_i    (rb_data),
    .rb_be_i      (rb_be),
    .rb_slot_i    (rb_slot),
    .rb_member_i  (rb_member),
    .rb_pop_o     (rb_pop),
    .wb_credit_i  (cii_intf.wb_credit),
    .wb_valid_o   (wb_valid),
    .wb_beat_o    (wb_beat),
    .free_o       (free_en),
    .free_slot_o  (free_slot)
  );

  assign cii_intf.wb_valid   = wb_valid;
  assign cii_intf.wb_data[0] = wb_beat;

  assign debug_wb_vec_valid = wb_valid && wb_beat.wb_wr_en;
  assign debug_wb_vec_wdata = {{(VLEN*8-VLEN){1'b0}}, wb_beat.wb_data};
  assign debug_wb_vec_wmask = 8'h01;

`ifndef SYNTHESIS
  always_ff @(posedge clk) begin
    if (reset_n && d_fire && d_ctl.unk)
      $error("tt_crypto_cii_wrapper_top: unrecognized crypto op tag=%0d (ENABLE_ZVKB=%0d), old-vd copy",
             d_tag, ENABLE_ZVKB);
  end
`endif

`ifdef CRYPTO_ASSERTS
  ap_pe_ready: assert property (@(posedge clk) disable iff (!reset_n)
    pe_req_valid |-> pe_req_ready)
    else $error("crypto wrapper: pe_req pushed while the unit PE FIFO is full");
  for (genvar s = 0; s < NSLOT; s++) begin : g_done_live
    ap_done_live: assert property (@(posedge clk) disable iff (!reset_n)
      pe_resp.vinsn_done[s] |-> otab_live[s])
      else $error("crypto wrapper: vinsn_done for a slot that is not live");
  end
  ap_inflight: assert property (@(posedge clk) disable iff (!reset_n)
    inflight <= ($clog2(NSLOT+1))'(NSLOT))
    else $error("crypto wrapper: inflight exceeds slot count");
`endif

endmodule
