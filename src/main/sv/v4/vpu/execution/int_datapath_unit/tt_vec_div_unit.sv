// See LICENSE.TT for license details.
`include "briscv_defines.h"
`include "tt_briscv_pkg.svh"

// Vector division-related instruction wrapper.
// Supports: vdiv, vdivu, vrem, vremu, vfdiv, vfrdiv, vfsqrt, vfsqrt7, vfrec7
// This module is currently a placeholder that accepts all needed inputs
// but does not perform computation yet.
//
// Instruction decoding:
// - Integer div/rem: funct7[6:0] = 100000(vdivu), 100001(vdiv), 100010(vremu), 100011(vrem)
// - FP operations: funct7[6:0] = 100000(vfdiv), 100011(vfsqrt), 100100(vfsqrt7), 100101(vfrec7)
// - vs1 field used for single-operand FP instructions (vfsqrt, vfrec7, vfsqrt7)
//
// Operation types based on funct3:
// - 3'b000 (OPIVV): Integer vector-vector (vdiv.vv, vdivu.vv, vrem.vv, vremu.vv)
// - 3'b001 (OPFVV): FP vector-vector (vfdiv.vv) or single-operand FP (vfsqrt, vfrec7, vfsqrt7)
// - 3'b100 (OPIVX): Integer vector-scalar (vdiv.vx, vdivu.vx, vrem.vx, vremu.vx)
// - 3'b101 (OPFVF): FP vector-scalar (vfdiv.vf)
//
// SEW support:
// - Integer operations: SEW = 8, 16, 32, 64 bits
// - FP operations: SEW = 16, 32 bits (FP16, FP32)
//
// Current behavior (placeholder):
// - Always reports not busy
// - Never asserts result valid
// - Outputs zero data and zero exceptions
// - Passes through the provided LQ ID
module tt_vec_div_unit
#(
   parameter NUM_LANE = 2,     // lanes = VLEN/64 from parent
   parameter VLEN     = 128
)
(
   input                              i_clk,
   input                              i_reset_n,

   // Handshake and control from ID stage
   input                              i_id_vdiv_ex0_rts,
   
   // Operation type decode (from vec_autogen_s)
   input  logic                           i_idivop,    // Integer division operation flag
   input  logic                           i_fdivop,    // Floating-point division operation flag
   input  logic [tt_briscv_pkg::LQ_DEPTH_LOG2-1:0] i_ldqid,     // Load queue ID for writeback

   // Source operands - full VLEN width for flexible SEW handling
   input  logic          [VLEN-1:0]       i_src1,      // vs1/scalar/imm source (divisor)
   input  logic          [VLEN-1:0]       i_src2,      // vs2 source (dividend)
   input  logic          [VLEN-1:0]       i_src3,      // vd source (for masked ops)
   
   // Scalar register file inputs for .vx operations
   input  logic          [63:0]           i_rf_scalar,  // Integer scalar (rs1) for integer .vx ops  
   input  logic          [63:0]           i_fprf_scalar, // FP scalar (rs1) for FP .vx ops
   
   // Vector control signals
   input  logic          [VLEN-1:0]       i_vm0,       // mask register
   input  logic [1:0]                     i_sew,       // element width: 00=8b, 01=16b, 10=32b, 11=64b
   input  logic [2:0]                     i_lmul,      // length multiplier
   input  logic [7:0]                     i_vl,        // vector length
   input  logic                           i_vta,       // vector tail agnostic
   input  logic                           i_vma,       // vector mask agnostic
   
   // Instruction decode signals
   input  logic [6:0]                     i_funct7,    // instruction-specific function
   input  logic [2:0]                     i_funct3,    // operation category (000=OPIVV, 001=OPFVV, 100=OPIVX, 101=OPFVF)
   input  logic [4:0]                     i_vs1,       // vs1 field (used for single-operand FP instructions)
   input  logic                           i_vm,        // vector mask enable
   
   // Floating-point control (IEEE FP only, no fixed-point)
   input  logic [2:0]                     i_frm,       // FP rounding mode
   
   // Replay control
   input  logic [2:0]                     i_lmul_cnt,   // LMUL counter for replay

   // Outputs towards MEM/LQ (division write port)
   output logic                           o_result_valid,
   output logic          [VLEN-1:0]       o_result,
   output tt_briscv_pkg::csr_fp_exc       o_result_exc,
   output logic [tt_briscv_pkg::LQ_DEPTH_LOG2-1:0] o_result_lqid,

   // Global busy indicator for ID resource hazard checks
   output logic                           o_busy
);

   // Internal operation decode
   logic is_integer_op, is_fp_op, is_single_operand;
   logic is_div_op, is_rem_op, is_sqrt_op, is_sqrt7_op, is_rec_op;
   logic is_signed_op, is_vector_scalar;
   logic is_reverse_div_op;
   
   // Decode operation type from high-level flags and instruction fields
   always_comb begin
      // Default values
      is_integer_op = 1'b0;
      is_fp_op = 1'b0;
      is_single_operand = 1'b0;
      is_div_op = 1'b0;
      is_rem_op = 1'b0;
      is_sqrt_op = 1'b0;
      is_sqrt7_op = 1'b0;
      is_rec_op = 1'b0;
      is_signed_op = 1'b0;
      is_vector_scalar = 1'b0;
      is_reverse_div_op = 1'b0;
      // Use high-level operation flags for main categorization
      is_integer_op = i_idivop;
      is_fp_op = i_fdivop;
//      is_vector_scalar = (i_funct3 == 3'b100) || (i_funct3 == 3'b101); // OPIVX or OPFVF
      is_vector_scalar = (i_funct3 == 3'b110) || (i_funct3 == 3'b101); // OPIVX or OPFVF
      
      // Detailed operation decode based on funct7[6:1] (ignore vm bit)
      if (i_idivop) begin
         // Integer division/remainder operations
         case (i_funct7[6:1])
            6'b100000: begin // vdivu
               is_div_op = 1'b1;
               is_signed_op = 1'b0;
            end
            6'b100001: begin // vdiv
               is_div_op = 1'b1;
               is_signed_op = 1'b1;
            end
            6'b100010: begin // vremu
               is_rem_op = 1'b1;
               is_signed_op = 1'b0;
            end
            6'b100011: begin // vrem
               is_rem_op = 1'b1;
               is_signed_op = 1'b1;
            end
         endcase
      end else if (i_fdivop) begin
         // Floating-point operations
         case (i_funct7[6:1])
            6'b100000: begin // vfdiv
               is_div_op = 1'b1;
            end
            6'b100001: begin // vfrdiv
               is_div_op = 1'b1;
               is_reverse_div_op = 1'b1;
            end
            6'b010011: begin // vfsqrt, vfrsqrt7, vfrec7 (all share same funct7[6:1])
               if (i_vs1 == 5'b00000) begin // vs1=00000 for vfsqrt
                  is_sqrt_op = 1'b1;
                  is_single_operand = 1'b1;
               end else if (i_vs1 == 5'b00100) begin // vs1=00100 for vfrsqrt7
                  is_sqrt7_op = 1'b1;
                  is_single_operand = 1'b1;
               end else if (i_vs1 == 5'b00101) begin // vs1=00101 for vfrec7
                  is_rec_op = 1'b1;
                  is_single_operand = 1'b1;
               end
            end
         endcase
      end
   end

   // Generalized SEW-based input data slicing
   logic [VLEN/8-1:0][7:0]   src1_sew8;   // SEW=8  (VLEN/8 elements)
   logic [VLEN/16-1:0][15:0] src1_sew16;  // SEW=16 (VLEN/16 elements)
   logic [VLEN/32-1:0][31:0] src1_sew32;  // SEW=32 (VLEN/32 elements)
   logic [VLEN/64-1:0][63:0] src1_sew64;  // SEW=64 (VLEN/64 elements)
   
   logic [VLEN/8-1:0][7:0]   src2_sew8;   // SEW=8  (VLEN/8 elements)
   logic [VLEN/16-1:0][15:0] src2_sew16;  // SEW=16 (VLEN/16 elements)
   logic [VLEN/32-1:0][31:0] src2_sew32;  // SEW=32 (VLEN/32 elements)
   logic [VLEN/64-1:0][63:0] src2_sew64;  // SEW=64 (VLEN/64 elements)
   
   // Flopped input data for multi-cycle operations
   logic [VLEN-1:0] src1_flopped, src2_flopped;
   
   // Flop input data when operation starts
   always_ff @(posedge i_clk) begin
      if (i_id_vdiv_ex0_rts && (is_div_op || is_rem_op || is_sqrt7_op || is_rec_op || is_sqrt_op)) begin
         src1_flopped <= i_src1;
         src2_flopped <= i_src2;
      end
   end
   // Integer division state and control (sequential approach)
   typedef enum logic [1:0] {
      INT_IDLE = 0,    // No integer operation in progress
      INT_BUSY = 1,    // Integer division in progress
      INT_DONE = 2,    // Integer result ready
      INT_RSVD = 3
   } int_div_state_e;
   
   int_div_state_e int_div_state, int_div_state_nxt;
   
   // Select between current input and flopped input based on operation type
   logic [VLEN-1:0] src1_data, src2_data;
   assign src1_data = (int_div_state != INT_IDLE) ? src1_flopped : i_src1;
   assign src2_data = (int_div_state != INT_IDLE) ? src2_flopped : i_src2;
   logic [63:0] sel_rf_scalar, sel_fprf_scalar;
   logic sel_is_vector_scalar, sel_idivop;
   
   // Generate input data slicing for all SEW values
   // For .vx operations, src1 is a scalar from the appropriate register file
   // Use selected signals to ensure consistency during multi-cycle operations
   generate
      for (genvar i = 0; i < VLEN/8; i++) begin : gen_sew8
         assign src2_sew8[i] = src2_data[i*8 +: 8];
         assign src1_sew8[i] = sel_is_vector_scalar ? 
                              (sel_idivop ? sel_rf_scalar[7:0] : sel_fprf_scalar[7:0]) : 
                              src1_data[i*8 +: 8];
      end
      for (genvar i = 0; i < VLEN/16; i++) begin : gen_sew16
         assign src2_sew16[i] = src2_data[i*16 +: 16];
         assign src1_sew16[i] = sel_is_vector_scalar ? 
                               (sel_idivop ? sel_rf_scalar[15:0] : sel_fprf_scalar[15:0]) : 
                               src1_data[i*16 +: 16];
      end
      for (genvar i = 0; i < VLEN/32; i++) begin : gen_sew32
         assign src2_sew32[i] = src2_data[i*32 +: 32];
         assign src1_sew32[i] = sel_is_vector_scalar ? 
                               (sel_idivop ? sel_rf_scalar[31:0] : sel_fprf_scalar[31:0]) : 
                               src1_data[i*32 +: 32];
      end
      for (genvar i = 0; i < VLEN/64; i++) begin : gen_sew64
         assign src2_sew64[i] = src2_data[i*64 +: 64];
         assign src1_sew64[i] = sel_is_vector_scalar ? 
                               (sel_idivop ? sel_rf_scalar[63:0] : sel_fprf_scalar[63:0]) : 
                               src1_data[i*64 +: 64];
      end
   endgenerate

   // Square root unit signals and instances
   logic [VLEN/16-1:0][15:0]  fp16_sqrt7_out;
   logic [VLEN/16-1:0][4:0]   fp16_sqrt7_exc;
   logic [VLEN/32-1:0][31:0] fp32_sqrt7_out;
   logic [VLEN/32-1:0][4:0]  fp32_sqrt7_exc;
   
   // Generate FP16 square root units (for SEW=16) - always connected
   generate
      for (genvar i = 0; i < VLEN/16; i++) begin : gen_fp16_sqrt
         VecFP16rsqrt7 fp16_sqrt_inst (
            .io_in            (src2_sew16[i]),
            .io_roundingMode  (i_frm),
            .io_out           (fp16_sqrt7_out[i]),
            .io_exceptionFlags(fp16_sqrt7_exc[i])
         );
      end
   endgenerate
   
   // Generate FP32 square root units (for SEW=32) - always connected
   generate
      for (genvar i = 0; i < VLEN/32; i++) begin : gen_fp32_sqrt
         VecFP32rsqrt7 fp32_sqrt_inst (
            .io_in            (src2_sew32[i]),
            .io_roundingMode  (i_frm),
            .io_out           (fp32_sqrt7_out[i]),
            .io_exceptionFlags(fp32_sqrt7_exc[i])
         );
      end
   endgenerate
   
   // Reciprocal unit signals and instances (vfrec7)
   logic [VLEN/16-1:0][15:0]  fp16_rec7_out;
   logic [VLEN/16-1:0][4:0]   fp16_rec7_exc;
   logic [VLEN/32-1:0][31:0] fp32_rec7_out;
   logic [VLEN/32-1:0][4:0]  fp32_rec7_exc;
   
   // Generate FP16 reciprocal units (for SEW=16) - always connected
   generate
      for (genvar i = 0; i < VLEN/16; i++) begin : gen_fp16_rec
         VecFP16rec7 fp16_rec_inst (
            .io_in            (src2_sew16[i]),
            .io_roundingMode  (i_frm),
            .io_out           (fp16_rec7_out[i]),
            .io_exceptionFlags(fp16_rec7_exc[i])
         );
      end
   endgenerate
   
   // Generate FP32 reciprocal units (for SEW=32) - always connected
   generate
      for (genvar i = 0; i < VLEN/32; i++) begin : gen_fp32_rec
         VecFP32rec7 fp32_rec_inst (
            .io_in            (src2_sew32[i]),
            .io_roundingMode  (i_frm),
            .io_out           (fp32_rec7_out[i]),
            .io_exceptionFlags(fp32_rec7_exc[i])
         );
      end
   endgenerate
   
   logic int_div_state_update;
   
   // Integer division context storage (preserved during multi-cycle operation)
   logic [tt_briscv_pkg::LQ_DEPTH_LOG2-1:0] stored_ldqid;
   logic [7:0] stored_vl;
   logic [2:0] stored_lmul_cnt;
   logic [1:0] stored_sew;
   logic stored_vm, stored_vta, stored_vma;
   logic [VLEN-1:0] stored_vm0;
   logic [VLEN-1:0] stored_src3;
   logic stored_is_div_op, stored_is_rem_op, stored_is_signed_op;
   logic stored_context_valid;
   // Scalar input context for .vx operations
   logic [63:0] stored_rf_scalar, stored_fprf_scalar;
   logic stored_is_vector_scalar, stored_idivop;
   // FP division context
   logic stored_is_fdiv_op;  // Tracks if operation is FP division
   logic stored_is_reverse_div_op;  // Tracks if operation is reverse division
   logic stored_is_sqrt_op;  // Tracks if operation is square root
   
   // Integer division unit interface
   logic int_div_vld, int_div_ack, int_div_rts, int_div_rtr;
   logic int_div_sgn, int_div_rem;
   logic [63:0] int_div_rs1, int_div_rs2;  // Max SEW=64
   logic [63:0] int_div_res;

   // FP16 division/sqrt unit interface
   logic fp16_div_vld, fp16_sqrt_vld, fp16_div_ack, fp16_div_rts, fp16_div_rtr;
   logic [15:0] fp16_div_a, fp16_div_b;  // IEEE FP16 inputs
   logic [15:0] fp16_div_result;         // IEEE FP16 output
   logic [4:0] fp16_div_exc;             // Exception flags

   // FP32 division/sqrt unit interface  
   logic fp32_div_vld, fp32_sqrt_vld, fp32_div_ack, fp32_div_rts, fp32_div_rtr;
   logic [31:0] fp32_div_a, fp32_div_b;  // IEEE FP32 inputs
   logic [31:0] fp32_div_result;         // IEEE FP32 output
   logic [4:0] fp32_div_exc;             // Exception flags
   
   //@req-spec-cii.h28
   //@req-spec-cii.h29
   // FP64 division/sqrt unit interface
   logic fp64_div_vld, fp64_sqrt_vld, fp64_div_ack, fp64_div_rts, fp64_div_rtr;
   logic [63:0] fp64_div_a, fp64_div_b;  // IEEE FP64 inputs
   logic [63:0] fp64_div_result;         // IEEE FP64 output
   logic [4:0] fp64_div_exc;             // Exception flags

   // Current element being processed for integer operations
   logic [7:0] int_element_idx;
   logic [7:0] int_elements_per_reg;
   logic int_operation_complete;

   // FP division result storage (accumulates results per element)
   logic [VLEN-1:0] fp_div_result;
   logic [VLEN-1:0] fp_div_exc;
//   tt_briscv_pkg::csr_fp_exc fp_div_exc;
   
   // Integer division unit instantiation
   tt_int_div_simple #(
      .XLEN(64)  // Support up to SEW=64
   ) int_div_unit (
      .i_clk(i_clk),
      .i_reset_n(i_reset_n),
      .i_vld(int_div_vld),
      .o_ack(int_div_ack),
      .i_sgn(int_div_sgn),
      .i_rem(int_div_rem),
      // IMPORTANT: Vector division is vs2/vs1, but tt_int_div_r2 expects dividend/divisor
      // Vector: vd[i] = vs2[i] / vs1[i] → dividend=vs2, divisor=vs1
      // So we swap: int_div_rs1=vs1(divisor) → i_rs2, int_div_rs2=vs2(dividend) → i_rs1
      .i_rs1(int_div_rs2),  // vs2 (dividend) → i_rs1 (dividend)
      .i_rs2(int_div_rs1),  // vs1 (divisor) → i_rs2 (divisor)
      .o_rts(int_div_rts),
      .i_rtr(int_div_rtr),
      .o_res(int_div_res)
   );

   // FP16 division/sqrt unit instantiation
   tt_fp16_div fp16_div_unit (
      .i_clk(i_clk),
      .i_reset_n(i_reset_n),
      .i_vld_div(fp16_div_vld),
      .i_vld_sqrt(fp16_sqrt_vld),
      .o_ack(fp16_div_ack),
      .i_a(fp16_div_a),
      .i_b(fp16_div_b),
      .i_rm(i_frm),
      .o_rts(fp16_div_rts),
      .i_rtr(fp16_div_rtr),
      .o_result(fp16_div_result),
      .o_exc(fp16_div_exc)
   );

   // FP32 division/sqrt unit instantiation  
   tt_fp32_div fp32_div_unit (
      .i_clk(i_clk),
      .i_reset_n(i_reset_n),
      .i_vld_div(fp32_div_vld),
      .i_vld_sqrt(fp32_sqrt_vld),
      .o_ack(fp32_div_ack),
      .i_a(fp32_div_a),
      .i_b(fp32_div_b),
      .i_rm(i_frm),
      .o_rts(fp32_div_rts),
      .i_rtr(fp32_div_rtr),
      .o_result(fp32_div_result),
      .o_exc(fp32_div_exc)
   );
   
   // FP64 division/sqrt unit instantiation
   tt_fp64_div fp64_div_unit (
      .i_clk(i_clk),
      .i_reset_n(i_reset_n),
      .i_vld_div(fp64_div_vld),
      .i_vld_sqrt(fp64_sqrt_vld),
      .o_ack(fp64_div_ack),
      .i_a(fp64_div_a),
      .i_b(fp64_div_b),
      .i_rm(i_frm),
      .o_rts(fp64_div_rts),
      .i_rtr(fp64_div_rtr),
      .o_result(fp64_div_result),
      .o_exc(fp64_div_exc)
   );

   // Separate output result multiplexing for sqrt, sqrt7, rec7, and integer operations
   logic [VLEN-1:0] sqrt_result, sqrt7_result, rec7_result, int_div_result;
   logic [VLEN-1:0] sqrt_exc, sqrt7_exc, rec7_exc;
//   tt_briscv_pkg::csr_fp_exc sqrt_exc, sqrt7_exc, rec7_exc;
   
   // Full precision square root results (vfsqrt)

   // 7-bit reciprocal square root results (vfrsqrt7)
   always_comb begin
      sqrt7_result = '0;
      sqrt7_exc = '0;
      
      if (is_sqrt7_op && i_sew == 2'b01) begin // SEW=16
         // Pack FP16 results into VLEN
         for (int i = 0; i < VLEN/16; i++) begin
            sqrt7_result[i*16 +: 16] = fp16_sqrt7_out[i];
            sqrt7_exc[i*16 +: 5] = fp16_sqrt7_exc[i];
         end
/*
         // Combine FP16 exceptions (OR all exception flags)
         for (int i = 0; i < VLEN/16; i++) begin
            sqrt7_exc |= {fp16_sqrt7_exc[i][4], fp16_sqrt7_exc[i][3:0]};
         end
*/
      end else if (is_sqrt7_op && i_sew == 2'b10) begin // SEW=32
         // Pack FP32 results into VLEN  
         for (int i = 0; i < VLEN/32; i++) begin
            sqrt7_result[i*32 +: 32] = fp32_sqrt7_out[i];
            sqrt7_exc[i*32 +: 5] = fp32_sqrt7_exc[i];
         end
/*
         // Combine FP32 exceptions (OR all exception flags)
         for (int i = 0; i < VLEN/32; i++) begin
            sqrt7_exc |= {fp32_sqrt7_exc[i][4], fp32_sqrt7_exc[i][3:0]};
         end
*/
      end
   end

   // 7-bit reciprocal results (vfrec7)
   always_comb begin
      rec7_result = '0;
      rec7_exc = '0;
      
      if (is_rec_op && i_sew == 2'b01) begin // SEW=16
         // Pack FP16 results into VLEN
         for (int i = 0; i < VLEN/16; i++) begin
            rec7_result[i*16 +: 16] = fp16_rec7_out[i];
            rec7_exc[i*16 +: 5] = fp16_rec7_exc[i];
         end
/*
         // Combine FP16 exceptions (OR all exception flags)
         for (int i = 0; i < VLEN/16; i++) begin
            rec7_exc |= {fp16_rec7_exc[i][4], fp16_rec7_exc[i][3:0]};
         end
         end
*/
      end else if (is_rec_op && i_sew == 2'b10) begin // SEW=32
         // Pack FP32 results into VLEN  
         for (int i = 0; i < VLEN/32; i++) begin
            rec7_result[i*32 +: 32] = fp32_rec7_out[i];
            rec7_exc[i*32 +: 5] = fp32_rec7_exc[i];
         end
/*
         // Combine FP32 exceptions (OR all exception flags)
         for (int i = 0; i < VLEN/32; i++) begin
            rec7_exc |= {fp32_rec7_exc[i][4], fp32_rec7_exc[i][3:0]};
         end
*/
      end
   end

   // Integer division state machine and control logic
   always_ff @(posedge i_clk) begin
      if (!i_reset_n) begin
         int_div_state <= INT_IDLE;
         stored_context_valid <= 1'b0;
         int_element_idx <= '0;
      end else if (int_div_state_update) begin
         int_div_state <= int_div_state_nxt;
         
         // Store context when starting integer operation
         if (int_div_state == INT_IDLE && int_div_state_nxt == INT_BUSY) begin
            stored_ldqid <= i_ldqid;
            stored_vl <= i_vl;
            stored_lmul_cnt <= i_lmul_cnt;
            stored_sew <= i_sew;
            stored_vm <= i_vm;
            stored_vta <= i_vta;
            stored_vma <= i_vma;
            stored_vm0 <= i_vm0;
            stored_src3 <= i_src3;
            stored_is_div_op <= is_div_op;
            stored_is_rem_op <= is_rem_op;
            stored_is_signed_op <= is_signed_op;
            // Store scalar input context for .vx operations
            stored_rf_scalar <= i_rf_scalar;
            stored_fprf_scalar <= i_fprf_scalar;
            stored_is_vector_scalar <= is_vector_scalar;
            stored_idivop <= i_idivop;
            // Store FP division context
            stored_is_fdiv_op <= is_fp_op && is_div_op;
            stored_is_reverse_div_op <= is_reverse_div_op;
            stored_is_sqrt_op <= is_sqrt_op;
            stored_context_valid <= 1'b1;
            int_element_idx <= '0;
         end
         
         // Update element index during processing
         if (int_div_state == INT_BUSY) begin
            if ((int_div_ack && !stored_is_fdiv_op && !stored_is_sqrt_op) || ((fp16_div_rts || fp32_div_rts || fp64_div_rts) && (stored_is_fdiv_op || stored_is_sqrt_op))) begin
               int_element_idx <= int_element_idx + 1;
            end
         end
         
         // Clear context when done
         if (int_div_state == INT_DONE && int_div_state_nxt == INT_IDLE) begin
            stored_context_valid <= 1'b0;
         end
      end
   end
   
   // Integer division state machine
   always_comb begin
      int_div_state_update = 1'b0;
      int_div_state_nxt = int_div_state;
      
      case (int_div_state)
         INT_IDLE: begin
            // Accept integer division/remainder, FP division, and FP sqrt operations
            if (i_id_vdiv_ex0_rts && ((i_idivop && (is_div_op || is_rem_op)) || (i_fdivop && (is_div_op || is_sqrt_op)))) begin
               int_div_state_update = 1'b1;
               int_div_state_nxt = INT_BUSY;
            end
         end
         
         INT_BUSY: begin
            // Move to next element or completion for integer division
            //@req-spec-cii.h30
            if (int_div_ack && !stored_is_fdiv_op && !stored_is_sqrt_op) begin  // FP sqrt must not take the integer-ack leg
               int_div_state_update = 1'b1;
               if (int_operation_complete) begin
                  int_div_state_nxt = INT_DONE;
               end
               // Stay in INT_BUSY for next element
            end
            // Handle FP division/sqrt completion
            else if ((fp16_div_rts || fp32_div_rts || fp64_div_rts) && (stored_is_fdiv_op || stored_is_sqrt_op)) begin
               int_div_state_update = 1'b1;
               if (int_operation_complete) begin
                  int_div_state_nxt = INT_DONE;
               end
               // Stay in INT_BUSY for next element
            end
         end
         
         INT_DONE: begin
            // Result is ready, immediately return to IDLE (blocking operation)
            int_div_state_update = 1'b1;
            int_div_state_nxt = INT_IDLE;
         end
         
         default: begin
            int_div_state_update = 1'b1;
            int_div_state_nxt = INT_IDLE;
         end
      endcase
   end
   
   // Calculate elements per register and completion status
   always_comb begin
      case (stored_context_valid ? stored_sew : i_sew)
         2'b00: int_elements_per_reg = VLEN / 8;   // SEW=8
         2'b01: int_elements_per_reg = VLEN / 16;  // SEW=16
         2'b10: int_elements_per_reg = VLEN / 32;  // SEW=32
         2'b11: int_elements_per_reg = VLEN / 64;  // SEW=64
      endcase
      
      int_operation_complete = (int_element_idx >= (int_elements_per_reg - 1));
   end
   
   // Integer division unit control and data preparation
   always_comb begin
      // Default values
      int_div_vld = 1'b0;
      int_div_sgn = 1'b0;
      int_div_rem = 1'b0;
      int_div_rs1 = '0;
      int_div_rs2 = '0;
      
      if (int_div_state == INT_BUSY) begin
         // Extract current element data based on SEW
         case (stored_sew)
            2'b00: begin // SEW=8
               int_div_rs1 = stored_is_signed_op ? {{56{src1_sew8[int_element_idx][7]}}, src1_sew8[int_element_idx]} : {56'b0, src1_sew8[int_element_idx]};
               int_div_rs2 = stored_is_signed_op ? {{56{src2_sew8[int_element_idx][7]}}, src2_sew8[int_element_idx]} : {56'b0, src2_sew8[int_element_idx]};
            end
            2'b01: begin // SEW=16
               int_div_rs1 = stored_is_signed_op ? {{48{src1_sew16[int_element_idx][15]}}, src1_sew16[int_element_idx]} : {48'b0, src1_sew16[int_element_idx]};
               int_div_rs2 = stored_is_signed_op ? {{48{src2_sew16[int_element_idx][15]}}, src2_sew16[int_element_idx]} : {48'b0, src2_sew16[int_element_idx]};
            end
            2'b10: begin // SEW=32
               int_div_rs1 = stored_is_signed_op ? {{32{src1_sew32[int_element_idx][31]}}, src1_sew32[int_element_idx]} : {32'b0, src1_sew32[int_element_idx]};
               int_div_rs2 = stored_is_signed_op ? {{32{src2_sew32[int_element_idx][31]}}, src2_sew32[int_element_idx]} : {32'b0, src2_sew32[int_element_idx]};
            end
            2'b11: begin // SEW=64
               int_div_rs1 = src1_sew64[int_element_idx];
               int_div_rs2 = src2_sew64[int_element_idx];
            end
         endcase
         
         // Control signals
         int_div_sgn = stored_is_signed_op;
         int_div_rem = stored_is_rem_op;
         int_div_vld = !int_div_rts && !stored_is_fdiv_op && !stored_is_sqrt_op;  // Start next operation when previous is done (integer ops only)
      end
   end
   
   // Always ready to accept results (blocking operation with dedicated writeback)
   assign int_div_rtr = 1'b1;

   // FP division/sqrt unit control and data preparation
   always_comb begin
      // Default values
      fp16_div_vld = 1'b0;
      fp16_sqrt_vld = 1'b0;
      fp16_div_a = '0;
      fp16_div_b = '0;
      fp32_div_vld = 1'b0;
      fp32_sqrt_vld = 1'b0;
      fp32_div_a = '0;
      fp32_div_b = '0;
      fp64_div_vld = 1'b0;
      fp64_sqrt_vld = 1'b0;
      fp64_div_a = '0;
      fp64_div_b = '0;
      
      if (int_div_state == INT_BUSY && (stored_is_fdiv_op || stored_is_sqrt_op)) begin
         // Extract current element data based on SEW
         case (stored_sew)
            2'b01: begin // SEW=16 (FP16)
               if (stored_is_sqrt_op) begin
                  // Square root: sqrt(vs2)
                  fp16_div_a = src2_sew16[int_element_idx];  // Radicand (vs2)
                  fp16_div_b = '0;  // Not used for sqrt
                  fp16_sqrt_vld = !fp16_div_rts;  // Start sqrt operation
               end else if (stored_is_reverse_div_op) begin
                  // Reverse division: vs1/scalar / vs2
                  fp16_div_a = src1_sew16[int_element_idx];  // Dividend (vs1 or scalar)
                  fp16_div_b = src2_sew16[int_element_idx];  // Divisor (vs2)
                  fp16_div_vld = !fp16_div_rts;  // Start div operation
               end else begin
                  // Normal division: vs2 / vs1/scalar
                  fp16_div_a = src2_sew16[int_element_idx];  // Dividend (vs2)
                  fp16_div_b = src1_sew16[int_element_idx];  // Divisor (vs1 or scalar)
                  fp16_div_vld = !fp16_div_rts;  // Start div operation
               end
            end
            2'b10: begin // SEW=32 (FP32)
               if (stored_is_sqrt_op) begin
                  // Square root: sqrt(vs2)
                  fp32_div_a = src2_sew32[int_element_idx];  // Radicand (vs2)
                  fp32_div_b = '0;  // Not used for sqrt
                  fp32_sqrt_vld = !fp32_div_rts;  // Start sqrt operation
               end else if (stored_is_reverse_div_op) begin
                  // Reverse division: vs1/scalar / vs2
                  fp32_div_a = src1_sew32[int_element_idx];  // Dividend (vs1 or scalar)
                  fp32_div_b = src2_sew32[int_element_idx];  // Divisor (vs2)
                  fp32_div_vld = !fp32_div_rts;  // Start div operation
               end else begin
                  // Normal division: vs2 / vs1/scalar
                  fp32_div_a = src2_sew32[int_element_idx];  // Dividend (vs2)
                  fp32_div_b = src1_sew32[int_element_idx];  // Divisor (vs1 or scalar)
                  fp32_div_vld = !fp32_div_rts;  // Start div operation
               end
            end
            2'b11: begin // SEW=64 (FP64)
               if (stored_is_sqrt_op) begin
                  fp64_div_a = src2_sew64[int_element_idx];  // Radicand (vs2)
                  fp64_div_b = '0;
                  fp64_sqrt_vld = !fp64_div_rts;
               end else if (stored_is_reverse_div_op) begin
                  fp64_div_a = src1_sew64[int_element_idx];  // Dividend (vs1 or scalar)
                  fp64_div_b = src2_sew64[int_element_idx];  // Divisor (vs2)
                  fp64_div_vld = !fp64_div_rts;
               end else begin
                  fp64_div_a = src2_sew64[int_element_idx];  // Dividend (vs2)
                  fp64_div_b = src1_sew64[int_element_idx];  // Divisor (vs1 or scalar)
                  fp64_div_vld = !fp64_div_rts;
               end
            end
         endcase
      end
   end
   
   // Always ready to accept FP results (blocking operation with dedicated writeback)
   assign fp16_div_rtr = 1'b1;
   assign fp32_div_rtr = 1'b1;
   assign fp64_div_rtr = 1'b1;
   
   // Integer division result register - updated incrementally as each element completes
   always_ff @(posedge i_clk) begin
      if (!i_reset_n) begin
         int_div_result <= '0;
      end else begin
         // Clear result when starting new operation
         if (int_div_state == INT_IDLE && int_div_state_nxt == INT_BUSY) begin
            int_div_result <= '0;
         end
         // Update result when each division completes
         else if (int_div_state == INT_BUSY && int_div_rts && int_div_rtr) begin
            case (stored_sew)
               2'b00: begin // SEW=8
                  int_div_result[int_element_idx*8 +: 8] <= int_div_res[7:0];
               end
               2'b01: begin // SEW=16
                  int_div_result[int_element_idx*16 +: 16] <= int_div_res[15:0];
               end
               2'b10: begin // SEW=32
                  int_div_result[int_element_idx*32 +: 32] <= int_div_res[31:0];
               end
               2'b11: begin // SEW=64
                  int_div_result[int_element_idx*64 +: 64] <= int_div_res[63:0];
               end
            endcase
         end
      end
   end

   // FP division result register - updated incrementally as each element completes
   always_ff @(posedge i_clk) begin
      if (!i_reset_n) begin
         fp_div_result <= '0;
         fp_div_exc <= '0;
      end else begin
         // Clear result when starting new operation
         if (int_div_state == INT_IDLE && int_div_state_nxt == INT_BUSY) begin
            fp_div_result <= '0;
            fp_div_exc <= '0;
         end
         // Update FP16 result when each division completes
         else if (int_div_state == INT_BUSY && (stored_is_fdiv_op | stored_is_sqrt_op) && stored_sew == 2'b01 && fp16_div_rts && fp16_div_rtr) begin
            fp_div_result[int_element_idx*16 +: 16] <= fp16_div_result;
            fp_div_exc[int_element_idx*16 +: 5] <= fp16_div_exc;  // Accumulate exceptions
         end
         // Update FP32 result when each division completes
         else if (int_div_state == INT_BUSY && (stored_is_fdiv_op | stored_is_sqrt_op) && stored_sew == 2'b10 && fp32_div_rts && fp32_div_rtr) begin
            fp_div_result[int_element_idx*32 +: 32] <= fp32_div_result;
            fp_div_exc[int_element_idx*32 +: 5] <= fp32_div_exc;  // Accumulate exceptions
         end
         // Update FP64 result when each division completes
         else if (int_div_state == INT_BUSY && (stored_is_fdiv_op | stored_is_sqrt_op) && stored_sew == 2'b11 && fp64_div_rts && fp64_div_rtr) begin
            fp_div_result[int_element_idx*64 +: 64] <= fp64_div_result;
            fp_div_exc[int_element_idx*64 +: 5] <= fp64_div_exc;
         end
      end
   end

   // Final result selection
   logic [VLEN-1:0] compute_result, merged_result;
   logic [VLEN-1:0] compute_exc, merged_exc;
//   tt_briscv_pkg::csr_fp_exc compute_exc;
   
   always_comb begin
      if (is_sqrt7_op) begin
         compute_result = sqrt7_result;
         compute_exc = sqrt7_exc;
      end else if (is_rec_op) begin
         compute_result = rec7_result;
         compute_exc = rec7_exc;
      end else if (int_div_state == INT_DONE && (stored_is_fdiv_op || stored_is_sqrt_op)) begin
         compute_result = fp_div_result;
         compute_exc = fp_div_exc;  // FP division/sqrt exceptions
      end else if (int_div_state == INT_DONE) begin
         compute_result = int_div_result;
         compute_exc = '0;  // Integer operations don't generate FP exceptions
      end else begin
         compute_result = '0;
         compute_exc = '0;
      end
   end
   
   // Context selection for mask/VL calculations
   logic use_stored_context;
   logic [1:0] sel_sew;
   logic [7:0] sel_vl;
   logic [2:0] sel_lmul_cnt;
   logic [VLEN-1:0] sel_vm0;
   
   assign use_stored_context = (int_div_state != INT_IDLE);
   assign sel_sew = use_stored_context ? stored_sew : i_sew;
   assign sel_vl = use_stored_context ? stored_vl : i_vl;
   assign sel_lmul_cnt = use_stored_context ? stored_lmul_cnt : i_lmul_cnt;
   assign sel_vm0 = use_stored_context ? stored_vm0 : i_vm0;
   
   // Scalar input selection for .vx operations (use stored context during multi-cycle ops)
   assign sel_rf_scalar = use_stored_context ? stored_rf_scalar : i_rf_scalar;
   assign sel_fprf_scalar = use_stored_context ? stored_fprf_scalar : i_fprf_scalar;
   assign sel_is_vector_scalar = use_stored_context ? stored_is_vector_scalar : is_vector_scalar;
   assign sel_idivop = use_stored_context ? stored_idivop : i_idivop;
   
   logic [2:0] log2_elements_per_reg; // log2(elements_per_reg) = log2(VLEN) - log2(SEW)
   assign log2_elements_per_reg = $clog2(VLEN) - (3 + sel_sew);
   // Mask extraction and merging logic
   logic [VLEN/8-1:0] active_mask;  // Mask for current register slice
   logic [7:0] mask_base_offset;
   assign mask_base_offset = sel_lmul_cnt << log2_elements_per_reg;
   
   // Extract appropriate mask slice based on SEW and LMUL_CNT
   always_comb begin
      active_mask = '0;
      
      // Calculate mask base offset using shift trick (same as VL calculation)
      
      // Generate mask per byte with nested loops
      case (sel_sew)
         2'b00: begin // SEW=8, 1 mask bit per byte
            for (int i = 0; i < VLEN/8; i++) begin
               active_mask[i] = sel_vm0[mask_base_offset + i];
            end
         end
         2'b01: begin // SEW=16, 1 mask bit per 2 bytes
            for (int i = 0; i < VLEN/16; i++) begin // VLEN/SEW elements
               for (int j = 0; j < 2; j++) begin // SEW/8 bytes per element
                  active_mask[i*2 + j] = sel_vm0[mask_base_offset + i];
               end
            end
         end
         2'b10: begin // SEW=32, 1 mask bit per 4 bytes
            for (int i = 0; i < VLEN/32; i++) begin // VLEN/SEW elements
               for (int j = 0; j < 4; j++) begin // SEW/8 bytes per element
                  active_mask[i*4 + j] = sel_vm0[mask_base_offset + i];
               end
            end
         end
         2'b11: begin // SEW=64, 1 mask bit per 8 bytes
            for (int i = 0; i < VLEN/64; i++) begin // VLEN/SEW elements
               for (int j = 0; j < 8; j++) begin // SEW/8 bytes per element
                  active_mask[i*8 + j] = sel_vm0[mask_base_offset + i];
               end
            end
         end
      endcase
   end
   
   // Vector length mask for tail agnostic behavior
   logic [VLEN/8-1:0] vl_mask;
   logic [7:0] effective_vl;  // VL for this LMUL iteration
   
   always_comb begin
      // Calculate log2(elements_per_reg) = log2(VLEN) - sel_sew
      // log2(VLEN=256) = 8, sel_sew: 00=3, 01=4, 10=5, 11=6 (log2 of SEW)
      
      // Calculate effective VL for this LMUL iteration using shifts
      // effective_vl = vl - (elements_per_reg * lmul_cnt) 
      //              = vl - (lmul_cnt << log2_elements_per_reg)
      if (sel_vl > (sel_lmul_cnt << log2_elements_per_reg)) begin
         effective_vl = sel_vl - (sel_lmul_cnt << log2_elements_per_reg);
      end else begin
         effective_vl = 8'b0;  // No active elements in this iteration
      end
      
      // Generate VL mask based on effective VL
      vl_mask = '0;
      case (sel_sew)
         2'b00: begin // SEW=8, 1 element per byte
            for (int i = 0; i < VLEN/8; i++) begin
               vl_mask[i] = (i < effective_vl);
            end
         end
         2'b01: begin // SEW=16, 1 element per 2 bytes
            for (int i = 0; i < VLEN/8; i++) begin
               vl_mask[i] = ((i/2) < effective_vl);
            end
         end
         2'b10: begin // SEW=32, 1 element per 4 bytes
            for (int i = 0; i < VLEN/8; i++) begin
               vl_mask[i] = ((i/4) < effective_vl);
            end
         end
         2'b11: begin // SEW=64, 1 element per 8 bytes
            for (int i = 0; i < VLEN/8; i++) begin
               vl_mask[i] = ((i/8) < effective_vl);
            end
         end
      endcase
   end

      logic sel_vm, sel_vta, sel_vma;
      logic [VLEN-1:0] sel_src3;
      assign sel_vm = use_stored_context ? stored_vm : i_vm;
      assign sel_vta = use_stored_context ? stored_vta : i_vta;
      assign sel_vma = use_stored_context ? stored_vma : i_vma;
      assign sel_src3 = use_stored_context ? stored_src3 : i_src3;
   // Merge compute_result with src3 based on mask and agnostic policies
   // Use stored context for integer operations (INT_DONE), current context for FP operations
   always_comb begin
      merged_result = '0;
      merged_exc = '0;
      // Select mask information based on operation state
      
      if (sel_vm) begin
         // Unmasked operation (vm=1): handle tail agnostic
         for (int i = 0; i < VLEN/8; i++) begin
            if (vl_mask[i]) begin
               merged_result[i*8 +: 8] = compute_result[i*8 +: 8];  // Active elements
               merged_exc[i*8 +: 5] = compute_exc[i*8 +: 5];  // Active elements
            end else begin
               // Tail elements: vta=1 -> agnostic (can be anything), vta=0 -> undisturbed (keep old)
               merged_result[i*8 +: 8] = sel_vta ? 8'hFF : sel_src3[i*8 +: 8];
            end
         end
      end else begin
         // Masked operation (vm=0): apply mask and handle agnostic policies
         for (int i = 0; i < VLEN/8; i++) begin
            if (vl_mask[i]) begin
               if (active_mask[i]) begin
                  merged_result[i*8 +: 8] = compute_result[i*8 +: 8];  // Active masked elements
                  merged_exc[i*8 +: 5] = compute_exc[i*8 +: 5];  // Active masked elements
               end else begin
                  // Masked-off elements: vma=1 -> agnostic (can be anything), vma=0 -> undisturbed (keep old)
                  merged_result[i*8 +: 8] = sel_vma ? 8'hFF : sel_src3[i*8 +: 8];
               end
            end else begin
               // Tail elements: vta=1 -> agnostic (can be anything), vta=0 -> undisturbed (keep old)
               merged_result[i*8 +: 8] = sel_vta ? 8'hFF : sel_src3[i*8 +: 8];   
            end
         end
      end
   end

   // Output assignments
   // Supports vfrsqrt7, vfrec7 (combinational) and vdiv/vdivu/vrem/vremu (sequential multi-cycle)
   assign o_busy         = (int_div_state != INT_IDLE); // Busy when state machine is active
   assign o_result_valid = (is_sqrt7_op | is_rec_op) ? (i_id_vdiv_ex0_rts & (is_sqrt7_op | is_rec_op)) :
                          (int_div_state == INT_DONE);
   assign o_result       = merged_result;
//   assign o_result_exc   = compute_exc;
   assign o_result_lqid  = stored_context_valid ? stored_ldqid : i_ldqid;

   // Final exception reduction - OR all bits in merged_exc
   always_comb begin
      o_result_exc = '0;
      for (int i = 0; i < VLEN/8; i++) begin
         o_result_exc[4:0] |= merged_exc[i*8 +: 5];
      end
   end

endmodule