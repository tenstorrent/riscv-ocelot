// ---------------------------------------------------------------------------
// crypto_cii_tb -- self-checking standalone testbench for
// tt_crypto_cii_wrapper_top (Caracal crypto HXI coprocessor, port 1).
//
// Plays the HOST on the CII through the real tt_cii credit relay:
//   * issues crypto ops (in order, gated on producers like the real IQ),
//   * serves Src-Requests from a renamed-VRF model in natural layout, one
//     Src-Data beat per request beat, lane i answering lane i,
//   * pops Writeback beats unconditionally, places them by wb_dst_offset into a
//     poisoned fresh destination group and completes on `last`,
//   * returns credits with configurable delay / rate / withholding.
// Every live op is checked bit-exact against crypto_ref_pkg (Marian golden
// functions + architectural vl/vstart/undisturbed semantics). Wrong-path ops
// (kill) get junk/X data and have all effects suppressed.
//
// Plusargs: +TESTS=T1a,T3 (default all)  +SEED=n  +NO_REQCHK  +NO_DBGCHK  +VERBOSE
// ---------------------------------------------------------------------------
`include "tt_cii_caracal_pkg.svh"

package crypto_tb_pkg;
  import crypto_ref_pkg::*;

  class opc;
    cop_e          op;
    bit            raw;
    logic [31:0]   insn;
    bit            exp_unk;
    int            vd, vs2, vs1, uimm, vlmul, vsew, vl, vstart;
    bit            vta;
    int            kill_after;      // -1 live; >=0 wrong-path, junk data after that many legit beats
    bit            killed;          // dynamically flushed
    int            idx, em, tag;
    geo_t          geo;
    int            exp_vs2, exp_vs1, exp_vd;
    int            n_vs2, n_vs1, n_vd;
    int            req_beats;       // request beats seen for this op
    int            served_beats;    // data beats served for this op
    logic [255:0]  exp [8];
    logic [255:0]  dst [8];
    int            wb_cnt;
    bit            issued, done, req_started;
    longint        t_issue, t_first_req, t_done;
    function new();
      kill_after = -1; killed = 0; issued = 0; done = 0; wb_cnt = 0; req_beats = 0; served_beats = 0;
      n_vs2 = 0; n_vs1 = 0; n_vd = 0; req_started = 0; raw = 0; exp_unk = 0; vta = 0;
      for (int i = 0; i < 8; i++) begin exp[i] = '0; dst[i] = {8{32'hDEADBEEF}}; end
    endfunction
    function bit wrongpath(); return killed || (kill_after >= 0); endfunction
    function string name();
      return raw ? $sformatf("raw(%08h)", insn) : cop_name(op);
    endfunction
  endclass

  typedef struct {
    int      tag [3];
    bit [2:0] id [3];
    int      off [3];
    longint  t_ready;
  } hreq_t;
endpackage

module crypto_cii_tb import tt_cii_caracal_pkg::*; import crypto_ref_pkg::*; import crypto_tb_pkg::*; ;
  localparam int VLEN = 256;
`ifdef RING_DEPTH_TB
  localparam int RING_DEPTH_P = `RING_DEPTH_TB;
`else
  localparam int RING_DEPTH_P = 4;
`endif

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  `define CII_PARAMS \
    .INSTR_T(cii_caracal_instr_t), .SRCID_T(cii_caracal_srcid_t), \
    .SRC_OFFSET_T(cii_caracal_offset_t), .DST_OFFSET_T(cii_caracal_offset_t), \
    .TAG_T(cii_caracal_tag_t), .SRC_DATA_T(cii_caracal_data_t), \
    .DST_DATA_T(cii_caracal_data_t), .WB_STATUS_T(cii_caracal_wb_status_t), \
    .SRC_FRWD_HINT_T(cii_caracal_frwd_hint_t), \
    .CII_NUM_INST_ISSUE(CII_NUM_INST_ISSUE), .CII_NUM_SRC_REQ(CII_NUM_SRC_REQ), \
    .CII_NUM_SRC_DAT_RSP(CII_NUM_SRC_DAT_RSP), .CII_NUM_DST_WB(CII_NUM_DST_WB), \
    .CII_MISA(CII_MISA)

  tt_cii_interface #(`CII_PARAMS) ifh ();   // host  <-> relay
  tt_cii_interface #(`CII_PARAMS) ifc ();   // relay <-> coproc

  tt_cii #(.CII_N_ISS_CREDITS(16), .CII_N_REQ_CREDITS(16),
           .CII_N_DAT_CREDITS(16), .CII_N_WB_CREDITS(16))
    relay (.clk(clk), .rst_n(rst_n), .cii_host(ifc), .cii_coproc(ifh));

  logic dbg_v; logic [VLEN*8-1:0] dbg_d; logic [7:0] dbg_m;
  tt_crypto_cii_wrapper_top #(.VLEN(VLEN), .ENABLE_ZVKB(1'b0), .RING_DEPTH(RING_DEPTH_P)) dut (
    .clk(clk), .reset_n(rst_n), .cii_intf(ifc),
    .debug_wb_vec_valid(dbg_v), .debug_wb_vec_wdata(dbg_d), .debug_wb_vec_wmask(dbg_m));

`ifdef FSDB
  initial begin $fsdbDumpfile("crypto_cii_tb.fsdb"); $fsdbDumpvars(0, crypto_cii_tb); end
`endif

  // ------------------------------------------------------------------------
  // Knobs (reset to defaults by begin_test)
  // ------------------------------------------------------------------------
  int  k_iss_gap, k_wake, k_lat_min, k_lat_max, k_dat_gap_pct;
  int  k_reqcr_delay, k_reqcr_rate, k_reqcr_hold;
  int  k_wbcr_delay,  k_wbcr_rate,  k_wbcr_hold;
  bit  k_serial, k_junk_x, k_lane3_x, k_reqchk, k_dbgchk, k_verbose;

  task automatic default_knobs();
    k_iss_gap = 0; k_wake = 0; k_lat_min = 0; k_lat_max = 0; k_dat_gap_pct = 0;
    k_reqcr_delay = 0; k_reqcr_rate = 1; k_reqcr_hold = 0;
    k_wbcr_delay = 0;  k_wbcr_rate = 1;  k_wbcr_hold = 0;
    k_serial = 0; k_junk_x = 1; k_lane3_x = 1;
  endtask

  // ------------------------------------------------------------------------
  // Host state
  // ------------------------------------------------------------------------
  longint  cyc;
  opc      ops [$];
  logic [255:0] arch_init [32];
  logic [255:0] ref_arch  [32];
  int      next_iss, n_done;
  bit      host_go, rel_holds;
  int      iss_cred, dat_cred;
  bit      tag_busy [16];
  opc      tag_op   [16];
  int      tag_rr;
  hreq_t   reqq [$];
  longint  reqcr_q [$];
  longint  wbcr_q  [$];
  longint  last_reqcr_t, last_wbcr_t, last_iss_t;
  int      held_req, held_wb;
  int      req_seen, req_cr_sent, wb_seen, wb_cr_sent, dat_sent, dat_cr_seen, iss_sent, iss_cr_seen;
  int      dat_stalls, outst_max, inflight_max, req_beats_tot, wb_beats_tot;
  int      errors, test_errors0;
  string   cur_test;
  int      n_pass, n_fail;
  string   fail_list;

  function automatic void err(string s);
    errors++;
    if (errors <= 200) $display("[TB][ERR] @%0d [%s] %s", cyc, cur_test, s);
  endfunction

  function automatic logic [255:0] rnd256();
    logic [255:0] r;
    for (int i = 0; i < 8; i++) r[i*32 +: 32] = $urandom;
    return r;
  endfunction

  function automatic bit has_src_vs1(opc o); return !o.raw && cop_has_vs1reg(o.op); endfunction

  // member count of the vs2 / vs1 groups as the host sees them
  function automatic int vs2_members(opc o); return (o.raw ? 0 : (cop_is_vs(o.op) ? 1 : o.em)); endfunction
  function automatic int vs1_members(opc o); return has_src_vs1(o) ? o.em : 0; endfunction

  function automatic opc last_writer(int idx, int r);
    for (int j = idx - 1; j >= 0; j--) begin
      opc w = ops[j];
      if (!w.wrongpath() && r >= w.vd && r < w.vd + w.em) return w;
    end
    return null;
  endfunction

  function automatic bit reg_ready(opc o, int r);
    opc w = last_writer(o.idx, r);
    if (w == null) return 1;
    return w.done && (cyc >= w.t_done + k_wake);
  endfunction

  function automatic bit deps_ready(opc o);
    if (o.wrongpath()) return 1;
    if (k_serial && o.idx > 0 && !ops[o.idx-1].done && !ops[o.idx-1].wrongpath()) return 0;
    for (int m = 0; m < o.em; m++) if (!reg_ready(o, o.vd + m)) return 0;
    for (int m = 0; m < vs2_members(o); m++) if (!reg_ready(o, o.vs2 + m)) return 0;
    for (int m = 0; m < vs1_members(o); m++) if (!reg_ready(o, o.vs1 + m)) return 0;
    return 1;
  endfunction

  // value of architectural register r as seen by op o (renamed-VRF model)
  function automatic logic [255:0] read_reg(opc o, int r, bit chk);
    opc w = last_writer(o.idx, r);
    if (r < 0 || r > 31) return 'x;
    if (w == null) return arch_init[r];
    if (!w.done) begin
      if (chk) err($sformatf("%s idx%0d reads reg %0d before producer %s idx%0d completed", o.name(), o.idx, r, w.name(), w.idx));
      return 'x;
    end
    return w.dst[r - w.vd];
  endfunction

  // ------------------------------------------------------------------------
  // Geometry / expected values
  // ------------------------------------------------------------------------
  function automatic void set_geo(opc o);
    if (o.raw) begin
      o.em = o.vlmul[2] ? 1 : (1 << o.vlmul[1:0]);
      o.exp_vs2 = 0; o.exp_vs1 = 0; o.exp_vd = o.em;
    end else begin
      o.geo = calc_geo(o.op, o.vsew, o.vlmul, o.vl, o.vstart);
      o.em  = o.geo.em;
      o.exp_vd = o.em;
      if (o.geo.degen) begin o.exp_vs2 = 0; o.exp_vs1 = 0; end
      else begin
        o.exp_vs2 = cop_is_vs(o.op) ? 1 : o.geo.nb;
        o.exp_vs1 = cop_has_vs1reg(o.op) ? o.geo.nb : 0;
      end
    end
  endfunction

  task automatic prepare();
    logic [2047:0] vdo, v2, v1, res;
    for (int r = 0; r < 32; r++) ref_arch[r] = arch_init[r];
    foreach (ops[i]) begin
      opc o = ops[i];
      o.idx = i;
      if (o.wrongpath()) continue;
      if (o.vd + o.em > 32 || (!o.raw && o.vs2 + (cop_is_vs(o.op) ? 1 : o.em) > 32) ||
          (has_src_vs1(o) && o.vs1 + o.em > 32)) begin
        err($sformatf("test bug: %s register group out of range", o.name()));
        continue;
      end
      vdo = '0; v2 = '0; v1 = '0;
      for (int m = 0; m < o.em; m++) vdo[m*256 +: 256] = ref_arch[o.vd + m];
      if (!o.raw) begin
        for (int m = 0; m < vs2_members(o); m++) v2[m*256 +: 256] = ref_arch[o.vs2 + m];
        for (int m = 0; m < vs1_members(o); m++) v1[m*256 +: 256] = ref_arch[o.vs1 + m];
        res = ref_exec(o.op, o.vsew, o.vlmul, o.vl, o.vstart, o.uimm, vdo, v2, v1);
      end else res = vdo;
      for (int m = 0; m < o.em; m++) begin
        o.exp[m] = res[m*256 +: 256];
        ref_arch[o.vd + m] = o.exp[m];
      end
    end
  endtask

  // ------------------------------------------------------------------------
  // Op builders
  // ------------------------------------------------------------------------
  function automatic opc add(cop_e op, int vd, int vs2, int vs1u, int vlmul, int vsew, int vl, int vstart);
    opc o = new();
    o.op = op; o.vd = vd; o.vs2 = vs2; o.vs1 = vs1u; o.uimm = vs1u;
    o.vlmul = vlmul; o.vsew = vsew; o.vl = vl; o.vstart = vstart;
    o.vta = $urandom_range(1, 0);
    o.insn = cop_encode(op, vd, vs2, vs1u);
    o.idx = ops.size();
    set_geo(o);
    ops.push_back(o);
    return o;
  endfunction

  function automatic opc add_raw(logic [31:0] insn, int vlmul, int vsew, int vl, int vstart, bit unk);
    opc o = new();
    o.raw = 1; o.op = T_RAW; o.insn = insn; o.exp_unk = unk;
    o.vd = insn[11:7]; o.vs2 = insn[24:20]; o.vs1 = insn[19:15];
    o.vlmul = vlmul; o.vsew = vsew; o.vl = vl; o.vstart = vstart;
    o.idx = ops.size();
    set_geo(o);
    ops.push_back(o);
    return o;
  endfunction

  function automatic int op_uimm(cop_e op);
    int mx = cop_uimm_max(op);
    return (mx == 0) ? 0 : $urandom_range(mx, 0);
  endfunction

  function automatic int vlmax(int vlmul, int vsew);
    if (vlmul >= 5) return (VLEN / (1 << (8 - vlmul))) / (8 << vsew);   // mf8/mf4/mf2
    return (VLEN * (1 << vlmul)) / (8 << vsew);
  endfunction

  function automatic opc add_std(cop_e op, int vd, int vs2, int vs1, int vlmul, int vsew, int vl, int vstart);
    return add(op, vd, vs2, (cop_has_uimm(op) ? op_uimm(op) : vs1), vlmul, vsew, vl, vstart);
  endfunction

  // ------------------------------------------------------------------------
  // Reset / sequencing helpers
  // ------------------------------------------------------------------------
  task automatic do_reset(int ncyc);
    host_go = 0;
    @(negedge clk); rst_n = 1'b0;
    repeat (ncyc) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);
  endtask

  task automatic begin_test(string name);
    cur_test = name;
    default_knobs();
    do_reset(4);
    ops.delete();
    rel_holds = 0;
    for (int r = 0; r < 32; r++) arch_init[r] = rnd256();
    test_errors0 = errors;
    dat_stalls = 0; outst_max = 0; inflight_max = 0;
  endtask

  task automatic launch();
    prepare();
    n_done = 0;
    host_go = 1;
  endtask

  task automatic wait_done(int max_cyc);
    int n = 0;
    while (n_done < ops.size() && n < max_cyc) begin @(posedge clk); n++; end
    if (n_done < ops.size()) begin
      err($sformatf("HANG: %0d of %0d ops complete after %0d cycles (iss_cred=%0d dat_cred=%0d reqq=%0d req_seen=%0d wb_seen=%0d req_cr=%0d wb_cr=%0d held_req=%0d held_wb=%0d reqcr_q=%0d wbcr_q=%0d)",
                    n_done, ops.size(), n, iss_cred, dat_cred, reqq.size(), req_seen, wb_seen, req_cr_sent, wb_cr_sent, held_req, held_wb, reqcr_q.size(), wbcr_q.size()));
      foreach (ops[i]) if (!ops[i].done && ops[i].issued)
        $display("[TB]   pending: idx%0d %s tag%0d wb_cnt=%0d/%0d req_beats=%0d", i, ops[i].name(), ops[i].tag, ops[i].wb_cnt, ops[i].em, ops[i].req_beats);
    end
  endtask

  task automatic settle_and_check();
    int n = 0;
    rel_holds = 1;
    repeat (20) @(posedge clk);
    while ((held_req != 0 || held_wb != 0 || reqcr_q.size() != 0 || wbcr_q.size() != 0) && n < 400) begin
      @(posedge clk); n++;
    end
    repeat (40) @(posedge clk);
    if (iss_cred != 16) err($sformatf("issue credits not restored: %0d/16 (issued %0d, returned %0d)", iss_cred, iss_sent, iss_cr_seen));
    if (dat_cred != 16) err($sformatf("data credits not restored: %0d/16", dat_cred));
    if (req_seen != req_cr_sent) err($sformatf("request credits not all returned (%0d beats vs %0d)", req_seen, req_cr_sent));
    if (wb_seen != wb_cr_sent)   err($sformatf("wb credits not all returned (%0d beats vs %0d)", wb_seen, wb_cr_sent));
    if (dat_sent != dat_cr_seen) err($sformatf("DUT returned %0d data credits for %0d data beats", dat_cr_seen, dat_sent));
    if (reqq.size() != 0) err($sformatf("%0d request beats left unanswered", reqq.size()));
    if (dat_stalls != 0) err($sformatf("host had to wait on a data credit %0d times (outstanding bound violated)", dat_stalls));
    if (req_seen - dat_sent != 0) err("request/data beat count mismatch at quiesce");
  endtask

  task automatic end_test(int max_cyc);
    longint c0 = cyc;
    wait_done(max_cyc);
    settle_and_check();
    if (errors == test_errors0) begin
      n_pass++;
      $display("[RESULT] %-6s PASS  ops=%0d cycles=%0d req_beats=%0d wb_beats=%0d max_outst=%0d max_inflight=%0d",
               cur_test, ops.size(), cyc - c0, req_beats_tot, wb_beats_tot, outst_max, inflight_max);
    end else begin
      n_fail++;
      fail_list = {fail_list, " ", cur_test};
      $display("[RESULT] %-6s FAIL  errors=%0d ops=%0d done=%0d", cur_test, errors - test_errors0, ops.size(), n_done);
    end
  endtask

  task automatic run_ops(int max_cyc);
    launch();
    end_test(max_cyc);
  endtask

  // ------------------------------------------------------------------------
  // HOST engine
  // ------------------------------------------------------------------------
  function automatic bit lane_junk(opc o);
    return o.killed || (o.kill_after >= 0 && o.served_beats >= o.kill_after);
  endfunction

  task automatic finish_op(opc o);
    o.done = 1; o.t_done = cyc; n_done++;
    tag_busy[o.tag] = 0;
    if (o.wb_cnt != o.em) err($sformatf("%s idx%0d `last` after %0d of %0d members", o.name(), o.idx, o.wb_cnt, o.em));
    if (k_reqchk) begin
      if (o.n_vs2 != o.exp_vs2 || o.n_vs1 != o.exp_vs1 || o.n_vd != o.exp_vd)
        err($sformatf("%s idx%0d request program: VS2 %0d/%0d VS1 %0d/%0d STALE_VD %0d/%0d (got/exp)", o.name(), o.idx,
                      o.n_vs2, o.exp_vs2, o.n_vs1, o.exp_vs1, o.n_vd, o.exp_vd));
    end
    if (!o.wrongpath()) begin
      for (int m = 0; m < o.em; m++)
        if (o.dst[m] !== o.exp[m]) begin
          err($sformatf("%s idx%0d vd=%0d m=%0d vl=%0d vstart=%0d sew=%0d lmul=%0d MISMATCH", o.name(), o.idx, o.vd, m, o.vl, o.vstart, o.vsew, o.vlmul));
          $display("[TB]      got %h\n[TB]      exp %h", o.dst[m], o.exp[m]);
        end
    end
    if (k_verbose) $display("[TB] @%0d done idx%0d %s lat=%0d", cyc, o.idx, o.name(), cyc - o.t_issue);
  endtask

  function automatic int first_pending_idx();
    foreach (ops[i]) if (ops[i].issued && !ops[i].done) return i;
    return -1;
  endfunction

  int  in_flight_now;
  opc  lo; hreq_t hb; hreq_t nb;
  logic [255:0] lane_dat [4];

  always @(posedge clk) begin
    cyc = cyc + 1;
    if (!rst_n) begin
      next_iss = 0; iss_cred = 16; dat_cred = 16; tag_rr = 0;
      for (int t = 0; t < 16; t++) begin tag_busy[t] = 0; tag_op[t] = null; end
      reqq.delete(); reqcr_q.delete(); wbcr_q.delete();
      last_reqcr_t = 0; last_wbcr_t = 0; last_iss_t = 0; held_req = 0; held_wb = 0;
      req_seen = 0; req_cr_sent = 0; wb_seen = 0; wb_cr_sent = 0; dat_sent = 0; dat_cr_seen = 0;
      iss_sent = 0; iss_cr_seen = 0; req_beats_tot = 0; wb_beats_tot = 0;
      ifh.iss_valid <= 1'b0; ifh.dat_valid <= 1'b0; ifh.req_credit <= 1'b0; ifh.wb_credit <= 1'b0;
      ifh.iss_data[0] <= '0;
      for (int i = 0; i < 4; i++) ifh.dat_data[i] <= '0;
    end else begin
      // ---------------- credits arriving from the DUT ----------------
      if (ifh.iss_credit) begin iss_cred++; iss_cr_seen++; if (iss_cred > 16) err("DUT returned more issue credits than pops"); end
      if (ifh.dat_credit) begin dat_cred++; dat_cr_seen++; if (dat_cred > 16) err("DUT returned more data credits than beats"); end

      // ---------------- Writeback receive ----------------
      if (ifh.wb_valid) begin
        cii_caracal_result_t w;
        int pidx;
        w = ifh.wb_data[0];
        wb_seen++; wb_beats_tot++;
        if (wb_seen - wb_cr_sent > 16) err("DUT sent a writeback beat without a credit");
        wbcr_q.push_back(cyc + k_wbcr_delay);
        if (!tag_busy[w.inst_tag]) begin
          err($sformatf("writeback for idle tag %0d (dst_off=%0d last=%b)", w.inst_tag, w.wb_dst_offset, w.wb_status.last));
        end else begin
          lo = tag_op[w.inst_tag];
          pidx = first_pending_idx();
          if (pidx != lo.idx) err($sformatf("writeback for %s idx%0d while older idx%0d pending (slot order violated)", lo.name(), lo.idx, pidx));
          if (w.wb_dst_offset !== 3'(lo.wb_cnt) || lo.wb_cnt >= lo.em)
            err($sformatf("%s idx%0d wb_dst_offset=%0d expected %0d (em=%0d)", lo.name(), lo.idx, w.wb_dst_offset, lo.wb_cnt, lo.em));
          if (w.wb_wr_en !== 1'b1) err($sformatf("%s idx%0d wb_wr_en=%b", lo.name(), lo.idx, w.wb_wr_en));
          if (w.wb_status.dst_kind !== 2'(CII_DST_VEC) || w.wb_status.vxsat !== 1'b0 || w.wb_status.fflags !== 5'b0)
            err($sformatf("%s idx%0d bad wb_status %b", lo.name(), lo.idx, w.wb_status));
          if (w.wb_status.last !== (lo.wb_cnt == lo.em - 1))
            err($sformatf("%s idx%0d last=%b at member %0d of %0d", lo.name(), lo.idx, w.wb_status.last, lo.wb_cnt, lo.em));
          if (lo.wb_cnt < 8 && !lo.wrongpath()) lo.dst[lo.wb_cnt] = w.wb_data;
          lo.wb_cnt++;
          if (w.wb_status.last === 1'b1 || lo.wb_cnt >= lo.em) finish_op(lo);
        end
      end

      // ---------------- Src-Request receive ----------------
      if (ifh.req_valid) begin
        int tg; bit have;
        nb.t_ready = cyc + 1 + ((k_lat_max > k_lat_min) ? $urandom_range(k_lat_max, k_lat_min) : k_lat_min);
        tg = -1;
        req_seen++; req_beats_tot++;
        if (req_seen - req_cr_sent > 16) err("DUT sent a request beat without a credit");
        reqcr_q.push_back(cyc + k_reqcr_delay);
        for (int i = 0; i < 3; i++) begin
          nb.id[i] = ifh.req_data[i].rsp_src_id; nb.off[i] = ifh.req_data[i].rsp_src_offset;
          nb.tag[i] = ifh.req_data[i].tag;
          if (nb.id[i] != 3'(CII_SRC_NONE) && tg < 0) tg = nb.tag[i];
        end
        if (ifh.req_data[3].rsp_src_id !== 3'(CII_SRC_NONE)) err("request lane 3 is not CII_SRC_NONE");
        if (tg < 0) err("empty request beat (all lanes NONE)");
        else if (!tag_busy[tg]) err($sformatf("request for idle tag %0d", tg));
        else begin
          for (int i = 0; i < 3; i++) begin
            if (nb.id[i] == 3'(CII_SRC_NONE)) continue;
            if (nb.tag[i] != tg) begin err("request beat lanes carry different tags"); continue; end
            lo = tag_op[tg];
            if (!lo.req_started) begin lo.req_started = 1; lo.t_first_req = cyc; end
            if (nb.off[i] >= lo.em && nb.id[i] != 3'(CII_SRC_NONE)) err($sformatf("%s idx%0d offset %0d >= em %0d", lo.name(), lo.idx, nb.off[i], lo.em));
            case (nb.id[i])
              3'(CII_SRC_VS2): begin
                if (k_reqchk && !lo.wrongpath() && lo.n_vs2 < lo.exp_vs2 && nb.off[i] != (cop_is_vs(lo.op) ? 0 : lo.geo.m0 + lo.n_vs2))
                  err($sformatf("%s idx%0d VS2 request #%0d member %0d expected %0d", lo.name(), lo.idx, lo.n_vs2, nb.off[i], lo.geo.m0 + lo.n_vs2));
                lo.n_vs2++;
              end
              3'(CII_SRC_VS1): begin
                if (k_reqchk && !lo.wrongpath() && lo.n_vs1 < lo.exp_vs1 && nb.off[i] != lo.geo.m0 + lo.n_vs1)
                  err($sformatf("%s idx%0d VS1 request #%0d member %0d expected %0d", lo.name(), lo.idx, lo.n_vs1, nb.off[i], lo.geo.m0 + lo.n_vs1));
                lo.n_vs1++;
              end
              3'(CII_SRC_STALE_VD): begin
                if (k_reqchk && !lo.wrongpath() && nb.off[i] != lo.n_vd)
                  err($sformatf("%s idx%0d STALE_VD request #%0d member %0d (expected ascending)", lo.name(), lo.idx, lo.n_vd, nb.off[i]));
                lo.n_vd++;
              end
              default: err($sformatf("%s idx%0d illegal source id %0d", lo.name(), lo.idx, nb.id[i]));
            endcase
            lo.req_beats++;
          end
          // in-flight (ops that started pulling and have not completed) <= 4
          in_flight_now = 0;
          for (int t = 0; t < 16; t++) if (tag_busy[t] && tag_op[t].req_started) in_flight_now++;
          if (in_flight_now > inflight_max) inflight_max = in_flight_now;
          if (in_flight_now > 4) err($sformatf("%0d crypto ops in flight (cap is 4)", in_flight_now));
        end
        reqq.push_back(nb);
        if (req_seen - dat_cr_seen > outst_max) outst_max = req_seen - dat_cr_seen;
        if (req_seen - dat_cr_seen > 16) err($sformatf("outstanding request beats %0d > 16", req_seen - dat_cr_seen));
      end

      // ---------------- Src-Data send (one per request beat, in order) ----------------
      ifh.dat_valid <= 1'b0;
      if (reqq.size() != 0 && cyc >= reqq[0].t_ready &&
          !(k_dat_gap_pct != 0 && $urandom_range(99, 0) < k_dat_gap_pct)) begin
        if (dat_cred == 0) dat_stalls++;
        else begin
          hb = reqq.pop_front();
          for (int i = 0; i < 4; i++) lane_dat[i] = k_junk_x ? 'x : rnd256();
          for (int i = 0; i < 3; i++) begin
            if (hb.id[i] == 3'(CII_SRC_NONE)) begin lane_dat[i] = rnd256(); continue; end
            lo = tag_op[hb.tag[i]];
            if (lo == null) continue;
            if (lane_junk(lo)) lane_dat[i] = k_junk_x ? 'x : rnd256();
            else begin
              case (hb.id[i])
                3'(CII_SRC_VS2):      lane_dat[i] = read_reg(lo, lo.vs2 + hb.off[i], 1);
                3'(CII_SRC_VS1):      lane_dat[i] = read_reg(lo, lo.vs1 + hb.off[i], 1);
                3'(CII_SRC_STALE_VD): lane_dat[i] = read_reg(lo, lo.vd  + hb.off[i], 1);
                default:              lane_dat[i] = 'x;
              endcase
            end
            lo.served_beats++;
          end
          if (!k_lane3_x) lane_dat[3] = rnd256(); else lane_dat[3] = 'x;
          for (int i = 0; i < 4; i++) ifh.dat_data[i].rsp_dat <= lane_dat[i];
          ifh.dat_valid <= 1'b1;
          dat_cred--; dat_sent++;
        end
      end

      // ---------------- request-credit return ----------------
      ifh.req_credit <= 1'b0;
      if (reqcr_q.size() != 0 && cyc >= reqcr_q[0] && (cyc - last_reqcr_t) >= k_reqcr_rate) begin
        if (held_req < k_reqcr_hold) begin held_req++; void'(reqcr_q.pop_front()); end
        else begin ifh.req_credit <= 1'b1; req_cr_sent++; last_reqcr_t = cyc; void'(reqcr_q.pop_front()); end
      end else if (rel_holds && held_req > 0 && reqcr_q.size() == 0) begin
        ifh.req_credit <= 1'b1; req_cr_sent++; held_req--;
      end

      // ---------------- writeback-credit return ----------------
      ifh.wb_credit <= 1'b0;
      if (wbcr_q.size() != 0 && cyc >= wbcr_q[0] && (cyc - last_wbcr_t) >= k_wbcr_rate) begin
        if (held_wb < k_wbcr_hold) begin held_wb++; void'(wbcr_q.pop_front()); end
        else begin ifh.wb_credit <= 1'b1; wb_cr_sent++; last_wbcr_t = cyc; void'(wbcr_q.pop_front()); end
      end else if (rel_holds && held_wb > 0 && wbcr_q.size() == 0) begin
        ifh.wb_credit <= 1'b1; wb_cr_sent++; held_wb--;
      end

      // ---------------- Issue ----------------
      ifh.iss_valid <= 1'b0;
      if (host_go && next_iss < ops.size() && iss_cred > 0 && (cyc - last_iss_t) > k_iss_gap) begin
        opc o;
        int tsel;
        cii_caracal_instr_t ins;
        o = ops[next_iss];
        tsel = -1;
        for (int t = 0; t < 16; t++)
          if (!tag_busy[(tag_rr + t) % 16] && tsel < 0) tsel = (tag_rr + t) % 16;
        if (tsel >= 0 && deps_ready(o)) begin
          ins = '0;
          ins.insn = o.insn;
          ins.vtype.vsew = o.vsew[2:0]; ins.vtype.vlmul = o.vlmul[2:0];
          ins.vtype.vta = o.vta; ins.vtype.vma = $urandom_range(1, 0);
          ins.vl = 9'(o.vl); ins.vstart = 9'(o.vstart);
          ifh.iss_data[0].tag <= 4'(tsel);
          ifh.iss_data[0].instr <= ins;
          ifh.iss_data[0].instr_src_valid <= 4'($urandom);
          ifh.iss_valid <= 1'b1;
          iss_cred--; iss_sent++;
          tag_busy[tsel] = 1; tag_op[tsel] = o; tag_rr = (tsel + 1) % 16;
          o.tag = tsel; o.issued = 1; o.t_issue = cyc;
          next_iss++; last_iss_t = cyc;
          if (k_verbose) $display("[TB] @%0d issue idx%0d %s tag%0d vd=%0d vs2=%0d vs1/uimm=%0d vl=%0d vstart=%0d sew=%0d lmul=%0d",
                                  cyc, o.idx, o.name(), tsel, o.vd, o.vs2, o.vs1, o.vl, o.vstart, o.vsew, o.vlmul);
        end
      end
    end
  end

  // DUT probes (hierarchical): push protocol, ready at every push, vinsn_done accounting
`ifndef NO_PROBES
  int pe_pushes, pe_notready, pe_widehigh, vdone_pulses, vdone_dead;
  logic pe_v_q;
  always @(posedge clk) if (rst_n) begin
    pe_v_q <= dut.pe_req_valid;
    if (dut.pe_req_valid && !dut.pe_req_ready) begin pe_notready++; err("pe_req_valid while pe_req_ready low (push would drop)"); end
    if (dut.pe_req_valid && !pe_v_q) pe_pushes++;
    if (dut.pe_req_valid && pe_v_q) begin pe_widehigh++; err("pe_req_valid high for more than one cycle"); end
    if (|dut.pe_resp.vinsn_done) begin
      vdone_pulses++;
      if (dut.otab_live == '0) begin vdone_dead++; err("vinsn_done with no live slot"); end
    end
  end
  initial begin pe_pushes = 0; pe_notready = 0; pe_widehigh = 0; vdone_pulses = 0; vdone_dead = 0; pe_v_q = 0; end
`endif

`ifndef NO_PROBES
  bit probe_unit;
  initial probe_unit = $test$plusargs("PROBE_UNIT");
  always @(posedge clk) if (probe_unit && rst_n)
    $display("[PU] @%0d res_valid=%b wb_ready=%b res_req=%b gnt=%b rb_valid=%b rb_pop=%b wbvalid=%b wbcred=%0d oc_valid=%b oc_ready=%b", cyc,
             dut.u_unit.wb_valid_s, dut.u_unit.wb_ready_s, dut.res_req[0], dut.res_gnt[0], dut.rb_valid, dut.rb_pop,
             ifc.wb_valid, wb_seen - wb_cr_sent,
             dut.u_unit.i_operand_collector.arg_buff_valid_q, dut.u_unit.i_operand_collector.crypto_args_ready_i);
`endif

`ifndef NO_PROBES
  // Marian exec-unit "hold until wb_ready rises" SVA false-fails on back-to-back results with wb_ready held
  // high (valid&&ready on consecutive cycles). +NO_UNIT_HOLD_SVA turns these three off to look past them.
  initial if ($test$plusargs("NO_UNIT_HOLD_SVA")) begin
    $assertoff(0, dut.u_unit.i_execution_units.ap_res_vld_hold);
    $assertoff(0, dut.u_unit.i_execution_units.ap_res_stable);
    $assertoff(0, dut.u_unit.i_execution_units.ap_req_stable);
    $assertoff(0, dut.u_unit.i_operand_collector.ap_arg_vld_hold);
    $assertoff(0, dut.u_unit.i_operand_collector.ap_arg_stable);
    $assertoff(0, dut.u_unit.i_operand_collector.ap_scalar_stable);
  end
`endif

  // Debug writeback port convention (DUT side of the relay)
  int dbg_errs;
  always @(posedge clk) if (rst_n && k_dbgchk) begin
    bit exp_v;
    cii_caracal_result_t dw;
    dw = ifc.wb_data[0];
    exp_v = ifc.wb_valid && dw.wb_wr_en && (dw.wb_status.dst_kind == 2'(CII_DST_VEC));
    if (dbg_v !== exp_v) begin dbg_errs++; if (dbg_errs < 5) err($sformatf("debug_wb_vec_valid=%b expected %b", dbg_v, exp_v)); end
    else if (exp_v && (dbg_d[255:0] !== dw.wb_data || dbg_m !== 8'h01)) begin
      dbg_errs++; if (dbg_errs < 5) err("debug_wb_vec data/mask mismatch");
    end
  end

  // ------------------------------------------------------------------------
  // Test builders
  // ------------------------------------------------------------------------
  cop_e all_ops [N_COPS];
  initial for (int i = 0; i < N_COPS; i++) all_ops[i] = cop_e'(i);

  function automatic bit is_sha(cop_e op); return op == T_SHA2CH || op == T_SHA2CL || op == T_SHA2MS; endfunction

  function automatic bit sel(string name, string list);
    string pat = {",", name, ","};
    string l   = {",", list, ","};
    if (list == "") return 1;
    for (int i = 0; i + pat.len() <= l.len(); i++) if (l.substr(i, i + pat.len() - 1) == pat) return 1;
    return 0;
  endfunction

  // T1: one op per class, LMUL=1, SEW32
  task automatic t1(string name, int vl, bit serial);
    begin_test(name);
    k_serial = serial;
    for (int i = 0; i < N_COPS; i++) begin
      cop_e op = all_ops[i];
      if (vl < cop_egs(op)) continue;
      void'(add_std(op, i, 24, 25, 0, 2, vl, 0));
    end
    run_ops(20000);
  endtask

  // T2: SEW64 SHA-2
  task automatic t2();
    int vd = 0;
    begin_test("T2");
    foreach (all_ops[i]) if (is_sha(all_ops[i])) begin
      void'(add_std(all_ops[i], vd, 16, 20, 0, 3, 4, 0));  vd += 1;
      void'(add_std(all_ops[i], vd, 16, 20, 1, 3, 8, 0));  vd += 2;
      void'(add_std(all_ops[i], vd, 16, 20, 2, 3, 16, 0)); vd += 4;
      if (vd > 24) vd = 0;
    end
    run_ops(40000);
  endtask

  // T3: LMUL 2/4/8 groups (full vl), vs forms with an unaligned vs2
  task automatic t3(int lm);   // lm = 1,2,3 -> m2,m4,m8
    int em = 1 << lm, nvd;
    begin_test($sformatf("T3m%0d", em));
    nvd = (em == 8) ? 1 : 4;
    for (int sw = 0; sw < 2; sw++) begin
      for (int i = 0; i < N_COPS; i++) begin
        cop_e op = all_ops[i];
        int vsew = (sw == 1) ? 3 : 2;
        int vd, vs2, vs1;
        if (sw == 1 && !is_sha(op)) continue;
        vd  = (em == 8) ? 0 : em * (i % nvd);
        vs2 = (em == 8) ? 8 : 16;
        vs1 = (em == 8) ? 16 : 24;
        if (cop_is_vs(op)) vs2 = 25;
        void'(add_std(op, vd, vs2, vs1, lm, vsew, vlmax(lm, vsew), 0));
      end
    end
    run_ops(200000);
  endtask

  // T4: vstart != 0 at m4
  task automatic t4();
    int vsl [6] = '{4, 8, 12, 16, 20, 28};
    int c = 0;
    begin_test("T4");
    foreach (vsl[k]) for (int i = 0; i < N_COPS; i++) begin
      cop_e op = all_ops[i];
      void'(add_std(op, 4 * (c % 4), 16, 20, 2, 2, 32, vsl[k]));
      c++;
    end
    foreach (all_ops[i]) if (is_sha(all_ops[i])) begin
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 3, 16, 4)); c++;
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 3, 16, 8)); c++;
    end
    run_ops(200000);
  endtask

  // T5: vl shorter than group, bypass cases
  task automatic t5();
    int vls [5] = '{0, 3, 4, 12, 20};
    int c = 0;
    begin_test("T5");
    foreach (vls[k]) for (int i = 0; i < N_COPS; i++) begin
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, vls[k], 0)); c++;
    end
    for (int i = 0; i < N_COPS; i++) begin   // vl <= vstart
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 8, 16));  c++;
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 16, 16)); c++;
    end
    run_ops(200000);
  endtask

  // T6: vl/vstart not multiples of EGS
  task automatic t6();
    int c = 0;
    begin_test("T6");
    for (int i = 0; i < N_COPS; i++) begin
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 10, 0)); c++;
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 7, 0));  c++;
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 32, 6)); c++;
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 14, 5)); c++;
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 30, 30)); c++;
      void'(add_std(all_ops[i], 4 * (c % 4), 16, 20, 2, 2, 27, 9)); c++;
    end
    run_ops(200000);
  endtask

  // T7: vd overlapping sources
  task automatic t7();
    begin_test("T7");
    for (int i = 0; i < N_COPS; i++) begin
      cop_e op = all_ops[i];
      void'(add_std(op, 4, 4, 20, 0, 2, 8, 0));        // vd == vs2
      void'(add_std(op, 4, 20, 4, 0, 2, 8, 0));        // vd == vs1 (uimm ops: plain)
      void'(add_std(op, 4, 4, 4, 0, 2, 8, 0));         // all three
      void'(add_std(op, 4, 5, 5, 1, 2, 16, 0));        // m2 groups {4,5} vs {5,6}
      void'(add_std(op, 6, 5, 4, 1, 2, 16, 0));
    end
    run_ops(200000);
  endtask

  // T8: ops without a vd source with partial beats
  task automatic t8();
    cop_e ops8 [3] = '{T_AESK1, T_SM4K, T_SM3ME};
    int c = 0;
    begin_test("T8");
    foreach (ops8[k]) begin
      void'(add_std(ops8[k], 4 * (c % 4), 16, 20, 2, 2, 12, 4));  c++;
      void'(add_std(ops8[k], 4 * (c % 4), 16, 20, 2, 2, 32, 8));  c++;
      void'(add_std(ops8[k], 4 * (c % 4), 16, 20, 2, 2, 24, 4));  c++;
      void'(add_std(ops8[k], 4 * (c % 4), 16, 20, 2, 2, 20, 16)); c++;
      void'(add_std(ops8[k], 2 * (c % 8), 16, 20, 1, 2, 12, 0));  c++;
      void'(add_std(ops8[k], 2 * (c % 8), 16, 20, 1, 2, 16, 8));  c++;
      void'(add_std(ops8[k], 4 * (c % 4), 16, 20, 2, 2, 17, 0));  c++;
      void'(add_std(ops8[k], 4 * (c % 4), 16, 20, 2, 2, 28, 12)); c++;
    end
    run_ops(100000);
  endtask

  // T9: AES-128 round chain (FIPS-197 vector) + 4-in-flight cap with 24 independent ops
  logic [255:0] kat_ct;
  task automatic t9a();
    begin_test("T9a");
    arch_init[0]  = {128'b0, bswap128(128'h2b7e151628aed2a6abf7158809cf4f3c)};
    arch_init[20] = {128'b0, bswap128(128'h3243f6a8885a308d313198a2e0370734)};
    for (int r = 1; r <= 10; r++) void'(add(T_AESK1, r, r - 1, r, 0, 2, 4, 0));
    void'(add(T_AESZ_VS, 20, 0, 0, 0, 2, 4, 0));
    for (int r = 1; r <= 9; r++) void'(add(T_AESEM_VV, 20, r, 0, 0, 2, 4, 0));
    void'(add(T_AESEF_VV, 20, 10, 0, 0, 2, 4, 0));
    launch();
    wait_done(40000);
    if (ops.size() > 0 && ops[ops.size()-1].done &&
        ops[ops.size()-1].dst[0][127:0] !== bswap128(128'h3925841d02dc09fbdc118597196a0b32))
      err($sformatf("AES-128 FIPS-197 ciphertext mismatch: %h", bswap128(ops[ops.size()-1].dst[0][127:0])));
    settle_and_check();
    if (errors == test_errors0) begin
      n_pass++;
      $display("[RESULT] T9a    PASS  ops=%0d cycles=%0d (AES-128 chain matches FIPS-197)", ops.size(), cyc);
      $display("[PERF] AES round chain: %0d ops total, last done %0d cycles after first issue; ~%0d cyc/round",
               ops.size(), ops[ops.size()-1].t_done - ops[0].t_issue,
               (ops[ops.size()-1].t_done - ops[10].t_issue) / 11);
    end else begin
      n_fail++; fail_list = {fail_list, " T9a"};
      $display("[RESULT] T9a    FAIL  errors=%0d", errors - test_errors0);
    end
  endtask

  task automatic t9b();
    begin_test("T9b");
    for (int i = 0; i < 24; i++) void'(add_std(all_ops[i % N_COPS], i, 28, 29, 0, 2, 8, 0));
    for (int i = 0; i < 24; i++) void'(add_std(all_ops[(i * 5) % N_COPS], i, 28, 29, 0, 2, 8, 0));   // reuse vd -> deps
    run_ops(100000);
  endtask

  // Random legal op
  function automatic opc add_rand(bit allow_bypass);
    cop_e op = cop_e'($urandom_range(N_COPS - 1, 0));
    int vsew = (is_sha(op) && $urandom_range(1, 0)) ? 3 : 2;
    int lm   = $urandom_range(9, 0);
    int vlmul, em, vd, vs2, vs1, vmax, vl, vs;
    vlmul = (lm < 3) ? 0 : (lm < 5) ? 1 : (lm < 7) ? 2 : (lm < 9) ? 3 : 5 + $urandom_range(2, 0);
    em = vlmul[2] ? 1 : 1 << vlmul[1:0];
    vmax = vlmax(vlmul, vsew);
    vl = ($urandom_range(9, 0) < 6) ? vmax : $urandom_range(vmax, 0);
    vs = ($urandom_range(9, 0) < 6) ? 0 : $urandom_range(vmax, 0);
    vd  = em * $urandom_range(((em == 8) ? 15 : 15) / em, 0);
    if (vd + em > 16) vd = 0;
    vs2 = 16 + em * $urandom_range(((em == 8) ? 7 : 15) / em, 0);
    if (vs2 + em > 32) vs2 = 16;
    vs1 = 16 + em * $urandom_range(((em == 8) ? 7 : 15) / em, 0);
    if (vs1 + em > 32) vs1 = 16;
    if (cop_is_vs(op)) vs2 = 16 + $urandom_range(15, 0);
    return add_std(op, vd, vs2, vs1, vlmul, vsew, vl, vs);
  endfunction

  // T10: mixed-stream back-pressure
  task automatic t10(string name, int cfg, int nops);
    begin_test(name);
    case (cfg)
      0: begin k_lat_min = 0; k_lat_max = 12; end
      1: begin k_dat_gap_pct = 60; end
      2: begin k_reqcr_hold = 15; end
      3: begin k_wbcr_hold = 15; end
      4: begin k_reqcr_hold = 15; k_wbcr_hold = 15; k_lat_max = 6; k_dat_gap_pct = 30; end
      5: begin k_wbcr_rate = 8; k_reqcr_rate = 3; k_wbcr_delay = 5; k_reqcr_delay = 4; end
      6: begin k_reqcr_hold = 14; k_lat_min = 3; k_lat_max = 20; k_iss_gap = 2; k_wake = 3; end
      default: ;
    endcase
    repeat (nops) void'(add_rand(1));
    run_ops(400000);
  endtask

  // T11: kill / flush with junk data
  task automatic t11(string name, int variant);
    int fl;
    begin_test(name);
    k_junk_x = (variant % 2 == 0);
    // live op, then wrong-path ops that will be flushed, then re-fetched live ops
    void'(add_std(T_AESEM_VV, 8, 16, 20, 1, 2, 16, 0));
    void'(add_std(T_SHA2MS, 10, 16, 20, 1, 2, 16, 0));
    void'(add_std(T_SM3C, 12, 16, 20, 2, 2, 32, 0));
    void'(add_std(T_GHSH, 0, 8, 16, 3, 2, 64, 0));   // m8 (wrong path)
    void'(add_std(T_AESK2, 14, 16, 20, 0, 2, 8, 0));
    prepare(); n_done = 0; host_go = 1;
    case (variant / 2)
      0: repeat (6)  @(posedge clk);     // flush while pulling
      1: repeat (30) @(posedge clk);     // flush while executing
      2: repeat (60) @(posedge clk);     // flush during writeback
      default: repeat (3) @(posedge clk);
    endcase
    // flush everything younger than idx0: mark issued ones killed, drop the rest
    fl = 1;
    host_go = 0;
    for (int i = ops.size() - 1; i >= fl; i--) begin
      if (ops[i].issued) ops[i].killed = 1;
      else ops.delete(i);
    end
    // re-fetched path: reuse the flushed vd registers
    void'(add_std(T_AESEF_VV, 10, 16, 20, 1, 2, 16, 0));
    void'(add_std(T_SM3ME, 0, 16, 24, 3, 2, 64, 0));
    void'(add_std(T_SM4R_VV, 12, 16, 20, 2, 2, 32, 0));
    void'(add_std(T_GHSH, 14, 24, 28, 0, 2, 8, 0));
    // wrong-path ops that were never issued were dropped; done counting only live + killed-issued ops
    prepare();
    n_done = 0;
    foreach (ops[i]) if (ops[i].done) n_done++;
    host_go = 1;
    end_test(200000);
  endtask

  // static wrong-path ops (kill_after = number of legit beats before junk)
  task automatic t11s(string name, int k_after, bit junk_x);
    opc o;
    begin_test(name);
    k_junk_x = junk_x;
    void'(add_std(T_AESEM_VV, 8, 16, 20, 1, 2, 16, 0));
    o = add_std(T_SHA2CH, 10, 16, 20, 2, 2, 32, 0);  o.kill_after = k_after;
    o = add_std(T_SM4R_VV, 12, 16, 20, 1, 2, 16, 0); o.kill_after = k_after + 1;
    o = add_std(T_SM3C, 0, 16, 20, 3, 2, 64, 0);     o.kill_after = 0;
    void'(add_std(T_AESEF_VV, 10, 16, 20, 1, 2, 16, 0));   // live, same vd as killed ops
    void'(add_std(T_GMUL, 12, 16, 20, 1, 2, 16, 0));
    run_ops(100000);
  endtask

  // T12: unrecognized encodings / bad sew / bad lmul
  task automatic t12();
    logic [31:0] i0;
    begin_test("T12");
    // unrecognized (funct6,vs1) with funct3=010, vm=1
    void'(add_raw({6'b101000, 1'b1, 5'd16, 5'b00100, 3'b010, 5'd8, 7'h77}, 0, 2, 8, 0, 1));
    void'(add_raw({6'b101001, 1'b1, 5'd16, 5'b01000, 3'b010, 5'd9, 7'h77}, 1, 2, 16, 0, 1));
    void'(add_raw({6'b110111, 1'b1, 5'd16, 5'd20,     3'b010, 5'd10, 7'h77}, 0, 2, 8, 0, 1));
    // funct3 != 010
    void'(add_raw({6'b101100, 1'b1, 5'd16, 5'd20, 3'b000, 5'd11, 7'h77}, 0, 2, 8, 0, 1));
    void'(add_raw({6'b101100, 1'b1, 5'd16, 5'd20, 3'b110, 5'd12, 7'h77}, 2, 2, 32, 0, 1));
    // vm == 0
    void'(add_raw({6'b101100, 1'b0, 5'd16, 5'd20, 3'b010, 5'd13, 7'h77}, 0, 2, 8, 0, 1));
    // Zvkb ops (OP-V 0x57): vandn.vv vror.vv vrol.vv vbrev8.v vrev8.v with ENABLE_ZVKB=0
    void'(add_raw({6'b000001, 1'b1, 5'd16, 5'd20, 3'b000, 5'd14, 7'h57}, 1, 2, 16, 0, 1));
    void'(add_raw({6'b010100, 1'b1, 5'd16, 5'd20, 3'b000, 5'd16 + 5'd0, 7'h57}, 0, 2, 8, 0, 1));
    void'(add_raw({6'b010101, 1'b1, 5'd24, 5'd28, 3'b000, 5'd0, 7'h57}, 2, 2, 32, 0, 1));
    void'(add_raw({6'b010010, 1'b1, 5'd24, 5'b01000, 3'b010, 5'd2, 7'h57}, 0, 2, 8, 0, 1));
    void'(add_raw({6'b010010, 1'b1, 5'd24, 5'b01001, 3'b010, 5'd3, 7'h57}, 0, 2, 8, 0, 1));
    // recognized but bad SEW / LMUL: copy of old vd (no $error expected)
    void'(add_std(T_AESEM_VV, 8, 16, 0, 0, 3, 8, 0));       // SEW64
    void'(add_std(T_AESEM_VV, 9, 16, 0, 0, 0, 8, 0));       // SEW8
    void'(add_std(T_SHA2MS, 10, 16, 20, 0, 1, 8, 0));       // SEW16
    void'(add_std(T_SM3ME, 11, 16, 20, 7, 2, 8, 0));        // argB 32 with mf2
    void'(add_std(T_SM3C, 12, 16, 0, 5, 2, 8, 0));          // mf8
    void'(add_std(T_SHA2CH, 13, 16, 20, 6, 3, 4, 0));       // SEW64 mf4
    void'(add_std(T_AESEM_VV, 14, 16, 0, 7, 2, 4, 0));      // legal mf2 argB16: must compute
    void'(add_std(T_AESEM_VV, 0, 16, 0, 0, 2, 100, 0));     // vl beyond group: copy
    // recovery: normal ops after the junk
    void'(add_std(T_AESEM_VV, 20, 24, 25, 1, 2, 16, 0));
    void'(add_std(T_GMUL, 22, 24, 25, 0, 2, 8, 0));
    run_ops(100000);
  endtask

  // T13: reset mid-operation; then more ops than the issue credit count and a long op
  task automatic t13(string name, int when);
    begin_test(name);
    for (int i = 0; i < 6; i++) void'(add_std(all_ops[(i * 3) % N_COPS], 8 * (i % 3), 16, 24, 3, 2, 64, 0));
    prepare(); n_done = 0; host_go = 1;
    repeat (when) @(posedge clk);
    host_go = 0;
    do_reset(3);
    ops.delete();
    for (int r = 0; r < 32; r++) arch_init[r] = rnd256();
    for (int i = 0; i < 26; i++) void'(add_std(all_ops[i % N_COPS], i % 20, 28, 29, 0, 2, 8, 0));
    void'(add_std(T_AESEM_VV, 0, 8, 0, 3, 2, 64, 0));       // m8 long op: >= 16 request/wb beats
    run_ops(200000);
  endtask

  // T14: WB back-pressure with m8 ops (rb full, vinsn_done early)
  task automatic t14();
    begin_test("T14");
    k_wbcr_hold = 15; k_wbcr_rate = 10; k_wbcr_delay = 3;
    for (int i = 0; i < 6; i++) void'(add_std(all_ops[(i * 4) % N_COPS], 0, 8, 16, 3, 2, 64, 0));
    run_ops(400000);
  endtask

  // T15: performance probes (informational)
  task automatic t15();
    longint lat [N_COPS];
    begin_test("T15");
    k_serial = 1;
    for (int i = 0; i < N_COPS; i++) void'(add_std(all_ops[i], i, 24, 25, 0, 2, 8, 0));
    launch();
    wait_done(100000);
    foreach (ops[i]) $display("[PERF] %-12s m1 vl=8 latency issue->last = %0d cycles", ops[i].name(), ops[i].t_done - ops[i].t_issue);
    settle_and_check();
    // m8 throughput
    do_reset(3); ops.delete(); n_done = 0; rel_holds = 0;
    for (int r = 0; r < 32; r++) arch_init[r] = rnd256();
    begin
      opc o = add_std(T_AESEM_VV, 0, 8, 0, 3, 2, 64, 0);
      launch();
      wait_done(100000);
      $display("[PERF] vaesem.vv m8 vl=64 (16 EG): latency %0d cycles (%0d cyc/EG)", o.t_done - o.t_issue, (o.t_done - o.t_issue) / 16);
    end
    settle_and_check();
    if (errors == test_errors0) begin n_pass++; $display("[RESULT] T15    PASS"); end
    else begin n_fail++; fail_list = {fail_list, " T15"}; $display("[RESULT] T15    FAIL"); end
  endtask

  // ------------------------------------------------------------------------
  // Main sequencer
  // ------------------------------------------------------------------------
  string tests_sel;
  int    seed, nfail_kat;
  initial begin
    cyc = 0; errors = 0; n_pass = 0; n_fail = 0; fail_list = ""; cur_test = "init";
    host_go = 0; rel_holds = 0; dbg_errs = 0; n_done = 0; next_iss = 0;
    default_knobs();
    k_reqchk = !$test$plusargs("NO_REQCHK");
    k_dbgchk = !$test$plusargs("NO_DBGCHK");
    k_verbose = $test$plusargs("VERBOSE");
    seed = 1;
    void'($value$plusargs("SEED=%d", seed));
    void'($urandom(seed));
    tests_sel = "";
    void'($value$plusargs("TESTS=%s", tests_sel));
    $display("[TB] crypto_cii_tb start, seed=%0d tests='%s' RING_DEPTH=%0d", seed, tests_sel, RING_DEPTH_P);

    nfail_kat = ref_selftest();
    if (nfail_kat != 0) $display("[TB][WARN] %0d reference-model KAT(s) failed; mismatches below may be reference errors", nfail_kat);

    rst_n = 1'b0;
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    repeat (3) @(negedge clk);

    if (sel("T1a", tests_sel)) t1("T1a", 8, 0);
    if (sel("T1b", tests_sel)) t1("T1b", 8, 1);
    if (sel("T1c", tests_sel)) t1("T1c", 4, 0);
    if (sel("T2",  tests_sel)) t2();
    if (sel("T3",  tests_sel)) begin t3(1); t3(2); t3(3); end
    if (sel("T4",  tests_sel)) t4();
    if (sel("T5",  tests_sel)) t5();
    if (sel("T6",  tests_sel)) t6();
    if (sel("T7",  tests_sel)) t7();
    if (sel("T8",  tests_sel)) t8();
    if (sel("T9",  tests_sel)) begin t9a(); t9b(); end
    for (int c = 0; c < 7; c++) if (sel("T10", tests_sel) || sel($sformatf("T10.%0d", c), tests_sel)) t10($sformatf("T10.%0d", c), c, 40);
    if (sel("T11", tests_sel)) begin
      for (int v = 0; v < 8; v++) t11($sformatf("T11f%0d", v), v);
      t11s("T11s0", 0, 1); t11s("T11s1", 1, 1); t11s("T11s2", 3, 0); t11s("T11s3", 6, 1);
    end
    if (sel("T12", tests_sel)) t12();
    if (sel("T13", tests_sel)) begin t13("T13a", 10); t13("T13b", 40); t13("T13c", 90); end
    if (sel("T14", tests_sel)) t14();
    if (sel("T15", tests_sel)) t15();

`ifndef NO_PROBES
    $display("[TB] probes: unit pushes=%0d not-ready-at-push=%0d vinsn_done pulses=%0d", pe_pushes, pe_notready, vdone_pulses);
`endif
    $display("[TB] SUMMARY: %0d test(s) passed, %0d failed%s, total errors=%0d", n_pass, n_fail, fail_list, errors);
    if (n_fail == 0 && errors == 0) $display("[TB] *** PASSED ***");
    else $display("[TB] *** FAILED ***");
    $finish;
  end

  // global watchdog
  initial begin
    #(64'd400_000_000);
    $display("[TB] *** FAILED *** global watchdog");
    $finish;
  end
endmodule
