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
  File Name: tt_crypto_lane_perm.svh
  Description: nat2lane / lane2nat per 32 B beat (SEW32 and SEW64 only), included inside a module body.
 */

function automatic logic [NR_LANES-1:0][ELEN-1:0] cry_nat2lane(
  input logic [2:0] vsew, input logic [VLEN-1:0] n);
  logic [NR_LANES-1:0][ELEN-1:0] r;
  for (int l = 0; l < NR_LANES; l++) begin
    if (vsew == 3'(EW32)) r[l] = {n[32*(l+4) +: 32], n[32*l +: 32]};
    else                  r[l] = n[64*l +: 64];
  end
  return r;
endfunction

function automatic logic [VLEN-1:0] cry_lane2nat(
  input logic [2:0] vsew, input logic [NR_LANES-1:0][ELEN-1:0] ln);
  logic [VLEN-1:0] n;
  for (int l = 0; l < NR_LANES; l++) begin
    if (vsew == 3'(EW32)) begin
      n[32*l +: 32]       = ln[l][31:0];
      n[32*(l+4) +: 32]   = ln[l][63:32];
    end else begin
      n[64*l +: 64] = ln[l];
    end
  end
  return n;
endfunction

function automatic logic [VLENB-1:0] cry_lane2nat_be(
  input logic [2:0] vsew, input logic [NR_LANES-1:0][ELENB-1:0] be);
  logic [VLENB-1:0] n;
  for (int l = 0; l < NR_LANES; l++) begin
    if (vsew == 3'(EW32)) begin
      n[4*l +: 4]       = be[l][3:0];
      n[4*(l+4) +: 4]   = be[l][7:4];
    end else begin
      n[8*l +: 8] = be[l];
    end
  end
  return n;
endfunction
