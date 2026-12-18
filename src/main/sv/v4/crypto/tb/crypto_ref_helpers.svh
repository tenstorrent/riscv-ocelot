// Vendored from Marian crypto_unit_tb_pkg.sv Scoreboard helpers (Sail-derived), made package-level automatic functions.
    function automatic bit [31:0] sm_constant_key(bit [4:0] r);
      case(r)
        5'h00: return 32'h00070E15;
        5'h01: return 32'h1C232A31;
        5'h02: return 32'h383F464D;
        5'h03: return 32'h545B6269;
        5'h04: return 32'h70777E85;
        5'h05: return 32'h8C939AA1;
        5'h06: return 32'hA8AFB6BD;
        5'h07: return 32'hC4CBD2D9;
        5'h08: return 32'hE0E7EEF5;
        5'h09: return 32'hFC030A11;
        5'h0A: return 32'h181F262D;
        5'h0B: return 32'h343B4249;
        5'h0C: return 32'h50575E65;
        5'h0D: return 32'h6C737A81;
        5'h0E: return 32'h888F969D;
        5'h0F: return 32'hA4ABB2B9;
        5'h10: return 32'hC0C7CED5;
        5'h11: return 32'hDCE3EAF1;
        5'h12: return 32'hF8FF060D;
        5'h13: return 32'h141B2229;
        5'h14: return 32'h30373E45;
        5'h15: return 32'h4C535A61;
        5'h16: return 32'h686F767D;
        5'h17: return 32'h848B9299;
        5'h18: return 32'hA0A7AEB5;
        5'h19: return 32'hBCC3CAD1;
        5'h1A: return 32'hD8DFE6ED;
        5'h1B: return 32'hF4FB0209;
        5'h1C: return 32'h10171E25;
        5'h1D: return 32'h2C333A41;
        5'h1E: return 32'h484F565D;
        5'h1F: return 32'h646B7279;
        default: return 32'h0;
      endcase
    endfunction

    // SM4 SubWord function used in the key expansion
    // Applies the forward sbox to each byte in the input word
    function automatic bit [31:0] sm_subword_fwd (bit [31:0] word_i);

      automatic bit [31:0] sb = '0;
      sb = {SMSboxFwd[int'(word_i[31:24])],
            SMSboxFwd[int'(word_i[23:16])],
            SMSboxFwd[int'(word_i[15:8])],
            SMSboxFwd[int'(word_i[7:0])]};
      return sb;

    endfunction

    function automatic bit [31:0] sm_round_key(bit [31:0] X,  bit [31:0] S);
      return (X ^ (S ^ sm_ROL32(S, 13) ^ sm_ROL32(S, 23)));
    endfunction

    //rotate X by a factor of S
    function automatic bit [31:0] sm_ROL32(bit [31:0] X, int unsigned S);
      return ((X << S) | (X >> (32 - S)));
    endfunction

    function automatic bit [31:0] sm_round(bit [31:0] X, bit [31:0] S);
      return X ^ (S ^ sm_ROL32(S, 2) ^ sm_ROL32(S, 10) ^ sm_ROL32(S, 18) ^ sm_ROL32(S, 24));
    endfunction

    /*endian byte swap */
    function automatic bit [31:0] sm_rev8(bit [31:0] word_i);
      return  (word_i >> 24 & 8'hff) |
              (word_i << 8 & 24'hff0000) |
              (word_i >> 8 & 16'hff00) |
              (word_i << 24 & 32'hff000000);
    endfunction

    function automatic bit [31:0] sm_p_1(bit [31:0] X);
      return (X ^ sm_ROL32(X, 15) ^ sm_ROL32(X, 23));
    endfunction

    function automatic bit [31:0] sm_zvksh_w(bit [31:0] M16, bit [31:0] M9, bit [31:0] M3,
                                   bit [31:0] M13, bit [31:0] M6);

      return (sm_p_1(M16 ^ M9 ^ sm_ROL32(M3, 15) ) ^ sm_ROL32(M13, 7) ^ M6);
    endfunction

    function automatic bit [31:0] sm_ff1(bit [31:0] X, bit [31:0] Y, bit [31:0] Z);
      return (X ^ Y ^ Z);
    endfunction

    function automatic bit [31:0] sm_ff2(bit [31:0] X, bit [31:0] Y, bit [31:0] Z);
      return (X & Y) | (X & Z) | (Y & Z);
    endfunction

    function automatic bit [31:0] sm_ff_j(bit [31:0] X, bit [31:0] Y, bit [31:0] Z, int unsigned J);
      return J <= 15 ? sm_ff1(X, Y, Z) : sm_ff2(X, Y, Z);
    endfunction

    function automatic bit [31:0] sm_gg1(bit [31:0] X, bit [31:0] Y, bit [31:0] Z);
      return (X ^ Y ^ Z);
    endfunction

    function automatic bit [31:0] sm_gg2(bit [31:0] X, bit [31:0] Y, bit [31:0] Z);
      return (X & Y) | ((~X) & Z);
    endfunction

    function automatic bit [31:0] sm_gg_j(bit [31:0] X, bit [31:0] Y, bit [31:0] Z, int J);
      return J <= 15 ? sm_gg1(X, Y, Z) : sm_gg2(X, Y, Z);
    endfunction


    function automatic bit [31:0] sm_t_j(int unsigned J);
      return J <= 15 ? 32'h79CC4519 : 32'h7A879D8A;
    endfunction

    function automatic bit [31:0] sm_p_0(bit [31:0] X);
      return (X ^ sm_ROL32(X, 9) ^ sm_ROL32(X, 17));
    endfunction

  /**************************************************************************
   * AES HELPER FUNCTIONS                                                   *
   **************************************************************************/

    // AES SubWord function used in the key expansion
    // Applies the forward sbox to each byte in the input word
    function automatic bit [3:0][31:0] aes_subword_fwd (bit [3:0][31:0] word_i);

      automatic bit [3:0][31:0] sb = '0;

      for (int word = 0; word < 4; word++) begin

        sb[word] = {SboxFwd[int'(word_i[word][31:24])],
                    SboxFwd[int'(word_i[word][23:16])],
                    SboxFwd[int'(word_i[word][15:8])],
                    SboxFwd[int'(word_i[word][7:0])]};
      end

      return sb;

    endfunction

    // AES SubWord function used in the key expansion
    // Applies the inverse sbox to each byte in the input word
    function automatic bit [3:0][31:0] aes_subword_inv (bit [3:0][31:0] word_i);

      automatic bit [3:0][31:0] sb = '0;

      for (int word = 0; word < 4; word++) begin

        sb[word] = {SboxInv[int'(word_i[word][31:24])],
                    SboxInv[int'(word_i[word][23:16])],
                    SboxInv[int'(word_i[word][15:8])],
                    SboxInv[int'(word_i[word][7:0])]};
      end

      return sb;

    endfunction

    // word rotation for AES key schedule
    function automatic bit [31:0] aes_rotword(bit [31:0] word_i);
      return {word_i[7:0],word_i[31:8]};
    endfunction

    // AES lookup round constant
    function automatic bit [31:0] aes_decode_rcon(bit [3:0] r);
      case(r)
        4'h0: return 32'h00000001;
        4'h1: return 32'h00000002;
        4'h2: return 32'h00000004;
        4'h3: return 32'h00000008;
        4'h4: return 32'h00000010;
        4'h5: return 32'h00000020;
        4'h6: return 32'h00000040;
        4'h7: return 32'h00000080;
        4'h8: return 32'h0000001B;
        4'h9: return 32'h00000036;
        4'hA: return 32'h00000000;
        4'hB: return 32'h00000000;
        4'hC: return 32'h00000000;
        4'hD: return 32'h00000000;
        4'hE: return 32'h00000000;
        4'hF: return 32'h00000000;
        default: return 32'h0;
      endcase
    endfunction

    // perform mix rows (fed/inv)
    function automatic bit [3:0][31:0] aes_shift_rows (
      bit       [3:0][31:0] curr_state,
      enc_sel_e             enc_dec_sel
    );

      automatic bit [3:0][ 3:0][7:0] c_state_bytes;
      automatic bit [3:0][31:0]      shifted_state;

      // transform word array into byte array for easy reference
      for (int word_idx = 0; word_idx < 4; word_idx++) begin
        for (int byte_idx = 0; byte_idx < 4; byte_idx++) begin
          c_state_bytes[word_idx][byte_idx] = curr_state[word_idx][(byte_idx*8) +: 8];
        end
      end

      if (enc_dec_sel == ENC) begin // encrypt

        shifted_state[0] = {c_state_bytes[3][3], c_state_bytes[2][2],
                            c_state_bytes[1][1], c_state_bytes[0][0]};
        shifted_state[1] = {c_state_bytes[0][3], c_state_bytes[3][2],
                            c_state_bytes[2][1], c_state_bytes[1][0]};
        shifted_state[2] = {c_state_bytes[1][3], c_state_bytes[0][2],
                            c_state_bytes[3][1], c_state_bytes[2][0]};
        shifted_state[3] = {c_state_bytes[2][3], c_state_bytes[1][2],
                            c_state_bytes[0][1], c_state_bytes[3][0]};

      end else begin // decrypt

        shifted_state[0] = {c_state_bytes[1][3], c_state_bytes[2][2],
                            c_state_bytes[3][1], c_state_bytes[0][0]};
        shifted_state[1] = {c_state_bytes[2][3], c_state_bytes[3][2],
                            c_state_bytes[0][1], c_state_bytes[1][0]};
        shifted_state[2] = {c_state_bytes[3][3], c_state_bytes[0][2],
                            c_state_bytes[1][1], c_state_bytes[2][0]};
        shifted_state[3] = {c_state_bytes[0][3], c_state_bytes[1][2],
                            c_state_bytes[2][1], c_state_bytes[3][0]};

      end

      return shifted_state;

    endfunction

    // perform mix columns (fwd/inv)
    function automatic bit [3:0][31:0] aes_mix_columns (
      bit       [3:0][31:0] curr_state,
      enc_sel_e             enc_dec_sel
    );
      automatic bit [3:0][ 3:0][7:0] c_state_bytes;
      automatic bit [3:0][31:0]      mixed_state;

      // transform word array into byte array for easy reference
      for (int word_idx = 0; word_idx < 4; word_idx++) begin
        for (int byte_idx = 0; byte_idx < 4; byte_idx++) begin
          c_state_bytes[word_idx][byte_idx] = curr_state[word_idx][(byte_idx*8) +: 8];
        end
      end

      for (int word = 0; word < 4; word++) begin

        if (enc_dec_sel == ENC) begin // encrypt

          mixed_state[word][  7:0] = xt2(c_state_bytes[word][0]) ^
                                     xt3(c_state_bytes[word][1]) ^
                                     c_state_bytes[word][2]      ^
                                     c_state_bytes[word][3];
          mixed_state[word][ 15:8] = c_state_bytes[word][0]      ^
                                     xt2(c_state_bytes[word][1]) ^
                                     xt3(c_state_bytes[word][2]) ^
                                     c_state_bytes[word][3];
          mixed_state[word][23:16] = c_state_bytes[word][0]      ^
                                     c_state_bytes[word][1]      ^
                                     xt2(c_state_bytes[word][2]) ^
                                     xt3(c_state_bytes[word][3]);
          mixed_state[word][31:24] = xt3(c_state_bytes[word][0]) ^
                                     c_state_bytes[word][1]      ^
                                     c_state_bytes[word][2]      ^
                                     xt2(c_state_bytes[word][3]);

        end else begin // decrypt

          mixed_state[word][  7:0] = gfmul(c_state_bytes[word][0], 4'hE) ^
                                     gfmul(c_state_bytes[word][1], 4'hB) ^
                                     gfmul(c_state_bytes[word][2], 4'hD) ^
                                     gfmul(c_state_bytes[word][3], 4'h9);
          mixed_state[word][ 15:8] = gfmul(c_state_bytes[word][0], 4'h9) ^
                                     gfmul(c_state_bytes[word][1], 4'hE) ^
                                     gfmul(c_state_bytes[word][2], 4'hB) ^
                                     gfmul(c_state_bytes[word][3], 4'hD);
          mixed_state[word][23:16] = gfmul(c_state_bytes[word][0], 4'hD) ^
                                     gfmul(c_state_bytes[word][1], 4'h9) ^
                                     gfmul(c_state_bytes[word][2], 4'hE) ^
                                     gfmul(c_state_bytes[word][3], 4'hB);
          mixed_state[word][31:24] = gfmul(c_state_bytes[word][0], 4'hB) ^
                                     gfmul(c_state_bytes[word][1], 4'hD) ^
                                     gfmul(c_state_bytes[word][2], 4'h9) ^
                                     gfmul(c_state_bytes[word][3], 4'hE);

        end
      end

      return mixed_state;

    endfunction

    // Auxiliary function for performing GF multiplication
    function automatic bit [7:0] xt2 (
      bit [7:0] x
    );
      xt2 = (x[7]) ? (x << 1) ^ 8'h1B : (x << 1) ^ 8'h00;
    endfunction

    // Auxiliary function for performing GF multiplication
    function automatic bit [7:0] xt3 (
      bit [7:0] x
    );
      xt3 = x ^ xt2(x);
    endfunction

    // Multiply 8-bit field element by 4-bit value for AES MixCols step
    function automatic bit [7:0] gfmul (
      bit [7:0] x,
      bit [3:0] y
    );
      automatic bit [7:0] x0, x1, x2, x3;

      x0 = (y[0]) ? x : 8'h00;
      x1 = (y[1]) ? xt2(x) : 8'h00;
      x2 = (y[2]) ? xt2(xt2(x)) : 8'h00;
      x3 = (y[3]) ? xt2(xt2(xt2(x))) : 8'h00;

      gfmul = x0 ^ x1 ^ x2 ^ x3;

    endfunction

    // reverse bits of bytes (128b word)
    function automatic bit [127:0] brev8_128( bit [127:0] word_i);

      const int ByteCount = 16;

      automatic bit [127:0] word_o = '0;

      for (int byte_idx = 0; byte_idx < ByteCount; byte_idx++) begin
        for (int bit_idx = 0; bit_idx < 8; bit_idx++) begin
          word_o[(byte_idx*8) + (7-bit_idx)] = word_i[(byte_idx*8) + bit_idx];
        end
      end

      return word_o;

    endfunction

  /****************************************************************************
   * SHA-2 HELPER FUNCTIONS                                                   *
   ****************************************************************************/    

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] ch(bit [63:0] x, bit [63:0] y, bit [63:0] z);

      return ((x & y) ^ ((~x) & z));

    endfunction

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] maj( bit [63:0] x, bit [63:0] y, bit [63:0] z);

      return ((x & y) ^ (x & z) ^ y & z);

    endfunction

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] ROTR( bit [63:0] x, int n, int sew);

      return ((x >> n) | (x << (sew - n)));

    endfunction

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] SHR( bit [63:0] x, int n);

      return (x >> n);

    endfunction

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] sum0(bit [63:0] x, int sew);

      if (sew == 32) begin
        return (ROTR(x, 2, 32) ^ ROTR(x, 13, 32) ^ ROTR(x, 22, 32));
      end else begin
        return (ROTR(x, 28, 64) ^ ROTR(x, 34, 64) ^ ROTR(x, 39, 64));
      end

    endfunction;

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] sum1(bit [63:0] x, int sew);

      if (sew == 32) begin
        return (ROTR(x, 6, 32) ^ ROTR(x, 11, 32) ^ ROTR(x, 25, 32));
      end else begin
        return (ROTR(x, 14, 64) ^ ROTR(x, 18, 64) ^ ROTR(x, 41, 64));
      end

    endfunction;

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] sig0(bit [63:0] x, int sew);

      if (sew == 32) begin
        return (ROTR(x, 7, 32) ^ ROTR(x, 18, 32) ^ SHR(x, 3));
      end else begin
        return (ROTR(x, 1, 64) ^ ROTR(x, 8, 64) ^ SHR(x, 7));
      end

    endfunction

    // note that SEW32 input needs to be padded with 0 in MSBs
    function automatic bit [63:0] sig1(bit [63:0] x, int sew);

      if (sew == 32) begin
        return (ROTR(x, 17, 32) ^ ROTR(x, 19, 32) ^ SHR(x, 10));
      end else begin
        return (ROTR(x, 19, 64) ^ ROTR(x, 61, 64) ^ SHR(x, 6));
      end

    endfunction
