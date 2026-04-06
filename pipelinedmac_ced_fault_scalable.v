// =============================================================================
// Project     : Pipelined MAC Unit with Digital Root CED
// File        : mac_ced_top.v   (v6 -- Quartus synthesis fixes)
// Target      : Altera Cyclone IV EP4CE115F29C7, Quartus II 13.1
//
// Supported bit widths (change DATA_WIDTH parameter):
//   DATA_WIDTH =  8 -> PROD= 16, ACC= 24
//   DATA_WIDTH = 16 -> PROD= 32, ACC= 40
//   DATA_WIDTH = 32 -> PROD= 64, ACC= 72  <-- default
//
// FIXES in v6 (over v5):
//
// FIX 1 -- lpm_divide LPM_WIDTHN > 64 error:
//   digital_root previously used (data_in % 9) directly, which Quartus maps
//   to lpm_divide with LPM_WIDTHN = DATA_WIDTH.
//   For ACC_WIDTH=72 this exceeded Quartus's 64-bit lpm_divide limit.
//
//   Solution: weighted-bit-sum reduction before dividing.
//   Property: N mod 9 = (sum of bit[k] * (2^k mod 9)) mod 9
//   2^k mod 9 repeats with period 6: {1, 2, 4, 8, 7, 5, 1, 2, 4, ...}
//   Max weighted sum for 72 bits = 72 * 8 = 576 < 2^10
//   lpm_divide LPM_WIDTHN is now always 10 -- well under the 64-bit limit.
//
// FIX 2 -- truncation warning on comb_sds_ab:
//   Previously: wire [7:0] comb_sds_ab = 8-bit * 8-bit (Quartus inferred
//   32-bit intermediate, warned about truncation).
//   Fixed: explicit 16-bit multiplication, then take lower 8 bits.
//   Max product = 9*9 = 81 < 128, so [6:0] carries all meaningful bits.
// =============================================================================


// =============================================================================
// Module 1: digital_root
// Computes Digital Root (Single Digit Sum) of an unsigned binary integer.
//   DR(0) = 0
//   DR(N) = 9        if N mod 9 == 0 and N != 0
//   DR(N) = N mod 9  otherwise
// Output always 0..9, 4 bits.
//
// Implementation: weighted-bit-sum reduction (avoids large lpm_divide).
//   Step 1: wsum = sum of bit[k] * weight[k%6],  weight[]={1,2,4,8,7,5}
//           wsum is always <= DATA_WIDTH * 8 <= 576, fits in 10 bits.
//   Step 2: wsum % 9   -> lpm_divide with LPM_WIDTHN=10 (always <= 64 OK).
//   Result: wsum==0 iff data_in==0  (all weights are positive).
// =============================================================================
module digital_root #(
    parameter DATA_WIDTH = 8
)(
    input  [DATA_WIDTH-1:0] data_in,
    output [3:0]            dr_out
);
    // Weighted sum: max = DATA_WIDTH * 8 = 576 for DATA_WIDTH=72 -> 10 bits
    localparam WSUM_W = 10;

    reg  [WSUM_W-1:0] wsum;
    integer           i;

    always @(*) begin
        wsum = {WSUM_W{1'b0}};
        for (i = 0; i < DATA_WIDTH; i = i + 1) begin
            if (data_in[i]) begin
                // 2^i mod 9 -- period-6 pattern: {1,2,4,8,7,5}
                case (i % 6)
                    0: wsum = wsum + 10'd1;
                    1: wsum = wsum + 10'd2;
                    2: wsum = wsum + 10'd4;
                    3: wsum = wsum + 10'd8;
                    4: wsum = wsum + 10'd7;
                    default: wsum = wsum + 10'd5;  // i%6 == 5
                endcase
            end
        end
    end

    // wsum <= 576, lpm_divide: LPM_WIDTHN=10, LPM_WIDTHD=4 -- always <= 64
    wire [WSUM_W-1:0] mod9_val;
    assign mod9_val = wsum % 9;

    // wsum==0 iff data_in==0 (all weights positive)
    assign dr_out = (wsum     == {WSUM_W{1'b0}}) ? 4'd0 :
                    (mod9_val == {WSUM_W{1'b0}}) ? 4'd9 :
                    mod9_val[3:0];

endmodule


// =============================================================================
// Module 2: seg2_multiplier
// Unsigned multiplier using 2-bit segment (Booth-like) encoding.
//   B[2k+1:2k] = 00 -> 0
//   B[2k+1:2k] = 01 -> A
//   B[2k+1:2k] = 10 -> 2A
//   B[2k+1:2k] = 11 -> 3A
// DATA_WIDTH/2 partial products (vs DATA_WIDTH for array multiplier).
// DATA_WIDTH must be even.  Supports 8, 16, 32.
// =============================================================================
module seg2_multiplier #(
    parameter DATA_WIDTH = 32
)(
    input  [DATA_WIDTH-1:0]   A,
    input  [DATA_WIDTH-1:0]   B,
    output [2*DATA_WIDTH-1:0] P
);
    localparam PROD_WIDTH = 2 * DATA_WIDTH;
    localparam N_SEG      = DATA_WIDTH / 2;

    integer k;
    reg [PROD_WIDTH-1:0] pp;

    always @(*) begin
        pp = {PROD_WIDTH{1'b0}};
        for (k = 0; k < N_SEG; k = k + 1) begin
            case (B[2*k +: 2])
                2'b01: pp = pp + ({{(PROD_WIDTH-DATA_WIDTH){1'b0}}, A} << (2*k));
                2'b10: pp = pp + ({{(PROD_WIDTH-DATA_WIDTH){1'b0}}, A} << (2*k+1));
                2'b11: pp = pp + ({{(PROD_WIDTH-DATA_WIDTH){1'b0}}, A} << (2*k))
                             + ({{(PROD_WIDTH-DATA_WIDTH){1'b0}}, A} << (2*k+1));
                default: ;
            endcase
        end
    end

    assign P = pp;
endmodule


// =============================================================================
// Module 3: pipelined_mac_ced  (TOP-LEVEL)
//
// 4-stage pipelined MAC with Digital Root (SDS) Concurrent Error Detection.
//
//   MAC:    result = (A x B) + acc_prev
//
//   SDS Verification (Gunita Samuccayah):
//     LHS = DR( DR(DR(A) x DR(B)) + DR(acc_prev) )  -- expected
//     RHS = DR( actual result XOR fault_inject )      -- observed
//     error_flag = (LHS != RHS)
//
//   Forwarding (1-cycle throughput, no RAW hazard, mac_ready always HIGH):
//     forwarded_acc =
//       s1_valid && s2_valid : comb_result + comb_product
//       s1_valid only        : acc_reg     + comb_product
//       neither              : acc_reg
//
//   Fault injection:
//     fault_inject = 0           : normal
//     fault_inject = 1           : flip bit 0  -> detectable
//     fault_inject = 4           : flip bit 2  -> detectable
//     fault_inject = 9           : XOR 9       -> undetectable (~2%)
// =============================================================================
module pipelinedmac_ced_fault_scalable #(
    parameter DATA_WIDTH = 16,
    parameter PROD_WIDTH = 2 * DATA_WIDTH,  // 64 for 32-bit
    parameter ACC_WIDTH  = PROD_WIDTH + 8   // 72 for 32-bit
)(
    input                   clk,
    input                   rst_n,
    input                   en,
    input                   clr_acc,
    input  [DATA_WIDTH-1:0] a,
    input  [DATA_WIDTH-1:0] b,
    input  [ACC_WIDTH-1:0]  fault_inject,   // XOR mask for fault emulation

    output [ACC_WIDTH-1:0]  result,
    output [ACC_WIDTH-1:0]  faulty_out,     // result XOR fault_inject
    output                  result_valid,
    output                  error_flag,
    output                  mac_ready,      // always HIGH
    output [3:0]            lhs_sds,        // expected SDS (from inputs)
    output [3:0]            rhs_sds,        // actual   SDS (from faulty result)
    output [3:0]            sds_a,          // DR(a) -- live
    output [3:0]            sds_b           // DR(b) -- live
);

    assign mac_ready = 1'b1;

    // =========================================================================
    // Accumulator
    // =========================================================================
    reg [ACC_WIDTH-1:0] acc_reg;
    initial acc_reg = {ACC_WIDTH{1'b0}};

    // =========================================================================
    // Stage 1 registers
    // =========================================================================
    reg [DATA_WIDTH-1:0] s1_a,  s1_b;
    reg [3:0]            s1_sds_a,  s1_sds_b;
    reg [ACC_WIDTH-1:0]  s1_acc;
    reg [3:0]            s1_sds_acc;
    reg                  s1_valid;

    initial begin
        s1_valid   = 1'b0;
        s1_a       = {DATA_WIDTH{1'b0}};
        s1_b       = {DATA_WIDTH{1'b0}};
        s1_sds_a   = 4'd0;  s1_sds_b   = 4'd0;
        s1_acc     = {ACC_WIDTH{1'b0}};
        s1_sds_acc = 4'd0;
    end

    // =========================================================================
    // Stage 2 registers
    // =========================================================================
    reg [PROD_WIDTH-1:0] s2_product;
    reg [3:0]            s2_sds_prod_exp;
    reg [3:0]            s2_sds_acc;
    reg [ACC_WIDTH-1:0]  s2_acc;
    reg                  s2_valid;

    initial begin
        s2_valid        = 1'b0;
        s2_product      = {PROD_WIDTH{1'b0}};
        s2_sds_prod_exp = 4'd0;  s2_sds_acc = 4'd0;
        s2_acc          = {ACC_WIDTH{1'b0}};
    end

    // =========================================================================
    // Stage 3 registers
    // =========================================================================
    reg [ACC_WIDTH-1:0]  s3_result;
    reg [3:0]            s3_sds_lhs,  s3_sds_rhs;
    reg                  s3_valid;

    initial begin
        s3_valid   = 1'b0;
        s3_result  = {ACC_WIDTH{1'b0}};
        s3_sds_lhs = 4'd0;  s3_sds_rhs = 4'd0;
    end

    // =========================================================================
    // Combinatorial
    // =========================================================================
    wire [3:0]            comb_sds_a;
    wire [3:0]            comb_sds_b;
    wire [PROD_WIDTH-1:0] comb_product;

    // FIX 2: explicit 16-bit intermediate to avoid Quartus truncation warning.
    // max(DR(A)*DR(B)) = 9*9 = 81, fits in 7 bits; 8-bit target has no loss.
    wire [7:0]  sds_a_ext   = {4'b0, s1_sds_a};
    wire [7:0]  sds_b_ext   = {4'b0, s1_sds_b};
    wire [15:0] sds_ab_full = sds_a_ext * sds_b_ext; // 16-bit product, max=81
    wire [7:0]  comb_sds_ab = sds_ab_full[7:0];       // no truncation (max 81)

    wire [3:0]            comb_sds_prod_exp;
    wire [ACC_WIDTH-1:0]  comb_result;
    wire [ACC_WIDTH-1:0]  faulty_result;
    // 5-bit sum of two 4-bit values, max = 9+9 = 18
    wire [4:0]            comb_sds_lhs_in = {1'b0, s2_sds_prod_exp}
                                           + {1'b0, s2_sds_acc};
    wire [3:0]            comb_sds_lhs;
    wire [3:0]            comb_sds_rhs;

    // =========================================================================
    // Forwarding
    // =========================================================================
    wire [ACC_WIDTH-1:0] fwd_prod_ext = {{(ACC_WIDTH-PROD_WIDTH){1'b0}}, comb_product};
    wire [ACC_WIDTH-1:0] forwarded_acc =
        (s1_valid && s2_valid) ? (comb_result + fwd_prod_ext) :
        (s1_valid)             ? (acc_reg     + fwd_prod_ext) :
        acc_reg;
    wire [3:0] fwd_sds_acc;

    // =========================================================================
    // Sub-module instantiations
    // =========================================================================

    // DR of live inputs (DATA_WIDTH bits -> weighted sum 10-bit -> % 9)
    digital_root #(.DATA_WIDTH(DATA_WIDTH)) u_dr_a (
        .data_in(a),             .dr_out(comb_sds_a));

    digital_root #(.DATA_WIDTH(DATA_WIDTH)) u_dr_b (
        .data_in(b),             .dr_out(comb_sds_b));

    // DR of forwarded accumulator (ACC_WIDTH bits -> weighted sum 10-bit -> % 9)
    digital_root #(.DATA_WIDTH(ACC_WIDTH))  u_dr_fwd (
        .data_in(forwarded_acc), .dr_out(fwd_sds_acc));

    // 2-bit segment multiplier (16 segments for 32-bit)
    seg2_multiplier #(.DATA_WIDTH(DATA_WIDTH)) u_mult (
        .A(s1_a), .B(s1_b),     .P(comb_product));

    // DR of expected product SDS: input is 8-bit (max 81), lpm_divide fine
    digital_root #(.DATA_WIDTH(8)) u_dr_prod_exp (
        .data_in(comb_sds_ab),   .dr_out(comb_sds_prod_exp));

    // Actual accumulated result + fault injection on observed path only
    assign comb_result   = {{(ACC_WIDTH-PROD_WIDTH){1'b0}}, s2_product} + s2_acc;
    assign faulty_result = comb_result ^ fault_inject;

    // DR of LHS (expected): 5-bit input (max 18), lpm_divide fine
    digital_root #(.DATA_WIDTH(5)) u_dr_lhs (
        .data_in(comb_sds_lhs_in), .dr_out(comb_sds_lhs));

    // DR of RHS (actual, fault-injected): ACC_WIDTH bits -> weighted 10-bit -> % 9
    // FIX 1: no longer uses data_in % 9 directly on 72-bit value
    digital_root #(.DATA_WIDTH(ACC_WIDTH)) u_dr_rhs (
        .data_in(faulty_result),   .dr_out(comb_sds_rhs));

    // =========================================================================
    // Stage 1: Latch inputs, use forwarded_acc
    // =========================================================================
    always @(posedge clk) begin
        if (!rst_n) begin
            s1_valid   <= 1'b0;
            s1_a       <= {DATA_WIDTH{1'b0}};
            s1_b       <= {DATA_WIDTH{1'b0}};
            s1_sds_a   <= 4'd0;  s1_sds_b   <= 4'd0;
            s1_acc     <= {ACC_WIDTH{1'b0}};
            s1_sds_acc <= 4'd0;
        end else begin
            s1_valid <= en;
            if (en) begin
                s1_a       <= a;           s1_b       <= b;
                s1_sds_a   <= comb_sds_a;  s1_sds_b   <= comb_sds_b;
                s1_acc     <= forwarded_acc;
                s1_sds_acc <= fwd_sds_acc;
            end
        end
    end

    // =========================================================================
    // Stage 2: Multiply
    // =========================================================================
    always @(posedge clk) begin
        if (!rst_n) begin
            s2_valid        <= 1'b0;
            s2_product      <= {PROD_WIDTH{1'b0}};
            s2_sds_prod_exp <= 4'd0;  s2_sds_acc <= 4'd0;
            s2_acc          <= {ACC_WIDTH{1'b0}};
        end else begin
            s2_valid        <= s1_valid;
            s2_product      <= comb_product;
            s2_sds_prod_exp <= comb_sds_prod_exp;
            s2_sds_acc      <= s1_sds_acc;
            s2_acc          <= s1_acc;
        end
    end

    // =========================================================================
    // Stage 3: Accumulate + SDS check + update acc_reg (always with true result)
    // =========================================================================
    always @(posedge clk) begin
        if (!rst_n) begin
            s3_valid   <= 1'b0;
            s3_result  <= {ACC_WIDTH{1'b0}};
            s3_sds_lhs <= 4'd0;  s3_sds_rhs <= 4'd0;
            acc_reg    <= {ACC_WIDTH{1'b0}};
        end else begin
            s3_valid   <= s2_valid;
            s3_result  <= comb_result;       // true result
            s3_sds_lhs <= comb_sds_lhs;
            s3_sds_rhs <= comb_sds_rhs;      // DR of faulty_result

            if (clr_acc)
                acc_reg <= {ACC_WIDTH{1'b0}};
            else if (s2_valid)
                acc_reg <= comb_result;      // accumulator always uncorrupted
        end
    end

    // =========================================================================
    // Stage 4 (combinatorial): outputs
    // =========================================================================
    assign result       = s3_result;
    assign faulty_out   = s3_result ^ fault_inject;
    assign result_valid = s3_valid;
    assign error_flag   = s3_valid & (s3_sds_lhs != s3_sds_rhs);
    assign lhs_sds      = s3_sds_lhs;
    assign rhs_sds      = s3_sds_rhs;
    assign sds_a        = comb_sds_a;
    assign sds_b        = comb_sds_b;

endmodule
