`timescale 1ns / 1ps
`default_nettype none

/**
 * CADDIE-SAFE-1 Rev B0 Silicon IP: Closed-Loop On-Chip CORDIC d/q FOC Engine
 *
 * Executes a complete deterministic Field-Oriented Control (FOC) update in
 * 16 clock cycles (320 ns @ 50 MHz, meeting the <= 16-clock / 320 ns budget)
 * on each `sample_stb_i` (V0 low-side shunt `adc_trig` apex pulse):
 *   1. Octant Pre-Rotation (Stages 0..1) + Single-Stage/Clk 10-Stage CORDIC (Stages 2..9)
 *   2. Multiplier-Free Forward Clarke (`i_a_i`, `i_b_i` -> `i_alpha`, `i_beta`)
 *   3. Pipelined Forward Park (`i_alpha`, `i_beta` -> `i_d_o`, `i_q_o`)
 *   4. Dual Anti-Windup PI Current Regulators (`i_d_ref = 0`, `i_q_ref_i`, Q6 sub-LSB integrators)
 *   5. Inverse Park Transform (`v_d`, `v_q` -> `v_alpha_o[11:0]`, `v_beta_o[11:0]`)
 */
module cordic_foc_loop #(
    parameter [7:0]         DEFAULT_KP_Q8 = 8'd128,
    parameter [7:0]         DEFAULT_KI_Q8 = 8'd64,
    parameter signed [11:0] V_MAX_CLAMP   = 12'sd900
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               enable_i,
    input  wire               sample_stb_i,
    input  wire [13:0]        theta_elec_i,
    input  wire signed [11:0] i_a_i,
    input  wire signed [11:0] i_b_i,
    input  wire signed [11:0] i_q_ref_i,
    input  wire [7:0]         kp_q8_i,
    input  wire [7:0]         ki_q8_i,
    output reg  signed [11:0] v_alpha_o,
    output reg  signed [11:0] v_beta_o,
    output reg  signed [11:0] i_d_o,
    output reg  signed [11:0] i_q_o,
    output reg  signed [13:0] sin_q12_o,
    output reg  signed [13:0] cos_q12_o,
    output reg                valid_o
);

    // Q8 anti-windup integrator clamp (+/- V_MAX_CLAMP * 256)
    localparam signed [21:0] INT_LIM_Q8 = {{2{V_MAX_CLAMP[11]}}, V_MAX_CLAMP, 8'd0};
    localparam signed [15:0] V_LIM_S16  = {{4{V_MAX_CLAMP[11]}}, V_MAX_CLAMP};

    wire [7:0] eff_kp_q8 = (kp_q8_i == 8'd0) ? DEFAULT_KP_Q8 : kp_q8_i;
    wire [7:0] eff_ki_q8 = (ki_q8_i == 8'd0) ? DEFAULT_KI_Q8 : ki_q8_i;

    function automatic signed [13:0] clamp_q12;
        input signed [15:0] val;
        begin
            if (val > 16'sd4096)
                clamp_q12 = 14'sd4096;
            else if (val < -16'sd4096)
                clamp_q12 = -14'sd4096;
            else
                clamp_q12 = val[13:0];
        end
    endfunction

    function automatic signed [11:0] clamp_s12;
        input signed [15:0] val;
        begin
            if (val > 16'sd2047)
                clamp_s12 = 12'sd2047;
            else if (val < -16'sd2048)
                clamp_s12 = -12'sd2048;
            else
                clamp_s12 = val[11:0];
        end
    endfunction

    function automatic signed [11:0] clamp_vmax;
        input signed [15:0] val;
        begin
            if (val > V_LIM_S16)
                clamp_vmax = V_MAX_CLAMP;
            else if (val < -V_LIM_S16)
                clamp_vmax = -V_MAX_CLAMP;
            else
                clamp_vmax = val[11:0];
        end
    endfunction

    function automatic signed [21:0] clamp_int_q8;
        input signed [21:0] val;
        begin
            if (val > INT_LIM_Q8)
                clamp_int_q8 = INT_LIM_Q8;
            else if (val < -INT_LIM_Q8)
                clamp_int_q8 = -INT_LIM_Q8;
            else
                clamp_int_q8 = val;
        end
    endfunction

    function automatic signed [15:0] addsub16;
        input signed [15:0] a;
        input signed [15:0] b;
        input               do_sub;
        reg   [15:0]        b_xor;
        reg   [16:0]        sum17;
        reg                 _unused_lsb16;
        begin
            b_xor         = do_sub ? ~($unsigned(b)) : $unsigned(b);
            sum17         = {$unsigned(a), 1'b1} + {b_xor, do_sub};
            _unused_lsb16 = sum17[0];
            addsub16      = $signed(sum17[16:1]);
        end
    endfunction

    function automatic signed [13:0] addsub14;
        input signed [13:0] a;
        input signed [13:0] b;
        input               do_sub;
        reg   [13:0]        b_xor;
        reg   [14:0]        sum15;
        reg                 _unused_lsb14;
        begin
            b_xor         = do_sub ? ~($unsigned(b)) : $unsigned(b);
            sum15         = {$unsigned(a), 1'b1} + {b_xor, do_sub};
            _unused_lsb14 = sum15[0];
            addsub14      = $signed(sum15[14:1]);
        end
    endfunction

    // -------------------------------------------------------------------------
    // Forward Clarke Transform (Multiplier-Free Q6: 1/sqrt(3) ~= 37/64 = 0.578125)
    // -------------------------------------------------------------------------
    wire signed [13:0] ia_ext   = {{2{i_a_i[11]}}, i_a_i};
    wire signed [13:0] ib_ext   = {{2{i_b_i[11]}}, i_b_i};
    wire signed [13:0] ia_2ib   = ia_ext + (ib_ext <<< 1);
    wire signed [19:0] ibeta_w  = ({{6{ia_2ib[13]}}, ia_2ib} <<< 5)
                                + ({{6{ia_2ib[13]}}, ia_2ib} <<< 2)
                                + {{6{ia_2ib[13]}}, ia_2ib};
    wire signed [19:0] ibeta_sh = ibeta_w >>> 6;

    // -------------------------------------------------------------------------
    // 10-Stage Circular CORDIC:
    //   - Stages 0..2 folded into a 16-sector LUT4 constant ROM (K=2487)
    //   - Stages 3..9 executed directly on registered cx_q/cy_q/cz_q (states 1..7)
    // -------------------------------------------------------------------------
    wire signed [13:0] s1_z = $signed({3'd0, theta_elec_i[10:0]})
                            - (theta_elec_i[11] ? 14'sd1209 : 14'sd839);
    wire [3:0]         s2_idx = {theta_elec_i[13:11], ~s1_z[13]};

    reg signed [15:0] s2_x, s2_y;
    always @(*) begin
        case (s2_idx)
            4'd0:  begin s2_x =  16'sd4041; s2_y =  16'sd312;  end
            4'd1:  begin s2_x =  16'sd3419; s2_y =  16'sd2176; end
            4'd2:  begin s2_x =  16'sd2176; s2_y =  16'sd3419; end
            4'd3:  begin s2_x =  16'sd312;  s2_y =  16'sd4041; end
            4'd4:  begin s2_x = -16'sd312;  s2_y =  16'sd4042; end
            4'd5:  begin s2_x = -16'sd2176; s2_y =  16'sd3420; end
            4'd6:  begin s2_x = -16'sd3420; s2_y =  16'sd2176; end
            4'd7:  begin s2_x = -16'sd4040; s2_y =  16'sd310;  end
            4'd8:  begin s2_x = -16'sd4042; s2_y = -16'sd310;  end
            4'd9:  begin s2_x = -16'sd3420; s2_y = -16'sd2176; end
            4'd10: begin s2_x = -16'sd2176; s2_y = -16'sd3420; end
            4'd11: begin s2_x = -16'sd310;  s2_y = -16'sd4042; end
            4'd12: begin s2_x =  16'sd310;  s2_y = -16'sd4040; end
            4'd13: begin s2_x =  16'sd2176; s2_y = -16'sd3420; end
            4'd14: begin s2_x =  16'sd3420; s2_y = -16'sd2176; end
            4'd15: begin s2_x =  16'sd4042; s2_y = -16'sd312;  end
        endcase
    end
    wire signed [13:0] s2_z = addsub14(s1_z, 14'sd639, ~s1_z[13]);

    reg [4:0]         state_q;
    reg signed [15:0] cx_q, cy_q;
    reg signed [13:0] cz_q;

    reg signed [15:0] d_x, d_y;
    reg signed [13:0] d_z;
    always @(*) begin
        case (state_q[2:0])
            3'd1:    begin d_x = cy_q >>> 3; d_y = cx_q >>> 3; d_z = 14'sd324; end
            3'd2:    begin d_x = cy_q >>> 4; d_y = cx_q >>> 4; d_z = 14'sd163; end
            3'd3:    begin d_x = cy_q >>> 5; d_y = cx_q >>> 5; d_z = 14'sd81;  end
            3'd4:    begin d_x = cy_q >>> 6; d_y = cx_q >>> 6; d_z = 14'sd41;  end
            3'd5:    begin d_x = cy_q >>> 7; d_y = cx_q >>> 7; d_z = 14'sd20;  end
            default: begin d_x = cy_q >>> 8; d_y = cx_q >>> 8; d_z = 14'sd10;  end
        endcase
    end

    wire signed [15:0] c_nx  = addsub16(cx_q, d_x, ~cz_q[13]);
    wire signed [15:0] c_ny  = addsub16(cy_q, d_y,  cz_q[13]);
    wire signed [13:0] c_nz  = addsub14(cz_q, d_z, ~cz_q[13]);

    // Final micro-stage 9 (>>> 9, 7-bit fine trim) folded at end of state 6
    wire signed [15:0] c9_nx = addsub16(c_nx, c_ny >>> 9, ~c_nz[13]);
    wire signed [15:0] c9_ny = addsub16(c_ny, c_nx >>> 9,  c_nz[13]);

    // -------------------------------------------------------------------------
    // Pipelined Park / Inverse-Park 14x14 Multiplier + Shared PI Regulator
    // -------------------------------------------------------------------------
    reg signed [13:0] i_alpha_q, i_beta_q;
    reg signed [11:0] iq_ref_q;
    reg signed [13:0] id_meas_q, iq_meas_q;
    reg signed [11:0] vd_q, vq_q;
    reg signed [21:0] int_d_q8_q, int_q_q8_q;
    reg signed [15:0] mul_q12_q;
    reg signed [15:0] acc_va_q;

    reg signed [13:0] mul_a_r;
    reg signed [13:0] mul_b_r;

    always @(*) begin
        mul_a_r = 14'sd0;
        mul_b_r = 14'sd0;
        case (state_q)
            5'd7:  begin mul_a_r = i_alpha_q;             mul_b_r = cos_q12_o; end
            5'd8:  begin mul_a_r = i_beta_q;              mul_b_r = sin_q12_o; end
            5'd9:  begin mul_a_r = i_beta_q;              mul_b_r = cos_q12_o; end
            5'd10: begin mul_a_r = i_alpha_q;             mul_b_r = sin_q12_o; end
            5'd11: begin mul_a_r = {{2{vd_q[11]}}, vd_q}; mul_b_r = cos_q12_o; end
            5'd12: begin mul_a_r = {{2{vd_q[11]}}, vd_q}; mul_b_r = sin_q12_o; end
            5'd13: begin mul_a_r = {{2{vq_q[11]}}, vq_q}; mul_b_r = sin_q12_o; end
            5'd14: begin mul_a_r = {{2{vq_q[11]}}, vq_q}; mul_b_r = cos_q12_o; end
            default: begin mul_a_r = 14'sd0;              mul_b_r = 14'sd0;    end
        endcase
    end

    wire signed [27:0] mul_raw_w   = mul_a_r * mul_b_r;
    wire signed [27:0] mul_sh12    = mul_raw_w >>> 12;
    wire               park_sub_en = (state_q == 5'd11) || (state_q == 5'd14);
    wire signed [15:0] park_sum16  = addsub16(acc_va_q, mul_q12_q, park_sub_en);
    wire signed [11:0] dq_clamp_w  = clamp_s12(park_sum16);

    // Shared PI Regulator Datapath (State 10: D-Axis | State 12: Q-Axis)
    wire               pi_is_d    = (state_q == 5'd10);
    wire               pi_active  = (state_q == 5'd10) || (state_q == 5'd12);
    wire signed [13:0] pi_err_w   = pi_is_d ? (-id_meas_q) : ({{2{iq_ref_q[11]}}, iq_ref_q} - iq_meas_q);
    wire signed [21:0] pi_kp_p    = pi_err_w * $signed({1'b0, eff_kp_q8});
    wire signed [21:0] pi_ki_p    = pi_err_w * $signed({1'b0, eff_ki_q8});
    wire signed [21:0] pi_int_cur = pi_is_d ? int_d_q8_q : int_q_q8_q;
    wire signed [21:0] pi_int_raw = pi_int_cur + pi_ki_p;
    wire signed [21:0] pi_int_nxt = clamp_int_q8(pi_int_raw);
    wire signed [21:0] pi_tot_sh  = (pi_kp_p + pi_int_raw) >>> 8;
    wire signed [15:0] vmax_mux   = pi_active ? pi_tot_sh[15:0] : park_sum16;
    wire signed [11:0] v_clamp_w  = clamp_vmax(vmax_mux);

    wire _unused_foc = &{1'b0, ibeta_sh[19:14], mul_sh12[27:16], pi_tot_sh[21:16]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q    <= 5'd0;
            cx_q       <= 16'sd0;
            cy_q       <= 16'sd0;
            cz_q       <= 14'sd0;
            i_alpha_q  <= 14'sd0;
            i_beta_q   <= 14'sd0;
            iq_ref_q   <= 12'sd0;
            id_meas_q  <= 14'sd0;
            iq_meas_q  <= 14'sd0;
            vd_q       <= 12'sd0;
            vq_q       <= 12'sd0;
            int_d_q8_q <= 22'sd0;
            int_q_q8_q <= 22'sd0;
            mul_q12_q  <= 16'sd0;
            acc_va_q   <= 16'sd0;
            v_alpha_o  <= 12'sd0;
            v_beta_o   <= 12'sd0;
            i_d_o      <= 12'sd0;
            i_q_o      <= 12'sd0;
            sin_q12_o  <= 14'sd0;
            cos_q12_o  <= 14'sd4096;
            valid_o    <= 1'b0;
        end else if (!enable_i) begin
            state_q    <= 5'd0;
            int_d_q8_q <= 22'sd0;
            int_q_q8_q <= 22'sd0;
            vd_q       <= 12'sd0;
            vq_q       <= 12'sd0;
            mul_q12_q  <= 16'sd0;
            acc_va_q   <= 16'sd0;
            v_alpha_o  <= 12'sd0;
            v_beta_o   <= 12'sd0;
            i_d_o      <= 12'sd0;
            i_q_o      <= 12'sd0;
            valid_o    <= 1'b0;
        end else begin
            valid_o   <= 1'b0;
            mul_q12_q <= mul_sh12[15:0];

            case (state_q)
                5'd0: begin
                    if (sample_stb_i) begin
                        i_alpha_q <= ia_ext;
                        i_beta_q  <= ibeta_sh[13:0];
                        iq_ref_q  <= i_q_ref_i;
                        cx_q      <= s2_x;
                        cy_q      <= s2_y;
                        cz_q      <= s2_z;
                        state_q   <= 5'd1;
                    end
                end

                5'd1, 5'd2, 5'd3, 5'd4, 5'd5: begin
                    cx_q    <= c_nx;
                    cy_q    <= c_ny;
                    cz_q    <= c_nz;
                    state_q <= state_q + 5'd1;
                end

                5'd6: begin
                    cos_q12_o <= clamp_q12(c9_nx);
                    sin_q12_o <= clamp_q12(c9_ny);
                    state_q   <= 5'd7;
                end

                5'd7: begin
                    state_q <= 5'd8;
                end

                5'd8: begin
                    acc_va_q <= mul_q12_q;
                    state_q  <= 5'd9;
                end

                5'd9: begin
                    id_meas_q <= {{2{dq_clamp_w[11]}}, dq_clamp_w};
                    i_d_o     <= dq_clamp_w;
                    state_q   <= 5'd10;
                end

                5'd10: begin
                    acc_va_q   <= mul_q12_q;
                    int_d_q8_q <= pi_int_nxt;
                    vd_q       <= v_clamp_w;
                    state_q    <= 5'd11;
                end

                5'd11: begin
                    iq_meas_q <= {{2{dq_clamp_w[11]}}, dq_clamp_w};
                    i_q_o     <= dq_clamp_w;
                    state_q   <= 5'd12;
                end

                5'd12: begin
                    acc_va_q   <= mul_q12_q;
                    int_q_q8_q <= pi_int_nxt;
                    vq_q       <= v_clamp_w;
                    state_q    <= 5'd13;
                end

                5'd13: begin
                    id_meas_q <= mul_q12_q[13:0];
                    state_q   <= 5'd14;
                end

                5'd14: begin
                    v_alpha_o <= v_clamp_w;
                    acc_va_q  <= {{2{id_meas_q[13]}}, id_meas_q};
                    state_q   <= 5'd15;
                end

                5'd15: begin
                    v_beta_o <= v_clamp_w;
                    valid_o  <= 1'b1;
                    state_q  <= 5'd0;
                end

                default: state_q <= 5'd0;
            endcase
        end
    end

endmodule

`default_nettype wire
