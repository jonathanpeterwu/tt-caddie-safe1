`timescale 1ns / 1ps
`default_nettype none

/**
 * CADDIE-SAFE-1 Silicon IP: 7-Segment Center-Aligned Space-Vector PWM (SVPWM)
 *                           with Non-Overlapping Dead-Time & Pad-Level STO
 *
 * - Carrier: 25.0 kHz symmetric up/down triangle @ 50 MHz clk (HALF_PERIOD = 1000)
 * - Modulation: Inverse Clarke + Min-Max Zero-Sequence Injection (+15.47% bus range)
 * - Dead-Time: Enforces hardware minimum floor >= 4 clocks (80 ns), nominal 25 clocks (500 ns)
 * - Shunt Sync: Pulses `adc_trig_o` for 1 clock at carrier apex (V0 low-side window)
 * - Safety: Combinational `sto_async_n_i` & synchronous `enable_i` force all 6 gates LOW
 */
module svpwm_foc_axis #(
    parameter [10:0] HALF_PERIOD      = 11'd1000,
    parameter [7:0]  MIN_DEADTIME_CLK = 8'd4,
    parameter [0:0]  PIPELINE_SVPWM   = 1'b1
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               enable_i,
    input  wire               sto_async_n_i,
    input  wire signed [11:0] v_alpha_i,
    input  wire signed [11:0] v_beta_i,
    input  wire [7:0]         deadtime_clks_i,
    output wire               pwm_uh_o,
    output wire               pwm_ul_o,
    output wire               pwm_vh_o,
    output wire               pwm_vl_o,
    output wire               pwm_wh_o,
    output wire               pwm_wl_o,
    output reg                adc_trig_o,
    output reg  [10:0]        duty_u_o,
    output reg  [10:0]        duty_v_o,
    output reg  [10:0]        duty_w_o
);

    // Enforce non-bypassable silicon minimum dead-time floor
    wire [7:0] eff_dt = (deadtime_clks_i < MIN_DEADTIME_CLK) ? MIN_DEADTIME_CLK : deadtime_clks_i;

    // -------------------------------------------------------------------------
    // 1. Inverse Clarke + Min/Max Space-Vector Zero-Sequence Injection (Q3)
    //    sqrt(3)/2 ~= 111 / 128 = 0.8671875 (0.13% error, zero DSP blocks)
    // -------------------------------------------------------------------------
    wire signed [15:0] alpha_ext = {{4{v_alpha_i[11]}}, v_alpha_i};
    wire signed [19:0] beta_ext  = {{8{v_beta_i[11]}},  v_beta_i};

    wire signed [15:0] va_comb   = alpha_ext <<< 3;
    wire signed [15:0] half_a    = alpha_ext <<< 2;
    // 111 * beta = (128 - 16 - 1) * beta, shifted >>> 4 into Q3
    wire signed [19:0] s3_b_q7   = (beta_ext <<< 7) - (beta_ext <<< 4) - beta_ext;
    wire signed [19:0] s3_b_sh   = s3_b_q7 >>> 4;

    // Optional 4-stage arithmetic pipeline (1'b1 for iCE40 LUT4 Fmax; 1'b0 for SKY130 2x2 area)
    reg signed [15:0] va_s1_q, half_a_s1_q, s3_b_s1_q;
    reg signed [15:0] va_q8, vb_q8, vc_q8;
    reg signed [15:0] va_s3_q, vb_s3_q, vc_s3_q, vmid_s3_q;
    reg signed [12:0] u_sv, v_sv, w_sv;

    wire signed [15:0] va_s1_m     = PIPELINE_SVPWM ? va_s1_q     : va_comb;
    wire signed [15:0] half_a_s1_m = PIPELINE_SVPWM ? half_a_s1_q : half_a;
    wire signed [15:0] s3_b_s1_m   = PIPELINE_SVPWM ? s3_b_s1_q   : s3_b_sh[15:0];

    wire signed [15:0] va_q8_w     = va_s1_m;
    wire signed [15:0] vb_q8_w     = -half_a_s1_m + s3_b_s1_m;
    wire signed [15:0] vc_q8_w     = -half_a_s1_m - s3_b_s1_m;

    wire signed [15:0] va_q8_m     = PIPELINE_SVPWM ? va_q8       : va_q8_w;
    wire signed [15:0] vb_q8_m     = PIPELINE_SVPWM ? vb_q8       : vb_q8_w;
    wire signed [15:0] vc_q8_m     = PIPELINE_SVPWM ? vc_q8       : vc_q8_w;

    // Parallel pairwise comparisons so vmax/vmin take 1 comparator depth instead of 2!
    wire ab_gt = (va_q8_m > vb_q8_m);
    wire ac_gt = (va_q8_m > vc_q8_m);
    wire bc_gt = (vb_q8_m > vc_q8_m);

    wire signed [15:0] vmax_q8 = (ab_gt && ac_gt) ? va_q8_m : (bc_gt ? vb_q8_m : vc_q8_m);
    wire signed [15:0] vmin_q8 = (!ab_gt && !ac_gt) ? va_q8_m : (!bc_gt ? vb_q8_m : vc_q8_m);
    wire signed [15:0] vmid_w  = (vmax_q8 + vmin_q8) >>> 1;

    wire signed [15:0] va_s3_m   = PIPELINE_SVPWM ? va_s3_q   : va_q8_m;
    wire signed [15:0] vb_s3_m   = PIPELINE_SVPWM ? vb_s3_q   : vb_q8_m;
    wire signed [15:0] vc_s3_m   = PIPELINE_SVPWM ? vc_s3_q   : vc_q8_m;
    wire signed [15:0] vmid_s3_m = PIPELINE_SVPWM ? vmid_s3_q : vmid_w;

    wire signed [15:0] u_sv_sh = (va_s3_m - vmid_s3_m) >>> 4;
    wire signed [15:0] v_sv_sh = (vb_s3_m - vmid_s3_m) >>> 4;
    wire signed [15:0] w_sv_sh = (vc_s3_m - vmid_s3_m) >>> 4;

    wire signed [12:0] u_sv_m  = PIPELINE_SVPWM ? u_sv : u_sv_sh[12:0];
    wire signed [12:0] v_sv_m  = PIPELINE_SVPWM ? v_sv : v_sv_sh[12:0];
    wire signed [12:0] w_sv_m  = PIPELINE_SVPWM ? w_sv : w_sv_sh[12:0];

    wire _unused_sv = &{
        1'b0, s3_b_sh[19:16], u_sv_sh[15:13], v_sv_sh[15:13], w_sv_sh[15:13],
        va_s1_q, half_a_s1_q, s3_b_s1_q, va_q8, vb_q8, vc_q8,
        va_s3_q, vb_s3_q, vc_s3_q, vmid_s3_q, u_sv, v_sv, w_sv
    };

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            va_s1_q   <= 16'sd0; half_a_s1_q <= 16'sd0; s3_b_s1_q <= 16'sd0;
            va_q8     <= 16'sd0; vb_q8       <= 16'sd0; vc_q8     <= 16'sd0;
            va_s3_q   <= 16'sd0; vb_s3_q     <= 16'sd0; vc_s3_q   <= 16'sd0;
            vmid_s3_q <= 16'sd0;
            u_sv      <= 13'sd0; v_sv        <= 13'sd0; w_sv      <= 13'sd0;
        end else begin
            va_s1_q     <= va_comb;
            half_a_s1_q <= half_a;
            s3_b_s1_q   <= s3_b_sh[15:0];

            va_q8       <= va_q8_w;
            vb_q8       <= vb_q8_w;
            vc_q8       <= vc_q8_w;

            va_s3_q     <= va_q8_m;
            vb_s3_q     <= vb_q8_m;
            vc_s3_q     <= vc_q8_m;
            vmid_s3_q   <= vmid_w;

            u_sv        <= u_sv_sh[12:0];
            v_sv        <= v_sv_sh[12:0];
            w_sv        <= w_sv_sh[12:0];
        end
    end

    // Reserve (eff_dt + 4) clocks below HALF_PERIOD so high-side bootstrap caps refresh
    // every cycle and all 3 low-side switches are settled ON when adc_trig_o fires at apex.
    wire [10:0] max_duty_lim = HALF_PERIOD - {3'd0, eff_dt} - 11'd4;
    wire signed [13:0] mid_cnt = {3'd0, (HALF_PERIOD >> 1)};
    wire signed [13:0] max_cnt = {3'd0, max_duty_lim};

    function automatic [10:0] clamp_duty;
        input signed [13:0] raw_val;
        input signed [13:0] hi_lim;
        begin
            if (raw_val <= 14'sd0)
                clamp_duty = 11'd0;
            else if (raw_val >= hi_lim)
                clamp_duty = hi_lim[10:0];
            else
                clamp_duty = raw_val[10:0];
        end
    endfunction

    wire [10:0] next_duty_u = clamp_duty(mid_cnt + {u_sv_m[12], u_sv_m}, max_cnt);
    wire [10:0] next_duty_v = clamp_duty(mid_cnt + {v_sv_m[12], v_sv_m}, max_cnt);
    wire [10:0] next_duty_w = clamp_duty(mid_cnt + {w_sv_m[12], w_sv_m}, max_cnt);

    // -------------------------------------------------------------------------
    // 2. Symmetric Up/Down Triangle Carrier & Double-Buffered Duty Shadow Latch
    // -------------------------------------------------------------------------
    reg [10:0] carrier_q;
    reg        dir_down_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            carrier_q  <= 11'd0;
            dir_down_q <= 1'b0;
            adc_trig_o <= 1'b0;
            duty_u_o   <= HALF_PERIOD >> 1;
            duty_v_o   <= HALF_PERIOD >> 1;
            duty_w_o   <= HALF_PERIOD >> 1;
        end else if (!enable_i) begin
            carrier_q  <= 11'd0;
            dir_down_q <= 1'b0;
            adc_trig_o <= 1'b0;
            duty_u_o   <= HALF_PERIOD >> 1;
            duty_v_o   <= HALF_PERIOD >> 1;
            duty_w_o   <= HALF_PERIOD >> 1;
        end else begin
            adc_trig_o <= 1'b0;
            if (!dir_down_q) begin
                if (carrier_q >= (HALF_PERIOD - 11'd1)) begin
                    carrier_q  <= HALF_PERIOD;
                    dir_down_q <= 1'b1;
                    adc_trig_o <= 1'b1; // Center of V0(0,0,0) low-side shunt window
                    duty_u_o   <= next_duty_u;
                    duty_v_o   <= next_duty_v;
                    duty_w_o   <= next_duty_w;
                end else begin
                    carrier_q <= carrier_q + 11'd1;
                end
            end else begin
                if (carrier_q <= 11'd1) begin
                    carrier_q  <= 11'd0;
                    dir_down_q <= 1'b0;
                    duty_u_o   <= next_duty_u;
                    duty_v_o   <= next_duty_v;
                    duty_w_o   <= next_duty_w;
                end else begin
                    carrier_q <= carrier_q - 11'd1;
                end
            end
        end
    end

    wire raw_u = (carrier_q < duty_u_o);
    wire raw_v = (carrier_q < duty_v_o);
    wire raw_w = (carrier_q < duty_w_o);

    // -------------------------------------------------------------------------
    // 3. Asymmetric Turn-On Delay Dead-Time Generators (U, V, W Half-Bridges)
    // -------------------------------------------------------------------------
    reg [7:0] dt_uh_cnt, dt_ul_cnt;
    reg [7:0] dt_vh_cnt, dt_vl_cnt;
    reg [7:0] dt_wh_cnt, dt_wl_cnt;
    reg       uh_q, ul_q, vh_q, vl_q, wh_q, wl_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dt_uh_cnt <= 8'd0; dt_ul_cnt <= 8'd0;
            dt_vh_cnt <= 8'd0; dt_vl_cnt <= 8'd0;
            dt_wh_cnt <= 8'd0; dt_wl_cnt <= 8'd0;
            uh_q <= 1'b0; ul_q <= 1'b0;
            vh_q <= 1'b0; vl_q <= 1'b0;
            wh_q <= 1'b0; wl_q <= 1'b0;
        end else if (!enable_i) begin
            dt_uh_cnt <= 8'd0; dt_ul_cnt <= 8'd0;
            dt_vh_cnt <= 8'd0; dt_vl_cnt <= 8'd0;
            dt_wh_cnt <= 8'd0; dt_wl_cnt <= 8'd0;
            uh_q <= 1'b0; ul_q <= 1'b0;
            vh_q <= 1'b0; vl_q <= 1'b0;
            wh_q <= 1'b0; wl_q <= 1'b0;
        end else begin
            // Phase U
            if (raw_u) begin
                ul_q      <= 1'b0;
                dt_ul_cnt <= 8'd0;
                if (dt_uh_cnt >= eff_dt)
                    uh_q <= 1'b1;
                else
                    dt_uh_cnt <= dt_uh_cnt + 8'd1;
            end else begin
                uh_q      <= 1'b0;
                dt_uh_cnt <= 8'd0;
                if (dt_ul_cnt >= eff_dt)
                    ul_q <= 1'b1;
                else
                    dt_ul_cnt <= dt_ul_cnt + 8'd1;
            end

            // Phase V
            if (raw_v) begin
                vl_q      <= 1'b0;
                dt_vl_cnt <= 8'd0;
                if (dt_vh_cnt >= eff_dt)
                    vh_q <= 1'b1;
                else
                    dt_vh_cnt <= dt_vh_cnt + 8'd1;
            end else begin
                vh_q      <= 1'b0;
                dt_vh_cnt <= 8'd0;
                if (dt_vl_cnt >= eff_dt)
                    vl_q <= 1'b1;
                else
                    dt_vl_cnt <= dt_vl_cnt + 8'd1;
            end

            // Phase W
            if (raw_w) begin
                wl_q      <= 1'b0;
                dt_wl_cnt <= 8'd0;
                if (dt_wh_cnt >= eff_dt)
                    wh_q <= 1'b1;
                else
                    dt_wh_cnt <= dt_wh_cnt + 8'd1;
            end else begin
                wh_q      <= 1'b0;
                dt_wh_cnt <= 8'd0;
                if (dt_wl_cnt >= eff_dt)
                    wl_q <= 1'b1;
                else
                    dt_wl_cnt <= dt_wl_cnt + 8'd1;
            end
        end
    end

    // Final pad-level combinational Safe-Torque-Off (STO) gate (<5 ns cutoff even if clk halts)
    wire gate_allow = enable_i & sto_async_n_i;
    assign pwm_uh_o = uh_q & gate_allow & (~ul_q);
    assign pwm_ul_o = ul_q & gate_allow & (~uh_q);
    assign pwm_vh_o = vh_q & gate_allow & (~vl_q);
    assign pwm_vl_o = vl_q & gate_allow & (~vh_q);
    assign pwm_wh_o = wh_q & gate_allow & (~wl_q);
    assign pwm_wl_o = wl_q & gate_allow & (~wh_q);

endmodule

`default_nettype wire
