`timescale 1ns / 1ps
`default_nettype none

/**
 * CADDIE-SAFE-1 Rev B0 Companion ASIC / FPGA Top-Level (QFN-48 / Standalone Die)
 *
 * Deterministic Dual-Axis Closed-Loop CORDIC d/q FOC + 7-Segment SVPWM Modulator,
 * AS5047P 14-Bit SPI Mode-1 Parity Guard, AUTOSAR CRC-8 Host SPI Slave,
 * Arc-Free 60s Hot-Swap Controller & <5 ns Asynchronous Safe-Torque-Off (STO).
 */
module caddie_safe1_top #(
    parameter [19:0] CLKS_PER_MS          = 20'd50_000,
    parameter [10:0] PWM_HALF_PERIOD      = 11'd1000,
    parameter [7:0]  DEFAULT_DEADTIME_CLK = 8'd25,
    parameter [4:0]  MOTOR_POLE_PAIRS     = 5'd15,
    parameter [3:0]  ENC_SCK_HALF_CLKS    = 4'd3,
    parameter [0:0]  ENABLE_ONCHIP_CORDIC = 1'b1
) (
    input  wire        clk,
    input  wire        rst_n,
    // Hardware Safety & Power-Path Sense Pads
    input  wire        estop_n_pad,     // NC hardware E-Stop loop (LOW = immediate STO)
    input  wire        pack_pres_n_pad, // Chogori FC09 early-break PRES# (LOW = seated)
    input  wire        ovp_n_pad,       // >30.5 V bus comparator (LOW = fault)
    input  wire        ocp_n_pad,       // >70.0 A bus shunt comparator (LOW = fault)
    input  wire        vbus_pg_pad,     // V_bus >= 22.0 V pre-charge power-good
    // Host SPI Control & Telemetry Bus (Orin Nano / STM32G474)
    input  wire        spi_cs_n_pad,
    input  wire        spi_sck_pad,
    input  wire        spi_mosi_pad,
    output wire        spi_miso_pad,
    // Left Hub Motor 3-Phase Complementary Gate Outputs (DRV8353RS #1)
    output wire        l_pwm_uh_pad,
    output wire        l_pwm_ul_pad,
    output wire        l_pwm_vh_pad,
    output wire        l_pwm_vl_pad,
    output wire        l_pwm_wh_pad,
    output wire        l_pwm_wl_pad,
    // Right Hub Motor 3-Phase Complementary Gate Outputs (DRV8353RS #2)
    output wire        r_pwm_uh_pad,
    output wire        r_pwm_ul_pad,
    output wire        r_pwm_vh_pad,
    output wire        r_pwm_vl_pad,
    output wire        r_pwm_wh_pad,
    output wire        r_pwm_wl_pad,
    // Synchronized Shunt ADC Trigger & High-Current Power Path Enables
    output wire        adc_trig_pad,
    output wire        prechg_en_pad,
    output wire        contactor_en_pad,
    output wire        emb_release_en_pad,
    output wire        holdup_en_pad,
    output wire        swap_warn_15s_pad,
    output wire        fault_irq_n_pad,
    // Rev B0 Closed-Loop Sensor SPI Master (AS5047P Dual Encoders + 4-Ch Shunt SAR ADC)
    output wire        enc_cs_n_pad,
    output wire        enc_sck_pad,
    output wire        enc_mosi_pad,
    input  wire        enc_l_miso_pad,
    input  wire        enc_r_miso_pad,
    input  wire        adc_sdata_pad
);

    // -------------------------------------------------------------------------
    // 1. 2-FF Metastability Synchronizers on External Asynchronous Sense Pads
    // -------------------------------------------------------------------------
    reg [1:0] estop_sync_q;
    reg [1:0] pres_sync_q;
    reg [1:0] ovp_sync_q;
    reg [1:0] ocp_sync_q;
    reg [1:0] pg_sync_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            estop_sync_q <= 2'b00;
            pres_sync_q  <= 2'b11;
            ovp_sync_q   <= 2'b11;
            ocp_sync_q   <= 2'b11;
            pg_sync_q    <= 2'b00;
        end else begin
            estop_sync_q <= {estop_sync_q[0], estop_n_pad};
            pres_sync_q  <= {pres_sync_q[0],  pack_pres_n_pad};
            ovp_sync_q   <= {ovp_sync_q[0],   ovp_n_pad};
            ocp_sync_q   <= {ocp_sync_q[0],   ocp_n_pad};
            pg_sync_q    <= {pg_sync_q[0],    vbus_pg_pad};
        end
    end

    // Asynchronous pad-level STO override (active even if 50 MHz oscillator stops!)
    wire sto_async_ok = estop_n_pad & ovp_n_pad & ocp_n_pad;

    // -------------------------------------------------------------------------
    // 2. SPI Register & Hardware AUTOSAR CRC-8 Slave (Open-Loop + Closed-Loop Torque)
    // -------------------------------------------------------------------------
    wire               cmd_valid_pulse;
    wire [7:0]         cmd_seq;
    wire               cmd_drive_req;
    wire               cmd_fault_clear;
    wire               foc_closed_loop_en;
    wire signed [11:0] v_alpha_l, v_beta_l;
    wire signed [11:0] v_alpha_r, v_beta_r;
    wire signed [11:0] i_q_ref_l, i_q_ref_r;
    wire [7:0]         kp_q8_cfg, ki_q8_cfg;
    wire [7:0]         deadtime_clks;
    wire               dft_fast_ms_en;
    wire [3:0]         crc_err_cnt;

    wire [2:0]         fsm_state;
    wire [8:0]         fsm_faults;
    wire               fsm_drive_en;
    wire               fsm_prechg_en;
    wire               fsm_contactor_en;
    wire               fsm_emb_rel_en;
    wire               fsm_holdup_en;
    wire               fsm_swap_warn;
    wire               fsm_fault_irq_n;

    spi_reg_if #(
        .DEFAULT_DEADTIME_CLKS (DEFAULT_DEADTIME_CLK)
    ) u_spi (
        .clk                  (clk),
        .rst_n                (rst_n),
        .spi_cs_n_i           (spi_cs_n_pad),
        .spi_sck_i            (spi_sck_pad),
        .spi_mosi_i           (spi_mosi_pad),
        .spi_miso_o           (spi_miso_pad),
        .state_i              (fsm_state),
        .fault_flags_i        (fsm_faults),
        .drive_enable_i       (fsm_drive_en),
        .sto_active_i         (~sto_async_ok),
        .swap_warn_15s_i      (fsm_swap_warn),
        .cmd_valid_pulse_o    (cmd_valid_pulse),
        .cmd_seq_o            (cmd_seq),
        .cmd_drive_req_o      (cmd_drive_req),
        .cmd_fault_clear_o    (cmd_fault_clear),
        .foc_closed_loop_en_o (foc_closed_loop_en),
        .v_alpha_l_o          (v_alpha_l),
        .v_beta_l_o           (v_beta_l),
        .v_alpha_r_o          (v_alpha_r),
        .v_beta_r_o           (v_beta_r),
        .i_q_ref_l_o          (i_q_ref_l),
        .i_q_ref_r_o          (i_q_ref_r),
        .kp_q8_o              (kp_q8_cfg),
        .ki_q8_o              (ki_q8_cfg),
        .deadtime_clks_o      (deadtime_clks),
        .dft_fast_ms_en_o     (dft_fast_ms_en),
        .crc_err_cnt_o        (crc_err_cnt)
    );

    // -------------------------------------------------------------------------
    // 3. Dual AS5047P 14-Bit Mode-1 SPI Encoder Guards + 4-Ch Shunt SAR ADC Rx
    // -------------------------------------------------------------------------
    reg [1:0] adc_sync_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            adc_sync_q <= 2'b00;
        else
            adc_sync_q <= {adc_sync_q[0], adc_sdata_pad};
    end

    wire        fault_clr_stb = cmd_valid_pulse & cmd_fault_clear;
    wire [13:0] angle_14_l, theta_elec_l;
    wire [13:0] angle_14_r, theta_elec_r;
    wire        enc_sck_sample_stb;
    wire        enc_valid_l, enc_valid_r;
    wire [15:0] enc_raw_l, enc_raw_r;
    wire        enc_fault_l, enc_fault_r;
    wire        enc_l_cs_w, enc_l_sck_w, enc_l_mosi_w;
    wire        enc_r_cs_unused, enc_r_sck_unused, enc_r_mosi_unused, enc_r_stb_unused;

    as5047p_spi_master #(
        .POLE_PAIRS    (MOTOR_POLE_PAIRS),
        .SCK_HALF_CLKS (ENC_SCK_HALF_CLKS)
    ) u_enc_l (
        .clk              (clk),
        .rst_n            (rst_n),
        .fault_clear_i    (fault_clr_stb),
        .enc_cs_n_o       (enc_l_cs_w),
        .enc_sck_o        (enc_l_sck_w),
        .enc_mosi_o       (enc_l_mosi_w),
        .enc_miso_i       (enc_l_miso_pad),
        .angle_14_o       (angle_14_l),
        .theta_elec_o     (theta_elec_l),
        .sck_sample_stb_o (enc_sck_sample_stb),
        .frame_valid_o    (enc_valid_l),
        .raw_frame_o      (enc_raw_l),
        .enc_fault_o      (enc_fault_l)
    );

    assign enc_cs_n_pad = ENABLE_ONCHIP_CORDIC ? enc_l_cs_w   : 1'b1;
    assign enc_sck_pad  = ENABLE_ONCHIP_CORDIC ? enc_l_sck_w  : 1'b0;
    assign enc_mosi_pad = ENABLE_ONCHIP_CORDIC ? enc_l_mosi_w : 1'b0;

    as5047p_spi_master #(
        .POLE_PAIRS    (MOTOR_POLE_PAIRS),
        .SCK_HALF_CLKS (ENC_SCK_HALF_CLKS)
    ) u_enc_r (
        .clk              (clk),
        .rst_n            (rst_n),
        .fault_clear_i    (fault_clr_stb),
        .enc_cs_n_o       (enc_r_cs_unused),
        .enc_sck_o        (enc_r_sck_unused),
        .enc_mosi_o       (enc_r_mosi_unused),
        .enc_miso_i       (enc_r_miso_pad),
        .angle_14_o       (angle_14_r),
        .theta_elec_o     (theta_elec_r),
        .sck_sample_stb_o (enc_r_stb_unused),
        .frame_valid_o    (enc_valid_r),
        .raw_frame_o      (enc_raw_r),
        .enc_fault_o      (enc_fault_r)
    );

    reg [3:0]         adc_bit_cnt_q;
    reg [14:0]        adc_shreg_q;
    reg signed [11:0] i_a_l_q, i_b_l_q;
    reg signed [11:0] i_a_r_q, i_b_r_q;
    wire [15:0]       adc_next_w = {adc_shreg_q, adc_sync_q[1]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            adc_bit_cnt_q <= 4'd0;
            adc_shreg_q   <= 15'd0;
            i_a_l_q       <= 12'sd0;
            i_b_l_q       <= 12'sd0;
            i_a_r_q       <= 12'sd0;
            i_b_r_q       <= 12'sd0;
        end else if (enc_l_cs_w) begin
            adc_bit_cnt_q <= 4'd0;
        end else if (enc_sck_sample_stb) begin
            adc_shreg_q   <= adc_next_w[14:0];
            adc_bit_cnt_q <= adc_bit_cnt_q + 4'd1;
            if (adc_bit_cnt_q == 4'd15) begin
                case (adc_next_w[15:14])
                    2'b00: i_a_l_q <= $signed(adc_next_w[11:0]);
                    2'b01: i_b_l_q <= $signed(adc_next_w[11:0]);
                    2'b10: i_a_r_q <= $signed(adc_next_w[11:0]);
                    2'b11: i_b_r_q <= $signed(adc_next_w[11:0]);
                endcase
            end
        end
    end

    wire               adc_trig_l, adc_trig_r;
    wire               use_cl_foc     = ENABLE_ONCHIP_CORDIC & foc_closed_loop_en;
    wire               cordic_en      = fsm_drive_en & use_cl_foc;
    wire               enc_fault_comb = ENABLE_ONCHIP_CORDIC & (enc_fault_l | enc_fault_r);
    wire signed [11:0] foc_va_l, foc_vb_l, foc_id_l, foc_iq_l;
    wire signed [11:0] foc_va_r, foc_vb_r, foc_id_r, foc_iq_r;
    wire signed [13:0] sin_l, cos_l, sin_r, cos_r;
    wire               foc_val_l, foc_val_r;

    cordic_foc_loop u_cordic_l (
        .clk          (clk),
        .rst_n        (rst_n),
        .enable_i     (cordic_en),
        .sample_stb_i (adc_trig_l),
        .theta_elec_i (theta_elec_l),
        .i_a_i        (i_a_l_q),
        .i_b_i        (i_b_l_q),
        .i_q_ref_i    (i_q_ref_l),
        .kp_q8_i      (kp_q8_cfg),
        .ki_q8_i      (ki_q8_cfg),
        .v_alpha_o    (foc_va_l),
        .v_beta_o     (foc_vb_l),
        .i_d_o        (foc_id_l),
        .i_q_o        (foc_iq_l),
        .sin_q12_o    (sin_l),
        .cos_q12_o    (cos_l),
        .valid_o      (foc_val_l)
    );

    cordic_foc_loop u_cordic_r (
        .clk          (clk),
        .rst_n        (rst_n),
        .enable_i     (cordic_en),
        .sample_stb_i (adc_trig_r),
        .theta_elec_i (theta_elec_r),
        .i_a_i        (i_a_r_q),
        .i_b_i        (i_b_r_q),
        .i_q_ref_i    (i_q_ref_r),
        .kp_q8_i      (kp_q8_cfg),
        .ki_q8_i      (ki_q8_cfg),
        .v_alpha_o    (foc_va_r),
        .v_beta_o     (foc_vb_r),
        .i_d_o        (foc_id_r),
        .i_q_o        (foc_iq_r),
        .sin_q12_o    (sin_r),
        .cos_q12_o    (cos_r),
        .valid_o      (foc_val_r)
    );

    wire signed [11:0] mux_va_l = use_cl_foc ? foc_va_l : v_alpha_l;
    wire signed [11:0] mux_vb_l = use_cl_foc ? foc_vb_l : v_beta_l;
    wire signed [11:0] mux_va_r = use_cl_foc ? foc_va_r : v_alpha_r;
    wire signed [11:0] mux_vb_r = use_cl_foc ? foc_vb_r : v_beta_r;

    wire _unused_cordic = &{
        1'b0, angle_14_l, angle_14_r, enc_valid_l, enc_valid_r, enc_raw_l, enc_raw_r,
        enc_r_cs_unused, enc_r_sck_unused, enc_r_mosi_unused, enc_r_stb_unused,
        adc_next_w[13:12], foc_id_l, foc_iq_l, foc_id_r, foc_iq_r,
        sin_l, cos_l, sin_r, cos_r, foc_val_l, foc_val_r
    };

    // -------------------------------------------------------------------------
    // 4. Deterministic Safety, Pre-Charge, Encoder-Guard & 60s Hot-Swap FSM
    // -------------------------------------------------------------------------
    safety_sto_fsm #(
        .CLKS_PER_MS (CLKS_PER_MS)
    ) u_fsm (
        .clk                (clk),
        .rst_n              (rst_n),
        .estop_n_sync_i     (estop_sync_q[1]),
        .pack_pres_n_sync_i (pres_sync_q[1]),
        .ovp_n_sync_i       (ovp_sync_q[1]),
        .ocp_n_sync_i       (ocp_sync_q[1]),
        .vbus_pg_sync_i     (pg_sync_q[1]),
        .enc_fault_i        (enc_fault_comb),
        .cmd_valid_pulse_i  (cmd_valid_pulse),
        .cmd_seq_i          (cmd_seq),
        .cmd_drive_req_i    (cmd_drive_req),
        .cmd_fault_clear_i  (cmd_fault_clear),
        .dft_fast_ms_en_i   (dft_fast_ms_en),
        .state_o            (fsm_state),
        .fault_flags_o      (fsm_faults),
        .drive_enable_o     (fsm_drive_en),
        .prechg_en_o        (fsm_prechg_en),
        .contactor_en_o     (fsm_contactor_en),
        .emb_release_en_o   (fsm_emb_rel_en),
        .holdup_en_o        (fsm_holdup_en),
        .swap_warn_15s_o    (fsm_swap_warn),
        .fault_irq_n_o      (fsm_fault_irq_n)
    );

    // -------------------------------------------------------------------------
    // 5. Dual 7-Segment Space-Vector FOC Modulators (Left & Right 250W Hubs)
    // -------------------------------------------------------------------------
    wire [10:0] du_l, dv_l, dw_l;
    wire [10:0] du_r, dv_r, dw_r;

    svpwm_foc_axis #(
        .HALF_PERIOD    (PWM_HALF_PERIOD),
        .PIPELINE_SVPWM (ENABLE_ONCHIP_CORDIC)
    ) u_foc_left (
        .clk             (clk),
        .rst_n           (rst_n),
        .enable_i        (fsm_drive_en),
        .sto_async_n_i   (sto_async_ok),
        .v_alpha_i       (mux_va_l),
        .v_beta_i        (mux_vb_l),
        .deadtime_clks_i (deadtime_clks),
        .pwm_uh_o        (l_pwm_uh_pad),
        .pwm_ul_o        (l_pwm_ul_pad),
        .pwm_vh_o        (l_pwm_vh_pad),
        .pwm_vl_o        (l_pwm_vl_pad),
        .pwm_wh_o        (l_pwm_wh_pad),
        .pwm_wl_o        (l_pwm_wl_pad),
        .adc_trig_o      (adc_trig_l),
        .duty_u_o        (du_l),
        .duty_v_o        (dv_l),
        .duty_w_o        (dw_l)
    );

    svpwm_foc_axis #(
        .HALF_PERIOD    (PWM_HALF_PERIOD),
        .PIPELINE_SVPWM (ENABLE_ONCHIP_CORDIC)
    ) u_foc_right (
        .clk             (clk),
        .rst_n           (rst_n),
        .enable_i        (fsm_drive_en),
        .sto_async_n_i   (sto_async_ok),
        .v_alpha_i       (mux_va_r),
        .v_beta_i        (mux_vb_r),
        .deadtime_clks_i (deadtime_clks),
        .pwm_uh_o        (r_pwm_uh_pad),
        .pwm_ul_o        (r_pwm_ul_pad),
        .pwm_vh_o        (r_pwm_vh_pad),
        .pwm_vl_o        (r_pwm_vl_pad),
        .pwm_wh_o        (r_pwm_wh_pad),
        .pwm_wl_o        (r_pwm_wl_pad),
        .adc_trig_o      (adc_trig_r),
        .duty_u_o        (du_r),
        .duty_v_o        (dv_r),
        .duty_w_o        (dw_r)
    );

    wire _unused_top = &{
        1'b0, crc_err_cnt, adc_trig_r, du_l, dv_l, dw_l, du_r, dv_r, dw_r
    };

    // Combinational pad-level STO override on contactor & electromagnetic hill brake
    assign adc_trig_pad       = adc_trig_l;
    assign prechg_en_pad      = fsm_prechg_en    & sto_async_ok;
    assign contactor_en_pad   = fsm_contactor_en & sto_async_ok;
    assign emb_release_en_pad = fsm_emb_rel_en   & sto_async_ok;
    assign holdup_en_pad      = fsm_holdup_en;
    assign swap_warn_15s_pad  = fsm_swap_warn;
    assign fault_irq_n_pad    = fsm_fault_irq_n;

endmodule

`default_nettype wire
