`timescale 1ns / 1ps
`default_nettype none

/**
 * TinyTapeout (SkyWater SKY130 130nm Shuttle) 2x2 Tile Top-Level Wrapper
 * Project : CADDIE-SAFE-1 Rev B0 Deterministic Dual-FOC & Safety Co-Processor ASIC
 *
 * Pin Mapping (24 Standard TinyTapeout User IOs — 100% Rev A0 Pin-Compatible):
 *   ui_in[0]  : estop_n_pad     (Active-LOW Hardware NC E-Stop)
 *   ui_in[1]  : pack_pres_n_pad (Active-LOW Chogori FC09 Early-Break PRES#)
 *   ui_in[2]  : ovp_n_pad       (Active-LOW >30.5 V Bus OVP Comparator)
 *   ui_in[3]  : ocp_n_pad       (Active-LOW >70.0 A Bus OCP Comparator)
 *   ui_in[4]  : vbus_pg_pad     (Active-HIGH V_bus >= 22.0 V Power-Good)
 *   ui_in[5]  : spi_cs_n_pad    (SPI Chip Select, Active-LOW)
 *   ui_in[6]  : spi_sck_pad     (SPI Serial Clock, <= 10 MHz)
 *   ui_in[7]  : spi_mosi_pad    (SPI Host -> ASIC MOSI)
 *
 *   uo_out[0] : l_pwm_uh_pad    (Left Hub Phase U High-Side)
 *   uo_out[1] : l_pwm_ul_pad    (Left Hub Phase U Low-Side)
 *   uo_out[2] : l_pwm_vh_pad    (Left Hub Phase V High-Side)
 *   uo_out[3] : l_pwm_vl_pad    (Left Hub Phase V Low-Side)
 *   uo_out[4] : l_pwm_wh_pad    (Left Hub Phase W High-Side)
 *   uo_out[5] : l_pwm_wl_pad    (Left Hub Phase W Low-Side)
 *   uo_out[6] : contactor_en    (Kilovac Main Bus Contactor Enable)
 *   uo_out[7] : emb_release_en  (Electromagnetic Hill-Hold Brake Release)
 *
 *   uio_out[0]: r_pwm_uh_pad    (Right Hub Phase U High-Side)
 *   uio_out[1]: r_pwm_ul_pad    (Right Hub Phase U Low-Side)
 *   uio_out[2]: r_pwm_vh_pad    (Right Hub Phase V High-Side)
 *   uio_out[3]: r_pwm_vl_pad    (Right Hub Phase V Low-Side)
 *   uio_out[4]: r_pwm_wh_pad    (Right Hub Phase W High-Side)
 *   uio_out[5]: r_pwm_wl_pad    (Right Hub Phase W Low-Side)
 *   uio_out[6]: spi_miso_pad    (SPI ASIC -> Host MISO)
 *   uio_out[7]: holdup_or_prechg(Hold-Up / Pre-Charge Bridge Mux: prechg | holdup)
 */
module tt_um_caddie_safe1 (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (1=output)
    input  wire       ena,      // Always 1 when tile is powered
    input  wire       clk,      // 50 MHz tile clock
    input  wire       rst_n     // Active-LOW reset
);

    wire adc_trig_w;
    wire prechg_en_w;
    wire holdup_en_w;
    wire swap_warn_w;
    wire fault_irq_n_w;
    wire enc_cs_n_w;
    wire enc_sck_w;
    wire enc_mosi_w;

    caddie_safe1_top #(
        .ENABLE_ONCHIP_CORDIC (1'b0)
    ) u_core (
        .clk                (clk),
        .rst_n              (rst_n),
        .estop_n_pad        (ui_in[0]),
        .pack_pres_n_pad    (ui_in[1]),
        .ovp_n_pad          (ui_in[2]),
        .ocp_n_pad          (ui_in[3]),
        .vbus_pg_pad        (ui_in[4]),
        .spi_cs_n_pad       (ui_in[5]),
        .spi_sck_pad        (ui_in[6]),
        .spi_mosi_pad       (ui_in[7]),
        .spi_miso_pad       (uio_out[6]),
        .l_pwm_uh_pad       (uo_out[0]),
        .l_pwm_ul_pad       (uo_out[1]),
        .l_pwm_vh_pad       (uo_out[2]),
        .l_pwm_vl_pad       (uo_out[3]),
        .l_pwm_wh_pad       (uo_out[4]),
        .l_pwm_wl_pad       (uo_out[5]),
        .r_pwm_uh_pad       (uio_out[0]),
        .r_pwm_ul_pad       (uio_out[1]),
        .r_pwm_vh_pad       (uio_out[2]),
        .r_pwm_vl_pad       (uio_out[3]),
        .r_pwm_wh_pad       (uio_out[4]),
        .r_pwm_wl_pad       (uio_out[5]),
        .adc_trig_pad       (adc_trig_w),
        .prechg_en_pad      (prechg_en_w),
        .contactor_en_pad   (uo_out[6]),
        .emb_release_en_pad (uo_out[7]),
        .holdup_en_pad      (holdup_en_w),
        .swap_warn_15s_pad  (swap_warn_w),
        .fault_irq_n_pad    (fault_irq_n_w),
        .enc_cs_n_pad       (enc_cs_n_w),
        .enc_sck_pad        (enc_sck_w),
        .enc_mosi_pad       (enc_mosi_w),
        .enc_l_miso_pad     (1'b0),
        .enc_r_miso_pad     (1'b0),
        .adc_sdata_pad      (1'b0)
    );

    assign uio_out[7] = prechg_en_w | holdup_en_w;
    assign uio_oe     = 8'b1111_1111; // All 8 bidirectional pads driven as outputs

    wire _unused_tt = &{
        1'b0, ena, uio_in, adc_trig_w, swap_warn_w, fault_irq_n_w,
        enc_cs_n_w, enc_sck_w, enc_mosi_w
    };

endmodule

`default_nettype wire
