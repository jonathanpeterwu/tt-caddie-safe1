`timescale 1ns / 1ps
`default_nettype none

/**
 * CADDIE-SAFE-1 Silicon IP: CDC-Synchronized 40-Bit Mode-0 SPI Slave
 *                           with Hardware AUTOSAR CRC-8 Frame Guard
 *
 * Frame Format (40 SCK clocks while spi_cs_n == 0, MSB-first):
 *   Byte 0 [39:32]: {reg_sel[2:0], drive_req, fault_clear, 3'b000}
 *     - reg_sel == 3'd0 : Heartbeat + Dead-Time Config (Byte 2 = deadtime_clks[7:0])
 *     - reg_sel == 3'd1 : Left  v_alpha_l[11:0]  ({Byte1[3:0], Byte2[7:0]})
 *     - reg_sel == 3'd2 : Left  v_beta_l[11:0]   ({Byte1[3:0], Byte2[7:0]})
 *     - reg_sel == 3'd3 : Right v_alpha_r[11:0]  ({Byte1[3:0], Byte2[7:0]})
 *     - reg_sel == 3'd4 : Right v_beta_r[11:0]   ({Byte1[3:0], Byte2[7:0]})
 *     - reg_sel == 3'd5 : Atomic Left  {v_alpha_s8, v_beta_s8} <<< 2 (open-loop)
 *     - reg_sel == 3'd6 : Atomic Right {v_alpha_s8, v_beta_s8} <<< 2 (open-loop)
 *     - reg_sel == 3'd7 : Atomic Closed-Loop Torque {i_q_ref_l_s8, i_q_ref_r_s8} <<< 2
 *   Byte 1 [31:24]: data_hi[7:0] (or optional kp_q8[7:0] when reg_sel == 0 and != 0)
 *   Byte 2 [23:16]: data_lo[7:0]
 *   Byte 3 [15:8] : seq[7:0]   (rolling sequence counter for watchdog)
 *   Byte 4 [7:0]  : crc8[7:0]  (AUTOSAR CRC-8 salted with CAN-ID 0x0101 LE)
 */
module spi_reg_if #(
    parameter [7:0] DEFAULT_DEADTIME_CLKS = 8'd25,
    parameter [7:0] DEFAULT_KP_Q8         = 8'd128,
    parameter [7:0] DEFAULT_KI_Q8         = 8'd64
) (
    input  wire               clk,
    input  wire               rst_n,
    // External SPI pins (asynchronous to 50 MHz core clk)
    input  wire               spi_cs_n_i,
    input  wire               spi_sck_i,
    input  wire               spi_mosi_i,
    output wire               spi_miso_o,
    // Live Telemetry Inputs for MISO readback
    input  wire [2:0]         state_i,
    input  wire [8:0]         fault_flags_i,
    input  wire               drive_enable_i,
    input  wire               sto_active_i,
    input  wire               swap_warn_15s_i,
    // Verified Command & FOC Vector / Torque Register Outputs
    output reg                cmd_valid_pulse_o,
    output reg  [7:0]         cmd_seq_o,
    output reg                cmd_drive_req_o,
    output reg                cmd_fault_clear_o,
    output reg                foc_closed_loop_en_o,
    output reg  signed [11:0] v_alpha_l_o,
    output reg  signed [11:0] v_beta_l_o,
    output reg  signed [11:0] v_alpha_r_o,
    output reg  signed [11:0] v_beta_r_o,
    output reg  signed [11:0] i_q_ref_l_o,
    output reg  signed [11:0] i_q_ref_r_o,
    output reg  [7:0]         kp_q8_o,
    output reg  [7:0]         ki_q8_o,
    output reg  [7:0]         deadtime_clks_o,
    output reg                dft_fast_ms_en_o,
    output reg  [3:0]         crc_err_cnt_o
);

    // Precomputed AUTOSAR CRC-8 seed after salting Init=0xFF with 16-bit ID 0x0101 (0x01, 0x01):
    //   step(0xFF, 0x01) = 0x6D  ->  step(0x6D, 0x01) = 0x7E
    localparam [7:0] CRC_SEED_ID_0101 = 8'h7E;

    // 2-FF CDC Synchronizers + Edge Detectors
    reg [2:0] cs_sync_q;
    reg [2:0] sck_sync_q;
    reg [1:0] mosi_sync_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs_sync_q   <= 3'b111;
            sck_sync_q  <= 3'b000;
            mosi_sync_q <= 2'b00;
        end else begin
            cs_sync_q   <= {cs_sync_q[1:0],  spi_cs_n_i};
            sck_sync_q  <= {sck_sync_q[1:0], spi_sck_i};
            mosi_sync_q <= {mosi_sync_q[0],  spi_mosi_i};
        end
    end

    wire cs_active = ~cs_sync_q[1];
    wire cs_fall   = (cs_sync_q[2] == 1'b1) && (cs_sync_q[1] == 1'b0);
    wire sck_rise  = cs_active && (sck_sync_q[2] == 1'b0) && (sck_sync_q[1] == 1'b1);
    wire sck_fall  = cs_active && (sck_sync_q[2] == 1'b1) && (sck_sync_q[1] == 1'b0);
    wire mosi_bit  = mosi_sync_q[1];

    // Instantiate hardware AUTOSAR CRC-8 engine
    reg        crc_init_r;
    reg        crc_bval_r;
    reg  [7:0] crc_bin_r;
    wire [7:0] crc_raw_unused;
    wire [7:0] crc_final_w;
    wire [7:0] crc_next_unused;

    autosar_crc8 u_crc8 (
        .clk              (clk),
        .rst_n            (rst_n),
        .init_en_i        (crc_init_r),
        .init_seed_i      (CRC_SEED_ID_0101),
        .byte_valid_i     (crc_bval_r),
        .byte_in_i        (crc_bin_r),
        .crc_raw_o        (crc_raw_unused),
        .crc_final_o      (crc_final_w),
        .crc_next_final_o (crc_next_unused)
    );

    wire _unused_ok = &{1'b0, crc_raw_unused, crc_next_unused};

    reg [5:0]  bit_cnt_q;
    reg [39:0] rx_shreg_q;
    reg [39:0] tx_shreg_q;
    reg        frame_done_q;

    wire [39:0] rx_shifted = {rx_shreg_q[38:0], mosi_bit};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bit_cnt_q         <= 6'd0;
            rx_shreg_q        <= 40'd0;
            tx_shreg_q        <= {8'h80, 8'h00, 8'h00, 8'h00, 8'hA5};
            frame_done_q      <= 1'b0;
            crc_init_r        <= 1'b0;
            crc_bval_r        <= 1'b0;
            crc_bin_r         <= 8'h00;
            cmd_valid_pulse_o    <= 1'b0;
            cmd_seq_o            <= 8'h00;
            cmd_drive_req_o      <= 1'b0;
            cmd_fault_clear_o    <= 1'b0;
            foc_closed_loop_en_o <= 1'b0;
            v_alpha_l_o          <= 12'sd0;
            v_beta_l_o           <= 12'sd0;
            v_alpha_r_o          <= 12'sd0;
            v_beta_r_o           <= 12'sd0;
            i_q_ref_l_o          <= 12'sd0;
            i_q_ref_r_o          <= 12'sd0;
            kp_q8_o              <= DEFAULT_KP_Q8;
            ki_q8_o              <= DEFAULT_KI_Q8;
            deadtime_clks_o      <= DEFAULT_DEADTIME_CLKS;
            dft_fast_ms_en_o     <= 1'b0;
            crc_err_cnt_o        <= 4'd0;
        end else begin
            crc_init_r        <= 1'b0;
            crc_bval_r        <= 1'b0;
            frame_done_q      <= 1'b0;
            cmd_valid_pulse_o <= 1'b0;

            if (cs_fall) begin
                bit_cnt_q  <= 6'd0;
                crc_init_r <= 1'b1;
                tx_shreg_q <= {
                    {1'b1, sto_active_i, drive_enable_i, swap_warn_15s_i, foc_closed_loop_en_o, state_i},
                    fault_flags_i[7:0],
                    {crc_err_cnt_o, 3'b000, fault_flags_i[8]},
                    cmd_seq_o,
                    8'hA5
                };
            end else if (!cs_active) begin
                bit_cnt_q <= 6'd0;
            end else begin
                if (sck_rise && (bit_cnt_q < 6'd40)) begin
                    rx_shreg_q <= rx_shifted;
                    bit_cnt_q  <= bit_cnt_q + 6'd1;

                    // Feed each completed payload byte (Bytes 0..3) into AUTOSAR CRC-8
                    if ((bit_cnt_q == 6'd7) || (bit_cnt_q == 6'd15)
                        || (bit_cnt_q == 6'd23) || (bit_cnt_q == 6'd31)) begin
                        crc_bval_r <= 1'b1;
                        crc_bin_r  <= rx_shifted[7:0];
                    end

                    if (bit_cnt_q == 6'd39) begin
                        frame_done_q <= 1'b1;
                    end
                end

                if (sck_fall && (bit_cnt_q > 6'd0) && (bit_cnt_q < 6'd40)) begin
                    tx_shreg_q <= {tx_shreg_q[38:0], 1'b0};
                end
            end

            // Commit registers ONLY if received CRC-8 matches hardware AUTOSAR CRC-8
            if (frame_done_q) begin
                if (rx_shreg_q[7:0] == crc_final_w) begin
                    cmd_valid_pulse_o <= 1'b1;
                    cmd_seq_o         <= rx_shreg_q[15:8];
                    cmd_drive_req_o   <= rx_shreg_q[36];
                    cmd_fault_clear_o <= rx_shreg_q[35];

                    case (rx_shreg_q[39:37])
                        3'd0: begin
                            dft_fast_ms_en_o <= rx_shreg_q[32];
                            if (rx_shreg_q[31:24] != 8'd0)
                                kp_q8_o <= rx_shreg_q[31:24];
                            if (rx_shreg_q[23:16] != 8'd0)
                                deadtime_clks_o <= rx_shreg_q[23:16];
                        end
                        3'd1: begin
                            foc_closed_loop_en_o <= 1'b0;
                            v_alpha_l_o          <= $signed(rx_shreg_q[27:16]);
                        end
                        3'd2: begin
                            foc_closed_loop_en_o <= 1'b0;
                            v_beta_l_o           <= $signed(rx_shreg_q[27:16]);
                        end
                        3'd3: begin
                            foc_closed_loop_en_o <= 1'b0;
                            v_alpha_r_o          <= $signed(rx_shreg_q[27:16]);
                        end
                        3'd4: begin
                            foc_closed_loop_en_o <= 1'b0;
                            v_beta_r_o           <= $signed(rx_shreg_q[27:16]);
                        end
                        3'd5: begin
                            foc_closed_loop_en_o <= 1'b0;
                            v_alpha_l_o <= $signed({{2{rx_shreg_q[31]}}, rx_shreg_q[31:24], 2'b00});
                            v_beta_l_o  <= $signed({{2{rx_shreg_q[23]}}, rx_shreg_q[23:16], 2'b00});
                        end
                        3'd6: begin
                            foc_closed_loop_en_o <= 1'b0;
                            v_alpha_r_o <= $signed({{2{rx_shreg_q[31]}}, rx_shreg_q[31:24], 2'b00});
                            v_beta_r_o  <= $signed({{2{rx_shreg_q[23]}}, rx_shreg_q[23:16], 2'b00});
                        end
                        3'd7: begin
                            foc_closed_loop_en_o <= 1'b1;
                            i_q_ref_l_o <= $signed({{2{rx_shreg_q[31]}}, rx_shreg_q[31:24], 2'b00});
                            i_q_ref_r_o <= $signed({{2{rx_shreg_q[23]}}, rx_shreg_q[23:16], 2'b00});
                        end
                    endcase
                end else begin
                    if (crc_err_cnt_o != 4'hF)
                        crc_err_cnt_o <= crc_err_cnt_o + 4'd1;
                end
            end
        end
    end

    assign spi_miso_o = cs_active ? tx_shreg_q[39] : 1'b0;

endmodule

`default_nettype wire
