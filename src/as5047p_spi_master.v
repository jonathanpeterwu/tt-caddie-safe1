`timescale 1ns / 1ps
`default_nettype none

/**
 * CADDIE-SAFE-1 Rev B0 Silicon IP: AS5047P 14-Bit Magnetic Encoder SPI Master
 *                                  with Even-Parity & Error-Flag Guard
 *
 * - SPI Mode-1 (CPOL = 0, CPHA = 1):
 *     * Transmits 16-bit `0xFFFF` (`PARC=1, RW=1 READ, ADDR=0x3FFF ANGLECOM`)
 *     * Shifts MOSI on rising edge of `enc_sck_o`, samples MISO on falling edge
 * - Frame Integrity Check on received `rx_word[15:0]`:
 *     * Bit [15]   : Even parity across all 16 bits (`^rx_word[15:0] == 1'b0`)
 *     * Bit [14]   : `EF == 1'b0` (no command/framing error inside AS5047P)
 *     * Bits [13:0]: 14-bit compensated mechanical angle `angle_14_o`
 * - Safety Guard:
 *     * Tracks consecutive parity / EF errors; `>= 4` consecutive bad frames
 *       asserts `enc_fault_o` until cleared by valid telemetry or `fault_clear_i`.
 * - Electrical Angle Projection:
 *     * `theta_elec_o = (angle_14_o * POLE_PAIRS)[13:0]` (default 15 pole-pairs
 *       for 30-magnet 250W direct-drive caddie hub wheels).
 */
module as5047p_spi_master #(
    parameter [4:0] POLE_PAIRS    = 5'd15,
    parameter [3:0] SCK_HALF_CLKS = 4'd3   // 50 MHz / (2*3) = 8.33 MHz (< 10 MHz AS5047P max)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        fault_clear_i,
    output reg         enc_cs_n_o,
    output reg         enc_sck_o,
    output wire        enc_mosi_o,
    input  wire        enc_miso_i,
    output reg  [13:0] angle_14_o,
    output reg  [13:0] theta_elec_o,
    output reg         sck_sample_stb_o,
    output reg         frame_valid_o,
    output reg  [15:0] raw_frame_o,
    output reg         enc_fault_o
);

    localparam [1:0] ST_CS_GAP  = 2'd0;
    localparam [1:0] ST_CS_LEAD = 2'd1;
    localparam [1:0] ST_SHIFT   = 2'd2;
    localparam [1:0] ST_CS_HOLD = 2'd3;

    // 2-FF synchronizer on asynchronous MISO pad
    reg [1:0] miso_sync_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            miso_sync_q <= 2'b00;
        else
            miso_sync_q <= {miso_sync_q[0], enc_miso_i};
    end

    // Always poll `0xFFFF` (READ 0x3FFF ANGLECOM with even parity bit 15 = 1)
    assign enc_mosi_o = ~enc_cs_n_o;

    reg [1:0]  state_q;
    reg [3:0]  div_cnt_q;
    reg [3:0]  bit_rem_q;
    reg [15:0] rx_shreg_q;
    reg [2:0]  bad_cnt_q;

    wire       half_tick  = (div_cnt_q >= (SCK_HALF_CLKS - 4'd1));
    wire [15:0] rx_next   = {rx_shreg_q[14:0], miso_sync_q[1]};
    wire       parity_ok  = ((^rx_shreg_q) == 1'b0);
    wire       ef_ok      = (rx_shreg_q[14] == 1'b0);
    wire       frame_good = parity_ok && ef_ok;

    wire [18:0] elec_mult = rx_shreg_q[13:0] * POLE_PAIRS;
    wire _unused_enc      = &{1'b0, elec_mult[18:14]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q          <= ST_CS_GAP;
            div_cnt_q        <= 4'd0;
            bit_rem_q        <= 4'd15;
            rx_shreg_q       <= 16'h0000;
            bad_cnt_q        <= 3'd0;
            enc_cs_n_o       <= 1'b1;
            enc_sck_o        <= 1'b0;
            angle_14_o       <= 14'd0;
            theta_elec_o     <= 14'd0;
            sck_sample_stb_o <= 1'b0;
            frame_valid_o    <= 1'b0;
            raw_frame_o      <= 16'h0000;
            enc_fault_o      <= 1'b0;
        end else begin
            sck_sample_stb_o <= 1'b0;
            frame_valid_o    <= 1'b0;

            if (fault_clear_i) begin
                bad_cnt_q   <= 3'd0;
                enc_fault_o <= 1'b0;
            end

            case (state_q)
                ST_CS_GAP: begin
                    enc_cs_n_o <= 1'b1;
                    enc_sck_o  <= 1'b0;
                    if (div_cnt_q >= 4'd7) begin
                        div_cnt_q <= 4'd0;
                        enc_cs_n_o <= 1'b0;
                        state_q   <= ST_CS_LEAD;
                    end else begin
                        div_cnt_q <= div_cnt_q + 4'd1;
                    end
                end

                ST_CS_LEAD: begin
                    if (half_tick) begin
                        div_cnt_q <= 4'd0;
                        bit_rem_q <= 4'd15;
                        enc_sck_o <= 1'b1; // First Mode-1 rising edge (AS5047P drives MSB)
                        state_q   <= ST_SHIFT;
                    end else begin
                        div_cnt_q <= div_cnt_q + 4'd1;
                    end
                end

                ST_SHIFT: begin
                    if (half_tick) begin
                        div_cnt_q <= 4'd0;
                        if (enc_sck_o) begin
                            // Falling edge of SCK (Mode-1 CPHA=1 capture edge)
                            enc_sck_o        <= 1'b0;
                            rx_shreg_q       <= rx_next;
                            sck_sample_stb_o <= 1'b1;
                            if (bit_rem_q == 4'd0) begin
                                state_q <= ST_CS_HOLD;
                            end else begin
                                bit_rem_q <= bit_rem_q - 4'd1;
                            end
                        end else begin
                            // Next rising edge of SCK
                            enc_sck_o <= 1'b1;
                        end
                    end else begin
                        div_cnt_q <= div_cnt_q + 4'd1;
                    end
                end

                ST_CS_HOLD: begin
                    if (half_tick) begin
                        div_cnt_q   <= 4'd0;
                        enc_cs_n_o  <= 1'b1;
                        raw_frame_o <= rx_shreg_q;
                        state_q     <= ST_CS_GAP;

                        if (frame_good) begin
                            angle_14_o    <= rx_shreg_q[13:0];
                            theta_elec_o  <= elec_mult[13:0];
                            frame_valid_o <= 1'b1;
                            bad_cnt_q     <= 3'd0;
                            enc_fault_o   <= 1'b0;
                        end else begin
                            if (bad_cnt_q >= 3'd3) begin
                                bad_cnt_q   <= 3'd4;
                                enc_fault_o <= 1'b1;
                            end else begin
                                bad_cnt_q   <= bad_cnt_q + 3'd1;
                            end
                        end
                    end else begin
                        div_cnt_q <= div_cnt_q + 4'd1;
                    end
                end

                default: state_q <= ST_CS_GAP;
            endcase
        end
    end

endmodule

`default_nettype wire
