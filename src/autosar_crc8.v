`timescale 1ns / 1ps
`default_nettype none

/**
 * CADDIE-SAFE-1 Silicon IP: Single-Cycle Byte-Parallel AUTOSAR CRC-8 Engine
 *
 * Polynomial : x^8 + x^5 + x^3 + x^2 + x + 1 (0x2F)
 * Init       : 0xFF (configurable via init_seed_i for CAN-ID domain salting)
 * XorOut     : 0xFF
 *
 * Bit-for-bit identical to STM32G474 C11 `fdcan_crc8_compute()` in fdcan_proto.c.
 */
module autosar_crc8 (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       init_en_i,
    input  wire [7:0] init_seed_i,
    input  wire       byte_valid_i,
    input  wire [7:0] byte_in_i,
    output wire [7:0] crc_raw_o,
    output wire [7:0] crc_final_o,
    output wire [7:0] crc_next_final_o
);

    function automatic [7:0] crc8_step;
        input [7:0] crc_cur;
        input [7:0] data_byte;
        reg   [7:0] c;
        integer     k;
        begin
            c = crc_cur ^ data_byte;
            for (k = 0; k < 8; k = k + 1) begin
                if (c[7])
                    c = {c[6:0], 1'b0} ^ 8'h2F;
                else
                    c = {c[6:0], 1'b0};
            end
            crc8_step = c;
        end
    endfunction

    reg [7:0] crc_q;
    wire [7:0] crc_stepped = crc8_step(crc_q, byte_in_i);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_q <= 8'hFF;
        end else if (init_en_i) begin
            crc_q <= init_seed_i;
        end else if (byte_valid_i) begin
            crc_q <= crc_stepped;
        end
    end

    assign crc_raw_o        = crc_q;
    assign crc_final_o      = crc_q ^ 8'hFF;
    assign crc_next_final_o = crc_stepped ^ 8'hFF;

endmodule

`default_nettype wire
