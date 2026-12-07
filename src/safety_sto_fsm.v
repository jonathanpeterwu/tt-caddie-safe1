`timescale 1ns / 1ps
`default_nettype none

/**
 * CADDIE-SAFE-1 Silicon IP: Deterministic Hardware Safe-Torque-Off (STO),
 *                           Arc-Free Pre-Charge, Sequence-Locked Watchdog &
 *                           60-Second Chogori PRES# Hot-Swap Bridge FSM
 *
 * State Encoding (100% parity with STM32G474 `safety_state_t` in safety_fsm.h):
 *   3'd0 : STATE_BOOT
 *   3'd1 : STATE_PRECHARGE
 *   3'd2 : STATE_RUN
 *   3'd3 : STATE_HOTSWAP_BRIDGE
 *   3'd4 : STATE_ESTOP_LATCHED
 *   3'd5 : STATE_FAULT_LATCHED
 *
 * Fault Bitmask (parity with `safety_fault_t` in safety_fsm.h):
 *   bit 0: FAULT_PRECHARGE_TIMEOUT
 *   bit 3: FAULT_OVERCURRENT_PEAK   (ocp_n_sync_i == 0)
 *   bit 5: FAULT_VBUS_OVERVOLTAGE   (ovp_n_sync_i == 0)
 *   bit 6: FAULT_ENCODER_SPI        (AS5047P >= 4 consecutive parity/EF errors)
 *   bit 7: FAULT_HEARTBEAT_TIMEOUT  (host CRC-8 seq watchdog expired)
 *   bit 8: FAULT_HOTSWAP_EXPIRED    (60s hold-up bridge expired without pack)
 */
module safety_sto_fsm #(
    parameter [19:0] CLKS_PER_MS          = 20'd50_000, // 50 MHz nominal (1 ms = 50,000 clks)
    parameter [15:0] BOOT_SETTLE_MS       = 16'd50,
    parameter [15:0] PRECHG_DURATION_MS   = 16'd120,
    parameter [15:0] PRECHG_TIMEOUT_MS    = 16'd500,
    parameter [15:0] HB_TIMEOUT_MS        = 16'd250,
    parameter [15:0] HOTSWAP_BUDGET_MS    = 16'd60_000,
    parameter [15:0] PACK_DEBOUNCE_MS     = 16'd200
) (
    input  wire        clk,
    input  wire        rst_n,
    // Synchronized hardware safety pins
    input  wire        estop_n_sync_i,     // Active-LOW NC mushroom / Watch E-Stop
    input  wire        pack_pres_n_sync_i, // Active-LOW Chogori FC09 early-break PRES#
    input  wire        ovp_n_sync_i,       // Active-LOW >30.5 V bus comparator
    input  wire        ocp_n_sync_i,       // Active-LOW >70.0 A bus shunt comparator
    input  wire        vbus_pg_sync_i,     // Active-HIGH V_bus >= 22.0 V pre-charge PG
    input  wire        enc_fault_i,        // Active-HIGH AS5047P SPI parity/EF fault
    // Host CRC-verified SPI command interface
    input  wire        cmd_valid_pulse_i,
    input  wire [7:0]  cmd_seq_i,
    input  wire        cmd_drive_req_i,
    input  wire        cmd_fault_clear_i,
    input  wire        dft_fast_ms_en_i,   // CRC-verified ATE/gl_test 20-clk/ms prescaler
    // Deterministic Safety & Power-Path Outputs
    output reg  [2:0]  state_o,
    output reg  [8:0]  fault_flags_o,
    output wire        drive_enable_o,
    output wire        prechg_en_o,
    output wire        contactor_en_o,
    output wire        emb_release_en_o,
    output wire        holdup_en_o,
    output wire        swap_warn_15s_o,
    output wire        fault_irq_n_o
);

    localparam [2:0] STATE_BOOT           = 3'd0;
    localparam [2:0] STATE_PRECHARGE      = 3'd1;
    localparam [2:0] STATE_RUN            = 3'd2;
    localparam [2:0] STATE_HOTSWAP_BRIDGE = 3'd3;
    localparam [2:0] STATE_ESTOP_LATCHED  = 3'd4;
    localparam [2:0] STATE_FAULT_LATCHED  = 3'd5;

    // 1 kHz millisecond prescaler (50,000 clks/ms mission mode; 20 clks/ms ATE probe mode)
    reg  [19:0] presc_q;
    wire [19:0] eff_clks_per_ms = dft_fast_ms_en_i ? 20'd20 : CLKS_PER_MS;
    wire        ms_tick         = (presc_q >= (eff_clks_per_ms - 20'd1));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            presc_q <= 20'd0;
        end else if (ms_tick) begin
            presc_q <= 20'd0;
        end else begin
            presc_q <= presc_q + 20'd1;
        end
    end

    // Sequence-advancing heartbeat watchdog (rejects frozen-DMA replay of identical seq!)
    reg [7:0]  last_seq_q;
    reg        hb_seen_q;
    reg [15:0] hb_age_ms_q;
    wire       fresh_seq_pulse = cmd_valid_pulse_i && (!hb_seen_q || (cmd_seq_i != last_seq_q));
    wire       hb_alive        = hb_seen_q && (hb_age_ms_q < HB_TIMEOUT_MS);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_seq_q  <= 8'h00;
            hb_seen_q   <= 1'b0;
            hb_age_ms_q <= 16'd0;
        end else if (fresh_seq_pulse) begin
            last_seq_q  <= cmd_seq_i;
            hb_seen_q   <= 1'b1;
            hb_age_ms_q <= 16'd0;
        end else if (ms_tick && hb_seen_q && (hb_age_ms_q < 16'hFFFF)) begin
            hb_age_ms_q <= hb_age_ms_q + 16'd1;
        end
    end

    // 4-clock post-reset pipeline flush so upstream 2-FF synchronizers fill cleanly
    reg [1:0]  sync_flush_q;
    wire       sync_ready = (sync_flush_q == 2'd3);

    // FSM Timers
    reg [15:0] state_ms_q;
    reg [15:0] swap_rem_ms_q;
    reg [15:0] pack_deb_ms_q;

    wire pack_present = ~pack_pres_n_sync_i;
    wire hw_ovp_fault = sync_ready & (~ovp_n_sync_i);
    wire hw_ocp_fault = sync_ready & (~ocp_n_sync_i);
    wire hw_enc_fault = sync_ready & enc_fault_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync_flush_q  <= 2'd0;
            state_o       <= STATE_BOOT;
            fault_flags_o <= 9'd0;
            state_ms_q    <= 16'd0;
            swap_rem_ms_q <= HOTSWAP_BUDGET_MS;
            pack_deb_ms_q <= 16'd0;
        end else if (!sync_ready) begin
            sync_flush_q  <= sync_flush_q + 2'd1;
        end else begin
            // Highest-priority single-cycle hardware fault traps (20 ns @ 50 MHz)
            if (hw_ocp_fault || hw_ovp_fault || hw_enc_fault) begin
                state_o <= STATE_FAULT_LATCHED;
                if (hw_ocp_fault) fault_flags_o[3] <= 1'b1;
                if (hw_ovp_fault) fault_flags_o[5] <= 1'b1;
                if (hw_enc_fault) fault_flags_o[6] <= 1'b1;
                state_ms_q <= 16'd0;
            end else if (!estop_n_sync_i) begin
                state_o    <= STATE_ESTOP_LATCHED;
                state_ms_q <= 16'd0;
            end else begin
                case (state_o)
                    STATE_BOOT: begin
                        if (ms_tick) begin
                            if (state_ms_q >= (BOOT_SETTLE_MS - 16'd1)) begin
                                if (pack_present) begin
                                    state_o    <= STATE_PRECHARGE;
                                    state_ms_q <= 16'd0;
                                end
                            end else begin
                                state_ms_q <= state_ms_q + 16'd1;
                            end
                        end
                    end

                    STATE_PRECHARGE: begin
                        if (!pack_present) begin
                            state_o    <= STATE_BOOT;
                            state_ms_q <= 16'd0;
                        end else if (ms_tick) begin
                            if ((state_ms_q >= (PRECHG_DURATION_MS - 16'd1)) && vbus_pg_sync_i) begin
                                state_o       <= STATE_RUN;
                                state_ms_q    <= 16'd0;
                                swap_rem_ms_q <= HOTSWAP_BUDGET_MS;
                            end else if (state_ms_q >= (PRECHG_TIMEOUT_MS - 16'd1)) begin
                                state_o          <= STATE_FAULT_LATCHED;
                                fault_flags_o[0] <= 1'b1;
                                state_ms_q       <= 16'd0;
                            end else begin
                                state_ms_q <= state_ms_q + 16'd1;
                            end
                        end
                    end

                    STATE_RUN: begin
                        if (!pack_present) begin
                            // Arc-free Chogori PRES# early-break -> shed load & enter 60s bridge
                            state_o       <= STATE_HOTSWAP_BRIDGE;
                            state_ms_q    <= 16'd0;
                            swap_rem_ms_q <= HOTSWAP_BUDGET_MS;
                            pack_deb_ms_q <= 16'd0;
                        end else if (hb_seen_q && !hb_alive) begin
                            // Host heartbeat stalled or frozen seq -> latch safe stop
                            state_o          <= STATE_FAULT_LATCHED;
                            fault_flags_o[7] <= 1'b1;
                            state_ms_q       <= 16'd0;
                        end
                    end

                    STATE_HOTSWAP_BRIDGE: begin
                        if (ms_tick) begin
                            if (pack_present) begin
                                if (pack_deb_ms_q >= (PACK_DEBOUNCE_MS - 16'd1)) begin
                                    state_o       <= STATE_PRECHARGE;
                                    state_ms_q    <= 16'd0;
                                    pack_deb_ms_q <= 16'd0;
                                end else begin
                                    pack_deb_ms_q <= pack_deb_ms_q + 16'd1;
                                end
                            end else begin
                                pack_deb_ms_q <= 16'd0;
                                if (swap_rem_ms_q <= 16'd1) begin
                                    swap_rem_ms_q    <= 16'd0;
                                    state_o          <= STATE_FAULT_LATCHED;
                                    fault_flags_o[8] <= 1'b1;
                                end else begin
                                    swap_rem_ms_q <= swap_rem_ms_q - 16'd1;
                                end
                            end
                        end
                    end

                    STATE_ESTOP_LATCHED: begin
                        // Requires E-Stop physically released AND fresh CRC-verified clear command
                        if (estop_n_sync_i && fresh_seq_pulse && cmd_fault_clear_i && !cmd_drive_req_i) begin
                            state_o    <= pack_present ? STATE_PRECHARGE : STATE_BOOT;
                            state_ms_q <= 16'd0;
                        end
                    end

                    STATE_FAULT_LATCHED: begin
                        if (estop_n_sync_i && !hw_ocp_fault && !hw_ovp_fault && !hw_enc_fault
                            && fresh_seq_pulse && cmd_fault_clear_i && !cmd_drive_req_i) begin
                            fault_flags_o <= 9'd0;
                            state_o       <= pack_present ? STATE_PRECHARGE : STATE_BOOT;
                            state_ms_q    <= 16'd0;
                        end
                    end

                    default: begin
                        state_o <= STATE_FAULT_LATCHED;
                    end
                endcase
            end
        end
    end

    wire run_drive_ok     = (state_o == STATE_RUN) && estop_n_sync_i && pack_present
                            && !hw_ocp_fault && !hw_ovp_fault && !hw_enc_fault && hb_alive && cmd_drive_req_i;

    assign drive_enable_o   = run_drive_ok;
    assign prechg_en_o      = (state_o == STATE_PRECHARGE) && estop_n_sync_i && pack_present;
    assign contactor_en_o   = (state_o == STATE_RUN) && estop_n_sync_i && pack_present
                            && !hw_ocp_fault && !hw_ovp_fault && !hw_enc_fault;
    assign emb_release_en_o = run_drive_ok;
    assign holdup_en_o      = (state_o == STATE_RUN) || (state_o == STATE_HOTSWAP_BRIDGE);
    assign swap_warn_15s_o  = (state_o == STATE_HOTSWAP_BRIDGE) && (swap_rem_ms_q <= 16'd15_000);
    assign fault_irq_n_o    = ~((state_o == STATE_ESTOP_LATCHED) || (state_o == STATE_FAULT_LATCHED) || (fault_flags_o != 9'd0));

endmodule

`default_nettype wire
