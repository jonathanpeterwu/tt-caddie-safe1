<!---
This file generates the Tiny Tapeout project datasheet (Pandoc + Typst PDF).
-->

## How it works

`CADDIE-SAFE-1` (`tt_um_caddie_safe1`) is a deterministic dual-axis motor control and functional safety co-processor ASIC designed for autonomous walking golf caddies and mobile field robots. Operating from a 50 MHz tile clock, it replaces firmware ISR-dependent motor safety loops with cycle-exact CMOS hardware and a `< 3 ns` combinational Safe-Torque-Off (STO) gate path that remains active even if the system oscillator stops.

### Core Silicon Subsystems

1. **Pad-Level Asynchronous Safe-Torque-Off (STO) (`< 3 ns`)**:
   - Dedicated hardware safety inputs `ui_in[0]` (`estop_n`), `ui_in[2]` (`ovp_n`, `> 30.5 V` bus over-voltage), and `ui_in[3]` (`ocp_n`, `> 70.0 A` bus over-current) feed a direct combinational pad-level gate (`sto_async_ok = estop_n & ovp_n & ocp_n`) ANDing all 12 complementary half-bridge gate outputs (`uo_out[5:0]` and `uio_out[5:0]`), the main bus contactor (`uo_out[6]`), and the electromagnetic hill-hold brake release (`uo_out[7]`).
   - Any fault or E-Stop assertion forces all 12 MOSFET gates LOW in `< 3 ns` independent of clock presence, while simultaneously latching `STATE_ESTOP_LATCHED` or `STATE_FAULT_LATCHED` in the synchronous FSM.

2. **Hardware AUTOSAR CRC-8 Guarded 40-Bit SPI Slave (`spi_reg_if` + `autosar_crc8`)**:
   - Accepts 40-bit Mode-0 (`CPOL=0, CPHA=0`) SPI frames (`<= 10 MHz` SCK via 2-FF CDC synchronizers) from a companion Linux/RTOS host (such as NVIDIA Jetson Orin Nano or STM32G474).
   - Every 4-byte command payload is verified on-chip against hardware AUTOSAR CRC-8 (`poly = 0x2F`, `init = 0xFF`, `xorout = 0xFF`, domain-salted with `0x0101` -> `seed = 0x7E`). Corrupted SPI frames are rejected with zero state mutation and increment a 4-bit `crc_err_cnt` counter reported on MISO (`uio_out[6]`).
   - Simultaneously shifts out a 40-bit real-time diagnostic telemetry word ending with silicon magic byte `0xA5`.

3. **Arc-Free Pre-Charge, Sequence-Locked Watchdog & 60-Second Hot-Swap FSM (`safety_sto_fsm`)**:
   - Enforces a 6-state power-path sequence (`BOOT -> PRECHARGE -> RUN -> HOTSWAP_BRIDGE -> ESTOP_LATCHED / FAULT_LATCHED`).
   - Closes the main DC contactor (`uo_out[6]`) only after `120 ms` pre-charge (`uio_out[7]`) and verified `vbus_pg == 1` (`ui_in[4]`).
   - Monitors Chogori early-break battery presence `pack_pres_n` (`ui_in[1]`): when a battery pack is unseated mid-round, `CADDIE-SAFE-1` sheds traction gates and opens the main contactor before power pins break (zero arc), engages the hill-hold brake, and asserts the `60 s` hold-up bridge (`uio_out[7]`) so compute stays alive across battery swaps.
   - Rejects frozen-DMA host crashes by requiring the 8-bit `seq` byte in valid CRC-8 SPI heartbeats to strictly advance within every `250 ms` window.

4. **Dual 7-Segment Space-Vector PWM (SVPWM) Modulators (`svpwm_foc_axis` x2)**:
   - Two independent 25.0 kHz center-aligned up/down triangle modulators (`HALF_PERIOD = 1000` clocks at `50 MHz`) drive Left (`uo_out[5:0]`) and Right (`uio_out[5:0]`) 3-phase BLDC hub stages.
   - Computes multiplier-free Inverse Clarke (`sqrt(3)/2 ~= 111/128`, `0.13%` accuracy) plus min/max third-harmonic zero-sequence injection (`+15.47%` DC bus utilization).
   - Enforces a non-bypassable hardware dead-time floor (`>= 4` clocks = `80 ns`; default `25` clocks = `500 ns`) with cross-coupled shoot-through interlocks (`uh & ~ul`).

### 40-Bit SPI Protocol (`MSB-first`, Mode 0)

| Byte | Bits | MOSI Command Field | MISO Telemetry Readback |
| :--- | :--- | :--- | :--- |
| Byte 0 | `[39:32]` | `{reg_sel[2:0], drive_req, fault_clear, 2'b00, fast_ms}` | `{1'b1, sto_act, drive_en, swap_warn, cl_en, state[2:0]}` |
| Byte 1 | `[31:24]` | `data_hi[7:0]` (or `v_alpha_s8`) | `fault_flags[7:0]` |
| Byte 2 | `[23:16]` | `data_lo[7:0]` (or `v_beta_s8` / `deadtime_clks`) | `{crc_err_cnt[3:0], 3'b000, fault_flags[8]}` |
| Byte 3 | `[15:8]` | `seq[7:0]` (advancing watchdog counter) | `last_valid_seq[7:0]` |
| Byte 4 | `[7:0]` | `crc8[7:0]` (AUTOSAR `0x2F` over `0x01,0x01,B0..B3`) | `8'hA5` (Silicon presence magic) |

Register select (`reg_sel[2:0]`):
- `0`: Heartbeat & Dead-Time config (`Byte 2` = `deadtime_clks`, `Byte 0[0]` = `fast_ms` ATE prescaler `20` clks/ms)
- `1`, `2`: Left 12-bit signed `v_alpha_l[11:0]` / `v_beta_l[11:0]`
- `3`, `4`: Right 12-bit signed `v_alpha_r[11:0]` / `v_beta_r[11:0]`
- `5`: Atomic Left `{v_alpha_s8, v_beta_s8} <<< 2`
- `6`: Atomic Right `{v_alpha_s8, v_beta_s8} <<< 2`

## How to test

1. **Safe Reset & Boot Check**:
   - Drive `clk` at `50 MHz` (`20 ns` period). Set safe idle inputs `ui_in = 8'b0010_1101` (`estop_n=1`, `pack_pres_n=0` seated, `ovp_n=1`, `ocp_n=1`, `vbus_pg=0`, `spi_cs_n=1`).
   - Pulse `rst_n = 0` for 10 clocks, then release `rst_n = 1`. Verify `uo_out == 8'h00` and `uio_out[5:0] == 6'h00`.

2. **Pre-Charge to `STATE_RUN`**:
   - Shift a 40-bit Mode-0 SPI heartbeat (`reg_sel=0`, `seq=1`, valid AUTOSAR CRC-8) and verify MISO (`uio_out[6]`) returns `0xA5` in `Byte 4`.
   - Wait `50 ms` (`1,000` clocks when `fast_ms=1`) for `STATE_PRECHARGE` (`uio_out[7] == 1`, `uo_out[6] == 0`).
   - Assert `vbus_pg = 1` (`ui_in[4] = 1`); after `120 ms` (`2,400` clocks in `fast_ms=1`), verify `uo_out[6]` (`contactor_en`) asserts HIGH (`STATE_RUN`).

3. **Dual SVPWM Modulation & `< 3 ns` E-Stop**:
   - Send `reg_sel=5` and `reg_sel=6` frames with `drive_req=1` and advancing `seq`. Verify `uo_out[7]` (`emb_release_en`) asserts HIGH and complementary 25 kHz SVPWM waveforms appear on `uo_out[5:0]` and `uio_out[5:0]` with zero overlap (`(uh & ul) == 0`).
   - Pull `ui_in[0]` (`estop_n`) LOW: verify all 12 gate outputs, `contactor_en`, and `emb_release_en` drop LOW immediately and latch `STATE_ESTOP_LATCHED` (`state == 3'd4`) until `estop_n` is restored HIGH and a fresh `fault_clear=1, drive_req=0` CRC-verified SPI command is sent.

4. **Automated `cocotb` Suite**:
   - Run `cd test && make` for RTL verification or `GATES=yes make` against the post-layout `sky130_fd_sc_hd` netlist.

## External hardware

- **Gate Drivers**: Two 3-phase half-bridge gate drivers such as Texas Instruments `DRV8353RS` (6x PWM inputs mode) driving 36 V / 24 V BLDC wheel hub motors (`uo_out[5:0]` Left, `uio_out[5:0]` Right).
- **Power-Path Actuators**: Pre-charge SSR + 24 V hold-up rail switch (`uio_out[7]`), main DC bus contactor (`uo_out[6]`), and 24 V fail-safe spring-applied electromagnetic hill-hold brake (`uo_out[7]`).
- **Host Controller & Safety Loop**: 3.3 V SPI master (`Jetson Orin Nano`, `RP2040` on TinyTapeout Demo Board, or `STM32G474`), normally-closed mushroom E-Stop switch (`ui_in[0]`), Chogori `PRES#` battery reed/pin (`ui_in[1]`), and analog window comparators (`OVP#`, `OCP#`, `VBUS_PG`).
