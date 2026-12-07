![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# CADDIE-SAFE-1 (`tt_um_caddie_safe1`) — Dual-FOC & `< 3 ns` Safety Co-Processor ASIC

- **Target Shuttle / PDK**: Tiny Tapeout SkyWater `SKY130` (`sky130A`, `sky130_fd_sc_hd`, `2x2` tile = `334.88 x 225.76 um`)
- **Top Module**: `tt_um_caddie_safe1` (`50 MHz` nominal clock, `24` digital user IOs)
- **Interactive 3D Silicon Layout Viewer**: [https://jonathanpeterwu.github.io/tt-caddie-safe1/](https://jonathanpeterwu.github.io/tt-caddie-safe1/)
- **Datasheet**: [docs/info.md](docs/info.md)

## Overview

`CADDIE-SAFE-1` is a deterministic dual-axis BLDC Space-Vector PWM (SVPWM) motor modulator and hardware Safe-Torque-Off (STO) safety co-processor designed for the **ROVER Autonomous Walking Golf Caddie**. It eliminates firmware interrupt latency from critical safety paths by enforcing:

- **`< 3 ns` Combinational Safe-Torque-Off (STO)**: Direct pad-to-pad hardware gate interlock across `estop_n`, `ovp_n`, and `ocp_n` killing all 12 MOSFET gate outputs, the main bus contactor, and the hill-hold brake release even if the clock halts.
- **Hardware AUTOSAR CRC-8 SPI Guard**: 40-bit Mode-0 SPI slave (`<= 10 MHz`) checking `0x2F` AUTOSAR CRC-8 (`0x0101` salted) and strictly advancing 8-bit `seq` watchdogs (`250 ms` timeout) in silicon.
- **Arc-Free Pre-Charge & 60s Battery Hot-Swap FSM**: Zero-arc Chogori `PRES#` early-break load shedding and `60 s` compute hold-up bridge control.
- **Dual 25 kHz 7-Segment SVPWM Engines**: Multiplier-free Inverse Clarke + min/max third-harmonic injection (`+15.47%` bus utilization) and non-bypassable `>= 80 ns` (`4` clk) hardware dead-time floors (`500 ns` default).

## Local Verification (`cocotb` + `iverilog`)

```bash
cd test
make clean && make
```

## Immediate FPGA Target (`Lattice iCE40UP5K-SG48`)

In addition to the `2x2` SkyWater `SKY130` MPW shuttle GDSII built by `.github/workflows/gds.yaml`, `.github/workflows/fpga.yaml` synthesizes and packs an `iCE40UP5K` bitstream on every push for immediate bench bring-up on a Tiny Tapeout FPGA breakout or `iCE40UP5K-SG48` carrier.
