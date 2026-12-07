# SPDX-FileCopyrightText: © 2026 Jonathan Wu (ROVER Golf Robotics)
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


def autosar_crc8_0101(payload_4b: bytes) -> int:
    """Compute AUTOSAR CRC-8 (poly=0x2F, init=0xFF, xorout=0xFF) salted with 0x01, 0x01."""
    crc = 0xFF
    for byte_val in (0x01, 0x01, *payload_4b):
        crc ^= byte_val
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x2F) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc ^ 0xFF


def pack_ui(
    estop_n: int = 1,
    pack_pres_n: int = 0,
    ovp_n: int = 1,
    ocp_n: int = 1,
    vbus_pg: int = 0,
    spi_cs_n: int = 1,
    spi_sck: int = 0,
    spi_mosi: int = 0,
) -> int:
    return (
        ((estop_n & 1) << 0)
        | ((pack_pres_n & 1) << 1)
        | ((ovp_n & 1) << 2)
        | ((ocp_n & 1) << 3)
        | ((vbus_pg & 1) << 4)
        | ((spi_cs_n & 1) << 5)
        | ((spi_sck & 1) << 6)
        | ((spi_mosi & 1) << 7)
    )


async def spi_xfer_40(
    dut,
    b0: int,
    b1: int,
    b2: int,
    b3: int,
    *,
    base_ui: int,
    corrupt_crc: bool = False,
) -> int:
    """Shift a 40-bit Mode-0 SPI frame and return the 40-bit MISO telemetry word."""
    crc = autosar_crc8_0101(bytes((b0 & 0xFF, b1 & 0xFF, b2 & 0xFF, b3 & 0xFF)))
    if corrupt_crc:
        crc ^= 0x5A
    tx40 = (
        ((b0 & 0xFF) << 32)
        | ((b1 & 0xFF) << 24)
        | ((b2 & 0xFF) << 16)
        | ((b3 & 0xFF) << 8)
        | (crc & 0xFF)
    )

    ui_masked = base_ui & 0x1F  # preserve safety & power-good pins [4:0]
    first_mosi = (tx40 >> 39) & 1

    # Assert CS_N low (SCK=0) and allow 2-FF CDC synchronizer to latch cs_fall
    dut.ui_in.value = ui_masked | (0 << 5) | (0 << 6) | (first_mosi << 7)
    await ClockCycles(dut.clk, 6)

    rx40 = 0
    for bit_idx in range(39, -1, -1):
        mosi_bit = (tx40 >> bit_idx) & 1
        dut.ui_in.value = ui_masked | (0 << 5) | (0 << 6) | (mosi_bit << 7)
        await ClockCycles(dut.clk, 5)

        miso_bit = (int(dut.uio_out.value) >> 6) & 1
        rx40 = (rx40 << 1) | miso_bit

        # Rising SCK edge (sampled by CDC synchronizer)
        dut.ui_in.value = ui_masked | (0 << 5) | (1 << 6) | (mosi_bit << 7)
        await ClockCycles(dut.clk, 5)

        # Falling SCK edge (shifts next MISO bit)
        dut.ui_in.value = ui_masked | (0 << 5) | (0 << 6) | (mosi_bit << 7)
        await ClockCycles(dut.clk, 5)

    # Deassert CS_N high and allow register commit pulse to complete
    dut.ui_in.value = ui_masked | (1 << 5) | (0 << 6) | (0 << 7)
    await ClockCycles(dut.clk, 6)
    return rx40


@cocotb.test()
async def test_caddie_safe1_full_flow(dut):
    """End-to-end RTL & Gate-Level verification of tt_um_caddie_safe1."""
    dut._log.info("Starting CADDIE-SAFE-1 50 MHz verification (RTL / GL_TEST)")

    # 50 MHz nominal tile clock (20 ns period)
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    # 1. Cold Reset & Safe Output Verification
    base_ui = pack_ui(estop_n=1, pack_pres_n=0, ovp_n=1, ocp_n=1, vbus_pg=0)
    dut.ena.value = 1
    dut.ui_in.value = base_ui
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    assert int(dut.uio_oe.value) == 0xFF, "All 8 uio pads must be configured as outputs"
    assert int(dut.uo_out.value) == 0x00, "All Left PWM gates, contactor & EMB must boot LOW"
    assert (int(dut.uio_out.value) & 0x3F) == 0x00, "All Right PWM gates must boot LOW"

    # 2. Enable ATE fast-ms prescaler (20 clks/ms) + deadtime=6 clks, verify 0xA5 silicon magic
    rx_boot = await spi_xfer_40(dut, 0x01, 0x00, 0x06, 0x01, base_ui=base_ui)
    assert (rx_boot & 0xFF) == 0xA5, f"Expected MISO magic 0xA5, got 0x{rx_boot & 0xFF:02X}"
    assert ((rx_boot >> 32) & 0x07) == 0, "Expected STATE_BOOT (0) immediately after reset"

    # Advance past 50 ms BOOT_SETTLE_MS (50 * 20 = 1,000 clocks) -> STATE_PRECHARGE (1)
    await ClockCycles(dut.clk, 1150)
    assert ((int(dut.uio_out.value) >> 7) & 1) == 1, "Pre-charge bridge must assert in STATE_PRECHARGE"
    assert ((int(dut.uo_out.value) >> 6) & 1) == 0, "Main contactor must remain OPEN during pre-charge"

    # 3. Assert VBUS_PG=1 (>=22.0V) and advance past 120 ms PRECHG_DURATION_MS (2,400 clocks) -> STATE_RUN (2)
    base_ui = pack_ui(estop_n=1, pack_pres_n=0, ovp_n=1, ocp_n=1, vbus_pg=1)
    dut.ui_in.value = base_ui
    rx_pre = await spi_xfer_40(dut, 0x01, 0x00, 0x06, 0x02, base_ui=base_ui)
    assert ((rx_pre >> 32) & 0x07) == 1, "Expected STATE_PRECHARGE (1) telemetry on MISO"

    await ClockCycles(dut.clk, 2600)
    assert ((int(dut.uo_out.value) >> 6) & 1) == 1, "Main contactor must CLOSE in STATE_RUN"
    assert ((int(dut.uo_out.value) >> 7) & 1) == 0, "Hill-hold brake must stay engaged while drive_req=0"

    # 4. Corrupted AUTOSAR CRC-8 SPI Frame Rejection
    await spi_xfer_40(dut, 0x11, 0x00, 0x06, 0x03, base_ui=base_ui, corrupt_crc=True)
    assert ((int(dut.uo_out.value) >> 7) & 1) == 0, "Corrupted CRC-8 frame must NEVER assert drive_enable"

    rx_crc_chk = await spi_xfer_40(dut, 0x01, 0x00, 0x06, 0x03, base_ui=base_ui)
    assert ((rx_crc_chk >> 32) & 0x07) == 2, "Expected STATE_RUN (2)"
    crc_err_cnt = (rx_crc_chk >> 20) & 0x0F
    assert crc_err_cnt == 1, f"Expected crc_err_cnt == 1 after bad frame, got {crc_err_cnt}"

    # 5. Dual 7-Segment SVPWM Active Modulation & Zero Shoot-Through Audit
    # Program Left (reg_sel=5: v_alpha=+80, v_beta=+30) & Right (reg_sel=6: v_alpha=-60, v_beta=+50) with drive_req=1
    await spi_xfer_40(dut, (5 << 5) | 0x10, 80, 30, 0x04, base_ui=base_ui)
    await spi_xfer_40(dut, (6 << 5) | 0x10, (-60) & 0xFF, 50, 0x05, base_ui=base_ui)
    # Switch prescaler back to mission 50,000 clks/ms while sampling full 2,000-clk 25 kHz SVPWM period
    await spi_xfer_40(dut, 0x10, 0x00, 0x06, 0x06, base_ui=base_ui)

    assert ((int(dut.uo_out.value) >> 6) & 1) == 1, "Contactor must stay closed during active drive"
    assert ((int(dut.uo_out.value) >> 7) & 1) == 1, "EMB hill-hold brake release must assert during active drive"

    l_seen_hi = 0
    l_seen_lo = 0
    r_seen_hi = 0
    r_seen_lo = 0

    for _ in range(2100):
        await ClockCycles(dut.clk, 1)
        uo = int(dut.uo_out.value)
        uio = int(dut.uio_out.value)
        l_pwm = uo & 0x3F
        r_pwm = uio & 0x3F

        # Non-overlapping complementary shoot-through check across all 6 half-bridges
        assert ((l_pwm >> 0) & 1) & ((l_pwm >> 1) & 1) == 0, "Left U shoot-through!"
        assert ((l_pwm >> 2) & 1) & ((l_pwm >> 3) & 1) == 0, "Left V shoot-through!"
        assert ((l_pwm >> 4) & 1) & ((l_pwm >> 5) & 1) == 0, "Left W shoot-through!"
        assert ((r_pwm >> 0) & 1) & ((r_pwm >> 1) & 1) == 0, "Right U shoot-through!"
        assert ((r_pwm >> 2) & 1) & ((r_pwm >> 3) & 1) == 0, "Right V shoot-through!"
        assert ((r_pwm >> 4) & 1) & ((r_pwm >> 5) & 1) == 0, "Right W shoot-through!"

        l_seen_hi |= l_pwm
        l_seen_lo |= (~l_pwm) & 0x3F
        r_seen_hi |= r_pwm
        r_seen_lo |= (~r_pwm) & 0x3F

    assert l_seen_hi == 0x3F and l_seen_lo == 0x3F, f"Left SVPWM stuck pin(s): hi=0x{l_seen_hi:02X} lo=0x{l_seen_lo:02X}"
    assert r_seen_hi == 0x3F and r_seen_lo == 0x3F, f"Right SVPWM stuck pin(s): hi=0x{r_seen_hi:02X} lo=0x{r_seen_lo:02X}"

    # 6. Chogori PRES# Hot-Swap Early-Break Load Shed -> STATE_HOTSWAP_BRIDGE (3)
    swap_ui = pack_ui(estop_n=1, pack_pres_n=1, ovp_n=1, ocp_n=1, vbus_pg=1)
    dut.ui_in.value = swap_ui
    await ClockCycles(dut.clk, 6)
    assert (int(dut.uo_out.value) & 0x3F) == 0x00, "Left gates must shed on PRES# early-break"
    assert (int(dut.uio_out.value) & 0x3F) == 0x00, "Right gates must shed on PRES# early-break"
    assert ((int(dut.uo_out.value) >> 6) & 1) == 0, "Contactor must open arc-free on PRES# early-break"
    assert ((int(dut.uio_out.value) >> 7) & 1) == 1, "60s hold-up bridge must stay HIGH during hot-swap"

    # 7. Hardware Asynchronous ESTOP_N (<3 ns combinational STO + STATE_ESTOP_LATCHED)
    estop_ui = pack_ui(estop_n=0, pack_pres_n=0, ovp_n=1, ocp_n=1, vbus_pg=1)
    dut.ui_in.value = estop_ui
    await ClockCycles(dut.clk, 2)
    assert int(dut.uo_out.value) == 0x00, "ESTOP_N=0 must force all uo_out gates, contactor & EMB LOW"
    assert (int(dut.uio_out.value) & 0x3F) == 0x00, "ESTOP_N=0 must force all Right uio_out gates LOW"

    await ClockCycles(dut.clk, 4)
    rx_estop = await spi_xfer_40(dut, 0x00, 0x00, 0x06, 0x07, base_ui=estop_ui)
    assert ((rx_estop >> 32) & 0x07) == 4, "Expected STATE_ESTOP_LATCHED (4)"
    assert ((rx_estop >> 38) & 0x01) == 1, "Expected sto_active_i == 1 during E-Stop"

    dut._log.info("ALL CADDIE-SAFE-1 TINY TAPEOUT TESTS PASSED")
