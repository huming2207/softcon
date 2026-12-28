# Softcon Rev 1 Bring-Up State

Last updated: 2026-12-28

## Verified Hardware (M1–M3)
- **Module**: `ESP32-S31-WROOM-3` (`ESP32-S31` rev 0.0, dual-core HP RISC-V @ 320 MHz)
- **Flash**: **16 MB** QIO (`CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`)
- **PSRAM**: **16 MB** 250 MHz DDR OCT PSRAM (`psram_test` 1024 KB PASS: write 113.7 MB/s, read 85.6 MB/s, 0 errors; ~16042 KB free)
- **Internal SRAM**: ~399 KB free (largest block 328 KB)
- **RTC Slow Clock**: `XTAL32K` (`Y1` on `IO0`/`IO1`) locked at `~32768 Hz`
- **Console**: `UART0` on `J1` (`IO58`/`IO59`) working cleanly with `softcon>` CLI
- **I2C Bus (`IO56`/`IO57`)**:
  - `0x18` (`FP9931` PMIC) detected; NTC reads ~18–20 C
  - `0x48` (`TMP75A` on `breakout_adaptor`) detected over Type A 50-pin FFC; reads ~17.1 C
- **PMIC (`FP9931`)**: `pmic on` / `pmic off` working cleanly (`PMIC_PG` transitions 0 -> 1 -> 0); all HV rail voltages manually probed and verified good

## Verified Parallel Bus & Gate Sync (M3, SLogic32 U3, HV OFF)
- **Architecture**: `soft_epd` drives `LCD_CAM` + `AXI_GDMA` directly via HAL/LL (bypassing `esp_lcd_panel_rgb`, which on ESP-IDF v6.1 / ESP32-S31 enabled `lcd_trans_buffer_ena=1`, reset `LCD_CAM` before `AXI_DMA`, and left bounce-buffer EOF parity unreset across on-demand frames).
- **Direct `LEH -> CKV` hardware sync (`IO39` -> `MCPWM`)**: Verified 1:1 lock with **0 unmatched pulses** across 2,310+ lines without needing a `JP1` jumper.
  - `LEH -> CKV` delay: `530–560 ns`
  - `CKV` pulse width: `11.99–12.01 us` (`0` truncated/anomalous pulses; final `CKV` falls ~8.0 us before `OEH`/`OEV` deassert)
  - `SPV` active-low width: `17.50 us` (1 line), `OEH`/`OEV` assert ~3.6 us before `SPV`
- **Multi-frame bit-exact data verification** (all 758 lines = 194,048 bytes/frame across consecutive frames `F0..F2`):
  - `walk1`, `checker`, `line` @ **16 MHz** (74.4 FPS, 13.45 ms/frame): **0 byte errors**, `min_setup=25 ns`, `min_hold=25 ns` (200 MHz capture)
  - `line` / `walk1` @ **8, 12, 20, 25, 32 MHz**: **0 byte errors**, **0 underruns**, exact `379` DMA EOFs/frame (`bb=2` lines)
  - High-speed ceiling with `bb=2`: **32 MHz (148.4 FPS, 6.74 ms/frame)** bit-exact (`min_setup=10 ns`, `min_hold=5 ns`); 40 MHz starts dropping bounce-buffer EOFs (`bb_isr < 379/frame`).
- **Stress & lifecycle**:
  - 100 consecutive frames @ 16 MHz (74.4 FPS), 25 MHz (116.1 FPS), and 32 MHz (148.4 FPS): `bb_isr=37900`, `vsync=100`, `underrun=0`
  - 15x init/deinit cycles across `direct` and `jp1` modes and multiple PCLKs: **0 bytes leaked** in SRAM and PSRAM
  - Post-`bus_stop` idle capture (100k samples @ 10 MHz): all 15 probed lines (`D0..D7`, `CKH`, `SPH`, `LEH`, `CKV`, `OEH`, `OEV`, `SPV`) cleanly driven LOW (`0x0000`)

## Pending Bench Verification
1. **M1 remaining**: `sd_test` with a MicroSD card inserted (`U4` slot 0 on `IO20`–`IO25`; without card, fails cleanly with `ESP_ERR_TIMEOUT`).
2. **M2 remaining**: `border float` / `border vpos` / `border vneg` voltage check on `J2.38` with HV ON and logic analyzer disconnected.
3. **M4 (Next implementation)**: `components/epd_waveform` + `components/epd_fb` + panel first light.
