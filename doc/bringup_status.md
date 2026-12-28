# Softcon Rev 1 Bring-Up State

Last updated: 2026-12-27

## Verified Hardware (First-Boot Log)
- **Module**: `ESP32-S31-WROOM-3` (`ESP32-S31` rev 0.0, dual-core HP RISC-V @ 320 MHz)
- **Flash**: **16 MB** QIO detected (`sdkconfig.defaults` currently has 8 MB; update to `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y` on next edit)
- **PSRAM**: **16 MB** 250 MHz DDR OCT PSRAM (`psram_test` 1024 KB PASS: write 113.7 MB/s, read 85.6 MB/s, 0 errors; ~16029 KB free)
- **Internal SRAM**: ~399 KB free (largest block 328 KB)
- **RTC Slow Clock**: `XTAL32K` (`Y1` on `IO0`/`IO1`) locked at `~32768 Hz`
- **Console**: `UART0` on `J1` (`IO58`/`IO59`) working cleanly with `softcon>` CLI
- **I2C Bus (`IO56`/`IO57`)**: `0x18` (`FP9931` PMIC) detected on bare main board
- **PMIC (`FP9931`)**: `pmic on` / `pmic off` working cleanly (`PMIC_PG` transitions 0 -> 1 -> 0); all HV rail voltages manually probed and verified good

## Minor Cleanup Noted
- Update `sdkconfig.defaults` flash size from `8MB` to `16MB`.
- Investigate `W (1160) gpio: conflict found for GPIO[53]` at boot (`softcon_bsp::init_safe_gpios` vs `fp9931_drv::init`).

## Pending Bench Verification (Next Session)
1. **M1 remaining**: `sd_test` (MicroSD 4-bit SDMMC slot 0 on `IO20`–`IO25`).
2. **M2 remaining**:
   - Attach `breakout_adaptor` via **Type A** 50-pin FFC → verify `0x48` (`TMP75A`) in `i2c_scan` and `temp`.
   - `border float` / `border vpos` / `border vneg` → verify `J2.38` voltage transitions.
3. **M3 (Logic Analyzer on `breakout_adaptor` `J2` pins 17–35, HV OFF)**:
   - Run `bus_test walk1 20 16 direct` and `bus_test line 20 16`.
   - Confirm `CKH`, `SPH`, `LEH`, 1:1 hardware-locked `CKV` (or test `jp1` fallback), single `SPV` pulse per frame, and `bus_info` (~13.4 ms/frame).
4. **M4 (Next implementation)**: `components/epd_waveform` + `components/epd_fb` + panel first light.
