# Softcon Rev 1 Bring-Up State

Last updated: 2026-12-28

## Verified Hardware (M1–M3)
- **Module**: `ESP32-S31-WROOM-3` (`ESP32-S31` rev 0.0, dual-core HP RISC-V @ 320 MHz)
- **Flash**: **16 MB** QIO (`CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`)
- **PSRAM**: **16 MB** 250 MHz DDR OCT PSRAM (`psram_test` 1024 KB PASS: write 113.7 MB/s, read 85.6 MB/s, 0 errors; ~16042 KB free)
- **Internal SRAM**: ~395–399 KB free (largest block ~320–328 KB)
- **RTC Slow Clock**: `XTAL32K` (`Y1` on `IO0`/`IO1`) locked at `~32768 Hz`
- **Console**: `UART0` on `J1` (`IO58`/`IO59`) working cleanly with `softcon>` CLI
- **I2C Bus (`IO56`/`IO57`)**:
  - `0x18` (`FP9931` PMIC) detected; NTC reads ~18–20 C
  - `0x48` (`TMP75A` on `breakout_adaptor`) detected over Type A 50-pin FFC; reads ~17–18 C
- **PMIC (`FP9931`)**: `pmic on` / `pmic off` working cleanly (`PMIC_PG` transitions 0 -> 1 -> 0); all HV rail voltages manually probed and verified good

## Verified Parallel Bus, Gate Sync & 16-Bit >1024-Line Mode (SLogic32 U3, HV OFF)
- **Architecture**: `soft_epd` drives `LCD_CAM` + `AXI_GDMA` directly via HAL/LL (bypassing `esp_lcd_panel_rgb`, which on ESP-IDF v6.1 / ESP32-S31 enabled `lcd_trans_buffer_ena=1`, reset `LCD_CAM` before `AXI_DMA`, and left bounce-buffer EOF parity unreset across on-demand frames).
- **Direct `LEH -> CKV` hardware sync (`IO39` -> `MCPWM`)**: Verified 1:1 lock with **0 unmatched pulses** without needing a `JP1` jumper.
  - `LEH -> CKV` delay: `530–560 ns`
  - `CKV` pulse width: `11.99–12.01 us` (`0` truncated/anomalous pulses; final `CKV` falls ~8.0 us before `OEH`/`OEV` deassert)
  - `SPV` active-low width: 1 line period; `OEH`/`OEV` assert before `SPV`
- **8-bit bus (`1024x758`, native `LCD_VSYNC`)**:
  - `walk1`, `checker`, `line` @ **16 MHz** (74.4 FPS, 13.45 ms/frame): **0 byte errors**, `min_setup=25 ns`, `min_hold=25 ns` (200 MHz capture)
  - `line` / `walk1` @ **8, 12, 20, 25, 32 MHz**: **0 byte errors**, **0 underruns**, exact `379` DMA EOFs/frame (`bb=2` lines); ceiling **32 MHz (148.4 FPS, 6.74 ms/frame)**
  - 100-frame stress @ 16, 25, 32 MHz and 15x init/deinit cycles: **0 underruns**, **0 bytes leaked**
- **16-bit bus + >1024-line `PARLIO TX` `SPV` (panels larger than 1024 lines)**:
  - **Silicon finding**: Even though `lcd_va_height` and `lcd_vt_height` are 16-bit registers on ESP32-S31, the internal `LCD_VSYNC` output comparator wraps at 1024 lines (emitting a spurious second `SPV` pulse at line 1024), while `SPH`, `LEH`, `CKV`, 16-bit data, and `VSYNC_END` IRQ operate cleanly above 1024 lines.
  - **Fix**: `epd_gate_sync` automatically switches `EPD_SPV` (`IO44`) to a 1-bit `PARLIO TX` unit clocked externally by `IO39` (`LEH`) whenever `v_total > 1024`.
  - **Verified on 32-channel SLogic32 (`D0..D15` + `CKH`/`SPH`/`LEH`/`CKV`/`OEH`/`OEV`/`SPV`)**:
    - Single `SPV` pulse per >1024-line frame (`width = 1.00 line`, `SPV_fall -> CKV_rise = 550 ns`, exact blanking `LEH` alignment before `SPH[0]`, zero spurious pulse at line 1024)
    - `line` and `walk1` up to **32 MHz** (and **40 MHz** `line` bus sweep): **0 errors on `D0..D7`**, **0 errors on `D8..D15`**, **0 clock errors**, **0 underruns**
    - Post-`bus_stop` idle capture across all 24 probed pins (`D0..D15`, `CKH..SPV`): all cleanly LOW (`0x000000`)

## Verified `epd_waveform` & `epd_fb` Pipeline (M4 Software + SLogic32 Dry-Run, HV OFF)
- **`components/epd_waveform`**:
  - Pre-allocated PSRAM WBF buffer and decoded phase LUT buffer (zero runtime heap churn); built-in fallback `INIT`/`DU`/`A2`/`GC16`/`GL16` modes + streaming `.wbf` parser (4-bit and 5-bit LUTs, checksum validation, semantic mode mapping).
  - Verified with host C++23 `-Wall -Wextra -Werror` test suite across 4-bit and 5-bit `.wbf` tables plus negative corruption tests.
- **`components/epd_fb`**:
  - Core 1 PIE SIMD (`epd_pie_build_diff_16` using `esp.vld.128.ip` / `esp.vzip.8` / `esp.vst.128.ip` / `esp.lp.setup`) for full-frame `build_diff_buffer()` (124–127 MB/s R+W, 2.2x faster than single-core scalar), plus dual-core dirty-row diffing and even/odd scanline encoding in `IRAM_ATTR` with a 64-line aligned internal SRAM ring buffer and zero PSRAM access in ISR.
  - Automatic `phase_uniform` fast path (zero PSRAM reads) and `phase_curr_only` 4bpp fast path (reads packed 4bpp `curr_fb` at 0.5 B/px instead of 1 B/px `diff_fb`, skipping `build_diff_buffer()` when all phases are `old4`-independent).
  - **SLogic32 bit-exact dry-run verification**:
    - `1024x758` 8-bit `bars` (`DU` @ 16 MHz), unaligned partial rect `(101,200 10x40)` in both **MSB-first** and **LSB-first** (`DU` @ 16 MHz), and `ramp` (`GC16` `curr_only` @ 25 MHz / 113.8 FPS): **0 byte errors**, **0 stalls**, **0 underruns**
    - 16-bit >1024-line `bars` (`DU` dry-run, `PARLIO SPV`, PIE `build_diff`): **0 errors on `D0..D15`**, **0 stalls**, **0 underruns**
  - **Measured dual-core throughput (dry-run, built-in waveforms)**:
    - `1024x758` (8-bit): `@16 MHz` 70.6–74.1 FPS (`stalls=0`); `@20 MHz` **87.6–92.6 FPS** (`stalls=0`, PIE `diff=11.8 ms`); `@25 MHz` **115.5 FPS** (`INIT`, `stalls=0`), **113.8 FPS** (`GC16` `curr_only`, `diff=0`, `stalls=0`), **101.5 FPS** (`DU` `diff_fb` ceiling)
    - `1200x825` (8-bit, `@20 MHz`): **74.1 FPS** (`INIT`), **73.2 FPS** (`GC16`), **70.1 FPS** (`DU`/`A2`, PIE `diff=17.3 ms`), all `stalls=0, underrun=0`
    - 16-bit >1024-line panels: verified stall-free with PIE `build_diff` and 4bpp `curr_only` fast path (~124–127 MB/s R+W PIE diff, ~92 MB/s scanline encode)
  - **Lifecycle**: 5x `epd init` / `demo card` / `refresh a2 dry` / `deinit` — **0 bytes leaked** in SRAM and PSRAM.

## Pending Bench Verification
1. **M1 remaining**: `sd_test` with a MicroSD card inserted (`U4` slot 0 on `IO20`–`IO25`; without card, fails cleanly with `ESP_ERR_TIMEOUT`).
2. **M2 remaining**: `border float` / `border vpos` / `border vneg` voltage check on `J2.38` with HV ON and logic analyzer disconnected.
3. **M4 optical**: Connect panel adaptor + panel with sticker `VCOM` (HV ON) for optical first light and pixel bit-order confirmation.
