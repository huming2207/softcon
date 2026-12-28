# softcon

Software-defined E-Paper Timing Controller (TCON) on ESP32-S31

Experimental project, 100% AI slop at this stage. DO NOT use it for production.

## Current state

- **M1–M2 (Board bring-up & PMIC)**: Verified on Rev 1 silicon — 320 MHz boot, 16 MB QIO flash, 16 MB 250 MHz DDR OCT PSRAM (`psram_test` PASS, up to 130 MB/s single-core PIE / 188 MB/s dual-core sequential read), external `XTAL32K` locked (~32768 Hz), I2C `FP9931` (`0x18`) + adaptor `TMP75A` (`0x48`) over Type A FFC, and `pmic on/off` HV rails verified by multimeter.
- **M3 (Parallel bus & gate sync, logic-analyzer verified with HV OFF)**:
  - Direct `LCD_CAM` + `AXI_GDMA` HAL/LL driver in `soft_epd` with zero-jumper hardware `LEH -> CKV` (`IO39 -> MCPWM`) sync.
  - **8-bit bus (`1024x758`, native `LCD_VSYNC`)**: Bit-exact from 8 to 32 MHz (up to **148.4 FPS**, 0 byte errors, 0 underruns).
  - **16-bit bus + `>1024`-line `PARLIO TX` `SPV` (larger panels >1024 lines)**: Automatically routes `SPV` through a `LEH`-clocked 1-bit `PARLIO TX` unit above 1024 lines to bypass ESP32-S31's 1024-line `LCD_VSYNC` wrap. Verified bit-exact across all 24 probed pins (`D0..D15` + `CKH..SPV`) up to **32 MHz** (and **40 MHz** bus sweep), 0 errors, 0 underruns.
- **M4 (Waveform + framebuffer pipeline, dry-run verified with HV OFF)**:
  - `epd_waveform`: Pre-allocated PSRAM streaming `.wbf` parser (4-bit and 5-bit LUTs, checksum validation, mode mapping) + built-in fallback modes.
  - `epd_fb`: Dual-core even/odd scanline encoder with Core 1 PIE SIMD (`esp.vzip.8`) full-frame `build_diff_buffer()` (2.2x faster than single-core scalar), 4bpp `curr_only` fast path, dirty-row tracking, and MSB/LSB bit-order selection. Verified bit-exact on SLogic32 across `1024x758` 8-bit (`87–115 FPS`, `diff=11.8 ms`), `1200x825` 8-bit (`70–74 FPS`, `diff=17.3 ms`), and 16-bit panels larger than 1024 lines (0 byte errors, 0 memory leaks).
- **Pending hardware checks**: `sd_test` with a MicroSD card inserted, `border` HV probe (`J2.38`), and optical panel first light with HV ON.

## Hardware Overview

- **MCU**: `ESP32-S31-WROOM-3` (dual-core 320 MHz HP RISC-V + 40 MHz LP RISC-V, 16 MB QIO flash, 16 MB 250 MHz DDR OCT PSRAM)
- **PMIC**: `FP9931` (`0x18` on `IO56`/`IO57`), `PMIC_EN` (`IO53`), `PMIC_PG` (`IO52`)
- **Power**: `TPS631000DRLR` (`VBUS` 5 V to `+3V3`); `VDD_EPD` tied to `+3V3` via `R14` (`0R`)
- **EPD bus (`J3`, 50-pin 0.5 mm FH12)**:
  - 16-bit data bus `D0..D15` (`IO8..IO19`, `IO35`, `IO46..IO48`) with 22 ohm series resistors
  - Control lines `CKH` (`IO37`), `SPH` (`IO38`), `LEH` (`IO39`), `OEH` (`IO40`), `OEV` (`IO42`), `CKV` (`IO43`), `SPV` (`IO44`)
  - Hardware-interlocked `BORDER` driver (`IO45`/`IO51` -> `VPOS`, `VNEG`, or Hi-Z)
  - Optional `JP1` loopback (`IO49`/`IO50`) for external `LEH` -> `CKV` sync
- **Storage**: 4-bit MicroSD (`U4`, native IOMUX SDMMC slot 0 on `IO20..IO25`)
- **Clocks & I/O**: External 32.768 kHz crystal (`Y1` on `IO0`/`IO1`), USB-C 2.0 HS OTG (`J5`), `J1` UART0/boot header (`ESP_PROG`), `J2` USB Serial/JTAG (`IO33`/`IO34`)
- **Adaptor boards**: `breakout_adaptor` (2x25 probe header + `TMP75A` at `0x48`) and a 34-pin 8-bit panel adaptor (`TMP75A` at `0x48`)

> **Cable safety**: Both adaptor boards use mirrored `FH12-50S-0.5SH` (bottom-contact) connectors. Always use a **Type A (same-side-contact) 50-pin 0.5 mm FFC** with both boards component-side up, mouths facing each other, and gold fingers facing down on both ends. Never twist a Type B cable between two face-up boards. Keep 3.3 V logic-analyzer probes off `breakout_adaptor` `J2` pins 38-49 (HV rails).

## Repository Layout

```text
softcon/
├── CMakeLists.txt
├── sdkconfig.defaults
├── doc/
│   ├── bringup_and_architecture_plan.md
│   └── bringup_status.md
├── main/
│   ├── main.cpp
│   └── bringup_cli.{hpp,cpp}      # Interactive esp_console bring-up shell
└── components/
    ├── softcon_bsp/               # Pin map, FP9931, TMP75A, BORDER, HV watchdog, SDMMC
    ├── soft_epd/                  # Direct LCD_CAM + AXI_GDMA 8/16-bit bus, MCPWM CKV, PARLIO SPV (>1024 lines)
    ├── epd_waveform/              # Built-in fallback modes + streaming .wbf RAM parser
    └── epd_fb/                    # PSRAM 4bpp framebuffers, dual-core + Core 1 PIE encoder, dirty-row tracking
```

## Build & Flash

Requires **ESP-IDF v6.1+** with `esp32s31` support.

```bash
idf.py --preview set-target esp32s31   # first time only
idf.py build
idf.py -p <PORT> -b 1000000 flash monitor
```

The default console is **UART0 on `J1`** (`IO58`/`IO59`, 115200 baud), with secondary log output on **`J2` USB Serial/JTAG** (`IO33`/`IO34`).

## Bring-Up CLI (`softcon>`)

| Command | Description |
|---|---|
| `sysinfo` | Chip revision, CPU clock, RTC 32 kHz crystal status, SRAM/PSRAM, PMIC and border state |
| `psram_test [size_kb]` | PSRAM write/verify pattern test with throughput (default 1024 KB) |
| `i2c_scan` | Scan shared `IO56`/`IO57` I2C bus (`0x18` FP9931, `0x48` TMP75A) |
| `sd_test` | Mount MicroSD (4-bit SDMMC slot 0) and run a 64 KB R/W verify |
| `gpio_safe` | Deinit `soft_epd`, turn PMIC off, and drive all EPD/PMIC/border pins LOW |
| `temp` | Read adaptor `TMP75A` (`0x48`) and `FP9931` NTC temperature |
| `pmic <on [vcom_mv] [wdog_s] \| off \| vcom <mv> \| vpos <hex> \| status>` | Control `FP9931` rails and dump registers (HV safety watchdog defaults to 30 s) |
| `border <float\|vpos\|vneg>` | Set `BORDER` driver output (`J3.38`) |
| `bus_info` | Print `soft_epd` timing parameters and frame/ISR counters |
| `bus_test <walk1\|checker\|line\|solid> [frames] [pclk_mhz] [direct\|jp1] [1024x758\|1200x825\|1600x1200]` | Run 8-bit or 16-bit parallel bus patterns with **HV-off interlock** for logic-analyzer verification |
| `bus_stop` | Deinit `soft_epd` / `epd_fb` and restore EPD pins safe LOW |
| `pin_id [ctrl\|data\|high\|all] [repeats]` | Pulse each EPD pin with a unique pulse count for logic-analyzer channel mapping (HV-off interlock) |
| `epd <init [pclk] [msb\|lsb] [direct\|jp1] [profile] \| deinit \| info \| clear [dry] \| demo ... \| refresh <mode> [dry]>` | Manage `epd_fb`, draw test patterns, and run full/partial refreshes (use `dry` with HV off) |
| `wf <info \| load <path> \| unload \| verify>` | Inspect, load from SD/flash, verify, or unload a `.wbf` waveform table |
| `reboot` | Restart the SoC |

## Status & Documentation

- Architecture & roadmap: [doc/bringup_and_architecture_plan.md](doc/bringup_and_architecture_plan.md)
- Detailed bench verification log: [doc/bringup_status.md](doc/bringup_status.md)

## License

MIT or Apache-2.0
