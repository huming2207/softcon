# Softcon (ESP32-S31) Hardware Bring-Up & Software Architecture Plan

> **Scope**: Hardware reference, bench bring-up checklist, and firmware architecture for the **Softcon Rev 1** parallel electrophoretic display (EPD) PoC board (`ESP32-S31-WROOM-3` + `FP9931` PMIC).
>
> **Implementation note**: All firmware is written from scratch on top of Apache-2.0 ESP-IDF APIs, hardware datasheets/TRMs, and online WBF resources.

---

## 1. Engineering & Coding Style Guidelines

All code in `softcon` follows the conventions established in `soulinjector`:

1. **Lean & human-readable**:
   - Do not overengineer or add speculative abstraction layers.
   - Keep code concise, direct, and easy to read.
   - No meaningless banner/divider comments (e.g. `// === section ===`). Only comment non-obvious hardware/timing rationale.
2. **C++ & STL discipline**:
   - C++ is used for component structure, **without heavy STL** (no `std::vector`, `std::string`, `std::function`, `<algorithm>`, `<iostream>`, etc.).
   - Lightweight, zero-overhead `constexpr` helpers and views such as `std::array` and `std::span` are allowed.
   - Use `#pragma once`, `snake_case` class and method names, `UPPER_SNAKE_CASE` constants (`static const constexpr`).
   - Follow `soulinjector`'s `.clang-format` (4-space indent, 150-column limit, right-aligned pointers/references, Allman braces on classes/functions/namespaces, attached braces on control statements/structs/enums, no single-line `if`/blocks).
3. **Class encapsulation (no free statics or inline lambdas)**:
   - Avoid inline lambdas.
   - Avoid free-hanging `static` helper functions in `.cpp` files; put helpers as `private` member functions on the owning class (and `private: static` member functions for C ISR/task/driver callbacks dispatching via `void *_ctx`).
4. **Memory & FreeRTOS allocation**:
   - Avoid frequent runtime `malloc`/`free`; allocate buffers, DMA descriptors, and tasks in `init()` and release in `deinit()`.
   - Do not use FreeRTOS `*Static()` allocation APIs; use ESP-IDF's `*WithCaps()` APIs (e.g. `xTaskCreatePinnedToCoreWithCaps()`, `xTaskCreateWithCaps()`) and `heap_caps_malloc()` / `heap_caps_aligned_alloc()` when targeting PSRAM or DMA-capable internal SRAM.

---

## 2. Hardware Reference (Rev 1 PCB & Schematics)

Source hardware files: `softcon` hardware repo (`softcon.kicad_pcb`, `esp32.kicad_sch`, `fp9931.kicad_sch`, `power.kicad_sch`, 34-pin 8-bit panel adaptor, `breakout_adaptor`).

### 2.1 Main Board Components

| Designator | Part | Function | JLCPCB Assembly |
|---|---|---|---|
| `U2` | `ESP32-S31-WROOM-3` | Dual-core 320 MHz RISC-V HP CPU + 40 MHz LP RISC-V CPU, 250 MHz DDR in-package PSRAM, Wi-Fi 6 / BLE 5.4 / 802.15.4 | **Unpopulated** (hand-solder / reflow) |
| `U1` | `FP9931` (TQFN-40) | EPD PMIC (`VPOS`, `VNEG`, `VGH`, `VGL`, `VCOM`), I2C addr `0x18` | Populated |
| `U3` | `TPS631000DRLR` | Buck-boost converter (`VBUS` 5 V -> `+3V3` @ ~3.31 V) | Populated |
| `U4` | `TF-021B-H265` | MicroSD card slot (4-bit SDMMC, 10 kOhm pull-ups `R51`–`R56`) | Populated |
| `Q1`, `Q2` | `MMDT2227` (SOT-363) | Dual complementary BJT `BORDER` level shifter (`VPOS` / `VNEG` / Hi-Z) | Populated |
| `Y1` | `32.768 kHz` (`C33`/`C34` = 20 pF) | External RTC slow crystal on `IO0`/`IO1` | Populated |
| `J5` | USB-C (`TYPE-C-31-M-12`) | 5 V input (5.11 kOhm CC1/CC2 `R58`/`R59`) + **USB 2.0 High-Speed OTG** | Populated |
| `J3` | `FH12-50S-0.5SH` (50-pin, 0.5 mm) | Generic 16-bit EPD bus + HV rails + I2C to adaptor boards | Populated |
| `J4` | 2x6 2.54 mm SMD socket | Expansion header (`IO2`–`IO7`, `IO54`, `IO55`, `+3V3`, `GND`) | Populated |
| `J1` | 1x6 1.27 mm header (B.Cu) | `ESP_PROG` UART0 + `EN` + `BOOT` (`IO61`) | **Unpopulated** |
| `J2` | 1x4 1.27 mm header (B.Cu) | `USB_JTAG` (`IO33`/`IO34` USB Serial/JTAG + `VBUS`/`GND`) | **Unpopulated** |

### 2.2 Complete `ESP32-S31-WROOM-3` Pin Map

#### Parallel EPD Bus (all have 22 Ohm series damping resistors `R28`–`R50`)

| Signal | GPIO | Module Pin | Series R | `J3` Pin | Notes |
|---|---|---|---|---|---|
| `D0` | `IO8` | 14 | `R35` (22R) | 25 | Native `LCD_DATA0_OUT` (IO MUX) |
| `D1` | `IO9` | 15 | `R36` (22R) | 24 | Native `LCD_DATA1_OUT` (IO MUX) |
| `D2` | `IO10` | 16 | `R37` (22R) | 23 | Native `LCD_DATA2_OUT` (IO MUX) |
| `D3` | `IO11` | 17 | `R38` (22R) | 22 | Native `LCD_DATA3_OUT` (IO MUX) |
| `D4` | `IO12` | 18 | `R39` (22R) | 20 | Native `LCD_DATA4_OUT` (IO MUX) |
| `D5` | `IO13` | 19 | `R40` (22R) | 19 | Native `LCD_DATA5_OUT` (IO MUX) |
| `D6` | `IO14` | 20 | `R41` (22R) | 18 | Native `LCD_DATA6_OUT` (IO MUX) |
| `D7` | `IO15` | 21 | `R42` (22R) | 17 | Native `LCD_DATA7_OUT` (IO MUX) |
| `D8` | `IO16` | 22 | `R43` (22R) | 15 | Native `LCD_DATA8_OUT` (16-bit panels) |
| `D9` | `IO17` | 23 | `R44` (22R) | 14 | Native `LCD_DATA9_OUT` (16-bit panels) |
| `D10` | `IO18` | 24 | `R45` (22R) | 13 | Native `LCD_DATA10_OUT` (16-bit panels) |
| `D11` | `IO19` | 25 | `R46` (22R) | 12 | Native `LCD_DATA11_OUT` (16-bit panels) |
| `D12` | `IO35` | 44 | `R47` (22R) | 10 | GPIO Matrix (`LCD_DATA12_OUT`) |
| `D13` | `IO46` | 56 | `R48` (22R) | 9 | GPIO Matrix (`LCD_DATA13_OUT`) |
| `D14` | `IO47` | 57 | `R49` (22R) | 8 | GPIO Matrix (`LCD_DATA14_OUT`) |
| `D15` | `IO48` | 58 | `R50` (22R) | 7 | GPIO Matrix (`LCD_DATA15_OUT`) |
| `CKH` | `IO37` | 46 | `R34` (22R) | 27 | Pixel clock (`LCD_PCLK`). Strapping pin (JTAG sel), safe at boot (ignored unless eFuse set; high-Z EPD input) |
| `SPH` | `IO38` | 49 | `R33` (22R) | 29 | Source start pulse (`LCD_DE`, active-low) |
| `LEH` | `IO39` | 50 | `R32` (22R) | 30 | Source latch enable (`LCD_HSYNC`) |
| `OEH` | `IO40` | 51 | `R31` (22R) | 31 | Source output enable |
| `OEV` | `IO42` | 52 | `R30` (22R) | 33 | Gate output enable |
| `CKV` | `IO43` | 53 | `R29` (22R) | 34 | Gate clock (MCPWM hardware-synced to `LEH`) |
| `SPV` | `IO44` | 54 | `R28` (22R) | 35 | Gate start pulse (`LCD_VSYNC`, or `PARLIO` for >1024-line panels) |

#### PMIC, Border, Loopback, Storage, USB, Debug & Expansion

| Subsystem | Signal | GPIO / Pin | Destination / Notes |
|---|---|---|---|
| **PMIC (`FP9931`)** | `PMIC_PG` | `IO52` (pin 62) | `U1.17`, 10 kOhm pull-up (`R5`) to `+3V3` |
| | `PMIC_EN` | `IO53` (pin 63) | `U1.16`, 10 kOhm pull-down (`R1`) to `GND` (defaults OFF) |
| | `PMIC_SCL` | `IO56` (pin 66) | `U1.13` + `J3.5` (`TMP75A` on adaptors), 10 kOhm pull-up (`R9`) |
| | `PMIC_SDA` | `IO57` (pin 67) | `U1.14` + `J3.4` (`TMP75A` on adaptors), 10 kOhm pull-up (`R7`) |
| **Border Driver** | `BORDER_1` | `IO45` (pin 55) | `R4`/`R2` -> `Q1` -> `BORDER` (`J3.38`) |
| | `BORDER_2` | `IO51` (pin 61) | `Q1B.E2` -> `BORDER` (`J3.38`) |
| **CKV Loopback** | `CKV_LB` | `IO49` (pin 59) | `JP1.2` (normally open; bridge only if hardware loopback sync needed) |
| | `SYNC_LB` | `IO50` (pin 60) | `JP1.1` |
| **MicroSD (4-bit)** | `SDD0`–`SDD3` | `IO20`–`IO23` (pins 27–30) | `U4` (`D0`–`D3`), 10 kOhm pull-ups (`R55`, `R56`, `R51`, `R52`) |
| | `SDCLK`, `SDCMD` | `IO24`, `IO25` (pins 31–32) | `U4` (`CLK`, `CMD`), 10 kOhm pull-ups (`R54`, `R53`) |
| **USB HS OTG** | `USB_DP`, `USB_DM` | Dedicated pins 40, 41 | `J5` USB-C (480 Mbps USB 2.0 HS OTG) |
| **USB Serial/JTAG** | `USJ_DM`, `USJ_DP` | `IO33`, `IO34` (pins 42, 43) | `J2` (`USB_JTAG` 1x4 1.27 mm: 1=`GND`, 2=`DM`, 3=`DP`, 4=`VBUS`) |
| **UART0 / Boot** | `U0TXD`, `U0RXD` | `IO58`, `IO59` (pins 68, 69) | `J1` (`ESP_PROG` 1x6 1.27 mm: 1=`+3V3`, 2=`EN`, 3=`IO61/BOOT`, 4=`TX0`, 5=`RX0`, 6=`GND`) |
| | `BOOT` | `IO61` (pin 71) | `J1.3`; internal weak pull-up (`1` = SPI Boot, `0` = Joint Download Boot) |
| | `EN` | Pin 5 | `J1.2`, 10 kOhm pull-up (`R25`) + 1 uF cap (`C32`) |
| **32.768 kHz XTAL** | `XTAL32K_N`, `_P` | `IO0`, `IO1` (pins 8, 9) | `Y1` + `C33`/`C34` (20 pF) |
| **Expansion (`J4`)** | `IO2`–`IO5`, `LP_UART` | `IO2`–`IO7`, `IO54`, `IO55` | `J4` 2x6: 1=`IO2`, 2=`IO55`, 3=`IO3`, 4=`IO54`, 5=`IO4`, 6=`GND`, 7=`IO5`, 8=`GND`, 9=`IO6/LP_TX`, 10=`+3V3`, 11=`IO7/LP_RX`, 12=`+3V3` |
| **Unused / NC** | `IO36`, `IO60` | Pins 45, 70 | Strapping pins intentionally left unconnected (safe defaults) |

### 2.3 Power Tree, Voltage Dividers & Test Points

- **`+3V3` (`U3` `TPS631000DRLR`)**:
  - `VREF = 0.5 V`, `R26 = 511 kOhm`, `R27 = 91 kOhm` -> `VOUT = 0.5 * (1 + 511/91) = 3.308 V`.
  - `EN` tied to `VBUS`; `MODE` tied to `GND` (auto PFM/PWM).
- **`VDD_EPD` (`TP6`)**:
  - `R14` = `0R` (populated) ties `+3V3` directly to `VDD_EPD`; `R13` (`FP9931.V3P3` pin 40 -> `VDD_EPD`) is `NC`.
  - Panel logic 3.3 V is therefore powered whenever `VBUS` is connected. Move `0R` from `R14` to `R13` only if PMIC-sequenced `VDD_EPD` is later needed.
- **`FP9931` HV Rails & Test Points**:
  - `TP1` (`VGH`): `R12 = 787 kOhm`, `R11 = 47 kOhm` -> `(787/47 + 1) * 1.25 ≈ +22.18 V` (`JP2` open). Shorting `JP2` (`VGH_SELECT`) parallels `R57 = 169 kOhm` with `R11` (`36.77 kOhm`) -> `≈ +28.0 V`.
  - `TP2` (`VGL`): `R18 = 75 kOhm`, `R17 = 4.7 kOhm` -> `≈ -20 V`.
  - `TP3` (`VPOS`) / `TP4` (`VNEG`): I2C programmable via `REG_VPOS_VNEG_SETTING (0x02)`; `0x3f` = `+-15 V`.
  - `TP5` (`VCOM`): I2C programmable via `REG_VCOM_SETTING (0x01)`; `reg ≈ |VCOM_mV| * 51 / 1000`.
  - `EN_TS` (`U1.15`): tied HIGH via `R24` (10 kOhm) to `+3V3` (`R23` = `NC`); onboard 10 kOhm 3380K NTC (`R16`) + `43 kOhm` (`R15`) on `TS` (`U1.1`).
- **`BORDER` Driver Truth Table (`Q1`/`Q2` `MMDT2227`)**:
  - Because `Q1B` emitter is driven by `IO51` (`BORDER_2`) and base by `IO45` (`BORDER_1`), `Q1B` conducts only when `IO51 = 1` and `IO45 = 0`. `Q2A` (`VNEG`) and `Q2B` (`VPOS`) **cannot conduct simultaneously** (hardware shoot-through proof):

  | `IO45` (`BORDER_1`) | `IO51` (`BORDER_2`) | `BORDER` (`J3.38`) |
  |---|---|---|
  | `0` | `0` | **Hi-Z (Floating)** |
  | `1` | `0` | **`VPOS` (+15 V)** |
  | `0` | `1` | **`VNEG` (-15 V)** |
  | `1` | `1` | `VPOS` (+15 V) *(safe, no shoot-through)* |

### 2.4 Adaptor Boards & Critical FFC Polarity Note

- **`breakout_adaptor`**:
  - Maps `J1` (`FH12-50S-0.5SH`) -> `J2` (2x25 2.54 mm male header, pin-for-pin matching `softcon.J3`) + `TMP75AIDR` (`U1`) at I2C `0x48` (`A2:A0 = 000`).
  - **Probe caution**: `J2` pins 38–49 carry HV rails (`BORDER`, `VCOM`, `VGL`, `VGH`, `VNEG`, `VPOS`). Keep 3.3 V logic analyzer probes off pins 38–49 (or keep `FP9931` disabled during timing capture).
- **34-pin 8-bit panel adaptor**:
  - Adapts `softcon.J3` to a 6" 1024x758 8-bit EPD (`J2`: `FH34SRJ-34S-0.5SH`, pin 1 = `VSL`, pin 34 = `VGH`), with per-spec 4.7 uF/50 V decoupling (`C1`–`C7`) and `TMP75AIDR` (`0x48`). Uses `D0..D7` only (`D8..D15` unused).
- **CRITICAL — FFC Cable Polarity**:
  - Both adaptor `J1` connectors are **mirrored** (`adaptor J1 pin n = softcon J3 pin 51 - n`).
  - Always use a **Type A (same-side-contact) 50-pin 0.5 mm FFC** with both boards component-side up facing each other.
  - A Type B (opposite-side-contact) FFC reverses all 50 pins and shorts HV rails into `+3V3`/I2C. Always beep `GND` and `+3V3` continuity across the cable before powering up.

### 2.5 Hardware Gotchas
1. **No physical `BOOT`/`RST` buttons**: Use `J2` (`USB_JTAG`) for zero-button auto-reset flashing + JTAG, or `J1` (`ESP_PROG`) for UART0 recovery. `J5` (USB-C HS OTG) only accepts flashing once already in Joint Download Boot (or via app TinyUSB).
2. **`IO54/VGH_SEL` & `IO55/PMIC_EN_TS` are not wired to `U1`**: They route only to `J4` (`EXPANSION`) and are free GPIOs.
3. **10 kOhm I2C pull-ups (`R7`, `R9`)**: Solid at 100 kHz Standard Mode across the FFC; check SCL rise time on a scope before raising to 400 kHz.

---

## 3. Phase 0 — Bench Inspection & Hardware Smoke Test

Run in order before flashing firmware:

1. **Unpowered visual & continuity checks**:
   - Inspect QFN joints on `U1` (`FP9931`), `U3` (`TPS631000`), `J3` (50-pin FH12), and `J5` (USB-C).
   - Measure resistance to `GND` on `VBUS`, `+3V3`, `TP6` (`VDD_EPD`), and `TP1`–`TP5` (`VGH`, `VGL`, `VPOS`, `VNEG`, `VCOM`). Verify no dead shorts.
2. **Pre-module power smoke test (recommended before soldering `U2`)**:
   - Power `J5` from a current-limited 5 V supply (100–200 mA limit).
   - Confirm low quiescent draw, `+3V3` ≈ `3.31 V`, `TP6` ≈ `3.31 V`, and `TP1`–`TP5` ≈ `0 V` (`PMIC_EN` pulled low by `R1`).
3. **Solder `U2` (`ESP32-S31-WROOM-3`) & debug access**:
   - Reflow `U2` (mind central GND thermal pads).
   - Populate `J2` (`USB_JTAG`) and/or `J1` (`ESP_PROG`), or connect via a 1.27 mm pogo clamp.
   - Verify `+3V3` remains steady and `J2` enumerates on macOS (`/dev/cu.usbmodem*`) and/or ROM boot logs appear on `J1` UART0.

---

## 4. Software Architecture (`softcon`)

### 4.1 Toolchain & ESP32-S31 Defaults
- **ESP-IDF**: `v6.1.1+` or `master` (`idf.py --preview set-target esp32s31`).
- Key `sdkconfig.defaults` settings (matching `soulinjector`'s `sdkconfig.defaults.esp32s31`):
  ```ini
  CONFIG_IDF_TARGET="esp32s31"
  CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_320=y
  CONFIG_SPIRAM=y
  CONFIG_SPIRAM_SPEED_250M=y
  ```

### 4.2 Component Layout

```text
softcon/
├── CMakeLists.txt
├── .clang-format                 # Matched to soulinjector
├── sdkconfig.defaults
├── doc/
│   └── bringup_and_architecture_plan.md
├── main/
│   ├── CMakeLists.txt
│   └── main.cpp                  # Minimal bring-up & diagnostic CLI (esp_console)
└── components/
    ├── softcon_bsp/              # Board pins, FP9931 PMIC, TMP75A, BORDER, power sequencing, SDMMC
    ├── soft_epd/                 # Parallel EPD bus timing engine (LCD_CAM + MCPWM CKV + optional PARLIO SPV)
    ├── epd_waveform/             # Waveform phase table abstraction + built-in test modes + WBF parser
    └── epd_fb/                   # PSRAM 4bpp framebuffers, dirty-rect tracking, 2bpp scanline encoder
```

### 4.3 Component Responsibilities

#### `components/softcon_bsp`
- **`softcon_pins.hpp`**: Single `constexpr` source of truth for all Rev 1 GPIOs and I2C addresses (`0x18` PMIC, `0x48` TMP75A).
- **`fp9931_drv`**: Clean class managing `FP9931` over `driver/i2c_master.h` (`IO56`/`IO57`), `PMIC_EN` (`IO53`), and `PMIC_PG` (`IO52` edge ISR -> EventGroup). Uses `gpio_set_level`/`gpio_get_level` (portable across ESP32-S31).
- **`tmp75_drv`**: Minimal `TMP75A` (`0x48`) reader on the shared I2C master bus, returning panel temperature in 0.25 C or 1 C steps (with automatic fallback to `FP9931` onboard NTC `REG_TMST_VALUE = 0x00` if no adaptor sensor is present).
- **`softcon_bsp` (board facade)**:
  - Owns shared I2C bus, `fp9931_drv`, `tmp75_drv`, `border_set(float / vpos / vneg)`, and `sd_mount()` (4-bit SDMMC on `IO20`–`IO25`).
  - Enforces EPD power-on / power-off sequencing and an idle HV watchdog timeout so HV rails can never remain stuck ON.

#### `components/soft_epd`
Drives the 8-bit or 16-bit parallel EPD bus cleanly using public ESP-IDF v6.1+ drivers:

```mermaid
flowchart LR
    subgraph PSRAM["250 MHz DDR PSRAM"]
        FB["epd_fb\n(curr_fb, prev_fb, dirty rects)"]
        WF["epd_waveform\n(active phase 256B LUT)"]
    end

    subgraph CORE1["HP Core 1 (Producer Task, *WithCaps)"]
        ENC["Scanline Encoder\n(4bpp diff -> 2bpp phase bytes)"]
    end

    subgraph SRAM["Internal HP SRAM (allocated at init)"]
        RING["Line Ring Buffer"]
        BB["Bounce Buffers x2\n(4-8 lines, 64B aligned)"]
    end

    subgraph HW["ESP32-S31 Hardware (Zero-Jitter)"]
        GDMA["GDMA-AXI"]
        LCD["LCD_CAM (RGB Mode)\nesp_lcd_new_rgb_panel(no_fb=1)"]
        MCPWM["MCPWM Timer\n(Synced to LEH / HSYNC)"]
        PARLIO["Optional PARLIO TX\n(SPV for >1024-line panels)"]
    end

    subgraph BUS["50-pin EPD Bus (J3)"]
        SRC["D0..D7 / D0..D15\nCKH (PCLK)\nSPH (DE)\nLEH (HSYNC)"]
        GATE["CKV (MCPWM)\nSPV (VSYNC or PARLIO)\nOEV / OEH"]
    end

    FB --> ENC
    WF --> ENC
    ENC --> RING
    RING -- "on_bounce_empty ISR (Core 0)" --> BB
    BB --> GDMA --> LCD --> SRC
    LCD -- "LEH/HSYNC edge\n(IO39 input-en or JP1 IO49->IO50)" --> MCPWM --> GATE
    LCD -. "HSYNC clk (if height > 1024)" .-> PARLIO -.-> GATE
```

Key design details in `soft_epd`:
- **`panel_spec_t`**: Plain `constexpr` struct holding panel geometry (`width`, `height`, `bus_width` = 8 or 16), clock frequency (`pclk_hz`), horizontal/vertical porches, signal polarities, and `CKV` delay/pulse widths. Starts with a 6" 1024x758 8-bit panel profile.
- **Source bus (`esp_lcd_new_rgb_panel`)**:
  - Configured with `no_fb = true`, `refresh_on_demand = true`, `clk_src = LCD_CLK_SRC_PLL160M`, `dma_burst_size = 64`, internal SRAM `bounce_buffer_size_px` (4–8 lines).
  - Handles ESP32-S31's **GDMA-AXI** channel and 64-byte cache alignment automatically via public Apache-2.0 APIs.
  - Signal mapping: `PCLK -> IO37 (CKH)`, `HSYNC -> IO39 (LEH)`, `DE -> IO38 (SPH, active-low)`, `VSYNC -> IO44 (SPV, active-low)`, `DATA[0..7/15] -> D0..D7/D15`.
- **Hardware-locked `CKV` (`MCPWM`)**:
  - Each `LEH` (`HSYNC`) edge syncs an MCPWM timer that emits one deterministic `CKV` pulse (`IO43`) strictly inside the line period — immune to ISR latency, Wi-Fi, or USB traffic.
  - Primary sync path: enable input on `IO39` (`LEH`) and route via GPIO Matrix to MCPWM sync (zero jumper).
  - Hardware fallback: route `HSYNC` to `IO49/CKV_LB`, bridge `JP1`, and take MCPWM sync on `IO50/SYNC_LB`.
- **>1024-line panel support**:
  - Native `LCD_CAM` `VSYNC` works cleanly up to `v_total <= 1024` (covers 758-line and 825-line panels).
  - Above 1024 lines, ESP32-S31's `LCD_VSYNC` output comparator wraps at 1024 lines even though `lcd_vt_height` is 16-bit; `soft_epd` automatically switches `SPV` (`IO44`) to a 1-bit `PARLIO TX` unit clocked externally by `LEH` (`IO39`), verified on 16-bit panels larger than 1024 lines.
- **All DMA buffers & task stacks** allocated once in `soft_epd::init()` and freed in `soft_epd::deinit()`.

#### `components/epd_waveform`
- Clean waveform interface returning:
  - Phase count for `(mode, temperature_c)`
  - 256-byte phase LUT mapping `(old_4b << 4) | new_4b -> 2-bit drive code` (`00` NOP, `01` darken, `10` lighten, `11` NOP)
  - Optional border drive state per phase
- **Stage 1 (Bring-up built-ins)**: Compact `constexpr` DC-balanced tables (`CLEAR`, `DU`, `GC16`) for immediate panel bring-up without external files.
- **Stage 2 (WBF loader)**: Parses standard `.wbf` binary files from a flash partition or SD card directly into a pre-allocated PSRAM buffer, validates header/mode/temperature checksums, and decodes the active `(mode, temp_bin)` LUT table on demand (zero runtime heap churn).

#### `components/epd_fb`
- Manages `curr_fb` and `prev_fb` in PSRAM (4bpp packed grayscale: 388 KB each for 1024x758), allocated once at `init()` via `heap_caps_malloc(..., MALLOC_CAP_SPIRAM)`.
- Tracks dirty bounding box / dirty row bitset for fast partial (`DU`/`A2`) updates.
- Provides lean drawing primitives for bring-up (`clear`, `fill_rect`, `checkerboard`, `gray_ramp`, `blit_4bpp`) and the fast `encode_line()` kernel (straight C first; optional ESP32-S31 RISC-V `XespV` SIMD later).
- Coordinates `refresh(mode)`: calls `softcon_bsp` power-on -> streams all waveform phases through `soft_epd` -> commits `curr_fb` into `prev_fb` -> calls `softcon_bsp` power-off.

### 4.4 Power Sequencing & Panel Safety State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE: All EPD IOs LOW\nPMIC_EN=0, BORDER=Hi-Z
    IDLE --> POWERING_UP: refresh_begin()
    POWERING_UP --> ACTIVE: 1. Assert PMIC_EN=1\n2. Wait 50ms, program VCOM/VPOS/VNEG\n3. Wait PMIC_PG=1 (timeout -> FAULT)\n4. Set BORDER, assert OEV/OEH
    ACTIVE --> SCANNING: Execute N waveform phases\n(LCD_CAM + MCPWM CKV)
    SCANNING --> ACTIVE: Next phase
    SCANNING --> POWERING_DOWN: All phases complete\n(DC-balanced)
    POWERING_DOWN --> IDLE: 1. Stop LCD_CAM & MCPWM\n2. Drive all EPD bus IOs LOW\n3. BORDER=Hi-Z, OEV/OEH=0\n4. PMIC_EN=0, wait PMIC_PG=0
    POWERING_UP --> FAULT: PG timeout / I2C error
    FAULT --> IDLE: Force PMIC_EN=0 & IOs LOW
```

---

## 5. Staged Bring-Up & Validation Roadmap

| Milestone | Scope | Verification Gate |
|---|---|---|
| **M1 — MCU & Board CLI** | Scaffold project + `softcon_bsp` basics + `esp_console` CLI over `J2`/`J1` (`sysinfo`, `sd_test`, `usb_hs`) | 320 MHz boot, PSRAM size/speed confirmed, 32.768 kHz XTAL lock, 4-bit SDMMC R/W pass, USB-HS 480 Mbps enumeration |
| **M2 — PMIC, Thermal & Border** | `fp9931_drv`, `tmp75_drv`, `border` API in `softcon_bsp` + `breakout_adaptor` (Type A FFC) | `i2c_scan` sees `0x18` + `0x48`; multimeter confirms `TP1`–`TP6` (`+22.2 V`, `-20 V`, `+15 V`, `-15 V`, swept `VCOM`, `+3.3 V`); `PMIC_PG` ISR toggles cleanly; `J2.38` switches Hi-Z / `+15 V` / `-15 V` |
| **M3 — Bus Timing Verification** | Implement `soft_epd` (`esp_lcd_rgb_panel` + `MCPWM` `CKV`), drive `breakout_adaptor` with **HV OFF** | Logic analyzer on `J2` confirms `CKH` freq, `SPH`/`LEH` polarity & porches, `CKV` locked 1:1 to `LEH` with zero drift across 758 lines, single `SPV` pulse per frame, zero DMA underruns |
| **M4 — First Light (6" 1024x758)** | Implement minimal `epd_waveform` (built-in `CLEAR`/`DU`/`GC16`) + `epd_fb`; connect 34-pin panel adaptor + panel with sticker `VCOM` | Clean white clear, sharp checkerboard & 16-level gray ramp, correct pixel bit order on `D0..D7`, clean HV shutdown |
| **M5 — WBF & Partial Updates** | Add `.wbf` parser in `epd_waveform`, temperature-bin selection via `TMP75A`, dirty-rect `DU`/`A2` in `epd_fb` | Flicker-free partial updates, clean `GC16` imagery, profile refresh latency |
| **M6 — ESP32-S31 Showcase** | USB 2.0 HS (`J5`) frame streaming, SD -> hardware JPEG -> PPA -> `epd_fb` viewer, 16-bit panel adaptor (`D0..D15` + `PARLIO` `SPV`), Wi-Fi 6 / LP-core deep-sleep frame | End-to-end PoC demos |

---

## 6. Inputs Needed Before Coding M1/M3

1. **Module SKU**: `ESP32-S31-WROOM-3` flash/PSRAM variant (8 / 16 / 32 MB PSRAM).
2. **Primary debug interface**: `J2` (`USB_JTAG`) or `J1` (`ESP_PROG`) as default console/flash port.
3. **Target panel datasheet**: Exact `CKH`/`SPH`/`LEH`/`CKV`/`SPV` timing minimums, pixel-to-`D0..D7` bit packing order, and `.wbf` file (if available) for M3–M5.
