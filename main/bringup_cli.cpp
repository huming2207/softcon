#include "bringup_cli.hpp"
#include "epd_fb.hpp"
#include "epd_waveform.hpp"
#include "soft_epd.hpp"
#include "softcon_bsp.hpp"
#include "softcon_pins.hpp"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <esp_chip_info.h>
#include <esp_clk_tree.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_private/esp_clk.h>
#include <esp_psram.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <hal/gpio_ll.h>
#include <soc/rtc.h>

esp_err_t bringup_cli::init()
{
    if (repl != nullptr) {
        return ESP_OK;
    }

    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = PROMPT;
    repl_cfg.max_cmdline_length = 256;
    repl_cfg.task_stack_size = 6144;

    esp_err_t ret = esp_console_new_repl_stdio(&repl_cfg, &repl);
    ret = ret ?: register_commands();
    ret = ret ?: esp_console_start_repl(repl);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "CLI init failed: 0x%x %s", ret, esp_err_to_name(ret));
        return ret;
    }

    return ESP_OK;
}

esp_err_t bringup_cli::deinit()
{
    if (repl == nullptr) {
        return ESP_OK;
    }

    esp_err_t ret = esp_console_stop_repl(repl);
    repl = nullptr;
    return ret;
}

esp_err_t bringup_cli::register_commands()
{
    const std::array<esp_console_cmd_t, 15> cmds = {{
        {
            .command = "sysinfo",
            .help = "Show chip, clock, SRAM/PSRAM, RTC XTAL, and PMIC status",
            .hint = nullptr,
            .func = &bringup_cli::cmd_sysinfo,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "psram_test",
            .help = "Pattern write/verify test in PSRAM",
            .hint = "[size_kb]",
            .func = &bringup_cli::cmd_psram_test,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "i2c_scan",
            .help = "Scan shared PMIC/adaptor I2C bus (IO56/IO57)",
            .hint = nullptr,
            .func = &bringup_cli::cmd_i2c_scan,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "sd_test",
            .help = "Mount MicroSD (4-bit SDMMC slot 0) and run R/W verify",
            .hint = nullptr,
            .func = &bringup_cli::cmd_sd_test,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "gpio_safe",
            .help = "Drive all EPD bus/PMIC/border IOs LOW and read PMIC_PG",
            .hint = nullptr,
            .func = &bringup_cli::cmd_gpio_safe,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "temp",
            .help = "Read adaptor TMP75A (0x48) and FP9931 NTC temperatures",
            .hint = nullptr,
            .func = &bringup_cli::cmd_temp,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "pmic",
            .help = "Control FP9931 PMIC rails",
            .hint = "<on [vcom_mv] [wdog_s] | off | vcom <mv> | vpos <hex> | status>",
            .func = &bringup_cli::cmd_pmic,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "border",
            .help = "Set BORDER output state (J3.38)",
            .hint = "<float|vpos|vneg>",
            .func = &bringup_cli::cmd_border,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "bus_info",
            .help = "Show soft_epd parallel bus configuration and counters",
            .hint = nullptr,
            .func = &bringup_cli::cmd_bus_info,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "bus_test",
            .help = "Run HV-off parallel EPD bus pattern test for logic analyzer",
            .hint = "<walk1|checker|line|solid> [frames] [pclk_mhz] [direct|jp1]",
            .func = &bringup_cli::cmd_bus_test,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "bus_stop",
            .help = "Deinitialize soft_epd and drive all EPD pins safe LOW",
            .hint = nullptr,
            .func = &bringup_cli::cmd_bus_stop,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "pin_id",
            .help = "Pulse EPD pins with unique burst counts (HV off) for LA mapping",
            .hint = "[ctrl|data|all] [repeats]",
            .func = &bringup_cli::cmd_pin_id,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "epd",
            .help = "Framebuffer, pattern draw, and display refresh (add 'dry' for HV-off LA test)",
            .hint = "<init [pclk_mhz] [msb|lsb] [direct|jp1] | deinit | info | clear [dry] | demo <checker|ramp|bars|card|rect> ... | refresh <init|du|gc16|gl16|a2|raw N> [dry]>",
            .func = &bringup_cli::cmd_epd,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "wf",
            .help = "Manage epd_waveform WBF loader",
            .hint = "<info | load <path> | unload | verify>",
            .func = &bringup_cli::cmd_wf,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
        {
            .command = "reboot",
            .help = "Restart the SoC",
            .hint = nullptr,
            .func = &bringup_cli::cmd_reboot,
            .argtable = nullptr,
            .func_w_context = nullptr,
            .context = nullptr,
        },
    }};

    for (const esp_console_cmd_t &cmd : cmds) {
        esp_err_t ret = esp_console_cmd_register(&cmd);
        if (ret != ESP_OK) {
            return ret;
        }
    }
    return ESP_OK;
}

const char *bringup_cli::rtc_slow_src_name() const
{
    switch (rtc_clk_slow_src_get()) {
        case SOC_RTC_SLOW_CLK_SRC_XTAL32K:
            return "XTAL32K (external Y1)";
        case SOC_RTC_SLOW_CLK_SRC_RC_SLOW:
            return "RC_SLOW (internal)";
        default:
            return "UNKNOWN";
    }
}

const char *bringup_cli::border_mode_name() const
{
    switch (softcon_bsp::instance()->get_border()) {
        case softcon_bsp::border_mode::VPOS:
            return "VPOS (+15V)";
        case softcon_bsp::border_mode::VNEG:
            return "VNEG (-15V)";
        case softcon_bsp::border_mode::FLOAT:
        default:
            return "FLOAT (Hi-Z)";
    }
}

int bringup_cli::run_sysinfo()
{
    auto *bsp = softcon_bsp::instance();
    esp_chip_info_t info = {};
    esp_chip_info(&info);

    uint32_t cpu_hz = 0;
    esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_CPU, ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX, &cpu_hz);

    uint32_t cal_period = esp_clk_slowclk_cal_get();
    uint32_t slow_hz = (cal_period > 0) ? static_cast<uint32_t>(((1ULL << 19) * 1000000ULL) / cal_period) : 0;

    printf("Chip:      ESP32-S31 rev %u.%u (%d cores)\n", info.revision / 100, info.revision % 100, info.cores);
    printf("CPU freq:  %lu MHz\n", (unsigned long)(cpu_hz / 1000000UL));
    printf("RTC slow:  %s (~%lu Hz)\n", rtc_slow_src_name(), (unsigned long)slow_hz);
    printf("SRAM:      %u KB free (largest %u KB)\n",
           (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
           (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));

    if (esp_psram_is_initialized()) {
        printf("PSRAM:     %u MB total, %u KB free (largest %u KB)\n",
               (unsigned)(esp_psram_get_size() / (1024 * 1024)),
               (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
               (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
    } else {
        printf("PSRAM:     not initialized\n");
    }

    printf("PMIC:      EN=%d PG=%d VCOM=-%u mV\n",
           bsp->is_epd_powered() ? 1 : 0, bsp->get_pmic_pg_level() ? 1 : 0, bsp->pmic().get_vcom_mv());
    printf("BORDER:    %s\n", border_mode_name());
    return 0;
}

int bringup_cli::run_psram_test(int argc, char **argv)
{
    if (!esp_psram_is_initialized()) {
        printf("PSRAM not initialized\n");
        return 1;
    }

    size_t size_kb = DEFAULT_PSRAM_TEST_KB;
    if (argc >= 2) {
        long parsed = std::strtol(argv[1], nullptr, 10);
        if (parsed > 0) {
            size_kb = static_cast<size_t>(parsed);
        }
    }

    const size_t bytes = size_kb * 1024;
    const size_t words = bytes / sizeof(uint32_t);
    auto *buf = static_cast<uint32_t *>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (buf == nullptr) {
        printf("Failed to allocate %u KB in PSRAM\n", (unsigned)size_kb);
        return 1;
    }

    int64_t t0 = esp_timer_get_time();
    for (size_t i = 0; i < words; i++) {
        buf[i] = static_cast<uint32_t>(i ^ 0xA55A5AA5UL);
    }
    int64_t t1 = esp_timer_get_time();

    size_t errors = 0;
    for (size_t i = 0; i < words; i++) {
        uint32_t expected = static_cast<uint32_t>(i ^ 0xA55A5AA5UL);
        if (buf[i] != expected) {
            if (errors < 4) {
                printf("Mismatch at word %u: got 0x%08lx expected 0x%08lx\n",
                       (unsigned)i, (unsigned long)buf[i], (unsigned long)expected);
            }
            errors++;
        }
    }
    int64_t t2 = esp_timer_get_time();

    heap_caps_free(buf);

    double wr_mbps = (t1 > t0) ? (static_cast<double>(bytes) / static_cast<double>(t1 - t0)) : 0.0;
    double rd_mbps = (t2 > t1) ? (static_cast<double>(bytes) / static_cast<double>(t2 - t1)) : 0.0;
    printf("PSRAM %u KB: %s (write %.1f MB/s, read %.1f MB/s, errors %u)\n",
           (unsigned)size_kb, errors == 0 ? "PASS" : "FAIL", wr_mbps, rd_mbps, (unsigned)errors);
    return errors == 0 ? 0 : 1;
}

int bringup_cli::run_i2c_scan()
{
    printf("Scanning I2C bus (SCL=IO56, SDA=IO57)...\n");
    return softcon_bsp::instance()->i2c_scan() == ESP_OK ? 0 : 1;
}

int bringup_cli::run_sd_test()
{
    auto *bsp = softcon_bsp::instance();
    bool already_mounted = bsp->sd_is_mounted();

    if (!already_mounted) {
        esp_err_t ret = bsp->sd_mount();
        if (ret != ESP_OK) {
            return 1;
        }
    }

    auto *tx = static_cast<uint8_t *>(heap_caps_malloc(SD_TEST_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    auto *rx = static_cast<uint8_t *>(heap_caps_malloc(SD_TEST_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (tx == nullptr || rx == nullptr) {
        heap_caps_free(tx);
        heap_caps_free(rx);
        if (!already_mounted) {
            bsp->sd_unmount();
        }
        printf("Failed to allocate SD test buffers\n");
        return 1;
    }

    for (size_t i = 0; i < SD_TEST_BYTES; i++) {
        tx[i] = static_cast<uint8_t>((i * 31U) ^ 0x5AU);
    }

    int rc = 0;
    FILE *f = std::fopen(SD_TEST_FILE, "wb");
    if (f == nullptr) {
        printf("Failed to open %s for write\n", SD_TEST_FILE);
        rc = 1;
    } else {
        int64_t t0 = esp_timer_get_time();
        size_t written = std::fwrite(tx, 1, SD_TEST_BYTES, f);
        std::fclose(f);
        int64_t t1 = esp_timer_get_time();

        f = std::fopen(SD_TEST_FILE, "rb");
        size_t read_n = 0;
        if (f != nullptr) {
            read_n = std::fread(rx, 1, SD_TEST_BYTES, f);
            std::fclose(f);
        }
        int64_t t2 = esp_timer_get_time();
        std::remove(SD_TEST_FILE);

        bool ok = (written == SD_TEST_BYTES) && (read_n == SD_TEST_BYTES) && (std::memcmp(tx, rx, SD_TEST_BYTES) == 0);
        double wr_mbps = (t1 > t0) ? (static_cast<double>(SD_TEST_BYTES) / static_cast<double>(t1 - t0)) : 0.0;
        double rd_mbps = (t2 > t1) ? (static_cast<double>(SD_TEST_BYTES) / static_cast<double>(t2 - t1)) : 0.0;
        printf("SD %u KB R/W: %s (write %.2f MB/s, read %.2f MB/s)\n",
               (unsigned)(SD_TEST_BYTES / 1024), ok ? "PASS" : "FAIL", wr_mbps, rd_mbps);
        rc = ok ? 0 : 1;
    }

    heap_caps_free(tx);
    heap_caps_free(rx);
    if (!already_mounted) {
        bsp->sd_unmount();
    }
    return rc;
}

int bringup_cli::run_gpio_safe()
{
    if (epd_fb::instance()->is_initialized()) {
        epd_fb::instance()->deinit();
    } else if (soft_epd::instance()->is_initialized()) {
        soft_epd::instance()->deinit();
    }

    auto *bsp = softcon_bsp::instance();
    bsp->epd_power_off();
    bsp->reclaim_epd_gpios_safe_low();
    printf("All EPD bus, PMIC_EN, and BORDER pins driven LOW; PMIC_PG=%d\n", bsp->get_pmic_pg_level() ? 1 : 0);
    return 0;
}

int bringup_cli::run_temp()
{
    auto *bsp = softcon_bsp::instance();
    int32_t tmp75_mc = 0;
    if (!bsp->tmp75().is_present()) {
        bsp->tmp75().init(bsp->get_i2c_bus());
    }
    if (bsp->tmp75().is_present() && bsp->tmp75().read_temp_mc(&tmp75_mc) == ESP_OK) {
        printf("TMP75A (0x48): %.3f C\n", static_cast<double>(tmp75_mc) / 1000.0);
    } else {
        printf("TMP75A (0x48): not detected\n");
    }

    int8_t pmic_c = 0;
    esp_err_t ret = bsp->pmic().read_temperature_c(&pmic_c);
    if (ret == ESP_OK) {
        printf("FP9931 NTC:    %d C\n", static_cast<int>(pmic_c));
    } else {
        printf("FP9931 NTC:    read failed (%s)\n", esp_err_to_name(ret));
    }
    return 0;
}

int bringup_cli::run_pmic(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: pmic <on [vcom_mv] [wdog_s] | off | vcom <mv> | vpos <hex> | status>\n");
        return 1;
    }

    auto *bsp = softcon_bsp::instance();
    if (std::strcmp(argv[1], "on") == 0) {
        if (argc >= 3) {
            long mv = std::strtol(argv[2], nullptr, 10);
            if (mv < 0 || mv > 5000) {
                printf("Invalid vcom_mv (0..5000)\n");
                return 1;
            }
            bsp->pmic().set_vcom_mv(static_cast<uint16_t>(mv));
        }
        uint32_t wdog_ms = 30000;
        if (argc >= 4) {
            long sec = std::strtol(argv[3], nullptr, 10);
            if (sec < 0) {
                printf("Invalid wdog_s\n");
                return 1;
            }
            wdog_ms = static_cast<uint32_t>(sec) * 1000U;
        }
        esp_err_t ret = bsp->epd_power_on(wdog_ms);
        if (ret != ESP_OK) {
            printf("PMIC power ON failed: 0x%x %s\n", ret, esp_err_to_name(ret));
            return 1;
        }
        printf("PMIC ON (PG=%d, VCOM=-%u mV, VPOS_VNEG=0x%02X, wdog=%lu s)\n",
               bsp->get_pmic_pg_level() ? 1 : 0, bsp->pmic().get_vcom_mv(),
               bsp->pmic().get_vpos_vneg(), (unsigned long)(wdog_ms / 1000U));
        return 0;
    }

    if (std::strcmp(argv[1], "off") == 0) {
        esp_err_t ret = bsp->epd_power_off();
        printf("PMIC OFF (%s, PG=%d)\n", esp_err_to_name(ret), bsp->get_pmic_pg_level() ? 1 : 0);
        return ret == ESP_OK ? 0 : 1;
    }

    if (std::strcmp(argv[1], "vcom") == 0 && argc >= 3) {
        long mv = std::strtol(argv[2], nullptr, 10);
        if (mv < 0 || mv > 5000) {
            printf("Invalid vcom_mv (0..5000)\n");
            return 1;
        }
        esp_err_t ret = bsp->pmic().set_vcom_mv(static_cast<uint16_t>(mv));
        printf("VCOM set to -%u mV (%s)\n", bsp->pmic().get_vcom_mv(), esp_err_to_name(ret));
        return ret == ESP_OK ? 0 : 1;
    }

    if (std::strcmp(argv[1], "vpos") == 0 && argc >= 3) {
        long cfg = std::strtol(argv[2], nullptr, 16);
        if (cfg < 0 || cfg > 0xFF) {
            printf("Invalid hex value (00..FF)\n");
            return 1;
        }
        esp_err_t ret = bsp->pmic().set_vpos_vneg(static_cast<uint8_t>(cfg));
        printf("VPOS_VNEG set to 0x%02X (%s)\n", bsp->pmic().get_vpos_vneg(), esp_err_to_name(ret));
        return ret == ESP_OK ? 0 : 1;
    }

    if (std::strcmp(argv[1], "status") == 0) {
        printf("PMIC EN=%d PG=%d VCOM=-%u mV VPOS_VNEG=0x%02X\n",
               bsp->is_epd_powered() ? 1 : 0, bsp->get_pmic_pg_level() ? 1 : 0,
               bsp->pmic().get_vcom_mv(), bsp->pmic().get_vpos_vneg());
        uint8_t tmst = 0;
        uint8_t vcom = 0;
        uint8_t vpos = 0;
        uint8_t ctrl1 = 0;
        uint8_t ctrl2 = 0;
        esp_err_t ret = bsp->pmic().read_regs(&tmst, &vcom, &vpos, &ctrl1, &ctrl2);
        if (ret == ESP_OK) {
            printf("Regs: TMST=0x%02X (%d C) VCOM=0x%02X VPOS_VNEG=0x%02X CTRL1=0x%02X CTRL2=0x%02X\n",
                   tmst, static_cast<int>(static_cast<int8_t>(tmst)), vcom, vpos, ctrl1, ctrl2);
        } else {
            printf("Reg read failed: %s (expected when PMIC_EN=0)\n", esp_err_to_name(ret));
        }
        return 0;
    }

    printf("Unknown pmic subcommand: %s\n", argv[1]);
    return 1;
}

int bringup_cli::run_border(int argc, char **argv)
{
    if (argc < 2) {
        printf("BORDER: %s (usage: border <float|vpos|vneg>)\n", border_mode_name());
        return 0;
    }

    auto *bsp = softcon_bsp::instance();
    if (std::strcmp(argv[1], "float") == 0) {
        bsp->set_border(softcon_bsp::border_mode::FLOAT);
    } else if (std::strcmp(argv[1], "vpos") == 0) {
        bsp->set_border(softcon_bsp::border_mode::VPOS);
    } else if (std::strcmp(argv[1], "vneg") == 0) {
        bsp->set_border(softcon_bsp::border_mode::VNEG);
    } else {
        printf("Unknown border mode: %s (use float|vpos|vneg)\n", argv[1]);
        return 1;
    }

    printf("BORDER set to %s\n", border_mode_name());
    return 0;
}

int bringup_cli::run_bus_info()
{
    soft_epd::instance()->print_info();
    return 0;
}

int bringup_cli::run_bus_test(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: bus_test <walk1|checker|line|solid> [frames] [pclk_mhz] [direct|jp1]\n");
        return 1;
    }

    soft_epd::test_pattern pattern = soft_epd::test_pattern::WALK1;
    if (std::strcmp(argv[1], "walk1") == 0) {
        pattern = soft_epd::test_pattern::WALK1;
    } else if (std::strcmp(argv[1], "checker") == 0) {
        pattern = soft_epd::test_pattern::CHECKER;
    } else if (std::strcmp(argv[1], "line") == 0) {
        pattern = soft_epd::test_pattern::LINE_IDX;
    } else if (std::strcmp(argv[1], "solid") == 0) {
        pattern = soft_epd::test_pattern::SOLID_55;
    } else {
        printf("Unknown pattern: %s (use walk1|checker|line|solid)\n", argv[1]);
        return 1;
    }

    uint32_t frames = 10;
    if (argc >= 3) {
        long parsed = std::strtol(argv[2], nullptr, 10);
        if (parsed <= 0) {
            printf("Invalid frames count\n");
            return 1;
        }
        frames = static_cast<uint32_t>(parsed);
    }

    panel_spec_t spec = PANEL_1024X758_8BIT;
    if (argc >= 6) {
        if (std::strcmp(argv[5], "1024x758") == 0) {
            spec = PANEL_1024X758_8BIT;
        } else if (std::strcmp(argv[5], "1200x825") == 0) {
            spec = PANEL_1200X825_8BIT;
        } else if (std::strcmp(argv[5], "1600x1200") == 0) {
            spec = PANEL_1600X1200_16BIT;
        } else {
            printf("Unknown panel profile: %s (use 1024x758|1200x825|1600x1200)\n", argv[5]);
            return 1;
        }
    }
    if (argc >= 4) {
        long mhz = std::strtol(argv[3], nullptr, 10);
        if (mhz < 2 || mhz > 40) {
            printf("Invalid pclk_mhz (2..40)\n");
            return 1;
        }
        spec.pclk_hz = static_cast<uint32_t>(mhz) * 1000000U;
        // Keep CKV high pulse strictly inside the line period when PCLK changes.
        uint32_t max_on_ns = (spec.line_period_ns() > (spec.ckv_delay_ns + 1500U)) ? (spec.line_period_ns() - spec.ckv_delay_ns - 1500U) : 1000U;
        if (spec.ckv_on_ns > max_on_ns) {
            spec.ckv_on_ns = max_on_ns;
        }
    }

    if (epd_fb::instance()->is_initialized()) {
        epd_fb::instance()->deinit();
    }

    auto *epd = soft_epd::instance();
    bool use_jp1 = epd->is_initialized() ? epd->is_loopback_mode() : false;
    if (argc >= 5) {
        if (std::strcmp(argv[4], "jp1") == 0) {
            use_jp1 = true;
        } else if (std::strcmp(argv[4], "direct") == 0) {
            use_jp1 = false;
        } else {
            printf("Invalid sync mode: %s (use direct|jp1)\n", argv[4]);
            return 1;
        }
    }

    const panel_spec_t &cur = epd->get_spec();
    bool need_reinit = !epd->is_initialized() || (cur.pclk_hz != spec.pclk_hz) || (cur.width != spec.width) ||
                       (cur.height != spec.height) || (cur.bus_width != spec.bus_width) || (epd->is_loopback_mode() != use_jp1);
    if (need_reinit) {
        epd->deinit();
        esp_err_t ret = epd->init(spec, use_jp1);
        if (ret != ESP_OK) {
            printf("soft_epd init failed: 0x%x %s\n", ret, esp_err_to_name(ret));
            return 1;
        }
    }

    esp_err_t ret = epd->run_bus_test(pattern, frames, true);
    if (ret != ESP_OK) {
        printf("bus_test failed: 0x%x %s\n", ret, esp_err_to_name(ret));
        return 1;
    }
    return 0;
}

int bringup_cli::run_bus_stop()
{
    if (epd_fb::instance()->is_initialized()) {
        epd_fb::instance()->deinit();
    } else {
        soft_epd::instance()->deinit();
    }
    printf("soft_epd stopped; all EPD pins restored LOW\n");
    return 0;
}

int bringup_cli::run_pin_id(int argc, char **argv)
{
    auto *bsp = softcon_bsp::instance();
    if (bsp->is_epd_powered()) {
        printf("Refusing pin_id while PMIC HV rails are ON; run 'pmic off' first\n");
        return 1;
    }

    const char *group = (argc >= 2) ? argv[1] : "ctrl";
    bool do_data = false;
    bool do_high = false;
    bool do_ctrl = false;
    if (std::strcmp(group, "ctrl") == 0) {
        do_ctrl = true;
    } else if (std::strcmp(group, "data") == 0) {
        do_data = true;
    } else if (std::strcmp(group, "high") == 0) {
        do_high = true;
    } else if (std::strcmp(group, "all") == 0) {
        do_data = true;
        do_high = true;
        do_ctrl = true;
    } else {
        printf("Usage: pin_id [ctrl|data|high|all] [repeats]\n");
        return 1;
    }

    long repeats = 30;
    if (argc >= 3) {
        repeats = std::strtol(argv[2], nullptr, 10);
        if (repeats <= 0 || repeats > 500) {
            printf("Invalid repeats (1..500)\n");
            return 1;
        }
    }

    if (epd_fb::instance()->is_initialized()) {
        epd_fb::instance()->deinit();
    } else if (soft_epd::instance()->is_initialized()) {
        soft_epd::instance()->deinit();
    }
    bsp->reclaim_epd_gpios_safe_low();

    struct pin_entry_t {
        const char *name;
        gpio_num_t gpio;
        uint8_t pulses;
        uint8_t group_id;  // 0=data(D0..D7), 1=high(D8..D15), 2=ctrl
    };

    const std::array<pin_entry_t, 23> all_pins = {{
        {"D0", softcon_pins::EPD_DATA[0], 1, 0},
        {"D1", softcon_pins::EPD_DATA[1], 2, 0},
        {"D2", softcon_pins::EPD_DATA[2], 3, 0},
        {"D3", softcon_pins::EPD_DATA[3], 4, 0},
        {"D4", softcon_pins::EPD_DATA[4], 5, 0},
        {"D5", softcon_pins::EPD_DATA[5], 6, 0},
        {"D6", softcon_pins::EPD_DATA[6], 7, 0},
        {"D7", softcon_pins::EPD_DATA[7], 8, 0},
        {"D8", softcon_pins::EPD_DATA[8], 1, 1},
        {"D9", softcon_pins::EPD_DATA[9], 2, 1},
        {"D10", softcon_pins::EPD_DATA[10], 3, 1},
        {"D11", softcon_pins::EPD_DATA[11], 4, 1},
        {"D12", softcon_pins::EPD_DATA[12], 5, 1},
        {"D13", softcon_pins::EPD_DATA[13], 6, 1},
        {"D14", softcon_pins::EPD_DATA[14], 7, 1},
        {"D15", softcon_pins::EPD_DATA[15], 8, 1},
        {"CKH", softcon_pins::EPD_CKH, 1, 2},
        {"SPH", softcon_pins::EPD_SPH, 2, 2},
        {"LEH", softcon_pins::EPD_LEH, 3, 2},
        {"OEH", softcon_pins::EPD_OEH, 4, 2},
        {"OEV", softcon_pins::EPD_OEV, 5, 2},
        {"CKV", softcon_pins::EPD_CKV, 6, 2},
        {"SPV", softcon_pins::EPD_SPV, 7, 2},
    }};

    printf("Pulsing %s (%ld repeats, 200us H/L):\n", group, repeats);
    for (size_t i = 0; i < all_pins.size(); i++) {
        uint8_t gid = all_pins[i].group_id;
        if ((gid == 0 && !do_data) || (gid == 1 && !do_high) || (gid == 2 && !do_ctrl)) {
            continue;
        }
        uint8_t pulses = (do_data && do_high && do_ctrl) ? static_cast<uint8_t>(i + 1) : all_pins[i].pulses;
        printf("  %s (IO%d): %u pulse(s)\n", all_pins[i].name, (int)all_pins[i].gpio, pulses);
    }
    fflush(stdout);

    for (long r = 0; r < repeats; r++) {
        for (size_t i = 0; i < all_pins.size(); i++) {
            uint8_t gid = all_pins[i].group_id;
            if ((gid == 0 && !do_data) || (gid == 1 && !do_high) || (gid == 2 && !do_ctrl)) {
                continue;
            }
            uint8_t pulses = (do_data && do_high && do_ctrl) ? static_cast<uint8_t>(i + 1) : all_pins[i].pulses;
            for (uint8_t p = 0; p < pulses; p++) {
                gpio_ll_set_level(&GPIO, all_pins[i].gpio, 1);
                esp_rom_delay_us(200);
                gpio_ll_set_level(&GPIO, all_pins[i].gpio, 0);
                esp_rom_delay_us(200);
            }
            esp_rom_delay_us(2000);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    bsp->reclaim_epd_gpios_safe_low();
    printf("pin_id done\n");
    return 0;
}

int bringup_cli::run_epd(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: epd <init [pclk_mhz] [msb|lsb] [direct|jp1] | deinit | info | clear [dry] | demo <checker|ramp|bars|card|rect> ... | refresh <init|du|gc16|gl16|a2|raw N> [dry]>\n");
        return 1;
    }

    auto *fb = epd_fb::instance();

    if (std::strcmp(argv[1], "init") == 0) {
        panel_spec_t spec = PANEL_1024X758_8BIT;
        bool use_jp1 = false;
        if (argc >= 6) {
            if (std::strcmp(argv[5], "1024x758") == 0) {
                spec = PANEL_1024X758_8BIT;
            } else if (std::strcmp(argv[5], "1200x825") == 0) {
                spec = PANEL_1200X825_8BIT;
            } else if (std::strcmp(argv[5], "1600x1200") == 0) {
                spec = PANEL_1600X1200_16BIT;
            } else {
                printf("Unknown panel profile: %s (use 1024x758|1200x825|1600x1200)\n", argv[5]);
                return 1;
            }
        }
        if (argc >= 3) {
            long mhz = std::strtol(argv[2], nullptr, 10);
            if (mhz < 2 || mhz > 40) {
                printf("Invalid pclk_mhz (2..40)\n");
                return 1;
            }
            spec.pclk_hz = static_cast<uint32_t>(mhz) * 1000000U;
            uint32_t max_on_ns = (spec.line_period_ns() > (spec.ckv_delay_ns + 1500U))
                                     ? (spec.line_period_ns() - spec.ckv_delay_ns - 1500U)
                                     : 1000U;
            if (spec.ckv_on_ns > max_on_ns) {
                spec.ckv_on_ns = max_on_ns;
            }
        }
        if (argc >= 4) {
            if (std::strcmp(argv[3], "lsb") == 0) {
                spec.pixel_msb_first = false;
            } else if (std::strcmp(argv[3], "msb") == 0) {
                spec.pixel_msb_first = true;
            } else {
                printf("Invalid pixel order: %s (use msb|lsb)\n", argv[3]);
                return 1;
            }
        }
        if (argc >= 5) {
            if (std::strcmp(argv[4], "jp1") == 0) {
                use_jp1 = true;
            } else if (std::strcmp(argv[4], "direct") == 0) {
                use_jp1 = false;
            } else {
                printf("Invalid sync mode: %s (use direct|jp1)\n", argv[4]);
                return 1;
            }
        }

        if (fb->is_initialized()) {
            fb->deinit();
        }
        esp_err_t ret = fb->init(spec, use_jp1);
        if (ret != ESP_OK) {
            printf("epd init failed: 0x%x %s\n", ret, esp_err_to_name(ret));
            return 1;
        }
        fb->print_info();
        return 0;
    }

    if (std::strcmp(argv[1], "deinit") == 0) {
        fb->deinit();
        printf("epd_fb deinitialized; all EPD pins restored LOW\n");
        return 0;
    }

    if (std::strcmp(argv[1], "info") == 0) {
        fb->print_info();
        return 0;
    }

    if (!fb->is_initialized()) {
        esp_err_t ret = fb->init(PANEL_1024X758_8BIT, false);
        if (ret != ESP_OK) {
            printf("epd auto-init failed: 0x%x %s\n", ret, esp_err_to_name(ret));
            return 1;
        }
    }

    if (std::strcmp(argv[1], "clear") == 0) {
        bool dry = (argc >= 3 && std::strcmp(argv[2], "dry") == 0);
        epd_fb::refresh_stats_t st = {};
        esp_err_t ret = fb->clear_panel(dry, &st);
        if (ret != ESP_OK) {
            printf("epd clear failed: 0x%x %s\n", ret, esp_err_to_name(ret));
            return 1;
        }
        printf("epd clear%s done: %u phases @ %d C in %.2f ms (diff=%lu us, scan=%.2f ms, stalls=%lu, underrun=%lu)\n",
               dry ? " (dry)" : "", st.phases, static_cast<int>(st.temp_c),
               static_cast<double>(st.total_us) / 1000.0, (unsigned long)st.diff_us,
               static_cast<double>(st.scan_us) / 1000.0, (unsigned long)st.ring_stalls,
               (unsigned long)st.dma_underruns);
        return 0;
    }

    if (std::strcmp(argv[1], "demo") == 0) {
        if (argc < 3) {
            printf("Usage: epd demo <checker [tile] | ramp | bars | card | solid <0..15> | rect <x> <y> <w> <h> <0..15>>\n");
            return 1;
        }
        if (std::strcmp(argv[2], "checker") == 0) {
            uint16_t tile = 32;
            if (argc >= 4) {
                long parsed = std::strtol(argv[3], nullptr, 10);
                if (parsed > 0 && parsed <= 512) {
                    tile = static_cast<uint16_t>(parsed);
                }
            }
            fb->draw_checkerboard(tile);
            printf("Drew checkerboard (tile=%u px)\n", tile);
            return 0;
        }
        if (std::strcmp(argv[2], "ramp") == 0) {
            fb->draw_gray_ramp();
            printf("Drew 16-level gray ramp\n");
            return 0;
        }
        if (std::strcmp(argv[2], "bars") == 0) {
            fb->draw_bars();
            printf("Drew 8 horizontal B/W bars\n");
            return 0;
        }
        if (std::strcmp(argv[2], "card") == 0) {
            fb->draw_test_card();
            printf("Drew test card\n");
            return 0;
        }
        if (std::strcmp(argv[2], "solid") == 0 && argc >= 4) {
            long g = std::strtol(argv[3], nullptr, 10);
            if (g < 0 || g > 15) {
                printf("Invalid gray level (0..15)\n");
                return 1;
            }
            fb->clear(static_cast<uint8_t>(g));
            printf("Filled framebuffer with gray=%ld\n", g);
            return 0;
        }
        if (std::strcmp(argv[2], "rect") == 0 && argc >= 8) {
            uint16_t x = static_cast<uint16_t>(std::strtol(argv[3], nullptr, 10));
            uint16_t y = static_cast<uint16_t>(std::strtol(argv[4], nullptr, 10));
            uint16_t w = static_cast<uint16_t>(std::strtol(argv[5], nullptr, 10));
            uint16_t h = static_cast<uint16_t>(std::strtol(argv[6], nullptr, 10));
            uint8_t g = static_cast<uint8_t>(std::strtol(argv[7], nullptr, 10) & 0x0F);
            fb->fill_rect(x, y, w, h, g);
            printf("Filled rect (%u,%u %ux%u) gray=%u\n", x, y, w, h, g);
            return 0;
        }
        printf("Unknown demo subcommand: %s\n", argv[2]);
        return 1;
    }

    if (std::strcmp(argv[1], "refresh") == 0) {
        if (argc < 3) {
            printf("Usage: epd refresh <init|du|gc16|gl16|a2|du4|raw <idx>> [dry]\n");
            return 1;
        }
        epd_fb::refresh_stats_t st = {};
        esp_err_t ret = ESP_OK;
        bool dry = false;

        if (std::strcmp(argv[2], "raw") == 0) {
            if (argc < 4) {
                printf("Usage: epd refresh raw <idx> [dry]\n");
                return 1;
            }
            long idx = std::strtol(argv[3], nullptr, 10);
            dry = (argc >= 5 && std::strcmp(argv[4], "dry") == 0);
            if (idx < 0 || idx > 255) {
                printf("Invalid raw mode index\n");
                return 1;
            }
            ret = fb->refresh_raw_mode(static_cast<uint8_t>(idx), dry, &st);
        } else {
            epd_waveform::mode_t mode = epd_waveform::mode_t::GC16;
            if (std::strcmp(argv[2], "init") == 0) {
                mode = epd_waveform::mode_t::INIT;
            } else if (std::strcmp(argv[2], "du") == 0) {
                mode = epd_waveform::mode_t::DU;
            } else if (std::strcmp(argv[2], "gc16") == 0) {
                mode = epd_waveform::mode_t::GC16;
            } else if (std::strcmp(argv[2], "gl16") == 0) {
                mode = epd_waveform::mode_t::GL16;
            } else if (std::strcmp(argv[2], "a2") == 0) {
                mode = epd_waveform::mode_t::A2;
            } else if (std::strcmp(argv[2], "du4") == 0) {
                mode = epd_waveform::mode_t::DU4;
            } else {
                printf("Unknown mode: %s\n", argv[2]);
                return 1;
            }
            dry = (argc >= 4 && std::strcmp(argv[3], "dry") == 0);
            ret = fb->refresh(mode, dry, &st);
        }

        if (ret != ESP_OK) {
            printf("epd refresh failed: 0x%x %s\n", ret, esp_err_to_name(ret));
            return 1;
        }
        double fps = (st.scan_us > 0) ? (static_cast<double>(st.phases) * 1000000.0 / static_cast<double>(st.scan_us)) : 0.0;
        printf("epd refresh%s done: %u phases @ %d C in %.2f ms (diff=%lu us, dec=%lu us, scan=%.2f ms = %.1f FPS, stalls=%lu, underrun=%lu)\n",
               dry ? " (dry)" : "", st.phases, static_cast<int>(st.temp_c),
               static_cast<double>(st.total_us) / 1000.0, (unsigned long)st.diff_us,
               (unsigned long)st.decode_us, static_cast<double>(st.scan_us) / 1000.0, fps,
               (unsigned long)st.ring_stalls, (unsigned long)st.dma_underruns);
        return 0;
    }

    printf("Unknown epd subcommand: %s\n", argv[1]);
    return 1;
}

int bringup_cli::run_wf(int argc, char **argv)
{
    auto *fb = epd_fb::instance();
    if (argc < 2 || std::strcmp(argv[1], "info") == 0) {
        if (!fb->is_initialized()) {
            printf("epd_fb not initialized (run 'epd init' first)\n");
            return 0;
        }
        fb->waveform().print_info();
        return 0;
    }

    if (!fb->is_initialized()) {
        esp_err_t ret = fb->init(PANEL_1024X758_8BIT, false);
        if (ret != ESP_OK) {
            printf("epd auto-init failed: 0x%x %s\n", ret, esp_err_to_name(ret));
            return 1;
        }
    }

    if (std::strcmp(argv[1], "load") == 0 && argc >= 3) {
        auto *bsp = softcon_bsp::instance();
        if (std::strncmp(argv[2], "/sdcard/", 8) == 0 && !bsp->sd_is_mounted()) {
            esp_err_t mret = bsp->sd_mount();
            if (mret != ESP_OK) {
                printf("SD mount failed: 0x%x %s\n", mret, esp_err_to_name(mret));
                return 1;
            }
        }
        esp_err_t ret = fb->waveform().load_wbf_file(argv[2]);
        if (ret != ESP_OK) {
            printf("wf load '%s' failed: 0x%x %s\n", argv[2], ret, esp_err_to_name(ret));
            return 1;
        }
        fb->waveform().print_info();
        return 0;
    }

    if (std::strcmp(argv[1], "unload") == 0) {
        fb->waveform().unload_wbf();
        printf("WBF unloaded; built-in fallback active\n");
        return 0;
    }

    if (std::strcmp(argv[1], "verify") == 0) {
        int64_t t0 = esp_timer_get_time();
        esp_err_t ret = fb->waveform().verify_all_tables();
        int64_t dt = esp_timer_get_time() - t0;
        printf("wf verify: %s (%.2f ms)\n", esp_err_to_name(ret), static_cast<double>(dt) / 1000.0);
        return ret == ESP_OK ? 0 : 1;
    }

    printf("Usage: wf <info | load <path> | unload | verify>\n");
    return 1;
}

int bringup_cli::run_reboot()
{
    printf("Rebooting...\n");
    esp_restart();
    return 0;
}

int bringup_cli::cmd_sysinfo(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_sysinfo();
}

int bringup_cli::cmd_psram_test(int argc, char **argv)
{
    return instance()->run_psram_test(argc, argv);
}

int bringup_cli::cmd_i2c_scan(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_i2c_scan();
}

int bringup_cli::cmd_sd_test(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_sd_test();
}

int bringup_cli::cmd_gpio_safe(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_gpio_safe();
}

int bringup_cli::cmd_temp(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_temp();
}

int bringup_cli::cmd_pmic(int argc, char **argv)
{
    return instance()->run_pmic(argc, argv);
}

int bringup_cli::cmd_border(int argc, char **argv)
{
    return instance()->run_border(argc, argv);
}

int bringup_cli::cmd_bus_info(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_bus_info();
}

int bringup_cli::cmd_bus_test(int argc, char **argv)
{
    return instance()->run_bus_test(argc, argv);
}

int bringup_cli::cmd_bus_stop(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_bus_stop();
}

int bringup_cli::cmd_pin_id(int argc, char **argv)
{
    return instance()->run_pin_id(argc, argv);
}

int bringup_cli::cmd_epd(int argc, char **argv)
{
    return instance()->run_epd(argc, argv);
}

int bringup_cli::cmd_wf(int argc, char **argv)
{
    return instance()->run_wf(argc, argv);
}

int bringup_cli::cmd_reboot(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return instance()->run_reboot();
}
