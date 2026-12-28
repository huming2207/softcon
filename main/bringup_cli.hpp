#pragma once

#include <esp_console.h>
#include <esp_err.h>

class bringup_cli
{
public:
    static bringup_cli *instance()
    {
        static bringup_cli _instance;
        return &_instance;
    }

    bringup_cli(bringup_cli const &) = delete;
    void operator=(bringup_cli const &) = delete;

private:
    bringup_cli() = default;

public:
    esp_err_t init();
    esp_err_t deinit();

private:
    esp_err_t register_commands();
    const char *rtc_slow_src_name() const;
    const char *border_mode_name() const;

    int run_sysinfo();
    int run_psram_test(int argc, char **argv);
    int run_i2c_scan();
    int run_sd_test();
    int run_gpio_safe();
    int run_temp();
    int run_pmic(int argc, char **argv);
    int run_border(int argc, char **argv);
    int run_bus_info();
    int run_bus_test(int argc, char **argv);
    int run_bus_stop();
    int run_pin_id(int argc, char **argv);
    int run_epd(int argc, char **argv);
    int run_wf(int argc, char **argv);
    int run_reboot();

    static int cmd_sysinfo(int argc, char **argv);
    static int cmd_psram_test(int argc, char **argv);
    static int cmd_i2c_scan(int argc, char **argv);
    static int cmd_sd_test(int argc, char **argv);
    static int cmd_gpio_safe(int argc, char **argv);
    static int cmd_temp(int argc, char **argv);
    static int cmd_pmic(int argc, char **argv);
    static int cmd_border(int argc, char **argv);
    static int cmd_bus_info(int argc, char **argv);
    static int cmd_bus_test(int argc, char **argv);
    static int cmd_bus_stop(int argc, char **argv);
    static int cmd_pin_id(int argc, char **argv);
    static int cmd_epd(int argc, char **argv);
    static int cmd_wf(int argc, char **argv);
    static int cmd_reboot(int argc, char **argv);

private:
    esp_console_repl_t *repl = nullptr;

private:
    static const constexpr char TAG[] = "bringup_cli";
    static const constexpr char PROMPT[] = "softcon> ";
    static const constexpr char SD_TEST_FILE[] = "/sdcard/.softcon_test.bin";
    static const constexpr size_t SD_TEST_BYTES = 64 * 1024;
    static const constexpr size_t DEFAULT_PSRAM_TEST_KB = 1024;
};
