#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#ifdef ESP_PLATFORM
#include <esp_err.h>
#else
#include <cstdint>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_INVALID_SIZE 0x104
#define ESP_ERR_NOT_FOUND 0x105
#define ESP_ERR_NOT_SUPPORTED 0x106
#define ESP_ERR_INVALID_CRC 0x109
#endif

class epd_waveform
{
public:
    enum class mode_t : uint8_t {
        INIT = 0,
        DU = 1,
        GC16 = 2,
        GL16 = 3,
        GLR16 = 4,
        GLD16 = 5,
        A2 = 6,
        DU4 = 7,
    };

    enum class drive_code : uint8_t {
        NOP = 0,
        DARKEN = 1,
        LIGHTEN = 2,
        HOLD = 3,
    };

    struct wbf_info_t {
        uint32_t file_size;
        uint32_t serial;
        uint8_t mode_version;
        uint8_t frame_rate_bcd;
        uint8_t bits_per_pixel;
        uint8_t mode_count;
        uint8_t temp_count;
        uint8_t end_byte;
        uint8_t switch_byte;
        uint32_t wmta;
        std::array<int8_t, 32> temp_bounds;
        std::array<char, 64> name;
    };

    struct phase_lut_t {
        uint16_t phase_count;
        uint8_t mode_index;
        uint8_t temp_index;
        bool from_wbf;
        // Indexed as lut[phase * 256 + ((new4 << 4) | old4)] -> drive_code (0..3).
        const uint8_t *lut;
    };

public:
    epd_waveform() = default;
    ~epd_waveform() { deinit(); }

    epd_waveform(const epd_waveform &) = delete;
    void operator=(const epd_waveform &) = delete;

    esp_err_t init(uint16_t max_phases = DEFAULT_MAX_PHASES, size_t max_wbf_bytes = DEFAULT_MAX_WBF_BYTES);
    esp_err_t deinit();

    esp_err_t load_wbf_buffer(std::span<const uint8_t> data);
    esp_err_t load_wbf_file(const char *path);
    void unload_wbf();

    esp_err_t decode(mode_t mode, int8_t temp_c, phase_lut_t *out);
    esp_err_t decode_raw(uint8_t mode_index, uint8_t temp_index, phase_lut_t *out);
    esp_err_t verify_all_tables();

    int8_t map_mode_index(mode_t mode) const;
    uint8_t select_temp_index(int8_t temp_c) const;
    void print_info() const;

    bool is_initialized() const { return initialized; }
    bool has_wbf() const { return wbf_loaded; }
    const wbf_info_t &get_wbf_info() const { return info; }

    static constexpr uint8_t lut_key(uint8_t old4, uint8_t new4)
    {
        return static_cast<uint8_t>(((new4 & 0x0FU) << 4U) | (old4 & 0x0FU));
    }

private:
    struct stream_decoder_t {
        uint8_t *dst;
        uint16_t max_phases;
        bool bpp5;
        size_t pos;
        bool overflow;
    };

    esp_err_t parse_wbf_header(std::span<const uint8_t> data, wbf_info_t *out) const;
    esp_err_t validate_pointer_tables(std::span<const uint8_t> data, const wbf_info_t &hdr) const;
    esp_err_t decode_stream(std::span<const uint8_t> data, uint32_t offset, uint8_t *dst, uint16_t *out_phases) const;
    esp_err_t build_builtin(mode_t mode, phase_lut_t *out);

    static void emit_stream_byte(stream_decoder_t &dec, uint8_t val);
    static uint8_t sum8(const uint8_t *ptr, size_t len);
    static uint32_t read_u24_le(const uint8_t *ptr);
    static uint32_t read_u32_le(const uint8_t *ptr);
    static void *alloc_buf(size_t bytes, bool prefer_psram);
    static void free_buf(void *ptr);

private:
    bool initialized = false;
    bool wbf_loaded = false;
    uint16_t max_phase_cap = 0;
    size_t max_wbf_cap = 0;

    uint8_t *wbf_buf = nullptr;
    size_t wbf_len = 0;
    uint8_t *lut_buf = nullptr;
    wbf_info_t info = {};

private:
    static const constexpr char TAG[] = "epd_waveform";
    static const constexpr uint16_t DEFAULT_MAX_PHASES = 256;
    static const constexpr size_t DEFAULT_MAX_WBF_BYTES = 512 * 1024;
    static const constexpr size_t PHASE_LUT_BYTES = 256;
    static const constexpr size_t WBF_MIN_SIZE = 0x34;
};
