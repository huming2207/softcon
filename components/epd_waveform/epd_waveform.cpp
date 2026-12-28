#include "epd_waveform.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifdef ESP_PLATFORM
#include <esp_heap_caps.h>
#include <esp_log.h>
#endif

void *epd_waveform::alloc_buf(size_t bytes, bool prefer_psram)
{
#ifdef ESP_PLATFORM
    uint32_t caps = MALLOC_CAP_8BIT | (prefer_psram ? MALLOC_CAP_SPIRAM : MALLOC_CAP_INTERNAL);
    void *ptr = heap_caps_malloc(bytes, caps);
    if (ptr == nullptr && prefer_psram) {
        ptr = heap_caps_malloc(bytes, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
    }
    return ptr;
#else
    (void)prefer_psram;
    return std::malloc(bytes);
#endif
}

void epd_waveform::free_buf(void *ptr)
{
    if (ptr == nullptr) {
        return;
    }
#ifdef ESP_PLATFORM
    heap_caps_free(ptr);
#else
    std::free(ptr);
#endif
}

uint8_t epd_waveform::sum8(const uint8_t *ptr, size_t len)
{
    uint32_t acc = 0;
    for (size_t i = 0; i < len; i++) {
        acc += ptr[i];
    }
    return static_cast<uint8_t>(acc & 0xFFU);
}

uint32_t epd_waveform::read_u24_le(const uint8_t *ptr)
{
    return static_cast<uint32_t>(ptr[0]) | (static_cast<uint32_t>(ptr[1]) << 8U) |
           (static_cast<uint32_t>(ptr[2]) << 16U);
}

uint32_t epd_waveform::read_u32_le(const uint8_t *ptr)
{
    return static_cast<uint32_t>(ptr[0]) | (static_cast<uint32_t>(ptr[1]) << 8U) |
           (static_cast<uint32_t>(ptr[2]) << 16U) | (static_cast<uint32_t>(ptr[3]) << 24U);
}

esp_err_t epd_waveform::init(uint16_t max_phases, size_t max_wbf_bytes)
{
    if (initialized) {
        return ESP_OK;
    }
    if (max_phases == 0 || max_wbf_bytes < WBF_MIN_SIZE) {
        return ESP_ERR_INVALID_ARG;
    }

    max_phase_cap = max_phases;
    max_wbf_cap = max_wbf_bytes;

    lut_buf = static_cast<uint8_t *>(alloc_buf(static_cast<size_t>(max_phase_cap) * PHASE_LUT_BYTES, true));
    wbf_buf = static_cast<uint8_t *>(alloc_buf(max_wbf_cap, true));
    if (lut_buf == nullptr || wbf_buf == nullptr) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    wbf_len = 0;
    wbf_loaded = false;
    info = {};
    initialized = true;
    return ESP_OK;
}

esp_err_t epd_waveform::deinit()
{
    free_buf(wbf_buf);
    free_buf(lut_buf);
    wbf_buf = nullptr;
    lut_buf = nullptr;
    wbf_len = 0;
    wbf_loaded = false;
    max_phase_cap = 0;
    max_wbf_cap = 0;
    info = {};
    initialized = false;
    return ESP_OK;
}

// Header and pointer layout follow the online WBF resources.
esp_err_t epd_waveform::parse_wbf_header(std::span<const uint8_t> data, wbf_info_t *out) const
{
    if (data.size() < WBF_MIN_SIZE || out == nullptr) {
        return ESP_ERR_INVALID_SIZE;
    }

    const uint8_t *d = data.data();
    const uint32_t file_size = read_u32_le(d + 0x04);
    if (file_size != data.size()) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (sum8(d + 0x08, 0x17) != d[0x1F]) {
        return ESP_ERR_INVALID_CRC;
    }
    if (sum8(d + 0x20, 0x0F) != d[0x2F]) {
        return ESP_ERR_INVALID_CRC;
    }

    const uint8_t mc = d[0x25];
    const uint8_t trc = d[0x26];
    const uint8_t mode_count = static_cast<uint8_t>(mc + 1U);
    const uint8_t temp_count = static_cast<uint8_t>(trc + 1U);
    if (temp_count == 0 || (static_cast<size_t>(temp_count) + 1U) > out->temp_bounds.size()) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    const size_t temp_bound_count = static_cast<size_t>(temp_count) + 1U;
    const size_t temp_cs_off = 0x30U + temp_bound_count;
    if (temp_cs_off >= data.size()) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (sum8(d + 0x30, temp_bound_count) != d[temp_cs_off]) {
        return ESP_ERR_INVALID_CRC;
    }

    wbf_info_t hdr = {};
    hdr.file_size = file_size;
    hdr.serial = read_u32_le(d + 0x08);
    hdr.mode_version = d[0x10];
    hdr.frame_rate_bcd = d[0x17];
    hdr.bits_per_pixel = (d[0x24] & 0x04U) ? 5U : 4U;
    hdr.mode_count = mode_count;
    hdr.temp_count = temp_count;
    hdr.end_byte = d[0x28];
    hdr.switch_byte = d[0x29];
    hdr.wmta = read_u24_le(d + 0x20);

    for (size_t i = 0; i < temp_bound_count; i++) {
        hdr.temp_bounds[i] = static_cast<int8_t>(d[0x30U + i]);
    }

    const uint32_t xwia = read_u24_le(d + 0x1C);
    if (xwia != 0) {
        if (xwia >= data.size()) {
            return ESP_ERR_INVALID_SIZE;
        }
        const uint8_t xwia_len = d[xwia];
        const size_t xwia_cs_off = static_cast<size_t>(xwia) + 1U + xwia_len;
        if (xwia_cs_off >= data.size()) {
            return ESP_ERR_INVALID_SIZE;
        }
        if (sum8(d + xwia, static_cast<size_t>(xwia_len) + 1U) != d[xwia_cs_off]) {
            return ESP_ERR_INVALID_CRC;
        }
        size_t copy_n = xwia_len;
        if (copy_n >= hdr.name.size()) {
            copy_n = hdr.name.size() - 1U;
        }
        std::memcpy(hdr.name.data(), d + xwia + 1U, copy_n);
        hdr.name[copy_n] = '\0';
    }

    *out = hdr;
    return ESP_OK;
}

esp_err_t epd_waveform::validate_pointer_tables(std::span<const uint8_t> data, const wbf_info_t &hdr) const
{
    const uint8_t *d = data.data();
    const size_t wmta_bytes = static_cast<size_t>(hdr.mode_count) * 4U;
    if (hdr.wmta >= data.size() || (data.size() - hdr.wmta) < wmta_bytes) {
        return ESP_ERR_INVALID_SIZE;
    }

    const size_t wtta_bytes = static_cast<size_t>(hdr.temp_count) * 4U;
    for (uint8_t m = 0; m < hdr.mode_count; m++) {
        const size_t m_off = static_cast<size_t>(hdr.wmta) + (static_cast<size_t>(m) * 4U);
        if (sum8(d + m_off, 3) != d[m_off + 3U]) {
            return ESP_ERR_INVALID_CRC;
        }
        const uint32_t t_tbl = read_u24_le(d + m_off);
        if (t_tbl >= data.size() || (data.size() - t_tbl) < wtta_bytes) {
            return ESP_ERR_INVALID_SIZE;
        }
        for (uint8_t t = 0; t < hdr.temp_count; t++) {
            const size_t t_off = static_cast<size_t>(t_tbl) + (static_cast<size_t>(t) * 4U);
            if (sum8(d + t_off, 3) != d[t_off + 3U]) {
                return ESP_ERR_INVALID_CRC;
            }
            const uint32_t w_ptr = read_u24_le(d + t_off);
            if (w_ptr >= data.size()) {
                return ESP_ERR_INVALID_SIZE;
            }
        }
    }
    return ESP_OK;
}

esp_err_t epd_waveform::load_wbf_buffer(std::span<const uint8_t> data)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (data.size() > max_wbf_cap) {
        return ESP_ERR_NO_MEM;
    }

    wbf_info_t parsed = {};
    esp_err_t ret = parse_wbf_header(data, &parsed);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = validate_pointer_tables(data, parsed);
    if (ret != ESP_OK) {
        return ret;
    }

    std::memcpy(wbf_buf, data.data(), data.size());
    wbf_len = data.size();
    info = parsed;
    wbf_loaded = true;

#ifdef ESP_PLATFORM
    ESP_LOGI(TAG, "Loaded WBF: %s (%lu B, %u-bit, fps=0x%02X, modes=%u, temps=%u)",
             info.name.data(), (unsigned long)info.file_size, info.bits_per_pixel,
             info.frame_rate_bcd, info.mode_count, info.temp_count);
#endif
    return ESP_OK;
}

esp_err_t epd_waveform::load_wbf_file(const char *path)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (path == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    FILE *f = std::fopen(path, "rb");
    if (f == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }

    if (std::fseek(f, 0, SEEK_END) != 0) {
        std::fclose(f);
        return ESP_FAIL;
    }
    long sz = std::ftell(f);
    if (sz <= 0 || static_cast<size_t>(sz) > max_wbf_cap) {
        std::fclose(f);
        return (sz <= 0) ? ESP_ERR_INVALID_SIZE : ESP_ERR_NO_MEM;
    }
    std::rewind(f);

    size_t read_n = std::fread(wbf_buf, 1, static_cast<size_t>(sz), f);
    std::fclose(f);
    if (read_n != static_cast<size_t>(sz)) {
        return ESP_FAIL;
    }

    wbf_info_t parsed = {};
    std::span<const uint8_t> view(wbf_buf, read_n);
    esp_err_t ret = parse_wbf_header(view, &parsed);
    ret = (ret == ESP_OK) ? validate_pointer_tables(view, parsed) : ret;
    if (ret != ESP_OK) {
        wbf_loaded = false;
        wbf_len = 0;
        return ret;
    }

    wbf_len = read_n;
    info = parsed;
    wbf_loaded = true;

#ifdef ESP_PLATFORM
    ESP_LOGI(TAG, "Loaded WBF file %s: %s (%lu B, %u-bit, modes=%u, temps=%u)",
             path, info.name.data(), (unsigned long)info.file_size,
             info.bits_per_pixel, info.mode_count, info.temp_count);
#endif
    return ESP_OK;
}

void epd_waveform::unload_wbf()
{
    wbf_loaded = false;
    wbf_len = 0;
    info = {};
}

void epd_waveform::emit_stream_byte(stream_decoder_t &dec, uint8_t val)
{
    const size_t phase_bytes = dec.bpp5 ? 256U : 64U;
    const size_t phase = dec.pos / phase_bytes;
    const size_t in_phase = dec.pos % phase_bytes;
    dec.pos++;

    if (dec.dst == nullptr) {
        return;
    }
    if (phase >= dec.max_phases) {
        dec.overflow = true;
        return;
    }

    uint8_t *phase_lut = dec.dst + (phase * PHASE_LUT_BYTES);
    if (!dec.bpp5) {
        const uint8_t to4 = static_cast<uint8_t>(in_phase >> 2U);
        const uint8_t from_base = static_cast<uint8_t>((in_phase & 3U) << 2U);
        uint8_t *row = phase_lut + (static_cast<size_t>(to4) << 4U) + from_base;
        row[0] = static_cast<uint8_t>(val & 0x03U);
        row[1] = static_cast<uint8_t>((val >> 2U) & 0x03U);
        row[2] = static_cast<uint8_t>((val >> 4U) & 0x03U);
        row[3] = static_cast<uint8_t>((val >> 6U) & 0x03U);
    } else {
        // 5-bit tables place 4-bit gray levels on even indices (0, 2, ..., 30).
        const uint8_t to5 = static_cast<uint8_t>(in_phase >> 3U);
        if ((to5 & 1U) != 0) {
            return;
        }
        const uint8_t to4 = static_cast<uint8_t>(to5 >> 1U);
        const uint8_t from4_base = static_cast<uint8_t>((in_phase & 7U) << 1U);
        uint8_t *row = phase_lut + (static_cast<size_t>(to4) << 4U) + from4_base;
        row[0] = static_cast<uint8_t>(val & 0x03U);
        row[1] = static_cast<uint8_t>((val >> 4U) & 0x03U);
    }
}

esp_err_t epd_waveform::decode_stream(std::span<const uint8_t> data, uint32_t offset, uint8_t *dst, uint16_t *out_phases) const
{
    if (offset >= data.size() || out_phases == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t *d = data.data();
    stream_decoder_t dec = {};
    dec.dst = dst;
    dec.max_phases = max_phase_cap;
    dec.bpp5 = (info.bits_per_pixel == 5U);

    size_t i = offset;
    bool rle = true;
    bool ended = false;
    while (i < data.size()) {
        const uint8_t b = d[i++];
        if (b == info.switch_byte) {
            rle = !rle;
            continue;
        }
        if (b == info.end_byte) {
            ended = true;
            break;
        }
        if (rle) {
            if (i >= data.size()) {
                return ESP_ERR_INVALID_SIZE;
            }
            const uint16_t count = static_cast<uint16_t>(d[i++]) + 1U;
            for (uint16_t k = 0; k < count; k++) {
                emit_stream_byte(dec, b);
            }
        } else {
            emit_stream_byte(dec, b);
        }
    }

    if (!ended || i >= data.size()) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (sum8(d + offset, i - offset) != d[i]) {
        return ESP_ERR_INVALID_CRC;
    }

    const size_t phase_bytes = dec.bpp5 ? 256U : 64U;
    if ((dec.pos % phase_bytes) != 0) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (dec.overflow) {
        return ESP_ERR_NO_MEM;
    }

    *out_phases = static_cast<uint16_t>(dec.pos / phase_bytes);
    return ESP_OK;
}

uint8_t epd_waveform::select_temp_index(int8_t temp_c) const
{
    if (!wbf_loaded || info.temp_count <= 1U) {
        return 0;
    }
    for (uint8_t i = 0; i < info.temp_count; i++) {
        if (temp_c < info.temp_bounds[i + 1U]) {
            return i;
        }
    }
    return static_cast<uint8_t>(info.temp_count - 1U);
}

int8_t epd_waveform::map_mode_index(mode_t mode) const
{
    if (!wbf_loaded) {
        return static_cast<int8_t>(mode);
    }

    uint8_t idx = 0xFFU;
    if (info.mode_count >= 8U && info.mode_version >= 0x19U) {
        switch (mode) {
            case mode_t::INIT: idx = 0; break;
            case mode_t::DU: idx = 1; break;
            case mode_t::GC16: idx = 2; break;
            case mode_t::GL16: idx = 3; break;
            case mode_t::GLR16: idx = 4; break;
            case mode_t::GLD16: idx = 5; break;
            case mode_t::A2: idx = 6; break;
            case mode_t::DU4: idx = 7; break;
        }
    } else {
        switch (mode) {
            case mode_t::INIT: idx = 0; break;
            case mode_t::DU: idx = 1; break;
            case mode_t::GC16: idx = 2; break;
            case mode_t::GL16: idx = 3; break;
            case mode_t::A2: idx = 4; break;
            case mode_t::DU4: idx = (info.mode_count > 6U) ? 6U : 0xFFU; break;
            case mode_t::GLR16:
            case mode_t::GLD16:
            default:
                idx = 0xFFU;
                break;
        }
    }

    if (idx >= info.mode_count) {
        return -1;
    }
    return static_cast<int8_t>(idx);
}

esp_err_t epd_waveform::decode_raw(uint8_t mode_index, uint8_t temp_index, phase_lut_t *out)
{
    if (!initialized || !wbf_loaded) {
        return ESP_ERR_INVALID_STATE;
    }
    if (out == nullptr || mode_index >= info.mode_count || temp_index >= info.temp_count) {
        return ESP_ERR_INVALID_ARG;
    }

    const size_t m_off = static_cast<size_t>(info.wmta) + (static_cast<size_t>(mode_index) * 4U);
    const uint32_t t_tbl = read_u24_le(wbf_buf + m_off);
    const size_t t_off = static_cast<size_t>(t_tbl) + (static_cast<size_t>(temp_index) * 4U);
    const uint32_t w_ptr = read_u24_le(wbf_buf + t_off);

    uint16_t phases = 0;
    esp_err_t ret = decode_stream(std::span<const uint8_t>(wbf_buf, wbf_len), w_ptr, lut_buf, &phases);
    if (ret != ESP_OK) {
        return ret;
    }

    out->phase_count = phases;
    out->mode_index = mode_index;
    out->temp_index = temp_index;
    out->from_wbf = true;
    out->lut = lut_buf;
    return ESP_OK;
}

esp_err_t epd_waveform::build_builtin(mode_t mode, phase_lut_t *out)
{
    if (out == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t phases = 0;
    if (mode == mode_t::INIT) {
        // DC-balanced clear-to-white sequence for initial bring-up without a loaded WBF.
        const std::array<uint8_t, 5> seq = {
            static_cast<uint8_t>(drive_code::DARKEN),
            static_cast<uint8_t>(drive_code::LIGHTEN),
            static_cast<uint8_t>(drive_code::DARKEN),
            static_cast<uint8_t>(drive_code::LIGHTEN),
            static_cast<uint8_t>(drive_code::NOP),
        };
        const std::array<uint16_t, 5> reps = {12, 12, 12, 14, 2};
        for (size_t s = 0; s < seq.size(); s++) {
            for (uint16_t r = 0; r < reps[s]; r++) {
                if (phases >= max_phase_cap) {
                    return ESP_ERR_NO_MEM;
                }
                std::memset(lut_buf + (static_cast<size_t>(phases) * PHASE_LUT_BYTES), seq[s], PHASE_LUT_BYTES);
                phases++;
            }
        }
    } else if (mode == mode_t::DU || mode == mode_t::A2) {
        const uint16_t pulse_n = (mode == mode_t::A2) ? 8U : 16U;
        phases = static_cast<uint16_t>(pulse_n + 1U);
        if (phases > max_phase_cap) {
            return ESP_ERR_NO_MEM;
        }
        for (uint16_t ph = 0; ph < phases; ph++) {
            uint8_t *dst = lut_buf + (static_cast<size_t>(ph) * PHASE_LUT_BYTES);
            for (uint8_t new4 = 0; new4 < 16U; new4++) {
                const bool target_white = (new4 >= 8U);
                for (uint8_t old4 = 0; old4 < 16U; old4++) {
                    const bool prev_white = (old4 >= 8U);
                    uint8_t code = static_cast<uint8_t>(drive_code::NOP);
                    if (ph < pulse_n && target_white != prev_white) {
                        code = target_white ? static_cast<uint8_t>(drive_code::LIGHTEN)
                                            : static_cast<uint8_t>(drive_code::DARKEN);
                    }
                    dst[lut_key(old4, new4)] = code;
                }
            }
        }
    } else {
        // Fallback 16-level grayscale: uniform erase to white, then proportional darken pulses.
        const uint16_t clear_b = 10U;
        const uint16_t clear_w = 14U;
        const uint16_t gray_steps = 15U;
        phases = static_cast<uint16_t>(clear_b + clear_w + gray_steps + 1U);
        if (phases > max_phase_cap) {
            return ESP_ERR_NO_MEM;
        }
        uint16_t ph = 0;
        for (uint16_t i = 0; i < clear_b; i++, ph++) {
            std::memset(lut_buf + (static_cast<size_t>(ph) * PHASE_LUT_BYTES),
                        static_cast<uint8_t>(drive_code::DARKEN), PHASE_LUT_BYTES);
        }
        for (uint16_t i = 0; i < clear_w; i++, ph++) {
            std::memset(lut_buf + (static_cast<size_t>(ph) * PHASE_LUT_BYTES),
                        static_cast<uint8_t>(drive_code::LIGHTEN), PHASE_LUT_BYTES);
        }
        for (uint16_t step = 0; step < gray_steps; step++, ph++) {
            uint8_t *dst = lut_buf + (static_cast<size_t>(ph) * PHASE_LUT_BYTES);
            for (uint8_t new4 = 0; new4 < 16U; new4++) {
                const uint8_t darken_pulses = static_cast<uint8_t>(15U - new4);
                const uint8_t code = (step < darken_pulses) ? static_cast<uint8_t>(drive_code::DARKEN)
                                                            : static_cast<uint8_t>(drive_code::NOP);
                std::memset(dst + (static_cast<size_t>(new4) << 4U), code, 16U);
            }
        }
        std::memset(lut_buf + (static_cast<size_t>(ph) * PHASE_LUT_BYTES),
                    static_cast<uint8_t>(drive_code::NOP), PHASE_LUT_BYTES);
    }

    out->phase_count = phases;
    out->mode_index = static_cast<uint8_t>(mode);
    out->temp_index = 0;
    out->from_wbf = false;
    out->lut = lut_buf;
    return ESP_OK;
}

esp_err_t epd_waveform::decode(mode_t mode, int8_t temp_c, phase_lut_t *out)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (out == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!wbf_loaded) {
        return build_builtin(mode, out);
    }

    int8_t mode_idx = map_mode_index(mode);
    if (mode_idx < 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    uint8_t temp_idx = select_temp_index(temp_c);
    return decode_raw(static_cast<uint8_t>(mode_idx), temp_idx, out);
}

esp_err_t epd_waveform::verify_all_tables()
{
    if (!initialized || !wbf_loaded) {
        return ESP_ERR_INVALID_STATE;
    }

    std::span<const uint8_t> view(wbf_buf, wbf_len);
    for (uint8_t m = 0; m < info.mode_count; m++) {
        const size_t m_off = static_cast<size_t>(info.wmta) + (static_cast<size_t>(m) * 4U);
        const uint32_t t_tbl = read_u24_le(wbf_buf + m_off);
        for (uint8_t t = 0; t < info.temp_count; t++) {
            const size_t t_off = static_cast<size_t>(t_tbl) + (static_cast<size_t>(t) * 4U);
            const uint32_t w_ptr = read_u24_le(wbf_buf + t_off);
            uint16_t phases = 0;
            esp_err_t ret = decode_stream(view, w_ptr, nullptr, &phases);
            if (ret != ESP_OK || phases == 0) {
                return (ret != ESP_OK) ? ret : ESP_ERR_INVALID_SIZE;
            }
        }
    }
    return ESP_OK;
}

void epd_waveform::print_info() const
{
    if (!initialized) {
        printf("epd_waveform: not initialized\n");
        return;
    }
    if (!wbf_loaded) {
        printf("epd_waveform: built-in fallback active (no WBF loaded)\n");
        return;
    }

    printf("WBF Name:    %s\n", info.name[0] ? info.name.data() : "(none)");
    printf("Size/Depth:  %lu bytes, %u-bit LUT, mode_ver=0x%02X, fps=0x%02X\n",
           (unsigned long)info.file_size, info.bits_per_pixel, info.mode_version, info.frame_rate_bcd);
    printf("Tables:      %u modes x %u temp bins (", info.mode_count, info.temp_count);
    for (uint8_t i = 0; i <= info.temp_count; i++) {
        printf("%s%d", (i == 0) ? "" : ",", static_cast<int>(info.temp_bounds[i]));
    }
    printf(" C)\n");
}
