    .section .iram1,"ax"
    .balign 4
    .global epd_pie_build_diff_16
    .type epd_pie_build_diff_16, @function
/* void epd_pie_build_diff_16(const uint8_t *cur16, const uint8_t *prv16, uint8_t *dst16, uint32_t blocks16) */
epd_pie_build_diff_16:
    beqz    a3, .Ldiff_done
    li      a4, 4
    esp.movx.w.sar  a4

    la      a4, .Lmask_f0
    esp.vld.128.ip  q6, a4, 0
    la      a4, .Lmask_0f
    esp.vld.128.ip  q7, a4, 0

    esp.lp.setup    0, a3, .Ldiff_end
    esp.vld.128.ip  q0, a0, 16          /* q0 = cur[0..15] (32 packed 4bpp pixels) */
    esp.vld.128.ip  q1, a1, 16          /* q1 = prv[0..15] */

    esp.andq        q2, q0, q6          /* even pixels: (cur & 0xF0) | ((prv >> 4) & 0x0F) */
    esp.vsr.u32     q3, q1
    esp.andq        q3, q3, q7
    esp.orq         q2, q2, q3

    esp.andq        q4, q0, q7          /* odd pixels: ((cur & 0x0F) << 4) | (prv & 0x0F) */
    esp.vsl.32      q4, q4
    esp.andq        q5, q1, q7
    esp.orq         q4, q4, q5

    esp.vzip.8      q2, q4              /* interleave even/odd -> 32 contiguous diff bytes */
    esp.vst.128.ip  q2, a2, 16
.Ldiff_end:
    esp.vst.128.ip  q4, a2, 16
.Ldiff_done:
    ret
    .size epd_pie_build_diff_16, .-epd_pie_build_diff_16

    .section .dram1,"aw"
    .balign 16
.Lmask_f0:
    .byte 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0
    .byte 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0
.Lmask_0f:
    .byte 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F
    .byte 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F
