/* Simulated JPEG hardware of the camera: UYVY -> complete 4:2:2 file. Made from
 * the module's own encoder, under other names. */
#define ps_jpeg_begin hw_begin
#define ps_jpeg_mcu hw_mcu
#define ps_jpeg_end hw_end
#define ps_jpeg_find_data hw_find
#define ps_jpeg_join_header hw_join
#define ps_jpeg_uyvy hw_uyvy
#define ps_color_rows hw_rows
#define ps_color_codes hw_codes
#define ps_color_uyvy hw_color_uyvy
#define ps_color_init hw_init
#define ps_color_init_codes hw_init_codes
#define ps_wb_from_kelvin hw_wb
#define ps_auto_kelvin hw_auto
#include "../pixshift/ps_jpeg.c"

int hw_encode(const uint8_t * yuv, int w, int h, uint8_t * out)
{
    static struct ps_jpeg j;
    j.out = out; j.orientation = 0;
    ps_jpeg_begin(&j, w, h, 95);
    for (uint8_t * p = out; p < j.out; p++)
        if (p[0] == 0xFF && p[1] == 0xC0) { p[11] = 0x21; break; }
    for (int y = 0; y < h; y += 8)
        for (int x = 0; x < w; x += 16)
        {
            uint32_t b[4][16];
            for (int i = 0; i < 8; i++)
                for (int k = 0; k < 16; k++)
                {
                    const uint8_t * p = yuv + ((y + i) * w + x + k) * 2;
                    ((uint8_t *) b[k / 8])[i * 8 + k % 8] = p[1];
                    if (k < 8) { p = yuv + ((y + i) * w + x + k * 2) * 2; ((uint8_t *) b[2])[i * 8 + k] = p[0] ^ 128; ((uint8_t *) b[3])[i * 8 + k] = p[2] ^ 128; }
                }
            encode_block(&j, (uint8_t *) b[0], 8, 0); encode_block(&j, (uint8_t *) b[1], 8, 0);
            encode_block(&j, (uint8_t *) b[2], 8, 1); encode_block(&j, (uint8_t *) b[3], 8, 2);
        }
    ps_jpeg_end(&j);
    return j.out - out;
}
