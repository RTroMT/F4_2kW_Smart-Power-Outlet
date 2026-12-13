/**
  ******************************************************************************
  * @file           : ili9341.c
  * @brief          : Driver màn hình TFT ILI9341 giao tiếp SPI (RGB565,
  *                   đồ họa cơ bản, Gradient, Bitmap và hiển thị văn bản)
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "ili9341.h"
#include "fonts.h"
#include "spi.h"
#include <string.h>

/* Private define ------------------------------------------------------------*/

/* --- Cấu hình SPI & Kích thước gốc của màn hình --- */
#define SPI_TIMEOUT_MS        100u
#define BUF_BYTES             2048u   /* Bộ đệm RAM để truyền pixel theo từng khối lớn */
#define NATIVE_WIDTH          240u    /* Kích thước gốc ở góc xoay 0° */
#define NATIVE_HEIGHT         320u
#define SCALE_MAX             16      /* Hệ số phóng to tối đa của ký tự */

/* --- Mã lệnh thanh ghi ILI9341 (theo Datasheet) --- */
#define CMD_SWRESET           0x01u
#define CMD_SLPOUT            0x11u
#define CMD_DISPON            0x29u
#define CMD_CASET             0x2Au   /* Thiết lập dải cột (X) */
#define CMD_PASET             0x2Bu   /* Thiết lập dải hàng (Y) */
#define CMD_RAMWR             0x2Cu   /* Ghi dữ liệu pixel vào GRAM */
#define CMD_MADCTL            0x36u   /* Điều khiển hướng xoay & thứ tự màu RGB/BGR */

/* Private typedef -----------------------------------------------------------*/
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t data[15];
} init_step_t;

/* Private variables ---------------------------------------------------------*/
static uint8_t            s_buf[BUF_BYTES];           /* Bộ đệm stream pixel (Big-Endian RGB565) */
static uint16_t           s_width    = NATIVE_WIDTH;
static uint16_t           s_height   = NATIVE_HEIGHT;
static ili9341_rotation_t s_rotation = ILI9341_ROT_0;

/* --- Chuỗi lệnh khởi tạo thanh ghi tiêu chuẩn cho ILI9341 --- */
static const init_step_t k_init_steps[] = {
    { 0xEFu,  3, { 0x03, 0x80, 0x02 } },
    { 0xCFu,  3, { 0x00, 0xC1, 0x30 } },
    { 0xEDu,  4, { 0x64, 0x03, 0x12, 0x81 } },
    { 0xE8u,  3, { 0x85, 0x00, 0x78 } },
    { 0xCBu,  5, { 0x39, 0x2C, 0x00, 0x34, 0x02 } },
    { 0xF7u,  1, { 0x20 } },
    { 0xEAu,  2, { 0x00, 0x00 } },
    { 0xC0u,  1, { 0x23 } },                              /* Power Control 1 (VRH) */
    { 0xC1u,  1, { 0x10 } },                              /* Power Control 2 */
    { 0xC5u,  2, { 0x3E, 0x28 } },                        /* VCOM Control 1 */
    { 0xC7u,  1, { 0x86 } },                              /* VCOM Control 2 */
    { 0x37u,  1, { 0x00 } },                              /* Vertical Scroll Start = 0 */
    { 0x3Au,  1, { 0x55 } },                              /* Pixel Format: 16-bit RGB565 */
    { 0xB1u,  2, { 0x00, 0x18 } },                        /* Frame Rate Control */
    { 0xB6u,  3, { 0x08, 0x82, 0x27 } },                  /* Display Function Control */
    { 0xF2u,  1, { 0x00 } },                              /* 3-Gamma Function Disable */
    { 0x26u,  1, { 0x01 } },                              /* Gamma Curve 1 */
    { 0xE0u, 15, { 0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
                   0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00 } }, /* Positive Gamma */
    { 0xE1u, 15, { 0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
                   0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F } }, /* Negative Gamma */
};

/* Private function prototypes -----------------------------------------------*/

/* --- Khối 1: Điều khiển chân GPIO & Giao tiếp SPI thô --- */
static inline void cs_low(void);
static inline void cs_high(void);
static inline void dc_low(void);
static inline void dc_high(void);
static void        spi_write(const uint8_t *data, uint16_t len);
static void        write_cmd(uint8_t cmd);
static void        send_command(uint8_t cmd, const uint8_t *params, uint8_t len);

/* --- Khối 2: Cửa sổ địa chỉ, Clipping & Stream pixel --- */
static void        set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
static void        stream_color(uint16_t color, uint32_t count);
static bool        clip_rect(int16_t *x, int16_t *y, int16_t *w, int16_t *h);
static uint32_t    isqrt_u32(uint32_t n);

/* ============================================================================
 * KHỐI 1: ĐIỀU KHIỂN CHÂN GPIO & GIAO TIẾP SPI THÔ
 * ============================================================================ */

static inline void cs_low(void)  { HAL_GPIO_WritePin(ILI9341_CS_PORT, ILI9341_CS_PIN, GPIO_PIN_RESET); }
static inline void cs_high(void) { HAL_GPIO_WritePin(ILI9341_CS_PORT, ILI9341_CS_PIN, GPIO_PIN_SET);   }
static inline void dc_low(void)  { HAL_GPIO_WritePin(ILI9341_DC_PORT, ILI9341_DC_PIN, GPIO_PIN_RESET); }
static inline void dc_high(void) { HAL_GPIO_WritePin(ILI9341_DC_PORT, ILI9341_DC_PIN, GPIO_PIN_SET);   }

static void spi_write(const uint8_t *data, uint16_t len)
{
    (void)HAL_SPI_Transmit(&ILI9341_SPI, (uint8_t *)data, len, SPI_TIMEOUT_MS);
}

static void write_cmd(uint8_t cmd)
{
    dc_low();
    spi_write(&cmd, 1u);
    dc_high();
}

static void send_command(uint8_t cmd, const uint8_t *params, uint8_t len)
{
    cs_low();
    write_cmd(cmd);
    if (len > 0u) {
        spi_write(params, len);
    }
    cs_high();
}

/* ============================================================================
 * KHỐI 2: CỬA SỔ ĐỊA CHỈ (WINDOW), CLIPPING & STREAM PIXEL
 * ============================================================================ */

/**
  * @brief  Chọn vùng chữ nhật (x0..x1, y0..y1) sẽ nhận dữ liệu pixel tiếp theo.
  * @note   Yêu cầu CS đã kéo xuống mức thấp trước khi gọi.
  */
static void set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t d[4];

    write_cmd(CMD_CASET);
    d[0] = (uint8_t)(x0 >> 8);  d[1] = (uint8_t)(x0 & 0xFFu);
    d[2] = (uint8_t)(x1 >> 8);  d[3] = (uint8_t)(x1 & 0xFFu);
    spi_write(d, 4u);

    write_cmd(CMD_PASET);
    d[0] = (uint8_t)(y0 >> 8);  d[1] = (uint8_t)(y0 & 0xFFu);
    d[2] = (uint8_t)(y1 >> 8);  d[3] = (uint8_t)(y1 & 0xFFu);
    spi_write(d, 4u);

    write_cmd(CMD_RAMWR);
}

/**
  * @brief  Đổ `count` pixel cùng 1 màu qua bộ đệm `s_buf` để giảm số lần gọi HAL_SPI.
  */
static void stream_color(uint16_t color, uint32_t count)
{
    const uint8_t hi = (uint8_t)(color >> 8);
    const uint8_t lo = (uint8_t)(color & 0xFFu);

    uint32_t chunk_px = BUF_BYTES / 2u;
    if (count < chunk_px) {
        chunk_px = count;
    }
    for (uint32_t i = 0u; i < chunk_px; i++) {
        s_buf[2u * i]      = hi;
        s_buf[2u * i + 1u] = lo;
    }

    while (count > 0u) {
        const uint32_t n = (count < chunk_px) ? count : chunk_px;
        spi_write(s_buf, (uint16_t)(n * 2u));
        count -= n;
    }
}

static bool clip_rect(int16_t *x, int16_t *y, int16_t *w, int16_t *h)
{
    if (*w <= 0 || *h <= 0) {
        return false;
    }

    int32_t x0 = *x;
    int32_t y0 = *y;
    int32_t x1 = (int32_t)*x + *w;
    int32_t y1 = (int32_t)*y + *h;

    if (x0 < 0) { x0 = 0; }
    if (y0 < 0) { y0 = 0; }
    if (x1 > (int32_t)s_width)  { x1 = (int32_t)s_width;  }
    if (y1 > (int32_t)s_height) { y1 = (int32_t)s_height; }

    if (x0 >= x1 || y0 >= y1) {
        return false;
    }

    *x = (int16_t)x0;
    *y = (int16_t)y0;
    *w = (int16_t)(x1 - x0);
    *h = (int16_t)(y1 - y0);
    return true;
}

static uint32_t isqrt_u32(uint32_t n)
{
    uint32_t r = 0u;
    while ((r + 1u) * (r + 1u) <= n) {
        r++;
    }
    return r;
}

/* ============================================================================
 * KHỐI 3: PUBLIC API - KHỞI TẠO, XOAY MÀN HÌNH & ĐÈN NỀN
 * ============================================================================ */

void ILI9341_SetBacklight(bool on)
{
#if defined(ILI9341_BL_PORT) && defined(ILI9341_BL_PIN)
    HAL_GPIO_WritePin(ILI9341_BL_PORT, ILI9341_BL_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    (void)on;
#endif
}

/**
  * @brief  Thiết lập hướng xoay màn hình (MADCTL kèm bit BGR 0x08).
  */
void ILI9341_SetRotation(ili9341_rotation_t rotation)
{
    static const uint8_t k_madctl[4] = { 0x48u, 0x28u, 0x88u, 0xE8u };

    if ((unsigned)rotation > 3u) {
        rotation = ILI9341_ROT_0;
    }

    send_command(CMD_MADCTL, &k_madctl[rotation], 1u);

    s_rotation = rotation;
    if (rotation == ILI9341_ROT_0 || rotation == ILI9341_ROT_180) {
        s_width  = NATIVE_WIDTH;
        s_height = NATIVE_HEIGHT;
    } else {
        s_width  = NATIVE_HEIGHT;
        s_height = NATIVE_WIDTH;
    }
}

uint16_t           ILI9341_Width(void)       { return s_width;    }
uint16_t           ILI9341_Height(void)      { return s_height;   }
ili9341_rotation_t ILI9341_GetRotation(void) { return s_rotation; }

/**
  * @brief  Khởi tạo phần cứng ILI9341, nạp bảng thanh ghi, xóa đen màn hình và bật đèn nền.
  * @retval None
  */
void ILI9341_Init(void)
{
    cs_high();
    dc_high();
    ILI9341_SetBacklight(false);

#ifdef ILI9341_RST_PORT
    HAL_GPIO_WritePin(ILI9341_RST_PORT, ILI9341_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(ILI9341_RST_PORT, ILI9341_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(120);
#endif

    send_command(CMD_SWRESET, NULL, 0u);
    HAL_Delay(150);

    for (uint32_t i = 0u; i < (sizeof(k_init_steps) / sizeof(k_init_steps[0])); i++) {
        send_command(k_init_steps[i].cmd, k_init_steps[i].data, k_init_steps[i].len);
    }

    send_command(CMD_SLPOUT, NULL, 0u);
    HAL_Delay(120);
    send_command(CMD_DISPON, NULL, 0u);
    HAL_Delay(20);

    ILI9341_SetRotation(ILI9341_DEFAULT_ROTATION);
    ILI9341_FillScreen(ILI9341_BLACK);
    ILI9341_SetBacklight(true);
}

/* ============================================================================
 * KHỐI 4: PUBLIC API - VẼ HÌNH CƠ BẢN
 * ============================================================================ */

void ILI9341_FillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color)
{
    if (!clip_rect(&x, &y, &w, &h)) {
        return;
    }

    cs_low();
    set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
    stream_color(color, (uint32_t)w * (uint32_t)h);
    cs_high();
}

void ILI9341_FillScreen(uint16_t color)
{
    ILI9341_FillRect(0, 0, (int16_t)s_width, (int16_t)s_height, color);
}

void ILI9341_DrawPixel(int16_t x, int16_t y, uint16_t color)
{
    if (x < 0 || y < 0 || x >= (int16_t)s_width || y >= (int16_t)s_height) {
        return;
    }

    const uint8_t px[2] = { (uint8_t)(color >> 8), (uint8_t)(color & 0xFFu) };

    cs_low();
    set_window((uint16_t)x, (uint16_t)y, (uint16_t)x, (uint16_t)y);
    spi_write(px, 2u);
    cs_high();
}

void ILI9341_DrawHLine(int16_t x, int16_t y, int16_t w, uint16_t color)
{
    ILI9341_FillRect(x, y, w, 1, color);
}

void ILI9341_DrawVLine(int16_t x, int16_t y, int16_t h, uint16_t color)
{
    ILI9341_FillRect(x, y, 1, h, color);
}

void ILI9341_DrawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    ILI9341_FillRect(x,                    y,                    w, 1, color);
    ILI9341_FillRect(x,                    (int16_t)(y + h - 1), w, 1, color);
    ILI9341_FillRect(x,                    y,                    1, h, color);
    ILI9341_FillRect((int16_t)(x + w - 1), y,                    1, h, color);
}

/**
  * @brief  Vẽ đoạn thẳng bằng thuật toán Bresenham (tối ưu đường ngang/dọc bằng FillRect).
  */
void ILI9341_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color)
{
    if (y0 == y1) {
        if (x1 < x0) { int16_t t = x0; x0 = x1; x1 = t; }
        ILI9341_FillRect(x0, y0, (int16_t)(x1 - x0 + 1), 1, color);
        return;
    }
    if (x0 == x1) {
        if (y1 < y0) { int16_t t = y0; y0 = y1; y1 = t; }
        ILI9341_FillRect(x0, y0, 1, (int16_t)(y1 - y0 + 1), color);
        return;
    }

    int32_t dx  =  (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int32_t dy  = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
    int32_t sx  = (x0 < x1) ? 1 : -1;
    int32_t sy  = (y0 < y1) ? 1 : -1;
    int32_t err = dx + dy;
    int32_t x   = x0;
    int32_t y   = y0;

    for (;;) {
        ILI9341_DrawPixel((int16_t)x, (int16_t)y, color);
        if (x == x1 && y == y1) {
            break;
        }
        const int32_t e2 = 2 * err;
        if (e2 >= dy) { err += dy; x += sx; }
        if (e2 <= dx) { err += dx; y += sy; }
    }
}

void ILI9341_DrawCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color)
{
    if (r < 0) {
        return;
    }

    int32_t x   = r;
    int32_t y   = 0;
    int32_t err = 1 - r;

    while (x >= y) {
        ILI9341_DrawPixel((int16_t)(cx + x), (int16_t)(cy + y), color);
        ILI9341_DrawPixel((int16_t)(cx - x), (int16_t)(cy + y), color);
        ILI9341_DrawPixel((int16_t)(cx + x), (int16_t)(cy - y), color);
        ILI9341_DrawPixel((int16_t)(cx - x), (int16_t)(cy - y), color);
        ILI9341_DrawPixel((int16_t)(cx + y), (int16_t)(cy + x), color);
        ILI9341_DrawPixel((int16_t)(cx - y), (int16_t)(cy + x), color);
        ILI9341_DrawPixel((int16_t)(cx + y), (int16_t)(cy - x), color);
        ILI9341_DrawPixel((int16_t)(cx - y), (int16_t)(cy - x), color);

        y++;
        if (err < 0) {
            err += 2 * y + 1;
        } else {
            x--;
            err += 2 * (y - x) + 1;
        }
    }
}

void ILI9341_FillCircle(int16_t cx, int16_t cy, int16_t r, uint16_t color)
{
    if (r < 0) {
        return;
    }

    for (int32_t dy = -r; dy <= r; dy++) {
        const int32_t half = (int32_t)isqrt_u32((uint32_t)((int32_t)r * r - dy * dy));
        ILI9341_FillRect((int16_t)(cx - half), (int16_t)(cy + dy), (int16_t)(2 * half + 1), 1, color);
    }
}

void ILI9341_FillRoundRect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color)
{
    if (w <= 0 || h <= 0) {
        return;
    }

    const int16_t max_r = (int16_t)(((w < h) ? w : h) / 2);
    if (r > max_r) { r = max_r; }
    if (r < 0)     { r = 0;     }

    ILI9341_FillRect(x, (int16_t)(y + r), w, (int16_t)(h - 2 * r), color);

    for (int32_t i = 0; i < r; i++) {
        const int32_t dist   = (int32_t)r - i;
        const int32_t inset  = (int32_t)r - (int32_t)isqrt_u32((uint32_t)((int32_t)r * r - dist * dist));
        const int16_t line_w = (int16_t)(w - 2 * inset);

        ILI9341_FillRect((int16_t)(x + inset), (int16_t)(y + i),         line_w, 1, color);
        ILI9341_FillRect((int16_t)(x + inset), (int16_t)(y + h - 1 - i), line_w, 1, color);
    }
}

/* ============================================================================
 * KHỐI 5: PUBLIC API - PHA MÀU, GRADIENT & BITMAP RGB565
 * ============================================================================ */

/**
  * @brief  Pha trộn 2 màu RGB565 theo tỷ lệ t (0 = màu a, 255 = màu b).
  */
uint16_t ILI9341_Blend(uint16_t a, uint16_t b, uint8_t t)
{
    const uint32_t ia = 255u - t;
    const uint32_t r  = (((a >> 11) & 0x1Fu) * ia + ((b >> 11) & 0x1Fu) * t + 127u) / 255u;
    const uint32_t g  = (((a >> 5)  & 0x3Fu) * ia + ((b >> 5)  & 0x3Fu) * t + 127u) / 255u;
    const uint32_t bl = (((a)       & 0x1Fu) * ia + ((b)       & 0x1Fu) * t + 127u) / 255u;

    return (uint16_t)((r << 11) | (g << 5) | bl);
}

void ILI9341_FillGradientV(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t top, uint16_t bottom)
{
    int16_t cx = x, cy = y, cw = w, ch = h;
    if (!clip_rect(&cx, &cy, &cw, &ch)) {
        return;
    }

    cs_low();
    set_window((uint16_t)cx, (uint16_t)cy, (uint16_t)(cx + cw - 1), (uint16_t)(cy + ch - 1));

    for (int32_t row = 0; row < ch; row++) {
        const int32_t pos = (int32_t)(cy - y) + row;
        const uint8_t t   = (h > 1) ? (uint8_t)((pos * 255) / (h - 1)) : 0u;
        stream_color(ILI9341_Blend(top, bottom, t), (uint32_t)cw);
    }
    cs_high();
}

void ILI9341_FillGradientH(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t left, uint16_t right)
{
    int16_t cx = x, cy = y, cw = w, ch = h;
    if (!clip_rect(&cx, &cy, &cw, &ch)) {
        return;
    }

    for (int32_t col = 0; col < cw; col++) {
        const int32_t  pos = (int32_t)(cx - x) + col;
        const uint8_t  t   = (w > 1) ? (uint8_t)((pos * 255) / (w - 1)) : 0u;
        const uint16_t c   = ILI9341_Blend(left, right, t);
        s_buf[2 * col]     = (uint8_t)(c >> 8);
        s_buf[2 * col + 1] = (uint8_t)(c & 0xFFu);
    }

    cs_low();
    set_window((uint16_t)cx, (uint16_t)cy, (uint16_t)(cx + cw - 1), (uint16_t)(cy + ch - 1));
    for (int32_t row = 0; row < ch; row++) {
        spi_write(s_buf, (uint16_t)(cw * 2));
    }
    cs_high();
}

void ILI9341_DrawBitmap565(int16_t x, int16_t y, int16_t w, int16_t h, const uint16_t *pixels)
{
    if (pixels == NULL) {
        return;
    }

    int16_t cx = x, cy = y, cw = w, ch = h;
    if (!clip_rect(&cx, &cy, &cw, &ch)) {
        return;
    }

    const int32_t skip_x = (int32_t)cx - x;
    const int32_t skip_y = (int32_t)cy - y;

    cs_low();
    set_window((uint16_t)cx, (uint16_t)cy, (uint16_t)(cx + cw - 1), (uint16_t)(cy + ch - 1));

    for (int32_t row = 0; row < ch; row++) {
        const uint16_t *src  = pixels + (skip_y + row) * (int32_t)w + skip_x;
        int32_t         done = 0;

        while (done < cw) {
            int32_t n = cw - done;
            if (n > (int32_t)(BUF_BYTES / 2u)) {
                n = (int32_t)(BUF_BYTES / 2u);
            }
            for (int32_t i = 0; i < n; i++) {
                s_buf[2 * i]     = (uint8_t)(src[done + i] >> 8);
                s_buf[2 * i + 1] = (uint8_t)(src[done + i] & 0xFFu);
            }
            spi_write(s_buf, (uint16_t)(n * 2));
            done += n;
        }
    }
    cs_high();
}

/* ============================================================================
 * KHỐI 6: PUBLIC API - HIỂN THỊ VĂN BẢN (SỬ DỤNG FONT 5x7 TỪ fonts.c)
 * ============================================================================ */

/**
  * @brief  Vẽ 1 ký tự ASCII trong ô (6*scale) x (8*scale) kèm màu nền (không nhấp nháy).
  */
void ILI9341_DrawChar(int16_t x, int16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale)
{
    if (scale == 0u)                           { scale = 1u; }
    if (scale > SCALE_MAX)                     { scale = SCALE_MAX; }
    if (c < FONT5X7_FIRST || c > FONT5X7_LAST) { c = '?'; }

    const uint8_t *glyph  = &g_font5x7[((int)c - FONT5X7_FIRST) * FONT5X7_COLS];
    const int16_t  cell_w = (int16_t)(ILI9341_CHAR_W * scale);
    const int16_t  cell_h = (int16_t)(ILI9341_CHAR_H * scale);

    /* Nhánh chậm: ký tự bị cắt ở mép màn hình */
    if (x < 0 || y < 0 || (int32_t)x + cell_w > (int32_t)s_width || (int32_t)y + cell_h > (int32_t)s_height) {
        ILI9341_FillRect(x, y, cell_w, cell_h, bg);
        for (int32_t col = 0; col < FONT5X7_COLS; col++) {
            for (int32_t row = 0; row < FONT5X7_ROWS; row++) {
                if (((glyph[col] >> row) & 1u) != 0u) {
                    ILI9341_FillRect((int16_t)(x + col * scale), (int16_t)(y + row * scale), scale, scale, fg);
                }
            }
        }
        return;
    }

    /* Nhánh nhanh: ký tự nằm trọn trong màn hình -> mở 1 window và stream từng dòng */
    const uint8_t fg_hi = (uint8_t)(fg >> 8), fg_lo = (uint8_t)(fg & 0xFFu);
    const uint8_t bg_hi = (uint8_t)(bg >> 8), bg_lo = (uint8_t)(bg & 0xFFu);

    cs_low();
    set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + cell_w - 1), (uint16_t)(y + cell_h - 1));

    for (int32_t row = 0; row < ILI9341_CHAR_H; row++) {
        uint32_t pos = 0u;
        for (int32_t col = 0; col < ILI9341_CHAR_W; col++) {
            const bool on = (col < FONT5X7_COLS) && (row < FONT5X7_ROWS) && (((glyph[col] >> row) & 1u) != 0u);
            for (uint8_t s = 0u; s < scale; s++) {
                s_buf[pos++] = on ? fg_hi : bg_hi;
                s_buf[pos++] = on ? fg_lo : bg_lo;
            }
        }
        for (uint8_t s = 0u; s < scale; s++) {
            spi_write(s_buf, (uint16_t)pos);
        }
    }
    cs_high();
}

void ILI9341_DrawString(int16_t x, int16_t y, const char *text, uint16_t fg, uint16_t bg, uint8_t scale)
{
    if (text == NULL)      { return; }
    if (scale == 0u)       { scale = 1u; }
    if (scale > SCALE_MAX) { scale = SCALE_MAX; }

    int16_t cursor_x = x;

    while (*text != '\0') {
        if (*text == '\n') {
            cursor_x = x;
            y = (int16_t)(y + ILI9341_CHAR_H * scale);
        } else {
            ILI9341_DrawChar(cursor_x, y, *text, fg, bg, scale);
            cursor_x = (int16_t)(cursor_x + ILI9341_CHAR_W * scale);
        }
        text++;
    }
}

uint16_t ILI9341_TextWidth(const char *text, uint8_t scale)
{
    if (text == NULL)      { return 0u; }
    if (scale == 0u)       { scale = 1u; }
    if (scale > SCALE_MAX) { scale = SCALE_MAX; }

    return (uint16_t)(strlen(text) * ILI9341_CHAR_W * scale);
}