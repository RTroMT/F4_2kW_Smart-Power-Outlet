/**
  ******************************************************************************
  * @file           : xpt2046.c
  * @brief          : Driver cảm ứng điện trở XPT2046 (Bit-bang SPI, lọc nhiễu
  *                   trung vị và hiệu chuẩn Affine 4 điểm)
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "xpt2046.h"

/* Private define ------------------------------------------------------------*/

/* --- Byte lệnh điều khiển: Start | Channel | 12-bit | Differential | Power-Down --- */
#define CMD_READ_X            0xD0u
#define CMD_READ_Y            0x90u

/* --- Thông số lọc nhiễu mẫu đo --- */
#define SAMPLES               5u      /* Số lần đọc mỗi trục (bỏ min/max, lấy trung bình 3 mẫu giữa) */
#define MAX_SPREAD_RAW        120u    /* Độ lệch tối đa cho phép giữa 3 mẫu giữa */
#define RAW_MIN               40u     /* Ngưỡng dưới (~0 là hở mạch / không chạm) */
#define RAW_MAX               4055u   /* Ngưỡng trên (~4095 là hở mạch / không chạm) */

/* Private variables ---------------------------------------------------------*/
static xpt2046_cal_t s_cal;
static bool          s_has_cal = false;

/* Private function prototypes -----------------------------------------------*/

/* --- Khối 1: Điều khiển chân GPIO & Giao tiếp Bit-bang SPI --- */
static inline void cs_low(void);
static inline void cs_high(void);
static inline void clk_low(void);
static inline void clk_high(void);
static inline void din_write(bool level);
static inline bool do_read(void);
static void        bit_delay(void);
static uint16_t    xpt_transfer(uint8_t cmd);

/* --- Khối 2: Lọc nhiễu mẫu đo --- */
static void        sort_u16(uint16_t *v, uint8_t n);
static bool        filter_samples(uint16_t *s, uint16_t *result);

/* --- Khối 3: Toán học hiệu chuẩn (Affine & Hệ phương trình 3x3) --- */
static int16_t     round_to_i16(float v);
static double      det3(const double m[3][3]);
static bool        solve3(const double m[3][3], const double rhs[3], double p[3]);

/* ============================================================================
 * KHỐI 1: ĐIỀU KHIỂN CHÂN GPIO & GIAO TIẾP BIT-BANG SPI
 * ============================================================================ */

static inline void cs_low(void)   { HAL_GPIO_WritePin(XPT2046_CS_PORT,  XPT2046_CS_PIN,  GPIO_PIN_RESET); }
static inline void cs_high(void)  { HAL_GPIO_WritePin(XPT2046_CS_PORT,  XPT2046_CS_PIN,  GPIO_PIN_SET);   }
static inline void clk_low(void)  { HAL_GPIO_WritePin(XPT2046_CLK_PORT, XPT2046_CLK_PIN, GPIO_PIN_RESET); }
static inline void clk_high(void) { HAL_GPIO_WritePin(XPT2046_CLK_PORT, XPT2046_CLK_PIN, GPIO_PIN_SET);   }

static inline void din_write(bool level)
{
    HAL_GPIO_WritePin(XPT2046_DIN_PORT, XPT2046_DIN_PIN, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static inline bool do_read(void)
{
    return HAL_GPIO_ReadPin(XPT2046_DO_PORT, XPT2046_DO_PIN) == GPIO_PIN_SET;
}

static void bit_delay(void)
{
    for (volatile uint32_t i = 0u; i < XPT2046_BIT_DELAY_LOOPS; i++) {
        __NOP();
    }
}

/**
  * @brief  Thực hiện 1 chu kỳ đọc ADC 12-bit trên XPT2046 (SPI Mode 0).
  * @param  cmd: Byte lệnh chọn kênh X (0xD0) hoặc Y (0x90).
  * @retval Giá trị ADC 12-bit (0..4095).
  */
static uint16_t xpt_transfer(uint8_t cmd)
{
    uint16_t value = 0u;

    cs_low();
    clk_low();

    /* 1. Gửi 8 bit lệnh (MSB trước) */
    for (int8_t bit = 7; bit >= 0; bit--) {
        din_write(((cmd >> bit) & 1u) != 0u);
        bit_delay();
        clk_high();
        bit_delay();
        clk_low();
    }
    din_write(false);

    /* 2. Chờ IC hoàn tất chuyển đổi ADC */
    for (uint8_t i = 0u; i < 6u; i++) {
        bit_delay();
    }

    /* 3. Đọc 16 xung clock (1 bit busy + 12 bit dữ liệu + 3 bit 0) */
    for (uint8_t i = 0u; i < 16u; i++) {
        bit_delay();
        clk_high();
        bit_delay();
        value = (uint16_t)((value << 1) | (do_read() ? 1u : 0u));
        clk_low();
    }

    cs_high();
    return (uint16_t)((value >> 3) & 0x0FFFu);
}

/* ============================================================================
 * KHỐI 2: LỌC NHIỄU MẪU ĐO
 * ============================================================================ */

static void sort_u16(uint16_t *v, uint8_t n)
{
    for (uint8_t i = 1u; i < n; i++) {
        const uint16_t key = v[i];
        int8_t j = (int8_t)i - 1;

        while (j >= 0 && v[j] > key) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = key;
    }
}

/**
  * @brief  Lọc 5 mẫu đọc thô: sắp xếp, loại bỏ 2 mẫu biên và tính trung bình 3 mẫu giữa.
  * @param  s:      Mảng 5 mẫu đầu vào.
  * @param  result: Con trỏ nhận giá trị đã lọc.
  * @retval true nếu mẫu ổn định và nằm trong dải hợp lệ, false nếu bị nhiễu.
  */
static bool filter_samples(uint16_t *s, uint16_t *result)
{
    sort_u16(s, (uint8_t)SAMPLES);

    if ((uint16_t)(s[SAMPLES - 2u] - s[1]) > MAX_SPREAD_RAW) {
        return false;
    }

    const uint32_t sum = (uint32_t)s[1] + (uint32_t)s[2] + (uint32_t)s[3];
    *result = (uint16_t)(sum / 3u);

    return (*result >= RAW_MIN) && (*result <= RAW_MAX);
}

/* ============================================================================
 * KHỐI 3: TOÁN HỌC HIỆU CHUẨN (AFFINE & GIẢI HỆ 3x3 CRAMER)
 * ============================================================================ */

static int16_t round_to_i16(float v)
{
    v += (v >= 0.0f) ? 0.5f : -0.5f;
    if (v >  32767.0f) { v =  32767.0f; }
    if (v < -32768.0f) { v = -32768.0f; }
    return (int16_t)v;
}

static double det3(const double m[3][3])
{
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
         - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
         + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

static bool solve3(const double m[3][3], const double rhs[3], double p[3])
{
    const double d = det3(m);
    if (d > -1e-9 && d < 1e-9) {
        return false;
    }

    for (int col = 0; col < 3; col++) {
        double t[3][3];
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                t[r][c] = (c == col) ? rhs[r] : m[r][c];
            }
        }
        p[col] = det3(t) / d;
    }
    return true;
}

/* ============================================================================
 * KHỐI 4: PUBLIC API - ĐỌC DỮ LIỆU CẢM ỨNG
 * ============================================================================ */

/**
  * @brief  Đặt trạng thái nhàn rỗi cho các chân SPI và chạy 1 lần đọc mồi để ổn định IC.
  * @retval None
  */
void XPT2046_Init(void)
{
    cs_high();
    clk_low();
    din_write(false);
    (void)xpt_transfer(CMD_READ_X);
}

/**
  * @brief  Kiểm tra nhanh chân PENIRQ (tích cực mức thấp khi có lực chạm).
  * @retval true nếu đang chạm màn hình.
  */
bool XPT2046_IsPressed(void)
{
    return HAL_GPIO_ReadPin(XPT2046_IRQ_PORT, XPT2046_IRQ_PIN) == GPIO_PIN_RESET;
}

/**
  * @brief  Đọc tọa độ ADC thô (12-bit) đã qua lọc nhiễu.
  * @param  raw_x, raw_y: Con trỏ nhận giá trị thô (có thể NULL).
  * @retval true nếu đọc thành công và ổn định.
  */
bool XPT2046_ReadRaw(uint16_t *raw_x, uint16_t *raw_y)
{
    uint16_t xs[SAMPLES];
    uint16_t ys[SAMPLES];

    if (!XPT2046_IsPressed()) {
        return false;
    }

    /* Bỏ mẫu đầu tiên ngay sau khi đánh thức từ chế độ Power-Down */
    (void)xpt_transfer(CMD_READ_X);

    for (uint8_t i = 0u; i < SAMPLES; i++) {
        xs[i] = xpt_transfer(CMD_READ_X);
        ys[i] = xpt_transfer(CMD_READ_Y);
    }

    if (!XPT2046_IsPressed()) {
        return false;
    }

    uint16_t fx, fy;
    if (!filter_samples(xs, &fx) || !filter_samples(ys, &fy)) {
        return false;
    }

    if (raw_x != NULL) { *raw_x = fx; }
    if (raw_y != NULL) { *raw_y = fy; }
    return true;
}

/**
  * @brief  Đọc tọa độ màn hình (pixel) đã áp dụng ma trận hiệu chuẩn.
  * @param  x, y: Con trỏ nhận tọa độ pixel.
  * @retval true nếu đã có hiệu chuẩn và đọc chạm hợp lệ.
  */
bool XPT2046_Read(int16_t *x, int16_t *y)
{
    uint16_t rx, ry;

    if (!s_has_cal || !XPT2046_ReadRaw(&rx, &ry)) {
        return false;
    }
    XPT2046_Transform(&s_cal, rx, ry, x, y);
    return true;
}

/* ============================================================================
 * KHỐI 5: PUBLIC API - HIỆU CHUẨN & BIẾN ĐỔI TỌA ĐỘ
 * ============================================================================ */

void XPT2046_SetCalibration(const xpt2046_cal_t *cal)
{
    if (cal != NULL) {
        s_cal     = *cal;
        s_has_cal = true;
    }
}

bool XPT2046_GetCalibration(xpt2046_cal_t *cal)
{
    if (!s_has_cal || cal == NULL) {
        return false;
    }
    *cal = s_cal;
    return true;
}

bool XPT2046_HasCalibration(void)
{
    return s_has_cal;
}

void XPT2046_Transform(const xpt2046_cal_t *cal, uint16_t raw_x, uint16_t raw_y, int16_t *x, int16_t *y)
{
    const float rx = (float)raw_x;
    const float ry = (float)raw_y;

    if (x != NULL) { *x = round_to_i16(cal->a * rx + cal->b * ry + cal->c); }
    if (y != NULL) { *y = round_to_i16(cal->d * rx + cal->e * ry + cal->f); }
}

/**
  * @brief  Tính ma trận hiệu chuẩn Affine từ 4 điểm chạm bằng bình phương tối thiểu.
  * @param  raw:          Tọa độ ADC thô của 4 điểm chạm.
  * @param  screen:       Tọa độ pixel đích tương ứng của 4 điểm.
  * @param  out:          Struct nhận 6 hệ số Affine (a..f).
  * @param  max_error_px: Sai số lớn nhất theo pixel giữa 4 điểm (có thể NULL).
  * @retval true nếu hệ phương trình giải được, false nếu điểm chạm suy biến.
  */
bool XPT2046_ComputeCalibration(const uint16_t raw[4][2],
                                const int16_t screen[4][2],
                                xpt2046_cal_t *out,
                                float *max_error_px)
{
    if (raw == NULL || screen == NULL || out == NULL) {
        return false;
    }

    /* 1. Tính tâm cụm điểm thô để chuẩn hóa về gần 0 (tránh mất chính xác số học) */
    double mx = 0.0, my = 0.0;
    for (int i = 0; i < 4; i++) {
        mx += raw[i][0];
        my += raw[i][1];
    }
    mx /= 4.0;
    my /= 4.0;

    /* 2. Lập hệ phương trình chuẩn (Normal Equations) */
    double suu = 0.0, suv = 0.0, svv = 0.0, su = 0.0, sv = 0.0;
    double tux = 0.0, tvx = 0.0, tx = 0.0;
    double tuy = 0.0, tvy = 0.0, ty = 0.0;

    for (int i = 0; i < 4; i++) {
        const double u = ((double)raw[i][0] - mx) / 1000.0;
        const double v = ((double)raw[i][1] - my) / 1000.0;
        const double X = screen[i][0];
        const double Y = screen[i][1];

        suu += u * u;  suv += u * v;  svv += v * v;  su += u;  sv += v;
        tux += u * X;  tvx += v * X;  tx += X;
        tuy += u * Y;  tvy += v * Y;  ty += Y;
    }

    const double m[3][3]  = { { suu, suv, su }, { suv, svv, sv }, { su, sv, 4.0 } };
    const double rhs_x[3] = { tux, tvx, tx };
    const double rhs_y[3] = { tuy, tvy, ty };
    double px[3], py[3];

    if (!solve3(m, rhs_x, px) || !solve3(m, rhs_y, py)) {
        return false;
    }

    /* 3. Quy đổi hệ số về lại đơn vị tọa độ thô */
    const double a = px[0] / 1000.0;
    const double b = px[1] / 1000.0;
    const double c = px[2] - a * mx - b * my;
    const double d = py[0] / 1000.0;
    const double e = py[1] / 1000.0;
    const double f = py[2] - d * mx - e * my;

    out->a = (float)a;  out->b = (float)b;  out->c = (float)c;
    out->d = (float)d;  out->e = (float)e;  out->f = (float)f;

    /* 4. Đánh giá sai số tối đa trên 4 điểm mẫu */
    if (max_error_px != NULL) {
        float worst = 0.0f;
        for (int i = 0; i < 4; i++) {
            int16_t x, y;
            XPT2046_Transform(out, raw[i][0], raw[i][1], &x, &y);
            float ex = (float)(x - screen[i][0]);
            float ey = (float)(y - screen[i][1]);
            if (ex < 0.0f) { ex = -ex; }
            if (ey < 0.0f) { ey = -ey; }
            if (ex > worst) { worst = ex; }
            if (ey > worst) { worst = ey; }
        }
        *max_error_px = worst;
    }
    return true;
}