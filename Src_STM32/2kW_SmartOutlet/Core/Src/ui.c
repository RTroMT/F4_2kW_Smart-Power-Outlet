/**
  ******************************************************************************
  * @file           : ui.c
  * @brief          : Giao diện người dùng ILI9341 + XPT2046 cho Ổ cắm thông minh 2kW
  *                   (Bản chữ lớn tương phản cao cho người mắt yếu - 320x240 Landscape)
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "ui.h"
#include "ili9341.h"
#include "xpt2046.h"
#include "flash_store.h"

#include <stdio.h>
#include <string.h>

/* Private define ------------------------------------------------------------*/

/* --- 1. Kích thước màn hình & Bố cục chung (320 x 240 Landscape) --- */
#define SCREEN_W              320
#define SCREEN_H              240
#define TAB_H                 28      /* Thanh tab trên cùng cao, chữ scale 2 dễ chạm */
#define FOOT_Y                216     /* Thanh trạng thái dưới cùng */
#define FOOT_H                24
#define CONTENT_Y             30      /* Vùng nội dung: CONTENT_Y .. FOOT_Y - 1 (cao 186 px) */
#define FIELD_MAX             12      /* Số ký tự tối đa của 1 trường văn bản vi phân */

/* --- 2. Thông số Meter Gauge Lớn (Trang MONITOR - Cột trái: Công suất W) --- */
#define GAUGE_R_OUT           68      /* Bán kính ngoài vòng cung */
#define GAUGE_R_IN            58      /* Bán kính trong vòng cung (dày 10 px rất rõ) */
#define GAUGE_R_TICK          51      /* Bán kính đầu trong của vạch chia */
#define GAUGE_R_NEEDLE        47      /* Chiều dài kim (cách vạch chia 4 px cho kim dày 3 px) */
#define GAUGE_HUB_R           5       /* Bán kính tâm trục kim */
#define GAUGE_CY_OFFSET       96      /* Tâm trục Y tính từ mép trên panel trái */
#define GAUGE_MAX_POWER       2000.0f /* Dải đo tối đa: 0 .. 2000 W */

/* --- 3. Cảm ứng & Cử chỉ --- */
#define TOUCH_POLL_MS         8u      /* Chu kỳ đọc cảm ứng tối thiểu (ms) */
#define TOUCH_RELEASE_MISSES  3u      /* Số lần đọc trống liên tiếp để xác nhận nhấc tay */
#define TAP_SLOP_PX           16      /* Sai lệch di chuyển tối đa vẫn tính là chạm (tap) */
#define SWIPE_MIN_PX          56      /* Quãng đường vuốt ngang tối thiểu để chuyển tab */
#define REPEAT_DELAY_MS       450u    /* Độ trễ trước khi tự lặp nút +/- */
#define REPEAT_PERIOD_MS      120u    /* Chu kỳ tự lặp nút +/- */

/* --- 4. Hiệu chuẩn cảm ứng & Lưu Flash --- */
#define CAL_INSET             24
#define CAL_SAMPLES           10u
#define CAL_JITTER_RAW        80
#define CAL_MAX_ERROR_PX      10.0f
#define CAL_ERROR_SHOW_MS     1800u
#define SETTINGS_MAGIC        0x32544553UL /* "SET2" */

/* Bảo vệ tuổi thọ Flash: chỉ tự động ghi khi tăng >= 0.05 kWh VÀ cách lần ghi trước >= 5 phút */
#define ENERGY_SAVE_DELTA_KWH   0.05f
#define ENERGY_SAVE_MIN_MS      3000u

/* --- 5. Thông số Bộ hẹn giờ (Trang TIMER) --- */
#define TIMER_MIN_S           60u
#define TIMER_MAX_S           (99u * 60u)
#define TIMER_DEFAULT_S       (10u * 60u)
#define TBAR_X                11
#define TBAR_Y                106
#define TBAR_SEGS             30
#define TBAR_SEG_W            8
#define TBAR_SEG_PITCH        10
#define TBAR_SEG_H            12

/* --- 6. Bảng màu Tương Phản Cao (High-Contrast Dark cho mắt yếu) --- */
#define C_BG                  ILI9341_RGB(0, 0, 0)         /* Đen sâu tối đa độ tương phản */
#define C_PANEL               ILI9341_RGB(14, 20, 34)      /* Nền thẻ tối sạch */
#define C_PANEL_HI            ILI9341_RGB(24, 42, 72)      /* Nền tab đang chọn */
#define C_WHITE               ILI9341_RGB(255, 255, 255)   /* Trắng tinh cho số chính & kim */
#define C_CYAN                ILI9341_RGB(60, 240, 255)    /* Xanh ngọc sáng (Voltage / Info) */
#define C_CYAN_DIM            ILI9341_RGB(20, 110, 140)
#define C_YELLOW              ILI9341_RGB(255, 230, 50)    /* Vàng sáng (Current / Cảnh báo) */
#define C_GREEN               ILI9341_RGB(50, 255, 110)    /* Xanh lá sáng (Power / ON) */
#define C_AMBER               ILI9341_RGB(255, 175, 20)    /* Cam sáng (Tải cao / Energy) */
#define C_RED                 ILI9341_RGB(255, 65, 65)     /* Đỏ tươi (Quá tải / OFF / Lỗi) */
#define C_TEXT                ILI9341_RGB(240, 248, 255)   /* Chữ phụ sáng rõ */
#define C_TEXT_DIM            ILI9341_RGB(145, 165, 190)   /* Nhãn phụ (vẫn đủ sáng để đọc) */

/* Private typedef -----------------------------------------------------------*/

typedef struct {
    int16_t x, y, w, h;
} rect_t;

typedef enum {
    MODE_RUN = 0,
    MODE_CAL
} ui_mode_t;

typedef enum {
    CAL_WAIT_TOUCH = 0,
    CAL_WAIT_RELEASE,
    CAL_VERIFY,
    CAL_ERROR
} cal_phase_t;

typedef enum {
    TOUCH_NONE = 0,
    TOUCH_DOWN,
    TOUCH_MOVE,
    TOUCH_UP
} touch_event_t;

/* Trường văn bản lưu nội dung cũ để chỉ vẽ lại ký tự thay đổi */
typedef struct {
    char     text[FIELD_MAX + 1];
    uint16_t fg;
} field_t;

/* Cấu trúc lưu cấu hình xoay màn hình & hiệu chuẩn vào Flash */
typedef struct {
    uint32_t      magic;
    uint8_t       rotation;
    uint8_t       pad[3];
    xpt2046_cal_t cal;
    float         energy_kwh;
} ui_settings_t;

/* Private variables ---------------------------------------------------------*/

/* --- Trạng thái tổng quát --- */
static ui_hooks_t s_hooks;
static ui_mode_t  s_mode        = MODE_RUN;
static ui_page_t  s_page        = UI_PAGE_MONITOR;
static bool       s_request_cal = false;
static bool       s_save_failed = false;

/* --- Dữ liệu đo & Trạng thái ngõ ra từ Application --- */
static ui_meas_t  s_meas;
static bool       s_meas_dirty   = true;
static bool       s_output_on    = false;
static bool       s_output_dirty = true;

/* --- Các trường văn bản vi phân --- */
static field_t    f_v, f_i, f_p, f_pf, f_kwh;  /* Trang MONITOR */
static field_t    f_load;                      /* Trang SSR     */
static field_t    f_timer;                     /* Trang TIMER   */
static field_t    f_link, f_out;               /* Thanh Footer  */

/* --- Trạng thái vẽ gần nhất của các widget động --- */
static int16_t    s_gauge_deg    = -1;         /* Góc kim đã vẽ (0..180, -1 = chưa vẽ) */
static int8_t     s_switch_drawn = -1;         /* Nút SSR: 0 OFF, 1 ON, -1 chưa vẽ */
static int        s_timer_bar    = -1;
static int8_t     s_timer_btn    = -1;

/* --- Trạng thái bộ hẹn giờ --- */
static uint16_t   s_timer_set_s       = TIMER_DEFAULT_S;
static uint16_t   s_timer_remaining_s = 0u;
static bool       s_timer_running     = false;
static uint32_t   s_timer_end_ms      = 0u;
static bool       s_timer_dirty       = true;

/* --- Trạng thái cảm ứng & cử chỉ --- */
static struct {
    bool     down;
    uint8_t  misses;
    int16_t  x, y;
    uint32_t last_poll_ms;
} s_touch;

static struct {
    int16_t  x0, y0;
    bool     swiped;
    bool     moved;
    bool     consumed;
    int8_t   repeat_idx;
    uint32_t next_repeat_ms;
} s_gest;

/* --- Trạng thái hiệu chuẩn cảm ứng --- */
static struct {
    cal_phase_t   phase;
    uint8_t       step;
    uint8_t       n;
    uint32_t      sum_x, sum_y;
    uint16_t      first_x, first_y;
    uint8_t       release_count;
    uint16_t      raw[4][2];
    int16_t       scr[4][2];
    xpt2046_cal_t result;
    uint32_t      error_since_ms;
} s_cal;

/* Thêm biến nội bộ theo dõi trạng thái NVM */
static ui_settings_t s_settings;
static bool          s_settings_valid      = false;
static float         s_saved_energy_kwh    = 0.0f;
static uint32_t      s_last_energy_save_ms = 0u;

/* --- Bảng tra sin(0°..90°) nhân 1024 (bước 10°) --- */
static const int16_t k_sin_q10[10] = {
    0, 178, 350, 512, 658, 784, 887, 962, 1008, 1024
};

/* --- Tọa độ cố định các khối giao diện (Trang MONITOR: 1 Gauge lớn + 3 thẻ số lớn) --- */
static const rect_t k_gauge_box    = {   4,  32, 164, 180 }; /* Trái: Meter Gauge Công suất (W) + PF */
static const rect_t k_cards[3]     = {
    { 172,  32, 144,  57 },  /* Phải 0: VOLTAGE (V)    */
    { 172,  93, 144,  57 },  /* Phải 1: CURRENT (A)    */
    { 172, 154, 144,  58 },  /* Phải 2: ENERGY  (kWh)  */
};

/* --- Tọa độ các nút bấm to cho trang SSR, TIMER, SETUP & CALIBRATION --- */
static const rect_t k_switch_btn   = {  40,  62, 240, 104 };
static const rect_t k_timer_adj[4] = {
    {  10, 124,  70, 32 }, {  86, 124,  70, 32 },
    { 164, 124,  70, 32 }, { 240, 124,  70, 32 },
};
static const rect_t k_timer_start  = {  40, 164, 240,  42 };
static const rect_t k_setup_recal  = {  16,  68, 288,  52 };
static const rect_t k_setup_flip   = {  16, 134, 288,  52 };
static const rect_t k_verify_retry = {  16, 176, 134,  46 };
static const rect_t k_verify_save  = { 170, 176, 134,  46 };

static const char *const k_tab_names[UI_PAGE_COUNT] = { "MON", "SSR", "TMR", "SET" };
static const int16_t     k_timer_delta_s[4]         = { -300, -60, 60, 300 };
static const char *const k_timer_adj_label[4]       = { "-5", "-1", "+1", "+5" };

/* Private function prototypes -----------------------------------------------*/

/* --- Khối 1: Tiện ích đồ họa, hình học & trường văn bản vi phân --- */
static void     fill(int x, int y, int w, int h, uint16_t c);
static void     hline(int x, int y, int w, uint16_t c);
static void     vline(int x, int y, int h, uint16_t c);
static void     line(int x0, int y0, int x1, int y1, uint16_t c);
static void     text(int x, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale);
static void     text_center(int cx, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale);
static void     text_right(int right_x, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale);
static bool     rect_hit(const rect_t *r, int x, int y);
static int      clamp_i(int v, int lo, int hi);
static int      abs_i(int v);
static void     field_reset(field_t *f);
static void     field_draw(field_t *f, int x, int y, const char *str, uint8_t width,
                           uint16_t fg, uint16_t bg, uint8_t scale, bool center);
static void     draw_outline(int x, int y, int w, int h, int cut, uint16_t color);
static void     fill_chamfer(int x, int y, int w, int h, int cut, uint16_t color);
static void     draw_panel(int x, int y, int w, int h, int cut, uint16_t fill_color, uint16_t line_color);
static void     draw_button(const rect_t *r, const char *label, uint16_t color,
                            bool enabled, bool highlight, uint8_t scale);

/* --- Khối 2: Meter Gauge Lớn (Vòng cung 180°, vạch chia & kim dày 3 px) --- */
static int16_t  sin_q10(int deg);
static int16_t  cos_q10(int deg);
static void     gauge_point(int cx, int cy, int r, int deg, int *px, int *py);
static uint16_t gauge_arc_color(int deg);
static void     draw_needle_thick(int cx, int cy, int nx, int ny, uint16_t col);
static void     draw_power_gauge_static(void);
static void     update_power_gauge_needle(float power_w, bool ok, uint16_t hub_col);

/* --- Khối 3: Định dạng số cố định dấu phẩy (không cần _printf_float) --- */
static uint32_t scaled(float value, float factor);
static void     fmt_voltage(char *b, size_t n, float v, bool ok);
static void     fmt_current(char *b, size_t n, float a, bool ok);
static void     fmt_power(char *b, size_t n, float w, bool ok);
static void     fmt_pf(char *b, size_t n, float pf, bool ok);
static void     fmt_energy(char *b, size_t n, float kwh, bool ok);

/* --- Khối 4: Logic điều khiển ngõ ra SSR & Bộ hẹn giờ --- */
static void     set_output(bool on);
static void     timer_adjust(int delta_s);
static void     timer_toggle(uint32_t now);
static void     timer_tick(uint32_t now);

/* --- Khối 5: Khung giao diện chung (Tab Bar & Footer) --- */
static void     draw_tabs(void);
static void     draw_page_dots(void);
static void     draw_footer(void);
static void     update_footer(void);

/* --- Khối 6: Vẽ & Cập nhật từng trang (MONITOR, SSR, TIMER, SETUP) --- */
static void     draw_monitor_static(void);
static void     update_monitor(void);
static void     draw_switch_toggle(void);
static void     draw_ssr_static(void);
static void     update_ssr(void);
static void     draw_timer_bar_segment(int i, bool lit);
static void     update_timer_bar(int level);
static void     draw_timer_buttons(void);
static void     draw_timer_static(void);
static void     update_timer(void);
static void     draw_setup_static(void);
static void     draw_page_static(void);
static void     update_dynamic(void);
static void     draw_all(void);
static void     go_page(int page);

/* --- Khối 7: Xử lý cảm ứng & cử chỉ --- */
static touch_event_t touch_poll(uint32_t now, int16_t *x, int16_t *y);
static void          handle_tap(int x, int y, uint32_t now);
static void          gesture_down(int x, int y, uint32_t now);
static void          gesture_move(int x, int y, uint32_t now);
static void          gesture_up(uint32_t now);
static void          handle_touch(uint32_t now);

/* --- Khối 8: Máy trạng thái hiệu chuẩn cảm ứng --- */
static void     cal_target(uint8_t step, int *x, int *y);
static void     cal_draw_target(uint8_t step, uint16_t color);
static void     cal_draw_step(void);
static void     cal_reset_samples(void);
static void     cal_start(void);
static void     cal_draw_verify(void);
static void     cal_finish(uint32_t now);
static void     cal_save_and_exit(void);
static void     cal_task(uint32_t now);

/* ============================================================================
 * KHỐI 1: TIỆN ÍCH ĐỒ HỌA, HÌNH HỌC & TRƯỜNG VĂN BẢN VI PHÂN
 * ============================================================================ */

static void fill(int x, int y, int w, int h, uint16_t c)
{
    ILI9341_FillRect((int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, c);
}

static void hline(int x, int y, int w, uint16_t c) { fill(x, y, w, 1, c); }
static void vline(int x, int y, int h, uint16_t c) { fill(x, y, 1, h, c); }

static void line(int x0, int y0, int x1, int y1, uint16_t c)
{
    ILI9341_DrawLine((int16_t)x0, (int16_t)y0, (int16_t)x1, (int16_t)y1, c);
}

static void text(int x, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale)
{
    ILI9341_DrawString((int16_t)x, (int16_t)y, s, fg, bg, scale);
}

static void text_center(int cx, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale)
{
    text(cx - (int)ILI9341_TextWidth(s, scale) / 2, y, s, fg, bg, scale);
}

static void text_right(int right_x, int y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale)
{
    text(right_x - (int)ILI9341_TextWidth(s, scale), y, s, fg, bg, scale);
}

static bool rect_hit(const rect_t *r, int x, int y)
{
    return x >= r->x && x < (r->x + r->w) && y >= r->y && y < (r->y + r->h);
}

static int clamp_i(int v, int lo, int hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static int abs_i(int v)
{
    return (v < 0) ? -v : v;
}

static void field_reset(field_t *f)
{
    memset(f, 0, sizeof(*f));
}

/**
  * @brief  Vẽ chuỗi độ rộng cố định; chỉ vẽ lại những ký tự thay đổi để không nhấp nháy.
  * @param  center: true = căn giữa chuỗi trong `width` ký tự, false = căn trái.
  */
static void field_draw(field_t *f, int x, int y, const char *str, uint8_t width,
                       uint16_t fg, uint16_t bg, uint8_t scale, bool center)
{
    char padded[FIELD_MAX + 1];
    size_t len = strlen(str);

    if (width > FIELD_MAX) {
        width = FIELD_MAX;
    }
    if (len > width) {
        len = width;
    }

    const uint8_t pad_left = center ? (uint8_t)((width - len) / 2u) : 0u;
    for (uint8_t i = 0u; i < width; i++) {
        if (i >= pad_left && (i - pad_left) < len) {
            padded[i] = str[i - pad_left];
        } else {
            padded[i] = ' ';
        }
    }
    padded[width] = '\0';

    const bool recolour = (f->fg != fg);
    for (uint8_t i = 0u; i < width; i++) {
        if (recolour || f->text[i] != padded[i]) {
            ILI9341_DrawChar((int16_t)(x + i * ILI9341_CHAR_W * scale), (int16_t)y,
                             padded[i], fg, bg, scale);
        }
    }
    memcpy(f->text, padded, (size_t)width + 1u);
    f->fg = fg;
}

static void draw_outline(int x, int y, int w, int h, int cut, uint16_t color)
{
    const int r = x + w - 1;
    const int b = y + h - 1;

    hline(x + cut, y, w - cut, color);
    vline(r, y, h - cut, color);
    line(r, b - cut, r - cut, b, color);
    hline(x, b, w - cut, color);
    vline(x, y + cut, h - cut, color);
    line(x, y + cut, x + cut, y, color);
}

static void fill_chamfer(int x, int y, int w, int h, int cut, uint16_t color)
{
    for (int i = 0; i < cut; i++) {
        fill(x + cut - i, y + i,           w - (cut - i), 1, color);
        fill(x,           y + h - cut + i, w - (i + 1),   1, color);
    }
    fill(x, y + cut, w, h - 2 * cut, color);
}

static void draw_panel(int x, int y, int w, int h, int cut, uint16_t fill_color, uint16_t line_color)
{
    fill_chamfer(x, y, w, h, cut, fill_color);
    draw_outline(x, y, w, h, cut, line_color);
    draw_outline(x + 1, y + 1, w - 2, h - 2, (cut > 1) ? cut - 1 : 0,
                 ILI9341_Blend(fill_color, line_color, 110));
}

static void draw_button(const rect_t *r, const char *label, uint16_t color,
                        bool enabled, bool highlight, uint8_t scale)
{
    const uint16_t line_color = enabled ? color : C_TEXT_DIM;
    const uint16_t fill_color = (enabled && highlight) ? ILI9341_Blend(C_PANEL, color, 65) : C_PANEL;
    const uint16_t text_color = enabled ? C_WHITE : C_TEXT_DIM;

    draw_panel(r->x, r->y, r->w, r->h, 6, fill_color, line_color);
    text_center(r->x + r->w / 2, r->y + (r->h - 7 * scale) / 2, label, text_color, fill_color, scale);
}

/* ============================================================================
 * KHỐI 2: METER GAUGE LỚN (VÒNG CUNG 180°, VẠCH CHIA & KIM DÀY 3 PX)
 * ============================================================================ */

static int16_t sin_q10(int deg)
{
    deg = clamp_i(deg, 0, 180);
    if (deg > 90) {
        deg = 180 - deg;
    }
    const int idx = deg / 10;
    const int rem = deg % 10;
    if (idx >= 9) {
        return k_sin_q10[9];
    }
    return (int16_t)(k_sin_q10[idx] + ((k_sin_q10[idx + 1] - k_sin_q10[idx]) * rem) / 10);
}

static int16_t cos_q10(int deg)
{
    deg = clamp_i(deg, 0, 180);
    if (deg <= 90) {
        return sin_q10(90 - deg);
    }
    return (int16_t)(-sin_q10(deg - 90));
}

static void gauge_point(int cx, int cy, int r, int deg, int *px, int *py)
{
    *px = cx + (r * (int)cos_q10(deg)) / 1024;
    *py = cy - (r * (int)sin_q10(deg)) / 1024;
}

static uint16_t gauge_arc_color(int deg)
{
    const int pct = ((180 - deg) * 100) / 180;
    if (pct > 85) return C_RED;
    if (pct > 60) return C_AMBER;
    return C_GREEN;
}

/**
  * @brief  Vẽ kim dày 3 px (vẽ lặp chính xác khi xóa bằng C_PANEL để không sót pixel).
  */
static void draw_needle_thick(int cx, int cy, int nx, int ny, uint16_t col)
{
    line(cx, cy, nx, ny, col);
    if (abs_i(nx - cx) >= abs_i(ny - cy)) {
        line(cx, cy - 1, nx, ny - 1, col);
        line(cx, cy + 1, nx, ny + 1, col);
    } else {
        line(cx - 1, cy, nx - 1, ny, col);
        line(cx + 1, cy, nx + 1, ny, col);
    }
}

/**
  * @brief  Vẽ phần tĩnh của Đồng hồ kim Công suất lớn (cột trái trang MONITOR).
  */
static void draw_power_gauge_static(void)
{
    const rect_t *r  = &k_gauge_box;
    const int     cx = r->x + r->w / 2;
    const int     cy = r->y + GAUGE_CY_OFFSET;

    draw_panel(r->x, r->y, r->w, r->h, 8, C_PANEL, C_GREEN);

    /* Tiêu đề & đơn vị cỡ scale 2 dễ đọc */
    text(r->x + 10, r->y + 6, "POWER", C_TEXT, C_PANEL, 2);
    text_right(r->x + r->w - 10, r->y + 6, "W", C_GREEN, C_PANEL, 2);

    /* Vòng cung 180° dày 10 px */
    for (int deg = 180; deg > 0; deg -= 5) {
        const uint16_t col = gauge_arc_color(deg);
        for (int rad = GAUGE_R_IN; rad <= GAUGE_R_OUT; rad++) {
            int x0, y0, x1, y1;
            gauge_point(cx, cy, rad, deg,     &x0, &y0);
            gauge_point(cx, cy, rad, deg - 5, &x1, &y1);
            line(x0, y0, x1, y1, col);
        }
    }

    /* 5 vạch chia chính tại 0%, 25%, 50%, 75%, 100% */
    for (int deg = 180; deg >= 0; deg -= 45) {
        int x0, y0, x1, y1;
        gauge_point(cx, cy, GAUGE_R_TICK, deg, &x0, &y0);
        gauge_point(cx, cy, GAUGE_R_IN,   deg, &x1, &y1);
        line(x0, y0, x1, y1, C_WHITE);
    }

    ILI9341_FillCircle((int16_t)cx, (int16_t)cy, GAUGE_HUB_R, C_GREEN);

    /* Khu vực PF ở đáy panel trái */
    hline(r->x + 12, r->y + 146, r->w - 24, ILI9341_Blend(C_PANEL, C_GREEN, 100));
    text(r->x + 14, r->y + 155, "PF", C_GREEN, C_PANEL, 2);

    s_gauge_deg = -1;
}

static void update_power_gauge_needle(float power_w, bool ok, uint16_t hub_col)
{
    const rect_t *r  = &k_gauge_box;
    const int     cx = r->x + r->w / 2;
    const int     cy = r->y + GAUGE_CY_OFFSET;

    int new_deg = 180;
    if (ok) {
        float ratio = power_w / GAUGE_MAX_POWER;
        if (ratio < 0.0f) ratio = 0.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        new_deg = 180 - (int)(ratio * 180.0f + 0.5f);
    }

    if (new_deg == s_gauge_deg) {
        return;
    }

    /* 1. Xóa kim cũ bằng màu nền panel */
    if (s_gauge_deg >= 0) {
        int ox, oy;
        gauge_point(cx, cy, GAUGE_R_NEEDLE, s_gauge_deg, &ox, &oy);
        draw_needle_thick(cx, cy, ox, oy, C_PANEL);
    }

    /* 2. Vẽ kim mới dày 3 px màu trắng sáng & tô lại tâm trục */
    int nx, ny;
    gauge_point(cx, cy, GAUGE_R_NEEDLE, new_deg, &nx, &ny);
    draw_needle_thick(cx, cy, nx, ny, ok ? C_WHITE : C_TEXT_DIM);
    ILI9341_FillCircle((int16_t)cx, (int16_t)cy, GAUGE_HUB_R, ok ? hub_col : C_TEXT_DIM);

    s_gauge_deg = (int16_t)new_deg;
}

/* ============================================================================
 * KHỐI 3: ĐỊNH DẠNG SỐ CỐ ĐỊNH DẤU PHẨY (KHÔNG CẦN _printf_float)
 * ============================================================================ */

static uint32_t scaled(float value, float factor)
{
    if (value < 0.0f) {
        value = 0.0f;
    }
    return (uint32_t)(value * factor + 0.5f);
}

static void fmt_voltage(char *b, size_t n, float v, bool ok)
{
    if (!ok) { (void)snprintf(b, n, "---.-"); return; }
    const uint32_t t = scaled(v, 10.0f);
    (void)snprintf(b, n, "%lu.%lu", (unsigned long)(t / 10u), (unsigned long)(t % 10u));
}

static void fmt_current(char *b, size_t n, float a, bool ok)
{
    if (!ok) { (void)snprintf(b, n, "-.--"); return; }
    if (a < 10.0f) {
        const uint32_t t = scaled(a, 100.0f);
        (void)snprintf(b, n, "%lu.%02lu", (unsigned long)(t / 100u), (unsigned long)(t % 100u));
    } else {
        const uint32_t t = scaled(a, 10.0f);
        (void)snprintf(b, n, "%lu.%lu", (unsigned long)(t / 10u), (unsigned long)(t % 10u));
    }
}

static void fmt_power(char *b, size_t n, float w, bool ok)
{
    if (!ok) { (void)snprintf(b, n, "----.-"); return; }
    const uint32_t t = scaled(w, 10.0f);
    (void)snprintf(b, n, "%lu.%lu", (unsigned long)(t / 10u), (unsigned long)(t % 10u));
}

static void fmt_pf(char *b, size_t n, float pf, bool ok)
{
    if (!ok) { (void)snprintf(b, n, "-.--"); return; }
    const uint32_t t = scaled(pf, 100.0f);
    (void)snprintf(b, n, "%lu.%02lu", (unsigned long)(t / 100u), (unsigned long)(t % 100u));
}

static void fmt_energy(char *b, size_t n, float kwh, bool ok)
{
    if (!ok) { (void)snprintf(b, n, "-.--"); return; }
    if (kwh < 10.0f) {
        const uint32_t t = scaled(kwh, 100.0f);
        (void)snprintf(b, n, "%lu.%02lu", (unsigned long)(t / 100u), (unsigned long)(t % 100u));
    } else if (kwh < 100.0f) {
        const uint32_t t = scaled(kwh, 10.0f);
        (void)snprintf(b, n, "%lu.%lu", (unsigned long)(t / 10u), (unsigned long)(t % 10u));
    } else {
        (void)snprintf(b, n, "%lu", (unsigned long)scaled(kwh, 1.0f));
    }
}

/* ============================================================================
 * KHỐI 4: LOGIC ĐIỀU KHIỂN NGÕ RA SSR & BỘ HẸN GIỜ
 * ============================================================================ */
static void energy_save_to_nvm(float kwh, uint32_t now)
{
    if (!s_settings_valid) {
        return;
    }
    if (kwh < 0.0f) {
        kwh = 0.0f;
    }

    s_settings.magic      = SETTINGS_MAGIC;
    s_settings.rotation   = (uint8_t)ILI9341_GetRotation();
    s_settings.energy_kwh = kwh;

    if (FlashStore_Write(&s_settings, (uint32_t)sizeof(s_settings))) {
        s_saved_energy_kwh    = kwh;
        s_last_energy_save_ms = now;
        s_save_failed         = false;
    } else {
        s_save_failed = true;
    }
}

static void set_output(bool on)
{
    if (s_output_on == on) {
        return;
    }
    s_output_on    = on;
    s_output_dirty = true;
    s_timer_dirty  = true;

    if (!on && s_timer_running) {
        s_timer_running = false;
    }
    if (s_hooks.set_output != NULL) {
        s_hooks.set_output(on);
    }

    /* Khi người dùng tắt tải, tranh thủ lưu ngay nếu số kWh đã tăng >= 0.01 */
    if (!on && s_settings_valid && (s_meas.energy_kwh - s_saved_energy_kwh) >= 0.01f) {
        energy_save_to_nvm(s_meas.energy_kwh, HAL_GetTick());
    }
}

static void timer_adjust(int delta_s)
{
    if (s_timer_running) {
        return;
    }
    s_timer_set_s = (uint16_t)clamp_i((int)s_timer_set_s + delta_s, (int)TIMER_MIN_S, (int)TIMER_MAX_S);
    s_timer_dirty = true;
}

static void timer_toggle(uint32_t now)
{
    if (s_timer_running) {
        s_timer_running = false;
    } else if (s_output_on) {
        s_timer_running     = true;
        s_timer_end_ms      = now + (uint32_t)s_timer_set_s * 1000u;
        s_timer_remaining_s = s_timer_set_s;
    }
    s_timer_dirty = true;
}

static void timer_tick(uint32_t now)
{
    if (!s_timer_running) {
        return;
    }

    const int32_t left_ms = (int32_t)(s_timer_end_ms - now);
    if (left_ms <= 0) {
        s_timer_running     = false;
        s_timer_remaining_s = 0u;
        s_timer_dirty       = true;
        set_output(false);
        return;
    }

    const uint16_t left_s = (uint16_t)((left_ms + 999) / 1000);
    if (left_s != s_timer_remaining_s) {
        s_timer_remaining_s = left_s;
        s_timer_dirty       = true;
    }
}

/* ============================================================================
 * KHỐI 5: KHUNG GIAO DIỆN CHUNG (TAB BAR & FOOTER - CHỮ SCALE 2 RÕ NÉT)
 * ============================================================================ */

static void draw_tabs(void)
{
    const int tab_w = SCREEN_W / UI_PAGE_COUNT;

    for (int i = 0; i < UI_PAGE_COUNT; i++) {
        const bool     active = (i == (int)s_page);
        const int      x      = i * tab_w;
        const uint16_t bg     = active ? C_PANEL_HI : C_BG;

        fill(x, 0, tab_w, TAB_H, bg);
        text_center(x + tab_w / 2, 6, k_tab_names[i], active ? C_WHITE : C_TEXT_DIM, bg, 2);
        if (active) {
            fill(x, TAB_H - 4, tab_w, 4, C_CYAN);
        }
    }
    fill(0, TAB_H, SCREEN_W, 2, C_CYAN_DIM);
}

static void draw_page_dots(void)
{
    for (int i = 0; i < UI_PAGE_COUNT; i++) {
        const int x = SCREEN_W - 10 - (UI_PAGE_COUNT * 15 - 5) + i * 15;
        const int y = FOOT_Y + 7;
        if (i == (int)s_page) {
            fill(x, y, 10, 10, C_CYAN);
        } else {
            fill(x, y, 10, 10, C_BG);
            ILI9341_DrawRect((int16_t)x, (int16_t)y, 10, 10, C_TEXT_DIM);
        }
    }
}

static void draw_footer(void)
{
    fill(0, FOOT_Y, SCREEN_W, FOOT_H, C_BG);
    fill(0, FOOT_Y, SCREEN_W, 2, C_CYAN_DIM);
    draw_page_dots();
    field_reset(&f_link);
    field_reset(&f_out);
}

static void update_footer(void)
{
    const int y = FOOT_Y + 5;

    field_draw(&f_link, 8, y, s_meas.link_ok ? "LINK OK" : "NO DATA", 7,
               s_meas.link_ok ? C_GREEN : C_RED, C_BG, 2, false);

    if (s_save_failed) {
        field_draw(&f_out, 114, y, "NO SAVE", 7, C_AMBER, C_BG, 2, false);
    } else {
        field_draw(&f_out, 114, y, s_output_on ? "OUT ON" : "OUT OFF", 7,
                   s_output_on ? C_GREEN : C_RED, C_BG, 2, false);
    }
}

/* ============================================================================
 * KHỐI 6: VẼ & CẬP NHẬT TỪNG TRANG (MONITOR, SSR, TIMER, SETUP)
 * ============================================================================ */

/**
  * @brief  Vẽ phần tĩnh trang MONITOR: 1 Gauge Công suất lớn (trái) + 3 thẻ số lớn (phải).
  */
static void draw_monitor_static(void)
{
    /* Cột trái: Đồng hồ kim Công suất (W) + PF */
    draw_power_gauge_static();

    /* Cột phải 0: VOLTAGE (V) */
    draw_panel(k_cards[0].x, k_cards[0].y, k_cards[0].w, k_cards[0].h, 6, C_PANEL, C_CYAN);
    text(k_cards[0].x + 8, k_cards[0].y + 5, "VOLT", C_TEXT_DIM, C_PANEL, 2);
    text_right(k_cards[0].x + k_cards[0].w - 8, k_cards[0].y + 5, "V", C_CYAN, C_PANEL, 2);

    /* Cột phải 1: CURRENT (A) */
    draw_panel(k_cards[1].x, k_cards[1].y, k_cards[1].w, k_cards[1].h, 6, C_PANEL, C_YELLOW);
    text(k_cards[1].x + 8, k_cards[1].y + 5, "AMP", C_TEXT_DIM, C_PANEL, 2);
    text_right(k_cards[1].x + k_cards[1].w - 8, k_cards[1].y + 5, "A", C_YELLOW, C_PANEL, 2);

    /* Cột phải 2: ENERGY (kWh) */
    draw_panel(k_cards[2].x, k_cards[2].y, k_cards[2].w, k_cards[2].h, 6, C_PANEL, C_AMBER);
    text(k_cards[2].x + 8, k_cards[2].y + 5, "ENERGY", C_TEXT_DIM, C_PANEL, 2);
    text_right(k_cards[2].x + k_cards[2].w - 8, k_cards[2].y + 5, "kWh", C_AMBER, C_PANEL, 2);

    field_reset(&f_v);
    field_reset(&f_i);
    field_reset(&f_p);
    field_reset(&f_pf);
    field_reset(&f_kwh);
}

/**
  * @brief  Cập nhật đồng hồ kim & giá trị số cỡ lớn trên trang MONITOR.
  */
static void update_monitor(void)
{
    char b[16];
    const bool     ok  = s_meas.link_ok;
    const uint16_t dim = C_TEXT_DIM;

    /* 1. Cột trái: Đồng hồ kim Công suất (W) + Số cực đại scale 4 + PF scale 2 */
    const float    load = s_meas.power / GAUGE_MAX_POWER;
    const uint16_t pcol = !ok ? dim : ((load > 0.85f) ? C_RED : ((load > 0.60f) ? C_AMBER : C_GREEN));

    update_power_gauge_needle(s_meas.power, ok, pcol);

    fmt_power(b, sizeof(b), s_meas.power, ok);
    field_draw(&f_p, k_gauge_box.x + 25, k_gauge_box.y + 108, b, 6, pcol, C_PANEL, 4, true);

    fmt_pf(b, sizeof(b), s_meas.pf, ok);
    field_draw(&f_pf, k_gauge_box.x + 92, k_gauge_box.y + 155, b, 5, ok ? C_WHITE : dim, C_PANEL, 2, false);

    /* 2. Cột phải 0: VOLTAGE (scale 3 - 18x21 px/chữ số) */
    fmt_voltage(b, sizeof(b), s_meas.voltage, ok);
    field_draw(&f_v, k_cards[0].x + 27, k_cards[0].y + 27, b, 5, ok ? C_CYAN : dim, C_PANEL, 3, true);

    /* 3. Cột phải 1: CURRENT (scale 3) */
    fmt_current(b, sizeof(b), s_meas.current, ok);
    field_draw(&f_i, k_cards[1].x + 27, k_cards[1].y + 27, b, 5, ok ? C_YELLOW : dim, C_PANEL, 3, true);

    /* 4. Cột phải 2: ENERGY kWh (scale 3) */
    fmt_energy(b, sizeof(b), s_meas.energy_kwh, ok);
    field_draw(&f_kwh, k_cards[2].x + 27, k_cards[2].y + 28, b, 5, ok ? C_WHITE : dim, C_PANEL, 3, true);
}

static void draw_switch_toggle(void)
{
    const rect_t  *r          = &k_switch_btn;
    const bool     on         = s_output_on;
    const uint16_t line_color = on ? C_GREEN : C_RED;
    const uint16_t fill_color = on ? ILI9341_Blend(C_PANEL, C_GREEN, 55)
                                   : ILI9341_Blend(C_PANEL, C_RED,   45);

    draw_panel(r->x, r->y, r->w, r->h, 14, fill_color, line_color);
    text_center(r->x + r->w / 2, r->y + (r->h - 42) / 2, on ? "ON" : "OFF", C_WHITE, fill_color, 6);
    s_switch_drawn = on ? 1 : 0;
}

static void draw_ssr_static(void)
{
    text_center(SCREEN_W / 2, 36, "SSR SWITCH", C_CYAN, C_BG, 2);
    draw_switch_toggle();
    field_reset(&f_load);
}

static void update_ssr(void)
{
    if (s_switch_drawn != (s_output_on ? 1 : 0)) {
        draw_switch_toggle();
    }

    char p[8], b[24];
    fmt_power(p, sizeof(p), s_meas.power, s_meas.link_ok);
    (void)snprintf(b, sizeof(b), "%s W", p);
    field_draw(&f_load, 79, 178, b, 9, (s_output_on && s_meas.link_ok) ? C_GREEN : C_TEXT_DIM, C_BG, 3, true);
}

static void draw_timer_bar_segment(int i, bool lit)
{
    fill(TBAR_X + i * TBAR_SEG_PITCH, TBAR_Y, TBAR_SEG_W, TBAR_SEG_H,
         lit ? C_CYAN : ILI9341_Blend(C_BG, C_CYAN, 50));
}

static void update_timer_bar(int level)
{
    if (level == s_timer_bar) {
        return;
    }
    int from = 0, to = TBAR_SEGS;
    if (s_timer_bar >= 0) {
        from = (level < s_timer_bar) ? level : s_timer_bar;
        to   = (level < s_timer_bar) ? s_timer_bar : level;
    }
    for (int i = from; i < to; i++) {
        draw_timer_bar_segment(i, i < level);
    }
    s_timer_bar = level;
}

static void draw_timer_buttons(void)
{
    const bool run = s_timer_running;

    for (int i = 0; i < 4; i++) {
        draw_button(&k_timer_adj[i], k_timer_adj_label[i], C_CYAN, !run, false, 2);
    }

    if (run) {
        draw_button(&k_timer_start, "STOP", C_RED, true, true, 3);
    } else if (s_output_on) {
        draw_button(&k_timer_start, "START", C_GREEN, true, true, 3);
    } else {
        draw_button(&k_timer_start, "TURN ON SSR", C_AMBER, false, false, 2);
    }

    s_timer_btn = run ? 2 : (s_output_on ? 1 : 0);
}

static void draw_timer_static(void)
{
    text_center(SCREEN_W / 2, 34, "AUTO-OFF TIMER", C_CYAN, C_BG, 2);
    field_reset(&f_timer);
    s_timer_bar = -1;
    update_timer_bar(0);
    draw_timer_buttons();
}

static void update_timer(void)
{
    char b[8];
    const uint16_t secs = s_timer_running ? s_timer_remaining_s : s_timer_set_s;

    (void)snprintf(b, sizeof(b), "%02u:%02u", (unsigned)(secs / 60u), (unsigned)(secs % 60u));
    field_draw(&f_timer, 70, 56, b, 5, s_timer_running ? C_CYAN : C_WHITE, C_BG, 6, true);

    int level = 0;
    if (s_timer_running && s_timer_set_s > 0u) {
        level = (int)(((uint32_t)s_timer_remaining_s * TBAR_SEGS + s_timer_set_s - 1u) / s_timer_set_s);
        level = clamp_i(level, 0, TBAR_SEGS);
    }
    update_timer_bar(level);

    const int8_t state = s_timer_running ? 2 : (s_output_on ? 1 : 0);
    if (state != s_timer_btn) {
        draw_timer_buttons();
    }
}

static void draw_setup_static(void)
{
    text_center(SCREEN_W / 2, 36, "SETUP", C_CYAN, C_BG, 2);
    draw_button(&k_setup_recal, "CALIBRATE TOUCH", C_CYAN,   true, false, 2);
    draw_button(&k_setup_flip,  "FLIP SCREEN 180", C_YELLOW, true, false, 2);
}

static void draw_page_static(void)
{
    switch (s_page) {
    case UI_PAGE_MONITOR: draw_monitor_static(); break;
    case UI_PAGE_SSR:     draw_ssr_static();     break;
    case UI_PAGE_TIMER:   draw_timer_static();   break;
    case UI_PAGE_SETUP:   draw_setup_static();   break;
    default: break;
    }
}

static void update_dynamic(void)
{
    update_footer();
    switch (s_page) {
    case UI_PAGE_MONITOR: update_monitor(); break;
    case UI_PAGE_SSR:     update_ssr();     break;
    case UI_PAGE_TIMER:   update_timer();   break;
    default: break;
    }
    s_meas_dirty = s_output_dirty = s_timer_dirty = false;
}

static void draw_all(void)
{
    ILI9341_FillScreen(C_BG);
    draw_tabs();
    draw_footer();
    draw_page_static();
    update_dynamic();
}

static void go_page(int page)
{
    page = clamp_i(page, 0, UI_PAGE_COUNT - 1);
    if (page == (int)s_page) {
        return;
    }
    s_page = (ui_page_t)page;

    draw_tabs();
    fill(0, CONTENT_Y, SCREEN_W, FOOT_Y - CONTENT_Y, C_BG);
    draw_page_dots();
    draw_page_static();
    update_dynamic();
}

/* ============================================================================
 * KHỐI 7: XỬ LÝ CẢM ỨNG & CỬ CHỈ (TAP / SWIPE / HOLD)
 * ============================================================================ */

static touch_event_t touch_poll(uint32_t now, int16_t *x, int16_t *y)
{
    if ((uint32_t)(now - s_touch.last_poll_ms) < TOUCH_POLL_MS) {
        return TOUCH_NONE;
    }
    s_touch.last_poll_ms = now;

    int16_t px, py;
    if (XPT2046_Read(&px, &py)) {
        s_touch.misses = 0u;
        s_touch.x = (int16_t)clamp_i(px, 0, SCREEN_W - 1);
        s_touch.y = (int16_t)clamp_i(py, 0, SCREEN_H - 1);
        *x = s_touch.x;
        *y = s_touch.y;

        if (!s_touch.down) {
            s_touch.down = true;
            return TOUCH_DOWN;
        }
        return TOUCH_MOVE;
    }

    if (s_touch.down && ++s_touch.misses >= TOUCH_RELEASE_MISSES) {
        s_touch.down   = false;
        s_touch.misses = 0u;
        *x = s_touch.x;
        *y = s_touch.y;
        return TOUCH_UP;
    }
    return TOUCH_NONE;
}

static void handle_tap(int x, int y, uint32_t now)
{
    if (y < TAB_H + 4) {
        go_page(x / (SCREEN_W / UI_PAGE_COUNT));
        return;
    }

    switch (s_page) {
    case UI_PAGE_SSR:
        if (rect_hit(&k_switch_btn, x, y)) {
            set_output(!s_output_on);
        }
        break;

    case UI_PAGE_TIMER:
        if (rect_hit(&k_timer_start, x, y)) {
            timer_toggle(now);
        }
        break;

    case UI_PAGE_SETUP:
        if (rect_hit(&k_setup_recal, x, y)) {
            UI_RequestCalibration();
        } else if (rect_hit(&k_setup_flip, x, y)) {
            const ili9341_rotation_t r = (ILI9341_GetRotation() == ILI9341_ROT_90)
                                         ? ILI9341_ROT_270 : ILI9341_ROT_90;
            ILI9341_SetRotation(r);
            UI_RequestCalibration();
        }
        break;

    default:
        break;
    }
}

static void gesture_down(int x, int y, uint32_t now)
{
    s_gest.x0         = (int16_t)x;
    s_gest.y0         = (int16_t)y;
    s_gest.swiped     = false;
    s_gest.moved      = false;
    s_gest.consumed   = false;
    s_gest.repeat_idx = -1;

    if (s_page == UI_PAGE_TIMER && !s_timer_running) {
        for (int i = 0; i < 4; i++) {
            if (rect_hit(&k_timer_adj[i], x, y)) {
                timer_adjust(k_timer_delta_s[i]);
                s_gest.consumed       = true;
                s_gest.repeat_idx     = (int8_t)i;
                s_gest.next_repeat_ms = now + REPEAT_DELAY_MS;
            }
        }
    }
}

static void gesture_move(int x, int y, uint32_t now)
{
    const int dx = x - s_gest.x0;
    const int dy = y - s_gest.y0;

    if (abs_i(dx) > TAP_SLOP_PX || abs_i(dy) > TAP_SLOP_PX) {
        s_gest.moved = true;
    }

    if (!s_gest.swiped && abs_i(dx) >= SWIPE_MIN_PX && abs_i(dx) >= 2 * abs_i(dy)) {
        s_gest.swiped     = true;
        s_gest.repeat_idx = -1;
        go_page((int)s_page + ((dx < 0) ? 1 : -1));
        return;
    }

    if (s_gest.repeat_idx >= 0 && !s_gest.moved && (int32_t)(now - s_gest.next_repeat_ms) >= 0) {
        timer_adjust(k_timer_delta_s[s_gest.repeat_idx]);
        s_gest.next_repeat_ms = now + REPEAT_PERIOD_MS;
    }
}

static void gesture_up(uint32_t now)
{
    if (!s_gest.swiped && !s_gest.consumed && !s_gest.moved) {
        handle_tap(s_gest.x0, s_gest.y0, now);
    }
}

static void handle_touch(uint32_t now)
{
    int16_t x = 0, y = 0;

    switch (touch_poll(now, &x, &y)) {
    case TOUCH_DOWN: gesture_down(x, y, now); break;
    case TOUCH_MOVE: gesture_move(x, y, now); break;
    case TOUCH_UP:   gesture_up(now);         break;
    default: break;
    }
}

/* ============================================================================
 * KHỐI 8: MÁY TRẠNG THÁI HIỆU CHUẨN CẢM ỨNG (TOUCH CALIBRATION)
 * ============================================================================ */

static void cal_target(uint8_t step, int *x, int *y)
{
    const int w = (int)ILI9341_Width();
    const int h = (int)ILI9341_Height();

    *x = (step == 0u || step == 3u) ? CAL_INSET : (w - 1 - CAL_INSET);
    *y = (step == 0u || step == 1u) ? CAL_INSET : (h - 1 - CAL_INSET);
}

static void cal_draw_target(uint8_t step, uint16_t color)
{
    int x, y;
    cal_target(step, &x, &y);

    hline(x - 16, y, 33, color);
    vline(x, y - 16, 33, color);
    ILI9341_DrawCircle((int16_t)x, (int16_t)y, 9, color);
    fill(x - 2, y - 2, 5, 5, color);
}

static void cal_draw_step(void)
{
    char b[32];

    fill(0, 0, SCREEN_W, SCREEN_H, C_BG);
    text_center(SCREEN_W / 2, 82, "TOUCH CALIBRATION", C_CYAN, C_BG, 2);
    (void)snprintf(b, sizeof(b), "TAP CROSS %u / 4", (unsigned)(s_cal.step + 1u));
    text_center(SCREEN_W / 2, 114, b, C_WHITE, C_BG, 2);

    for (uint8_t i = 0u; i < 4u; i++) {
        if (i < s_cal.step) {
            cal_draw_target(i, C_GREEN);
        }
    }
    cal_draw_target(s_cal.step, C_YELLOW);
}

static void cal_reset_samples(void)
{
    s_cal.n             = 0u;
    s_cal.sum_x         = 0u;
    s_cal.sum_y         = 0u;
    s_cal.release_count = 0u;
}

static void cal_start(void)
{
    s_mode         = MODE_CAL;
    s_touch.down   = false;
    s_touch.misses = 0u;
    s_cal.phase    = CAL_WAIT_TOUCH;
    s_cal.step     = 0u;
    cal_reset_samples();
    cal_draw_step();
}

static void cal_draw_verify(void)
{
    fill(0, 0, SCREEN_W, SCREEN_H, C_BG);
    text_center(SCREEN_W / 2, 20, "CALIBRATION OK", C_GREEN, C_BG, 2);
    text_center(SCREEN_W / 2, 50, "TEST TOUCH, PRESS SAVE", C_WHITE, C_BG, 2);
    draw_button(&k_verify_retry, "RETRY", C_AMBER, true, false, 2);
    draw_button(&k_verify_save,  "SAVE",  C_GREEN, true, true,  2);
}

static void cal_finish(uint32_t now)
{
    float err = 0.0f;

    for (uint8_t i = 0u; i < 4u; i++) {
        int x, y;
        cal_target(i, &x, &y);
        s_cal.scr[i][0] = (int16_t)x;
        s_cal.scr[i][1] = (int16_t)y;
    }

    if (XPT2046_ComputeCalibration(s_cal.raw, s_cal.scr, &s_cal.result, &err) &&
        err <= CAL_MAX_ERROR_PX) {
        XPT2046_SetCalibration(&s_cal.result);
        s_cal.phase = CAL_VERIFY;
        cal_draw_verify();
    } else {
        s_cal.phase          = CAL_ERROR;
        s_cal.error_since_ms = now;
        fill(0, 0, SCREEN_W, SCREEN_H, C_BG);
        text_center(SCREEN_W / 2, 92,  "CALIBRATION ERROR", C_RED, C_BG, 2);
        text_center(SCREEN_W / 2, 126, "TRY AGAIN ...", C_WHITE, C_BG, 2);
    }
}

static void cal_save_and_exit(void)
{
    memset(&s_settings, 0, sizeof(s_settings));
    s_settings.magic      = SETTINGS_MAGIC;
    s_settings.rotation   = (uint8_t)ILI9341_GetRotation();
    s_settings.cal        = s_cal.result;
    s_settings.energy_kwh = (s_meas.energy_kwh > s_saved_energy_kwh)
                            ? s_meas.energy_kwh : s_saved_energy_kwh;

    fill(60, 96, 200, 48, C_PANEL);
    ILI9341_DrawRect(60, 96, 200, 48, C_CYAN);
    text_center(SCREEN_W / 2, 113, "SAVING ...", C_WHITE, C_PANEL, 2);

    s_save_failed = !FlashStore_Write(&s_settings, (uint32_t)sizeof(s_settings));
    if (!s_save_failed) {
        s_settings_valid      = true;
        s_saved_energy_kwh    = s_settings.energy_kwh;
        s_last_energy_save_ms = HAL_GetTick();
    }

    s_mode       = MODE_RUN;
    s_touch.down = false;
    s_page       = UI_PAGE_MONITOR;
    draw_all();
}

static void cal_task(uint32_t now)
{
    if (s_cal.phase == CAL_ERROR) {
        if ((uint32_t)(now - s_cal.error_since_ms) >= CAL_ERROR_SHOW_MS) {
            cal_start();
        }
        return;
    }

    if (s_cal.phase == CAL_VERIFY) {
        int16_t x = 0, y = 0;
        const touch_event_t e = touch_poll(now, &x, &y);

        if ((e == TOUCH_DOWN || e == TOUCH_MOVE) && y < 168) {
            fill(x - 2, y - 2, 5, 5, C_YELLOW);
        } else if (e == TOUCH_UP) {
            if (rect_hit(&k_verify_save, x, y)) {
                cal_save_and_exit();
            } else if (rect_hit(&k_verify_retry, x, y)) {
                cal_start();
            }
        }
        return;
    }

    if ((uint32_t)(now - s_touch.last_poll_ms) < TOUCH_POLL_MS) {
        return;
    }
    s_touch.last_poll_ms = now;

    if (s_cal.phase == CAL_WAIT_RELEASE) {
        if (XPT2046_IsPressed()) {
            s_cal.release_count = 0u;
        } else if (++s_cal.release_count >= 4u) {
            s_cal.step++;
            cal_reset_samples();
            if (s_cal.step >= 4u) {
                cal_finish(now);
            } else {
                s_cal.phase = CAL_WAIT_TOUCH;
                cal_draw_step();
            }
        }
        return;
    }

    uint16_t rx, ry;
    if (!XPT2046_ReadRaw(&rx, &ry)) {
        return;
    }
    if (s_cal.n == 0u) {
        s_cal.first_x = rx;
        s_cal.first_y = ry;
    } else if (abs_i((int)rx - (int)s_cal.first_x) > CAL_JITTER_RAW ||
               abs_i((int)ry - (int)s_cal.first_y) > CAL_JITTER_RAW) {
        cal_reset_samples();
        return;
    }

    s_cal.sum_x += rx;
    s_cal.sum_y += ry;
    s_cal.n++;

    if (s_cal.n >= CAL_SAMPLES) {
        s_cal.raw[s_cal.step][0] = (uint16_t)(s_cal.sum_x / s_cal.n);
        s_cal.raw[s_cal.step][1] = (uint16_t)(s_cal.sum_y / s_cal.n);
        cal_draw_target(s_cal.step, C_GREEN);
        s_cal.phase         = CAL_WAIT_RELEASE;
        s_cal.release_count = 0u;
    }
}

/* ============================================================================
 * KHỐI 9: PUBLIC API
 * ============================================================================ */

/**
  * @brief  Khởi tạo UI, đọc cấu hình hiệu chuẩn từ Flash và đặt ngõ ra ban đầu ở OFF.
  * @param  hooks: Con trỏ bảng callback kết nối với phần cứng (điều khiển SSR).
  * @retval None
  */
void UI_Init(const ui_hooks_t *hooks)
{
    memset(&s_hooks, 0, sizeof(s_hooks));
    if (hooks != NULL) {
        s_hooks = *hooks;
    }

    s_output_on = true;
    set_output(false);

    s_page        = UI_PAGE_MONITOR;
    s_save_failed = false;
    memset(&s_meas, 0, sizeof(s_meas));

    ui_settings_t st;
    const bool have = FlashStore_Read(&st, (uint32_t)sizeof(st)) &&
                      st.magic == SETTINGS_MAGIC &&
                      (st.rotation == (uint8_t)ILI9341_ROT_90 ||
                       st.rotation == (uint8_t)ILI9341_ROT_270);

    if (have) {
        s_settings            = st;
        s_settings_valid      = true;
        s_saved_energy_kwh    = (st.energy_kwh >= 0.0f) ? st.energy_kwh : 0.0f;
        s_meas.energy_kwh     = s_saved_energy_kwh;
        s_last_energy_save_ms = HAL_GetTick();

        ILI9341_SetRotation((ili9341_rotation_t)st.rotation);
        XPT2046_SetCalibration(&st.cal);
        s_mode = MODE_RUN;
        draw_all();
    } else {
        s_settings_valid   = false;
        s_saved_energy_kwh = 0.0f;
        if (ILI9341_Width() != SCREEN_W) {
            ILI9341_SetRotation(ILI9341_ROT_90);
        }
        cal_start();
    }
}

float UI_GetSavedEnergy(void)
{
    return s_saved_energy_kwh;
}

void UI_SaveEnergyNow(void)
{
    energy_save_to_nvm(s_meas.energy_kwh, HAL_GetTick());
}
void UI_RequestCalibration(void)
{
    s_request_cal = true;
}

void UI_SetMeasurements(const ui_meas_t *meas)
{
    if (meas != NULL) {
        s_meas       = *meas;
        s_meas_dirty = true;
    }
}

void UI_SetOutput(bool on)
{
    set_output(on);
}

bool UI_IsOutputOn(void)
{
    return s_output_on;
}

ui_page_t UI_GetPage(void)
{
    return s_page;
}

/**
  * @brief  Tác vụ UI chạy liên tục trong vòng lặp chính (hẹn giờ, cảm ứng & cập nhật màn hình).
  * @retval None
  */
void UI_Task(void)
{
    const uint32_t now = HAL_GetTick();

    if (s_request_cal) {
        s_request_cal = false;
        if (s_mode != MODE_CAL) {
            cal_start();
        }
    }

    if (s_mode == MODE_CAL) {
        cal_task(now);
        return;
    }

    timer_tick(now);
    handle_touch(now);

    /* Tự động lưu số kWh xuống Flash định kỳ khi tăng đủ ngưỡng */
    if (s_settings_valid && s_meas.link_ok &&
        (s_meas.energy_kwh - s_saved_energy_kwh) >= ENERGY_SAVE_DELTA_KWH &&
        (uint32_t)(now - s_last_energy_save_ms) >= ENERGY_SAVE_MIN_MS) {
        energy_save_to_nvm(s_meas.energy_kwh, now);
        }

    if (s_meas_dirty || s_output_dirty || s_timer_dirty) {
        update_dynamic();
    }
}