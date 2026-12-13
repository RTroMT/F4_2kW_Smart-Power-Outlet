/**
  ******************************************************************************
  * @file           : hlw8032.c
  * @brief          : Driver giải mã khung dữ liệu 24 byte từ IC đo điện năng HLW8032
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "hlw8032.h"

/* Private define ------------------------------------------------------------*/

/* --- Các mặt nạ bit thanh ghi trạng thái (State Register - Byte 0) --- */
#define HLW_STATE_NORMAL        0x55u   /* Đo bình thường */
#define HLW_STATE_OVF_MASK      0xF0u   /* Cờ báo có tràn thanh ghi */
#define HLW_STATE_PARAM_ERR     0x01u   /* Thanh ghi tham số không hợp lệ */
#define HLW_STATE_PWR_OVF       0x02u   /* Tràn thanh ghi công suất (tải rất nhỏ / bằng 0) */
#define HLW_STATE_CUR_OVF       0x04u   /* Tràn thanh ghi dòng điện (dòng rất nhỏ / bằng 0) */
#define HLW_STATE_VOL_OVF       0x08u   /* Tràn thanh ghi điện áp (mất áp / áp rất nhỏ) */

/* --- Các mặt nạ bit thanh ghi cập nhật dữ liệu (Data Update Reg - Byte 20) --- */
#define HLW_UPD_VOL_READY       (1u << 6)
#define HLW_UPD_CUR_READY       (1u << 5)
#define HLW_UPD_PWR_READY       (1u << 4)

/* Private function prototypes -----------------------------------------------*/
static uint32_t hlw_read_u24(const uint8_t *p);

/* ============================================================================
 * KHỐI 1: TIỆN ÍCH NỘI BỘ
 * ============================================================================ */

/**
  * @brief  Ghép 3 byte liên tiếp (Big-Endian) thành giá trị thanh ghi 24-bit.
  * @param  p: Con trỏ tới byte cao nhất (MSB).
  * @retval Giá trị nguyên không dấu 24-bit.
  */
static uint32_t hlw_read_u24(const uint8_t *p)
{
    return ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | (uint32_t)p[2];
}

/* ============================================================================
 * KHỐI 2: PUBLIC API
 * ============================================================================ */

/**
  * @brief  Khởi tạo (xóa về 0) cấu trúc dữ liệu đo của HLW8032.
  * @param  out: Con trỏ tới struct lưu kết quả đo.
  * @retval None
  */
void HLW8032_Init(HLW8032_Data_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
}

/**
  * @brief  Kiểm tra Checksum, trạng thái tràn và giải mã khung 24 byte của HLW8032.
  * @param  in_data:  Bộ đệm chứa khung dữ liệu thô 24 byte nhận qua UART.
  * @param  len:      Độ dài bộ đệm đầu vào.
  * @param  out_data: Struct đầu ra chứa V, I, P, S, PF và các cờ trạng thái.
  * @param  config:   Cấu hình hệ số quy đổi điện áp và dòng điện (phụ thuộc cầu phân áp & shunt).
  * @retval HLW8032_Status_t (HLW8032_OK nếu giải mã thành công).
  */
HLW8032_Status_t HLW8032_Parse_Data(const uint8_t *in_data,
                                    size_t len,
                                    HLW8032_Data_t *out_data,
                                    const HLW8032_Config_t *config)
{
    /* 1. Kiểm tra tham số đầu vào */
    if (in_data == NULL || out_data == NULL || config == NULL) {
        return HLW8032_ERR_ARG;
    }
    if (len < HLW8032_FRAME_LENGTH) {
        return HLW8032_ERR_LEN;
    }

    out_data->is_valid = false;

    /* 2. Kiểm tra Checksum (tổng các byte từ 2 đến 22 so với byte 23) */
    uint8_t crc = 0u;
    for (int i = 2; i < 23; i++) {
        crc = (uint8_t)(crc + in_data[i]);
    }
    if (crc != in_data[23]) {
        return HLW8032_ERR_CHECKSUM;
    }

    /* 3. Kiểm tra thanh ghi trạng thái (Byte 0) */
    const uint8_t state_reg  = in_data[0];
    const uint8_t updata_reg = in_data[20];
    const bool    is_ovf_reg = ((state_reg & HLW_STATE_OVF_MASK) == HLW_STATE_OVF_MASK);

    if (state_reg != HLW_STATE_NORMAL && !is_ovf_reg) {
        return HLW8032_ERR_STATE;
    }
    if (is_ovf_reg && ((state_reg & HLW_STATE_PARAM_ERR) != 0u)) {
        return HLW8032_ERR_PARAM;
    }

    /* 4. Khởi tạo lại các cờ overflow & updated sau khi khung đã vượt qua bước kiểm tra */
    out_data->voltage_overflow = false;
    out_data->current_overflow = false;
    out_data->power_overflow   = false;
    out_data->voltage_updated  = false;
    out_data->current_updated  = false;
    out_data->power_updated    = false;

    /* Khi thanh ghi bị tràn (giá trị thực tế quá nhỏ), ép giá trị đo về 0.0f */
    if (is_ovf_reg) {
        if ((state_reg & HLW_STATE_PWR_OVF) != 0u) {
            out_data->power_overflow = true;
            out_data->power_active   = 0.0f;
            out_data->power_updated  = true;
        }
        if ((state_reg & HLW_STATE_CUR_OVF) != 0u) {
            out_data->current_overflow = true;
            out_data->current          = 0.0f;
            out_data->current_updated  = true;
        }
        if ((state_reg & HLW_STATE_VOL_OVF) != 0u) {
            out_data->voltage_overflow = true;
            out_data->voltage          = 0.0f;
            out_data->voltage_updated  = true;
        }
    }

    /* 5. Giải mã Điện áp (V), Dòng điện (A) và Công suất thực (W) */
    const bool v_ready = ((updata_reg & HLW_UPD_VOL_READY) != 0u);
    const bool i_ready = ((updata_reg & HLW_UPD_CUR_READY) != 0u);
    const bool p_ready = ((updata_reg & HLW_UPD_PWR_READY) != 0u);

    if (!out_data->voltage_overflow) {
        const uint32_t v_param = hlw_read_u24(&in_data[2]);
        const uint32_t v_reg   = hlw_read_u24(&in_data[5]);

        if (v_ready && (v_reg != 0u)) {
            const float calc_v = ((float)v_param / (float)v_reg) * config->voltage_coef;
            float diff_v       = calc_v - out_data->voltage;
            if (diff_v < 0.0f) {
                diff_v = -diff_v;
            }

            /* Cập nhật ngay lần đầu (từ 0V) hoặc khi biến thiên >= HLW8032_VOLTAGE_DELTA */
            if ((out_data->voltage <= 0.0f) || (diff_v >= HLW8032_VOLTAGE_DEADBAND)) {
                out_data->voltage         = calc_v;
                out_data->voltage_updated = true;
            }
        }
    }
    if (!out_data->current_overflow) {
        const uint32_t i_param = hlw_read_u24(&in_data[8]);
        const uint32_t i_reg   = hlw_read_u24(&in_data[11]);

        if (i_ready && (i_reg != 0u)) {
            float calc_i = ((float)i_param / (float)i_reg) * config->current_coef;
            if (calc_i < HLW8032_CURRENT_CUTOFF) {
                calc_i = 0.0f;
            }
            out_data->current         = calc_i;
            out_data->current_updated = true;
        }
    }

    if (!out_data->power_overflow) {
        const uint32_t p_param = hlw_read_u24(&in_data[14]);
        const uint32_t p_reg   = hlw_read_u24(&in_data[17]);

        if (p_ready && (p_reg != 0u)) {
            out_data->power_active  = ((float)p_param / (float)p_reg)
                                      * config->voltage_coef * config->current_coef;
            out_data->power_updated = true;
        }
    }

    /* 6. Tính Công suất biểu kiến (VA) và Hệ số công suất (PF) */
    out_data->power_apparent = out_data->voltage * out_data->current;
    if (out_data->power_apparent > 0.001f) {
        out_data->power_factor = out_data->power_active / out_data->power_apparent;
        if (out_data->power_factor > 1.0f) {
            out_data->power_factor = 1.0f;
        }
    } else {
        out_data->power_factor = 0.0f;
    }

    out_data->is_valid = true;
    return HLW8032_OK;
}