/**
******************************************************************************
  * @file           : fonts.h
  * @brief          : Khai báo bảng font ký tự ASCII 5x7 cho màn hình TFT
  ******************************************************************************
  */

#ifndef FONTS_H
#define FONTS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/
#define FONT5X7_FIRST       32      /* Ký tự đầu tiên: ' ' (Space) */
#define FONT5X7_LAST        126     /* Ký tự cuối cùng: '~'        */
#define FONT5X7_COLS        5       /* Chiều rộng mỗi ký tự (cột)  */
#define FONT5X7_ROWS        7       /* Chiều cao mỗi ký tự (hàng)  */

/* Exported variables --------------------------------------------------------*/
extern const uint8_t g_font5x7[(FONT5X7_LAST - FONT5X7_FIRST + 1) * FONT5X7_COLS];

#ifdef __cplusplus
}
#endif

#endif /* FONTS_H */