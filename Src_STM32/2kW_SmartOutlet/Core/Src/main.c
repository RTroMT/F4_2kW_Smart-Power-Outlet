/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 2kW Smart Outlet Application (HLW8032 Monitor, ILI9341 UI,
  *                   SSR Control & ESP8266 Telemetry / FOTA Trigger)
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "rtc.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "hlw8032.h"
#include "ili9341.h"
#include "xpt2046.h"
#include "ui.h"

#include <stdbool.h>
#include <stdio.h>      /* snprintf cho chuỗi telemetry/debug trên USART6 */
#include <string.h>     /* memmove, strstr */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* --- 1. Phân vùng FOTA Bootloader --- */
#define APP_START_ADDR          0x08008000U  /* Địa chỉ bắt đầu Application (Sector 2) */
#define FOTA_MAGIC_FLAG         0xDEADBEEFU  /* Cờ báo vào Bootloader lưu tại RTC->BKP4R */

/* --- 2. Cấu hình UART & Khung dữ liệu HLW8032 (Datasheet REV 1.5) --- */
#define HLW_UART                huart1
#define HLW_FRAME_LEN           HLW8032_FRAME_LENGTH
#define HLW_RX_SIZE             128u         /* ~293 ms dữ liệu ở tốc độ 4800 8E1 */
#define HLW_CHECK_BYTE          0x5Au        /* Giá trị cố định của thanh ghi Check REG */
#define HLW_IDX_CHECK           1u           /* Vị trí Check REG */
#define HLW_IDX_SUM_FIRST       2u           /* Checksum cộng từ byte 2... */
#define HLW_IDX_SUM_LAST        22u          /* ...đến byte 22 */
#define HLW_IDX_CHECKSUM        23u          /* Vị trí CheckSum REG */

/* --- 3. Giao tiếp ESP8266 & Debug UART --- */
#define DBG_UART                huart6
#define HLW_DBG_PERIOD_MS       500u         /* Chu kỳ tối thiểu cho chế độ debug định kỳ */
#define FOTA_RX_BUF_SIZE        32u          /* Bộ đệm nhận chuỗi lệnh từ ESP8266 */

/* --- 4. Thông số nút nhấn SW_MAIN --- */
#define BTN_DEBOUNCE_MS         50u          /* Thời gian chống dội tối thiểu (ms) */
#define BTN_FOTA_HOLD_MS        3000u        /* Giữ nút >= 3 giây để kích hoạt FOTA */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* LED PC13 tích cực mức LOW, SSR_CTRL tích cực mức HIGH */
#define LED_ON()                HAL_GPIO_WritePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin, GPIO_PIN_RESET)
#define LED_OFF()               HAL_GPIO_WritePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin, GPIO_PIN_SET)
#define LED_TOGGLE()            HAL_GPIO_TogglePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* --- Hệ số hiệu chuẩn & Dữ liệu đo HLW8032 (Mặc định mạch: V=1.88, I=1.0) --- */
static const HLW8032_Config_t hlw_cfg = {
  .voltage_coef = 1.9f,
  .current_coef = 0.34f
};
static HLW8032_Data_t hlw_data;               /* Kết quả đo điện năng mới nhất */

/* --- Bộ đệm DMA vòng tròn & Cửa sổ trượt 24 byte cho HLW8032 --- */
static uint8_t  hlw_ring[HLW_RX_SIZE];        /* DMA ghi vào đây, CPU đọc đuổi phía sau */
static uint16_t hlw_read_idx;                 /* Vị trí byte tiếp theo CPU sẽ đọc */
static uint8_t  hlw_window[HLW_FRAME_LEN];    /* Cửa sổ trượt giữ tối đa 24 byte gần nhất */
static uint8_t  hlw_window_len;               /* Số byte hiện có trong cửa sổ */
static volatile bool hlw_uart_error;          /* Cờ báo lỗi UART1 từ ISR để vòng lặp xử lý */

/* --- Bộ đếm chẩn đoán HLW8032 (theo dõi qua Debugger / Debug UART) --- */
static uint32_t hlw_frames_ok;                /* Số khung hợp lệ đã giải mã */
static uint32_t hlw_frames_rejected;          /* Số khung bị chip đánh dấu lỗi (vd: 0xAA) */
static uint32_t hlw_bytes_dropped;            /* Số byte bỏ qua trong lúc đồng bộ lại khung */
static uint32_t hlw_dma_restarts;             /* Số lần khởi động lại DMA sau lỗi UART */
static uint32_t hlw_bytes_rx;                 /* Tổng số byte nhận được từ HLW8032 */
static volatile uint32_t hlw_uart_errors;     /* Tổng số lần xảy ra callback lỗi UART1 */
static volatile uint32_t hlw_last_error_code; /* PE=0x01 NE=0x02 FE=0x04 ORE=0x08 DMA=0x10 */

/* --- Bộ đệm truyền Telemetry / Debug qua USART6 (không sửa khi TX IT đang chạy) --- */
static char     hlw_dbg_line[200];
static uint32_t hlw_dbg_last_ms;

/* --- Bộ đệm & Cờ trạng thái nhận lệnh từ ESP8266 qua USART6 --- */
static uint8_t  fota_rx_byte;
static char     fota_rx_buf[FOTA_RX_BUF_SIZE];
static uint8_t  fota_rx_idx = 0u;
static volatile uint8_t fota_trigger_pending  = 0u;
static volatile uint8_t fota_locked           = 0u;
static volatile uint8_t telemetry_req_pending = 0u;

/* --- Biến cho lượng điện tiêu thụ  --- */
static double   s_energy_kwh     = 0.0;
static uint32_t s_energy_last_ms = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */

/* --- Khối 1: Điều khiển phần cứng (LED, SSR) & Nút nhấn vật lý --- */
static void              LED_BUILTIN_Init(void);
static void              app_set_ssr_control(bool enable);
static void              app_toggle_ssr_control(void);
static void              Button_SW_MAIN_Task(void);

/* --- Khối 2: Thu thập & Giải mã dữ liệu HLW8032 (DMA Ring + Sliding Window) --- */
static uint16_t          hlw_dma_write_index(void);
static void              hlw_window_push(uint8_t byte);
static bool              hlw_window_is_frame(void);
static bool              hlw_feed_byte(uint8_t byte);
static bool              hlw_process_new_bytes(void);
static void              hlw_restart_dma(void);
static HAL_StatusTypeDef hlw_start(void);
static bool              hlw_poll(void);

/* --- Khối 3: Giao tiếp Telemetry & Debug qua USART6 (ESP8266) --- */
static uint32_t          hlw_scaled(float value, uint32_t scale);
static char              hlw_flag(bool on, char letter);
static void              hlw_debug_hello(void);
static void              hlw_debug_print(const HLW8032_Data_t *m) __attribute__((unused));
static void              hlw_send_telemetry_if_requested(const HLW8032_Data_t *m);

/* --- Khối 4: Kích hoạt FOTA Bootloader --- */
static void              Trigger_FOTA_Update(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* Ánh xạ lại bảng Vector ngắt về đầu vùng Application sau khi Bootloader nhảy sang */
  SCB->VTOR = APP_START_ADDR;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_RTC_Init();
  MX_SPI1_Init();
  MX_USART6_UART_Init();

  /* USER CODE BEGIN 2 */
  /* 1. Nháy LED PC13 báo hiệu Application đã khởi chạy */
  LED_BUILTIN_Init();

  /* 2. Khởi tạo màn hình ILI9341, cảm ứng XPT2046 và gắn hook điều khiển SSR cho UI */
  ILI9341_Init();
  XPT2046_Init();
  ui_hooks_t ui_hooks = {
    .set_output = app_set_ssr_control
  };

  UI_Init(&ui_hooks);
  s_energy_kwh = UI_GetSavedEnergy();   /* Thay g_energy_kwh bằng tên biến tích lũy trong main.c */

  /* 3. Khởi động nhận DMA vòng tròn cho cảm biến điện năng HLW8032 (USART1) */
  if (hlw_start() != HAL_OK) {
    Error_Handler();
  }

  /* Addon. Thêm hàm tick đếm KWh */
  s_energy_last_ms = HAL_GetTick();

  /* 4. Bật ngắt nhận lệnh từ ESP8266 và gửi bản tin khởi động trên USART6 */
  __HAL_UART_CLEAR_OREFLAG(&DBG_UART);
  __HAL_UART_CLEAR_FEFLAG(&DBG_UART);
  HAL_UART_Receive_IT(&DBG_UART, &fota_rx_byte, 1);
  hlw_debug_hello();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 1. Rút dữ liệu HLW8032 từ DMA ring buffer và cập nhật thông số lên màn hình */
    if (hlw_poll()) {
      uint32_t now   = HAL_GetTick();
      uint32_t dt_ms = now - s_energy_last_ms;
      s_energy_last_ms = now;

      if (hlw_data.is_valid && hlw_data.power_active > 0.0f && dt_ms < 5000u) {
        s_energy_kwh += ((double)hlw_data.power_active * (double)dt_ms) / 3600000000.0;
      }

      ui_meas_t meas = {
        .voltage    = hlw_data.voltage,
        .current    = hlw_data.current,
        .power      = hlw_data.power_active,
        .apparent   = hlw_data.power_apparent,
        .pf         = hlw_data.power_factor,
        .energy_kwh = (float)s_energy_kwh,
        .link_ok    = hlw_data.is_valid
      };
      UI_SetMeasurements(&meas);
    }

    /* 2. Đồng bộ trạng thái chân SSR phần cứng với giao diện màn hình */
    bool ssr_hw_on = (HAL_GPIO_ReadPin(SSR_CTRL_GPIO_Port, SSR_CTRL_Pin) == GPIO_PIN_SET);
    if (UI_IsOutputOn() != ssr_hw_on) {
      UI_SetOutput(ssr_hw_on);
    }

    /* 3. Xử lý tác vụ cảm ứng / vẽ màn hình và nút nhấn vật lý */
    UI_Task();
    Button_SW_MAIN_Task();

    /* 4. Kiểm tra yêu cầu vào chế độ nạp FOTA từ ESP8266 */
    if (fota_trigger_pending) {
      fota_trigger_pending = 0u;
      Trigger_FOTA_Update();
    }

    /* 5. Gửi gói dữ liệu đo về ESP8266 khi có lệnh GET_DATA / RELAY_* */
    hlw_send_telemetry_if_requested(&hlw_data);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* ============================================================================
 * KHỐI 1: ĐIỀU KHIỂN PHẦN CỨNG (LED, SSR) & NÚT NHẤN VẬT LÝ
 * ============================================================================ */

/**
  * @brief  Tạo chuỗi chớp LED PC13 khi khởi động để xác nhận App đang chạy.
  * @retval None
  */
static void LED_BUILTIN_Init(void)
{
  LED_OFF();
  LED_TOGGLE(); HAL_Delay(150);
  LED_TOGGLE(); HAL_Delay(200);
  LED_TOGGLE(); HAL_Delay(150);
  LED_TOGGLE(); HAL_Delay(200);
  LED_TOGGLE(); HAL_Delay(500);
  LED_TOGGLE();
}

/**
  * @brief  Đặt trạng thái ngõ ra SSR 2kW và đồng bộ đèn báo LED PC13.
  * @param  enable: true để BẬT tải (SSR HIGH, LED ON), false để TẮT tải.
  * @retval None
  */
static void app_set_ssr_control(bool enable)
{
  HAL_GPIO_WritePin(SSR_CTRL_GPIO_Port, SSR_CTRL_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
  if (enable) {
    LED_ON();
  } else {
    LED_OFF();
  }
}

/**
  * @brief  Đảo trạng thái ngõ ra SSR hiện tại và giữ LED PC13 luôn đồng bộ với SSR.
  * @retval None
  */
static void app_toggle_ssr_control(void)
{
  bool is_on = (HAL_GPIO_ReadPin(SSR_CTRL_GPIO_Port, SSR_CTRL_Pin) == GPIO_PIN_SET);
  app_set_ssr_control(!is_on);
}

/**
  * @brief  Quét nút nhấn vật lý SW_MAIN (non-blocking).
  * @note   - Nhấn nhả nhanh (50 ms .. < 3 s): Đảo trạng thái SSR & LED.
  *         - Nhấn giữ >= 3 giây: Khóa tải và reset vào Bootloader FOTA.
  * @retval None
  */
static void Button_SW_MAIN_Task(void)
{
  static uint8_t  initialized    = 0u;
  static uint8_t  last_state     = GPIO_PIN_SET;
  static uint32_t press_start_ms = 0u;
  static uint8_t  is_pressing    = 0u;

  if (fota_locked) {
    return;
  }

  uint8_t  cur_state = HAL_GPIO_ReadPin(SW_MAIN_GPIO_Port, SW_MAIN_Pin);
  uint32_t now       = HAL_GetTick();

  if (!initialized) {
    last_state  = cur_state;
    initialized = 1u;
    return;
  }

  /* Phát hiện cạnh xuống (bắt đầu nhấn nút) */
  if (last_state == GPIO_PIN_SET && cur_state == GPIO_PIN_RESET) {
    press_start_ms = now;
    is_pressing    = 1u;
  }

  /* Đang nhấn giữ đủ 3 giây -> Vào Bootloader FOTA */
  if (is_pressing && cur_state == GPIO_PIN_RESET) {
    if ((now - press_start_ms) >= BTN_FOTA_HOLD_MS) {
      is_pressing = 0u;
      Trigger_FOTA_Update();
    }
  }

  /* Phát hiện cạnh lên (nhả nút trước 3 giây) -> Đảo tải */
  if (last_state == GPIO_PIN_RESET && cur_state == GPIO_PIN_SET) {
    if (is_pressing) {
      uint32_t held_ms = now - press_start_ms;
      if (held_ms >= BTN_DEBOUNCE_MS && held_ms < BTN_FOTA_HOLD_MS) {
        app_toggle_ssr_control();
      }
      is_pressing = 0u;
    }
  }

  last_state = cur_state;
}

/* ============================================================================
 * KHỐI 2: THU THẬP & GIẢI MÃ DỮ LIỆU HLW8032 (DMA RING + SLIDING WINDOW)
 * ============================================================================ */

/**
  * @brief  [Bước 1] Tính vị trí index tiếp theo mà DMA sẽ ghi vào hlw_ring.
  * @retval Vị trí ghi hiện tại của DMA trong khoảng [0 .. HLW_RX_SIZE - 1].
  */
static uint16_t hlw_dma_write_index(void)
{
  uint32_t remaining = __HAL_DMA_GET_COUNTER(HLW_UART.hdmarx);

  if (remaining == 0u || remaining >= HLW_RX_SIZE) {
    return 0u;
  }
  return (uint16_t)(HLW_RX_SIZE - remaining);
}

/**
  * @brief  [Bước 2a] Đẩy 1 byte mới vào cửa sổ trượt; nếu đầy thì loại bỏ byte cũ nhất.
  * @param  byte: Byte vừa đọc từ DMA ring buffer.
  * @retval None
  */
static void hlw_window_push(uint8_t byte)
{
  if (hlw_window_len >= HLW_FRAME_LEN) {
    memmove(hlw_window, hlw_window + 1, HLW_FRAME_LEN - 1u);
    hlw_window_len = (uint8_t)(HLW_FRAME_LEN - 1u);
    hlw_bytes_dropped++;
  }
  hlw_window[hlw_window_len++] = byte;
}

/**
  * @brief  [Bước 2b] Kiểm tra cửa sổ 24 byte có khớp Check REG (0x5A) và Checksum không.
  * @retval true nếu hợp lệ định dạng khung, false nếu sai.
  */
static bool hlw_window_is_frame(void)
{
  if (hlw_window[HLW_IDX_CHECK] != HLW_CHECK_BYTE) {
    return false;
  }

  uint8_t sum = 0u;
  for (uint32_t i = HLW_IDX_SUM_FIRST; i <= HLW_IDX_SUM_LAST; i++) {
    sum = (uint8_t)(sum + hlw_window[i]);
  }
  return (sum == hlw_window[HLW_IDX_CHECKSUM]);
}

/**
  * @brief  [Bước 3] Nạp từng byte vào bộ tìm khung; nếu đủ 24 byte hợp lệ thì giải mã vào hlw_data.
  * @param  byte: Byte đầu vào từ HLW8032.
  * @retval true nếu vừa giải mã thành công một khung hợp lệ, false nếu chưa.
  */
static bool hlw_feed_byte(uint8_t byte)
{
  hlw_window_push(byte);

  if (hlw_window_len < HLW_FRAME_LEN) {
    return false;
  }
  if (!hlw_window_is_frame()) {
    return false;
  }

  HLW8032_Status_t status = HLW8032_Parse_Data(hlw_window, HLW_FRAME_LEN, &hlw_data, &hlw_cfg);
  hlw_window_len = 0u;

  if (status == HLW8032_OK) {
    hlw_frames_ok++;
    return true;
  }

  hlw_frames_rejected++;
  return false;
}

/**
  * @brief  [Bước 4] Rút toàn bộ byte mới DMA đã ghi vào hlw_ring kể từ lần gọi trước.
  * @retval true nếu giải mã được ít nhất 1 khung hợp lệ mới.
  */
static bool hlw_process_new_bytes(void)
{
  bool     new_frame = false;
  uint16_t write_idx = hlw_dma_write_index();

  while (hlw_read_idx != write_idx) {
    hlw_bytes_rx++;
    if (hlw_feed_byte(hlw_ring[hlw_read_idx])) {
      new_frame = true;
    }

    hlw_read_idx++;
    if (hlw_read_idx >= HLW_RX_SIZE) {
      hlw_read_idx = 0u;
    }
  }
  return new_frame;
}

/**
  * @brief  [Bước 5] Khởi động lại DMA nhận USART1 sau khi HAL dừng DMA do lỗi UART (PE/FE/NE/ORE).
  * @retval None
  */
static void hlw_restart_dma(void)
{
  hlw_uart_error = false;
  (void)HAL_UART_DMAStop(&HLW_UART);

  hlw_read_idx   = 0u;
  hlw_window_len = 0u;

  if (HAL_UART_Receive_DMA(&HLW_UART, hlw_ring, HLW_RX_SIZE) == HAL_OK) {
    hlw_dma_restarts++;
  } else {
    hlw_uart_error = true;
  }
}

/**
  * @brief  Khởi tạo cấu trúc HLW8032 và bắt đầu nhận DMA vòng tròn trên USART1.
  * @retval HAL_OK nếu bắt đầu DMA thành công.
  */
static HAL_StatusTypeDef hlw_start(void)
{
  HLW8032_Init(&hlw_data);
  hlw_read_idx   = 0u;
  hlw_window_len = 0u;
  hlw_uart_error = false;

  return HAL_UART_Receive_DMA(&HLW_UART, hlw_ring, HLW_RX_SIZE);
}

/**
  * @brief  Hàm tác vụ chính cho HLW8032 (gọi liên tục trong while(1), chu kỳ < 290 ms).
  * @retval true nếu có dữ liệu đo điện năng mới trong hlw_data.
  */
static bool hlw_poll(void)
{
  bool new_frame = hlw_process_new_bytes();

  if (hlw_uart_error) {
    hlw_restart_dma();
  }
  return new_frame;
}

/* ============================================================================
 * KHỐI 3: GIAO TIẾP TELEMETRY & DEBUG QUA USART6 (ESP8266)
 * ============================================================================ */

/**
  * @brief  Chuyển giá trị float không âm sang số nguyên cố định dấu phẩy (tránh cần _printf_float).
  * @param  value: Giá trị thực cần quy đổi.
  * @param  scale: Hệ số nhân (100 cho 2 chữ số thập phân, 1000 cho 3 chữ số).
  * @retval Giá trị nguyên đã làm tròn.
  */
static uint32_t hlw_scaled(float value, uint32_t scale)
{
  if (value < 0.0f) {
    value = 0.0f;
  }
  return (uint32_t)(value * (float)scale + 0.5f);
}

/**
  * @brief  Trả về ký tự đại diện nếu cờ bật, hoặc '-' nếu tắt (dùng cho log debug).
  * @param  on:     Trạng thái cờ.
  * @param  letter: Ký tự hiển thị khi cờ bật ('V', 'I', 'P').
  * @retval Ký tự kết quả.
  */
static char hlw_flag(bool on, char letter)
{
  return on ? letter : '-';
}

/**
  * @brief  Gửi chuỗi kiểm tra đường truyền USART6 một lần lúc khởi động (non-blocking IT).
  * @retval None
  */
static void hlw_debug_hello(void)
{
  static const char msg[] = "\r\nHLW8032 debug on USART6 ready\r\n";
  (void)HAL_UART_Transmit_IT(&DBG_UART, (uint8_t *)msg, (uint16_t)(sizeof(msg) - 1u));
}

/**
  * @brief  In dòng log chẩn đoán đầy đủ ra USART6 định kỳ (tùy chọn khi debug trực tiếp).
  * @param  m: Con trỏ tới dữ liệu đo HLW8032.
  * @retval None
  */
static void hlw_debug_print(const HLW8032_Data_t *m)
{
  uint32_t now = HAL_GetTick();
  if (HLW_DBG_PERIOD_MS != 0u && (now - hlw_dbg_last_ms) < HLW_DBG_PERIOD_MS) {
    return;
  }
  if (DBG_UART.gState != HAL_UART_STATE_READY) {
    return;
  }

  uint32_t v  = hlw_scaled(m->voltage,        100u);
  uint32_t i  = hlw_scaled(m->current,       1000u);
  uint32_t p  = hlw_scaled(m->power_active,   100u);
  uint32_t s  = hlw_scaled(m->power_apparent, 100u);
  uint32_t pf = hlw_scaled(m->power_factor,   100u);

  int len = snprintf(hlw_dbg_line, sizeof(hlw_dbg_line),
                     "V=%lu.%02luV I=%lu.%03luA P=%lu.%02luW S=%lu.%02luVA PF=%lu.%02lu"
                     " | upd=%c%c%c ovf=%c%c%c"
                     " | rx=%lu ok=%lu rej=%lu drop=%lu rst=%lu err=%lu(0x%02lX)\r\n",
                     (unsigned long)(v / 100u),   (unsigned long)(v % 100u),
                     (unsigned long)(i / 1000u),  (unsigned long)(i % 1000u),
                     (unsigned long)(p / 100u),   (unsigned long)(p % 100u),
                     (unsigned long)(s / 100u),   (unsigned long)(s % 100u),
                     (unsigned long)(pf / 100u),  (unsigned long)(pf % 100u),
                     hlw_flag(m->voltage_updated,  'V'),
                     hlw_flag(m->current_updated,  'I'),
                     hlw_flag(m->power_updated,    'P'),
                     hlw_flag(m->voltage_overflow, 'V'),
                     hlw_flag(m->current_overflow, 'I'),
                     hlw_flag(m->power_overflow,   'P'),
                     (unsigned long)hlw_bytes_rx,
                     (unsigned long)hlw_frames_ok,
                     (unsigned long)hlw_frames_rejected,
                     (unsigned long)hlw_bytes_dropped,
                     (unsigned long)hlw_dma_restarts,
                     (unsigned long)hlw_uart_errors,
                     (unsigned long)hlw_last_error_code);
  if (len <= 0) {
    return;
  }
  if ((size_t)len >= sizeof(hlw_dbg_line)) {
    len = (int)sizeof(hlw_dbg_line) - 1;
  }

  if (HAL_UART_Transmit_IT(&DBG_UART, (uint8_t *)hlw_dbg_line, (uint16_t)len) == HAL_OK) {
    hlw_dbg_last_ms = now;
  }
}

/**
  * @brief  Gửi chuỗi Telemetry chuẩn hóa sang ESP8266 khi có cờ telemetry_req_pending.
  * @note   Định dạng: "V=220.15V I=0.452A P=95.30W S=99.50VA PF=0.96 RELAY=OFF\r\n"
  * @param  m: Con trỏ tới dữ liệu đo HLW8032.
  * @retval None
  */
static void hlw_send_telemetry_if_requested(const HLW8032_Data_t *m)
{
  if (fota_locked || !telemetry_req_pending) {
    return;
  }
  if (DBG_UART.gState != HAL_UART_STATE_READY) {
    return;
  }

  uint32_t v  = hlw_scaled(m->voltage,        100u);
  uint32_t i  = hlw_scaled(m->current,       1000u);
  uint32_t p  = hlw_scaled(m->power_active,   100u);
  uint32_t s  = hlw_scaled(m->power_apparent, 100u);
  uint32_t pf = hlw_scaled(m->power_factor,   100u);
  const char *relay_str = (HAL_GPIO_ReadPin(SSR_CTRL_GPIO_Port, SSR_CTRL_Pin) == GPIO_PIN_SET) ? "ON" : "OFF";

  int len = snprintf(hlw_dbg_line, sizeof(hlw_dbg_line),
                     "V=%lu.%02luV I=%lu.%03luA P=%lu.%02luW S=%lu.%02luVA PF=%lu.%02lu RELAY=%s\r\n",
                     (unsigned long)(v / 100u),  (unsigned long)(v % 100u),
                     (unsigned long)(i / 1000u), (unsigned long)(i % 1000u),
                     (unsigned long)(p / 100u),  (unsigned long)(p % 100u),
                     (unsigned long)(s / 100u),  (unsigned long)(s % 100u),
                     (unsigned long)(pf / 100u), (unsigned long)(pf % 100u),
                     relay_str);
  if (len <= 0) {
    return;
  }
  if ((size_t)len >= sizeof(hlw_dbg_line)) {
    len = (int)sizeof(hlw_dbg_line) - 1;
  }

  if (HAL_UART_Transmit_IT(&DBG_UART, (uint8_t *)hlw_dbg_line, (uint16_t)len) == HAL_OK) {
    telemetry_req_pending = 0u;
  }
}

/* ============================================================================
 * KHỐI 4: KÍCH HOẠT FOTA BOOTLOADER
 * ============================================================================ */

/**
  * @brief  Ngắt tải 2kW an toàn, ghi cờ FOTA_MAGIC_FLAG vào RTC->BKP4R và Reset sang Bootloader.
  * @retval None (hệ thống tự reset ở cuối hàm).
  */
static void Trigger_FOTA_Update(void)
{
  fota_locked           = 1u;
  fota_trigger_pending  = 0u;
  telemetry_req_pending = 0u;

  /* Ngắt tải 2kW và hủy mọi phiên truyền/nhận UART6 đang dở dang */
  app_set_ssr_control(false);
  HAL_UART_Abort(&DBG_UART);

  /* Chớp nhanh LED PC13 3 chu kỳ xác nhận đã khóa vào chế độ Flash Mode */
  for (uint8_t i = 0; i < 6; i++) {
    LED_TOGGLE();
    HAL_Delay(60);
  }

  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();

  RTC->BKP4R = FOTA_MAGIC_FLAG;
  NVIC_SystemReset();
}

/* ============================================================================
 * KHỐI 5: HAL UART INTERRUPT CALLBACKS
 * ============================================================================ */

/**
  * @brief  Callback nhận từng byte lệnh từ ESP8266 qua USART6 (kết thúc bằng '\n').
  * @note   Hỗ trợ các lệnh: OTA_READY, GET_DATA, RELAY_ON, RELAY_OFF, RELAY_TOGGLE.
  * @param  huart: Con trỏ handle UART phát sinh ngắt.
  * @retval None
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == DBG_UART.Instance) {
    if (!fota_locked) {
      if (fota_rx_byte == '\n' || fota_rx_idx >= (FOTA_RX_BUF_SIZE - 1u)) {
        fota_rx_buf[fota_rx_idx] = '\0';

        if (strstr(fota_rx_buf, "OTA_READY") != NULL) {
          fota_locked          = 1u;
          fota_trigger_pending = 1u;
        } else if (strstr(fota_rx_buf, "GET_DATA") != NULL) {
          telemetry_req_pending = 1u;
        } else if (strstr(fota_rx_buf, "RELAY_ON") != NULL) {
          app_set_ssr_control(true);
          telemetry_req_pending = 1u;
        } else if (strstr(fota_rx_buf, "RELAY_OFF") != NULL) {
          app_set_ssr_control(false);
          telemetry_req_pending = 1u;
        } else if (strstr(fota_rx_buf, "RELAY_TOGGLE") != NULL) {
          app_toggle_ssr_control();
          telemetry_req_pending = 1u;
        }
        fota_rx_idx = 0u;
      } else if (fota_rx_byte != '\r') {
        fota_rx_buf[fota_rx_idx++] = (char)fota_rx_byte;
      }
    }
    HAL_UART_Receive_IT(&DBG_UART, &fota_rx_byte, 1);
  }
}

/**
  * @brief  Callback xử lý lỗi UART (Parity, Framing, Noise, Overrun) cho cả USART1 và USART6.
  * @param  huart: Con trỏ handle UART gặp lỗi.
  * @retval None
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == HLW_UART.Instance) {
    hlw_uart_errors++;
    hlw_last_error_code = HAL_UART_GetError(huart);
    hlw_uart_error      = true;
  } else if (huart->Instance == DBG_UART.Instance) {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    HAL_UART_AbortReceive_IT(&DBG_UART);
    HAL_UART_Receive_IT(&DBG_UART, &fota_rx_byte, 1);
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */