/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F401CCU6 UART FOTA Bootloader (USART6 <-> ESP8266)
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef void (*pFunction)(void);
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* --- 1. Phân vùng bộ nhớ Flash & RAM (STM32F401CCU6) --- */
#define APP_START_ADDR          0x08008000U  /* Sector 2: Bắt đầu vùng Application (224 KB) */
#define APP_SECTOR3_ADDR        0x0800C000U  /* Sector 3 (16 KB)  */
#define APP_SECTOR4_ADDR        0x08010000U  /* Sector 4 (64 KB)  */
#define APP_SECTOR5_ADDR        0x08020000U  /* Sector 5 (128 KB) */
#define SRAM_START_ADDR         0x20000000U
#define SRAM_END_ADDR           0x20010000U  /* 64 KB SRAM */
#define FOTA_MAGIC_FLAG         0xDEADBEEFU  /* Cờ yêu cầu FOTA lưu trong RTC->BKP4R */

/* --- 2. Giao thức khung truyền FOTA (UART6 - 115200 bps) --- */
#define FOTA_SOF_BYTE0          0xAAu
#define FOTA_SOF_BYTE1          0x55u
#define CMD_REQUEST_OTA         0xA0u
#define CMD_DATA_PACKET         0x01u
#define CMD_END_PACKET          0x02u
#define RESP_ACK                0x06u
#define RESP_NACK               0x15u

#define FOTA_MAX_PAYLOAD        512u
#define FOTA_SYNC_MAX_RETRIES   20u
#define FOTA_CRC_INIT           0xFFFFu
#define FOTA_CRC_POLY           0x1021u

/* --- 3. Fallback chân GPIO (nếu CubeMX không sinh tên tương ứng trong main.h) --- */
#ifndef LED_BUILTIN_Pin
#define LED_BUILTIN_Pin         GPIO_PIN_13
#define LED_BUILTIN_GPIO_Port   GPIOC
#endif

#ifndef SW_MAIN_Pin
#define SW_MAIN_Pin             GPIO_PIN_0
#define SW_MAIN_GPIO_Port       GPIOA
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* LED PC13 trên Black Pill tích cực mức LOW */
#define LED_ON()                HAL_GPIO_WritePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin, GPIO_PIN_RESET)
#define LED_OFF()               HAL_GPIO_WritePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin, GPIO_PIN_SET)
#define LED_TOGGLE()            HAL_GPIO_TogglePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */
/* Bộ đệm tĩnh cho nhận gói FOTA (tránh cấp phát >1 KB trên Stack) */
static uint8_t s_rxPayload[FOTA_MAX_PAYLOAD + 4u];    /* 512 byte data + 2 byte CRC (dư đệm căn lề 4 byte) */
static uint8_t s_crcBuf[FOTA_MAX_PAYLOAD + 3u];       /* 3 byte meta (cmd + len) + 512 byte data */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART6_UART_Init(void);

/* USER CODE BEGIN PFP */
/* --- Khối 1: Tiện ích & Giao diện phần cứng --- */
static uint16_t          Calc_CRC16(const uint8_t *data, uint16_t len);
static void              LED_Signal_Error(void);
static uint8_t           Is_Rescue_Key_Pressed(void);
static void              UART_SendByte(uint8_t byte);

/* --- Khối 2: Quản lý Flash & Chuyển tiếp Application --- */
static HAL_StatusTypeDef Erase_Sector_If_Needed(uint32_t addr);
static void              Jump_To_App(void);

/* --- Khối 3: Giao thức nhận & nạp FOTA --- */
static uint8_t           Receive_And_Flash_Firmware(void);

/* --- Khối 4: Điều phối chính Bootloader --- */
static void              Bootloader_Main(void);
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

  /* USER CODE END 1 */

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
  MX_USART6_UART_Init();

  /* USER CODE BEGIN 2 */
  Bootloader_Main();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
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

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{
  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USER_LED_GPIO_Port, USER_LED_Pin, GPIO_PIN_RESET);

  /* Configure GPIO pin : USER_LED_Pin */
  GPIO_InitStruct.Pin = USER_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USER_LED_GPIO_Port, &GPIO_InitStruct);

  /* Configure GPIO pin : FLASH_MODE_Pin */
  GPIO_InitStruct.Pin = FLASH_MODE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(FLASH_MODE_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ============================================================================
 * KHỐI 1: TIỆN ÍCH & GIAO DIỆN PHẦN CỨNG
 * ============================================================================ */

/**
  * @brief  Tính mã kiểm tra CRC16-CCITT (Poly 0x1021, Init 0xFFFF).
  * @param  data: Con trỏ tới mảng dữ liệu cần tính CRC.
  * @param  len:  Độ dài dữ liệu tính theo byte.
  * @retval Giá trị CRC16 16-bit.
  */
static uint16_t Calc_CRC16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = FOTA_CRC_INIT;

  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t j = 0; j < 8; j++) {
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ FOTA_CRC_POLY) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

/**
  * @brief  Chớp LED PC13 nhanh 5 chu kỳ để báo lỗi truyền UART, sai CRC hoặc lỗi ghi Flash.
  * @retval None
  */
static void LED_Signal_Error(void)
{
  for (uint8_t i = 0; i < 10; i++) {
    LED_TOGGLE();
    HAL_Delay(80);
  }
  LED_OFF();
}

/**
  * @brief  Kiểm tra nút nhấn cứu hộ (PA0, Pull-up, nhấn giữ mức LOW >= 250 ms).
  * @retval 1 nếu nút đang được nhấn giữ hợp lệ, 0 nếu không.
  */
static uint8_t Is_Rescue_Key_Pressed(void)
{
  if (HAL_GPIO_ReadPin(SW_MAIN_GPIO_Port, SW_MAIN_Pin) == GPIO_PIN_RESET) {
    HAL_Delay(250);
    if (HAL_GPIO_ReadPin(SW_MAIN_GPIO_Port, SW_MAIN_Pin) == GPIO_PIN_RESET) {
      return 1u;
    }
  }
  return 0u;
}

/**
  * @brief  Gửi 1 byte phản hồi/yêu cầu qua USART6 tới ESP8266.
  * @param  byte: Giá trị byte cần gửi (CMD_REQUEST_OTA, RESP_ACK, RESP_NACK).
  * @retval None
  */
static void UART_SendByte(uint8_t byte)
{
  HAL_UART_Transmit(&huart6, &byte, 1, 100);
}

/* ============================================================================
 * KHỐI 2: QUẢN LÝ FLASH & CHUYỂN TIẾP APPLICATION
 * ============================================================================ */

/**
  * @brief  Xóa đúng Sector Flash tương ứng khi địa chỉ ghi chạm mốc bắt đầu Sector mới.
  * @note   Chỉ xóa lười (lazy erase) để bảo toàn App cũ nếu bắt tay FOTA thất bại.
  * @param  addr: Địa chỉ Flash sắp ghi dữ liệu.
  * @retval HAL_OK nếu không cần xóa hoặc xóa thành công; ngược lại trả về mã lỗi HAL.
  */
static HAL_StatusTypeDef Erase_Sector_If_Needed(uint32_t addr)
{
  uint32_t sector;

  if (addr == APP_START_ADDR)        sector = FLASH_SECTOR_2; /* 16 KB  */
  else if (addr == APP_SECTOR3_ADDR) sector = FLASH_SECTOR_3; /* 16 KB  */
  else if (addr == APP_SECTOR4_ADDR) sector = FLASH_SECTOR_4; /* 64 KB  */
  else if (addr == APP_SECTOR5_ADDR) sector = FLASH_SECTOR_5; /* 128 KB */
  else return HAL_OK;

  FLASH_EraseInitTypeDef eraseInit = {0};
  uint32_t sectorError = 0;

  eraseInit.TypeErase    = FLASH_TYPEERASE_SECTORS;
  eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  eraseInit.Sector       = sector;
  eraseInit.NbSectors    = 1;

  return HAL_FLASHEx_Erase(&eraseInit, &sectorError);
}

/**
  * @brief  Giải phóng toàn bộ ngoại vi, ngắt và nhảy sang vùng Application (0x08008000).
  * @retval None (không quay lại hàm gọi).
  */
static void Jump_To_App(void)
{
  uint32_t appStack = *(__IO uint32_t *)APP_START_ADDR;
  uint32_t appEntry = *(__IO uint32_t *)(APP_START_ADDR + 4U);

  __disable_irq();

  /* Tắt SysTick để tránh phát sinh ngắt trong lúc chuyển ngữ cảnh */
  SysTick->CTRL = 0;
  SysTick->LOAD = 0;
  SysTick->VAL  = 0;

  HAL_RCC_DeInit();
  HAL_DeInit();

  /* Xóa toàn bộ cờ kích hoạt và chờ xử lý của NVIC */
  for (uint8_t i = 0; i < 8; i++) {
    NVIC->ICER[i] = 0xFFFFFFFFU;
    NVIC->ICPR[i] = 0xFFFFFFFFU;
  }

  __set_MSP(appStack);
  __enable_irq();

  ((pFunction)appEntry)();
}

/* ============================================================================
 * KHỐI 3: GIAO THỨC NHẬN & NẠP FOTA QUA USART6
 * ============================================================================ */

/**
  * @brief  Bắt tay 0xA0 với ESP8266, nhận các khung dữ liệu [0xAA 0x55 | CMD | LEN | DATA | CRC16]
  *         và ghi dần vào vùng Application Flash.
  * @retval 1 nếu nạp hoàn tất (nhận đủ CMD_END_PACKET), 0 nếu timeout hoặc gặp lỗi.
  */
static uint8_t Receive_And_Flash_Firmware(void)
{
  uint8_t  header[2];
  uint8_t  meta[3];
  uint32_t writeAddr     = APP_START_ADDR;
  uint8_t  isFirstPacket = 1u;
  uint8_t  flashUnlocked = 0u;

  while (1) {
    /* 1. Đồng bộ byte mở đầu khung (0xAA) */
    if (isFirstPacket) {
      uint8_t gotSync = 0u;
      for (uint8_t wait = 0; wait < FOTA_SYNC_MAX_RETRIES; wait++) {
        LED_TOGGLE();
        UART_SendByte(CMD_REQUEST_OTA);

        if (HAL_UART_Receive(&huart6, &header[0], 1, 300) == HAL_OK &&
            header[0] == FOTA_SOF_BYTE0) {
          gotSync = 1u;
          break;
        }
      }
      if (!gotSync) break;
    } else {
      if (HAL_UART_Receive(&huart6, &header[0], 1, 3000) != HAL_OK) break;
      if (header[0] != FOTA_SOF_BYTE0) continue;
    }

    /* 2. Kiểm tra byte mở đầu thứ hai (0x55) */
    if (HAL_UART_Receive(&huart6, &header[1], 1, 500) != HAL_OK) break;
    if (header[1] != FOTA_SOF_BYTE1) continue;

    /* 3. Đọc Metadata: CMD (1 byte) + LEN (2 byte Little-Endian) */
    if (HAL_UART_Receive(&huart6, meta, 3, 500) != HAL_OK) break;
    uint8_t  cmd = meta[0];
    uint16_t len = (uint16_t)meta[1] | ((uint16_t)meta[2] << 8);

    if (len > FOTA_MAX_PAYLOAD) {
      UART_SendByte(RESP_NACK);
      continue;
    }

    /* 4. Đọc Payload + 2 byte CRC16 ở cuối khung */
    if (HAL_UART_Receive(&huart6, s_rxPayload, (uint16_t)(len + 2u), 1000) != HAL_OK) break;

    uint16_t recvCrc = (uint16_t)s_rxPayload[len] | ((uint16_t)s_rxPayload[len + 1u] << 8);
    s_crcBuf[0] = meta[0];
    s_crcBuf[1] = meta[1];
    s_crcBuf[2] = meta[2];
    for (uint16_t i = 0; i < len; i++) {
      s_crcBuf[3u + i] = s_rxPayload[i];
    }

    if (Calc_CRC16(s_crcBuf, (uint16_t)(len + 3u)) != recvCrc) {
      UART_SendByte(RESP_NACK);
      continue;
    }

    /* 5. Xử lý gói kết thúc (CMD_END_PACKET) */
    if (cmd == CMD_END_PACKET) {
      if (flashUnlocked) HAL_FLASH_Lock();
      LED_OFF();
      UART_SendByte(RESP_ACK);
      return 1u;
    }

    /* 6. Xử lý gói dữ liệu (CMD_DATA_PACKET): Mở khóa, xóa Sector nếu cần và ghi Word */
    if (cmd == CMD_DATA_PACKET) {
      if (!flashUnlocked) {
        HAL_FLASH_Unlock();
        flashUnlocked = 1u;
      }

      if (Erase_Sector_If_Needed(writeAddr) != HAL_OK) {
        UART_SendByte(RESP_NACK);
        break;
      }

      isFirstPacket = 0u;
      while ((len % 4u) != 0u) {
        s_rxPayload[len++] = 0xFFu;
      }

      uint8_t writeOk = 1u;
      for (uint16_t i = 0; i < len; i += 4u) {
        uint32_t word = *(uint32_t *)&s_rxPayload[i];
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, writeAddr, word) != HAL_OK) {
          writeOk = 0u;
          break;
        }
        writeAddr += 4u;
      }

      if (writeOk) {
        LED_TOGGLE();
        UART_SendByte(RESP_ACK);
      } else {
        UART_SendByte(RESP_NACK);
        break;
      }
    }
  }

  if (flashUnlocked) HAL_FLASH_Lock();
  LED_Signal_Error();
  return 0u;
}

/* ============================================================================
 * KHỐI 4: ĐIỀU PHỐI CHÍNH BOOTLOADER
 * ============================================================================ */

/**
  * @brief  Quyết định vào chế độ nạp FOTA hay nhảy thẳng sang Application.
  * @note   Vào FOTA khi thỏa 1 trong 3 điều kiện:
  *         (1) Có cờ FOTA_MAGIC_FLAG trong RTC->BKP4R
  *         (2) Chưa có Application hợp lệ tại 0x08008000
  *         (3) Người dùng nhấn giữ nút cứu hộ PA0 khi khởi động
  * @retval None
  */
static void Bootloader_Main(void)
{
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();

  uint32_t appStack   = *(__IO uint32_t *)APP_START_ADDR;
  uint8_t  isAppValid = (appStack >= SRAM_START_ADDR && appStack <= SRAM_END_ADDR) ? 1u : 0u;
  uint8_t  fotaFlag   = (RTC->BKP4R == FOTA_MAGIC_FLAG) ? 1u : 0u;

  /* Xóa cờ FOTA ngay lập tức để tránh kẹt vòng lặp nạp lại sau khi reset */
  if (fotaFlag) {
    RTC->BKP4R = 0U;
  }

  if (fotaFlag || !isAppValid || Is_Rescue_Key_Pressed()) {
    if (Receive_And_Flash_Firmware()) {
      HAL_Delay(50);
      Jump_To_App();
    } else if (isAppValid) {
      /* Bắt tay thất bại nhưng App cũ vẫn nguyên vẹn -> quay lại chạy App cũ */
      Jump_To_App();
    } else {
      NVIC_SystemReset();
    }
  } else {
    Jump_To_App();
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