/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_START_ADDR    0x08008000U
#define FOTA_MAGIC_FLAG   0xDEADBEEFU

#define CMD_REQUEST_OTA   0xA0
#define CMD_DATA_PACKET   0x01
#define CMD_END_PACKET    0x02
#define RESP_ACK          0x06
#define RESP_NACK         0x15

#ifndef LED_BUILTIN_Pin
#define LED_BUILTIN_Pin        GPIO_PIN_13
#define LED_BUILTIN_GPIO_Port  GPIOC
#endif

#ifndef SW_MAIN_Pin
#define SW_MAIN_Pin            GPIO_PIN_0
#define SW_MAIN_GPIO_Port      GPIOA
#endif

#ifndef SSR_CTRL_Pin
#define SSR_CTRL_Pin           GPIO_PIN_2
#define SSR_CTRL_GPIO_Port     GPIOA
#endif

/* LED PC13 tren bo Black Pill tich cuc muc LOW */
#define LED_ON()      HAL_GPIO_WritePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin, GPIO_PIN_RESET)
#define LED_OFF()     HAL_GPIO_WritePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin, GPIO_PIN_SET)
#define LED_TOGGLE()  HAL_GPIO_TogglePin(LED_BUILTIN_GPIO_Port, LED_BUILTIN_Pin)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */
typedef void (*pFunction)(void);

static uint16_t Calc_CRC16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFu;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t j = 0; j < 8; j++) {
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

/* Chop den nhanh 5 lan bao loi truyen UART, sai CRC hoac loi ghi Flash */
static void LED_Signal_Error(void)
{
  for (uint8_t i = 0; i < 10; i++) {
    LED_TOGGLE();
    HAL_Delay(80);
  }
  LED_OFF();
}

/* Kiem tra nut nhan cuu ho SW_MAIN (PA0 - Pull-down, nhan giu muc HIGH) */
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
/* Xoa toan bo vung Application: Sector 2, 3, 4, 5 = 224 KB (STM32F401CCU6) */

/* Nhan khung du lieu tu ESP8266 qua USART6 va ghi vao Flash */


/* Giai phong ngoai vi Bootloader va nhay sang Application */
static void Jump_To_App(void)
{
  uint32_t appStack = *(__IO uint32_t *)APP_START_ADDR;
  uint32_t appEntry = *(__IO uint32_t *)(APP_START_ADDR + 4U);

  __disable_irq();

  SysTick->CTRL = 0;
  SysTick->LOAD = 0;
  SysTick->VAL  = 0;

  HAL_RCC_DeInit();
  HAL_DeInit();

  for (uint8_t i = 0; i < 8; i++) {
    NVIC->ICER[i] = 0xFFFFFFFFU;
    NVIC->ICPR[i] = 0xFFFFFFFFU;
  }

  __set_MSP(appStack);
  __enable_irq();

  ((pFunction)appEntry)();
}

/* Chi xoa dung Sector sap ghi khi dia chi cham moc Sector moi */
static HAL_StatusTypeDef Erase_Sector_If_Needed(uint32_t addr)
{
  uint32_t sector = 0xFFFFFFFFU;
  if (addr == 0x08008000U)      sector = FLASH_SECTOR_2; /* 16 KB */
  else if (addr == 0x0800C000U) sector = FLASH_SECTOR_3; /* 16 KB */
  else if (addr == 0x08010000U) sector = FLASH_SECTOR_4; /* 64 KB */
  else if (addr == 0x08020000U) sector = FLASH_SECTOR_5; /* 128 KB */
  else return HAL_OK;

  FLASH_EraseInitTypeDef eraseInit = {0};
  uint32_t sectorError = 0;
  eraseInit.TypeErase    = FLASH_TYPEERASE_SECTORS;
  eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  eraseInit.Sector       = sector;
  eraseInit.NbSectors    = 1;
  return HAL_FLASHEx_Erase(&eraseInit, &sectorError);
}

static uint8_t Receive_And_Flash_Firmware(void)
{
  uint8_t  header[2];
  uint8_t  meta[3];
  uint8_t  payload[516];
  uint8_t  crcBuf[515];
  uint32_t writeAddr = APP_START_ADDR;
  uint8_t  txByte;
  uint8_t  isFirstPacket = 1u;
  uint8_t  flashUnlocked = 0u;

  /* Khong xoa Flash o day - chi gui 0xA0 cho ESP8266 phan hoi */
  txByte = CMD_REQUEST_OTA;
  HAL_UART_Transmit(&huart6, &txByte, 1, 100);

  /* Xoa bo lenh HAL_UART_Transmit le o phia tren while (1) */
  while (1) {
    if (isFirstPacket) {
      uint8_t gotSync = 0u;
      for (uint8_t wait = 0; wait < 20; wait++) {
        LED_TOGGLE();
        txByte = CMD_REQUEST_OTA;
        HAL_UART_Transmit(&huart6, &txByte, 1, 50);

        if (HAL_UART_Receive(&huart6, &header[0], 1, 300) == HAL_OK && header[0] == 0xAAu) {
          gotSync = 1u;
          break;
        }
      }
      if (!gotSync) break;
    } else {
      if (HAL_UART_Receive(&huart6, &header[0], 1, 3000) != HAL_OK) break;
      if (header[0] != 0xAAu) continue;
    }

    if (HAL_UART_Receive(&huart6, &header[1], 1, 500) != HAL_OK) break;
    if (header[1] != 0x55u) continue;

    if (HAL_UART_Receive(&huart6, meta, 3, 500) != HAL_OK) break;
    uint8_t  cmd = meta[0];
    uint16_t len = (uint16_t)meta[1] | ((uint16_t)meta[2] << 8);

    if (len > 512u) {
      txByte = RESP_NACK;
      HAL_UART_Transmit(&huart6, &txByte, 1, 100);
      continue;
    }

    if (HAL_UART_Receive(&huart6, payload, (uint16_t)(len + 2u), 1000) != HAL_OK) break;

    uint16_t recvCrc = (uint16_t)payload[len] | ((uint16_t)payload[len + 1u] << 8);
    crcBuf[0] = meta[0];
    crcBuf[1] = meta[1];
    crcBuf[2] = meta[2];
    for (uint16_t i = 0; i < len; i++) crcBuf[3u + i] = payload[i];

    if (Calc_CRC16(crcBuf, (uint16_t)(len + 3u)) != recvCrc) {
      txByte = RESP_NACK;
      HAL_UART_Transmit(&huart6, &txByte, 1, 100);
      continue;
    }

    if (cmd == CMD_END_PACKET) {
      if (flashUnlocked) HAL_FLASH_Lock();
      LED_OFF();
      txByte = RESP_ACK;
      HAL_UART_Transmit(&huart6, &txByte, 1, 100);
      return 1u;
    }

    if (cmd == CMD_DATA_PACKET) {
      if (!flashUnlocked) {
        HAL_FLASH_Unlock();
        flashUnlocked = 1u;
      }

      if (Erase_Sector_If_Needed(writeAddr) != HAL_OK) {
        txByte = RESP_NACK;
        HAL_UART_Transmit(&huart6, &txByte, 1, 100);
        break;
      }

      isFirstPacket = 0u;
      while ((len % 4u) != 0u) payload[len++] = 0xFFu;

      uint8_t writeOk = 1u;
      for (uint16_t i = 0; i < len; i += 4u) {
        uint32_t word = *(uint32_t *)&payload[i];
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, writeAddr, word) != HAL_OK) {
          writeOk = 0u;
          break;
        }
        writeAddr += 4u;
      }

      if (writeOk) {
        LED_TOGGLE();
        txByte = RESP_ACK;
        HAL_UART_Transmit(&huart6, &txByte, 1, 100);
      } else {
        txByte = RESP_NACK;
        HAL_UART_Transmit(&huart6, &txByte, 1, 100);
        break;
      }
    }
  }

  if (flashUnlocked) HAL_FLASH_Lock();
  LED_Signal_Error();
  return 0u;
}

static void Bootloader_Main(void)
{
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();

  uint32_t appStack   = *(__IO uint32_t *)APP_START_ADDR;
  uint8_t  isAppValid = (appStack >= 0x20000000U && appStack <= 0x20010000U) ? 1u : 0u;
  uint8_t  fotaFlag   = (RTC->BKP4R == FOTA_MAGIC_FLAG) ? 1u : 0u;

  /* Xoa co ngay lap tuc de khong bi lap xoa sau khi nap bang ST-LINK */
  if (fotaFlag) {
    RTC->BKP4R = 0U;
  }

  if (fotaFlag || !isAppValid || Is_Rescue_Key_Pressed()) {
    if (Receive_And_Flash_Firmware()) {
      HAL_Delay(50);
      Jump_To_App();
    } else if (isAppValid) {
      /* Neu ESP8266 chua gui du lieu ma App cu van con nguyen -> quay lai App cu */
      Jump_To_App();
    } else {
      NVIC_SystemReset();
    }
  } else {
    Jump_To_App();
  }
}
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
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USER_LED_GPIO_Port, USER_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_LED_Pin */
  GPIO_InitStruct.Pin = USER_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USER_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : FLASH_MODE_Pin */
  GPIO_InitStruct.Pin = FLASH_MODE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(FLASH_MODE_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
