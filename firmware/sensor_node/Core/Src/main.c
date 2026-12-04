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
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* MPU-6050 registers (MPU-6000/MPU-6050 Register Map, Rev 4.2) */
#define MPU_ADDR               (0x68 << 1)
#define MPU_REG_SMPLRT_DIV     0x19
#define MPU_REG_CONFIG         0x1A
#define MPU_REG_GYRO_CONFIG    0x1B
#define MPU_REG_ACCEL_CONFIG   0x1C
#define MPU_REG_ACCEL_XOUT_H   0x3B
#define MPU_REG_PWR_MGMT_1     0x6B
#define MPU_REG_WHO_AM_I       0x75
#define MPU_WHO_AM_I_VALUE     0x68

/* DLPF_CFG = 2 (~94/98 Hz bandwidth), Fs = 1 kHz, SMPLRT_DIV = 3 -> 250 Hz */
#define MPU_DLPF_CFG           0x02
#define MPU_SMPLRT_DIV         0x03
#define SAMPLE_PERIOD_MS       4U

/* Telemetry packet: 28 bytes, CRC16-CCITT over bytes 0..25 */
#define PACKET_LEN             28U
#define PACKET_SYNC0           0xA5
#define PACKET_SYNC1           0x5A

/* Status byte bits */
#define STATUS_FAN_POWER       0x01
#define STATUS_HEARTBEAT_OK    0x02
#define STATUS_SENSOR_ERROR    0x04
#define STATUS_LINK_ABORT      0x08

/* Fan control: PWM on PB10 (TIM2_CH3, open-drain), MOSFET gate on PA9, tach on PA6 (TIM3_CH1) */
#define FAN_PWM_HZ             25000U
#define FAN_GATE_PORT          GPIOA
#define FAN_GATE_PIN           GPIO_PIN_9
#define TACH_PULSES_PER_REV    2U
#define TACH_SLOT_MS           250U
#define TACH_SLOTS             4U      /* RPM averaged over the last 1 s */

/* Ground station must send a command at least this often while the fan is powered */
#define HEARTBEAT_TIMEOUT_MS   500U

#define RX_RING_SIZE           64U
#define CMD_MAX_LEN            16U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static volatile uint8_t rxRing[RX_RING_SIZE];
static volatile uint16_t rxHead = 0;
static uint16_t rxTail = 0;
static char cmdLine[CMD_MAX_LEN];
static uint8_t cmdLen = 0;

static uint32_t pwmPeriodTicks = 0;
static uint8_t fanPowered = 0;
static uint8_t fanDutyPct = 0;
static uint8_t linkAbort = 0;
static uint8_t sensorOk = 0;
static uint32_t lastCommandMs = 0;

static uint16_t tachSlotCounts[TACH_SLOTS];
static uint8_t tachSlotIndex = 0;
static uint16_t tachLastCount = 0;
static uint32_t tachLastSlotMs = 0;
static uint16_t fanRpm = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void MPU_Init(void);
static uint8_t MPU_ReadRaw(uint8_t raw[14]);
static void Fan_Init(void);
static void Fan_SetDuty(uint8_t pct);
static void Fan_SetPower(uint8_t on);
static void Fan_Abort(uint8_t fromLinkLoss);
static void Tach_Init(void);
static void Tach_Update(uint32_t nowMs);
static void Command_Init(void);
static void Command_Poll(void);
static void Command_Handle(const char *cmd);
static uint16_t Crc16_Ccitt(const uint8_t *data, uint16_t len);
static void Packet_Build(uint8_t *pkt, uint16_t seq, uint32_t timeMs, const uint8_t raw[14], uint8_t status);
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
  uint8_t rawData[14];
  uint8_t packet[PACKET_LEN];
  uint16_t sequence = 0;
  uint32_t nextSampleMs = 0;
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
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Fan hardware comes up first so the gate is held low and the PWM line is driven low */
  Fan_Init();
  Tach_Init();
  MPU_Init();
  Command_Init();
  nextSampleMs = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Handle commands before reading the clock: Command_Handle stamps lastCommandMs with
       HAL_GetTick(), so reading nowMs afterwards keeps nowMs - lastCommandMs from going negative
       and wrapping to a huge unsigned value that would trip the failsafe */
    Command_Poll();
    uint32_t nowMs = HAL_GetTick();

    Tach_Update(nowMs);

    /* Link-loss failsafe: no command from the ground station while the fan is powered */
    if (fanPowered && (nowMs - lastCommandMs) > HEARTBEAT_TIMEOUT_MS)
    {
      Fan_Abort(1);
    }

    if ((int32_t)(nowMs - nextSampleMs) >= 0)
    {
      nextSampleMs += SAMPLE_PERIOD_MS;
      /* If the loop stalled, resync instead of sending a burst of late samples */
      if ((int32_t)(nowMs - nextSampleMs) > (int32_t)(10U * SAMPLE_PERIOD_MS))
      {
        nextSampleMs = nowMs + SAMPLE_PERIOD_MS;
      }

      uint8_t status = 0;
      if (!MPU_ReadRaw(rawData))
      {
        memset(rawData, 0, sizeof(rawData));
        status |= STATUS_SENSOR_ERROR;
      }
      if (fanPowered)
      {
        status |= STATUS_FAN_POWER;
      }
      if ((nowMs - lastCommandMs) <= HEARTBEAT_TIMEOUT_MS)
      {
        status |= STATUS_HEARTBEAT_OK;
      }
      if (linkAbort)
      {
        status |= STATUS_LINK_ABORT;
      }

      Packet_Build(packet, sequence, nowMs, rawData, status);
      HAL_UART_Transmit(&huart2, packet, PACKET_LEN, 10);
      sequence++;
    }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */
  /* Fast mode (400 kHz) so a 14-byte burst read fits inside the 4 ms sample period */
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* ---------------- MPU-6050 ---------------- */

static void MPU_WriteReg(uint8_t reg, uint8_t value)
{
  HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 10);
}

static void MPU_Init(void)
{
  uint8_t whoAmI = 0;

  MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x80);   /* device reset */
  HAL_Delay(100);
  MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x01);   /* wake, clock from gyro X PLL */
  HAL_Delay(10);
  MPU_WriteReg(MPU_REG_SMPLRT_DIV, MPU_SMPLRT_DIV);
  MPU_WriteReg(MPU_REG_CONFIG, MPU_DLPF_CFG);
  MPU_WriteReg(MPU_REG_GYRO_CONFIG, 0x00);  /* +/-250 deg/s */
  MPU_WriteReg(MPU_REG_ACCEL_CONFIG, 0x00); /* +/-2 g */

  if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, MPU_REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &whoAmI, 1, 10) == HAL_OK
      && whoAmI == MPU_WHO_AM_I_VALUE)
  {
    sensorOk = 1;
  }
}

/* Burst-read accel XYZ, temp, gyro XYZ (14 bytes, big-endian as sent by the sensor) */
static uint8_t MPU_ReadRaw(uint8_t raw[14])
{
  if (!sensorOk)
  {
    return 0;
  }
  return HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, MPU_REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT, raw, 14, 5) == HAL_OK;
}

/* ---------------- Fan control ---------------- */

static void Fan_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint32_t timerClockHz;

  /* MOSFET gate: push-pull output, starts low so the fan is unpowered */
  HAL_GPIO_WritePin(FAN_GATE_PORT, FAN_GATE_PIN, GPIO_PIN_RESET);
  gpio.Pin = FAN_GATE_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FAN_GATE_PORT, &gpio);

  /* PWM pin: open-drain so the fan's own pull-up supplies the high level (PB10 is 5 V tolerant) */
  gpio.Pin = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_AF_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOB, &gpio);

  /* TIM2 runs from APB1; the timer clock is doubled whenever the APB1 prescaler is not 1 */
  __HAL_RCC_TIM2_CLK_ENABLE();
  timerClockHz = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
  {
    timerClockHz *= 2U;
  }
  pwmPeriodTicks = timerClockHz / FAN_PWM_HZ;

  TIM2->CR1 = 0;
  TIM2->PSC = 0;
  TIM2->ARR = pwmPeriodTicks - 1U;
  TIM2->CCR3 = 0;                                                     /* 0 % duty = line held low */
  TIM2->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE; /* PWM mode 1 */
  TIM2->CCER = TIM_CCER_CC3E;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

  Fan_SetPower(0);
}

static void Fan_SetDuty(uint8_t pct)
{
  if (pct > 100U)
  {
    pct = 100U;
  }
  fanDutyPct = pct;
  TIM2->CCR3 = (pwmPeriodTicks * pct) / 100U;
}

static void Fan_SetPower(uint8_t on)
{
  if (on)
  {
    HAL_GPIO_WritePin(FAN_GATE_PORT, FAN_GATE_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    fanPowered = 1;
    linkAbort = 0;
  }
  else
  {
    /* Pull the PWM line low before the fan's ground is disconnected */
    Fan_SetDuty(0);
    HAL_GPIO_WritePin(FAN_GATE_PORT, FAN_GATE_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    fanPowered = 0;
  }
}

static void Fan_Abort(uint8_t fromLinkLoss)
{
  Fan_SetPower(0);
  if (fromLinkLoss)
  {
    linkAbort = 1;
  }
}

/* ---------------- Tachometer ---------------- */

/* TIM3 counts tach edges in hardware: external clock mode 1 on TI1 (PA6) */
static void Tach_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  gpio.Pin = GPIO_PIN_6;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;            /* tach output is open-collector */
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &gpio);

  __HAL_RCC_TIM3_CLK_ENABLE();
  TIM3->CR1 = 0;
  TIM3->PSC = 0;
  TIM3->ARR = 0xFFFF;
  TIM3->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1F;                       /* TI1 input, max filter */
  TIM3->CCER = 0;                                                         /* rising edge */
  TIM3->SMCR = TIM_SMCR_TS_2 | TIM_SMCR_TS_0                              /* trigger = TI1FP1 */
             | TIM_SMCR_SMS_2 | TIM_SMCR_SMS_1 | TIM_SMCR_SMS_0;          /* external clock mode 1 */
  TIM3->CNT = 0;
  TIM3->CR1 = TIM_CR1_CEN;

  tachLastCount = 0;
  tachLastSlotMs = HAL_GetTick();
}

static void Tach_Update(uint32_t nowMs)
{
  if ((nowMs - tachLastSlotMs) < TACH_SLOT_MS)
  {
    return;
  }
  tachLastSlotMs += TACH_SLOT_MS;

  uint16_t count = (uint16_t)TIM3->CNT;
  tachSlotCounts[tachSlotIndex] = (uint16_t)(count - tachLastCount);
  tachLastCount = count;
  tachSlotIndex = (uint8_t)((tachSlotIndex + 1U) % TACH_SLOTS);

  uint32_t pulses = 0;
  for (uint8_t i = 0; i < TACH_SLOTS; i++)
  {
    pulses += tachSlotCounts[i];
  }
  /* pulses over 1 s -> revolutions per minute */
  fanRpm = (uint16_t)((pulses * 60U) / TACH_PULSES_PER_REV);
}

/* ---------------- Commands from the ground station ---------------- */

/* Line-based ASCII commands: H (heartbeat), P1/P0 (fan power), D<0-100> (duty %), A (abort) */
static void Command_Init(void)
{
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
  HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void USART2_IRQHandler(void)
{
  uint32_t sr = USART2->SR;
  if (sr & (USART_SR_RXNE | USART_SR_ORE))
  {
    uint8_t byte = (uint8_t)USART2->DR;   /* reading DR clears RXNE and ORE */
    uint16_t next = (uint16_t)((rxHead + 1U) % RX_RING_SIZE);
    if (next != rxTail)
    {
      rxRing[rxHead] = byte;
      rxHead = next;
    }
  }
}

static void Command_Poll(void)
{
  while (rxTail != rxHead)
  {
    char c = (char)rxRing[rxTail];
    rxTail = (uint16_t)((rxTail + 1U) % RX_RING_SIZE);

    if (c == '\n' || c == '\r')
    {
      if (cmdLen > 0U)
      {
        cmdLine[cmdLen] = '\0';
        Command_Handle(cmdLine);
        cmdLen = 0;
      }
    }
    else if (cmdLen < (CMD_MAX_LEN - 1U))
    {
      cmdLine[cmdLen++] = c;
    }
    else
    {
      cmdLen = 0;   /* overlong line, drop it */
    }
  }
}

static void Command_Handle(const char *cmd)
{
  lastCommandMs = HAL_GetTick();

  switch (cmd[0])
  {
    case 'H':
      break;
    case 'A':
      Fan_Abort(0);
      break;
    case 'P':
      if (cmd[1] == '1')
      {
        Fan_SetPower(1);
      }
      else
      {
        Fan_SetPower(0);
      }
      break;
    case 'D':
      if (fanPowered)
      {
        Fan_SetDuty((uint8_t)atoi(&cmd[1]));
      }
      break;
    default:
      break;
  }
}

/* ---------------- Telemetry packet ---------------- */

static uint16_t Crc16_Ccitt(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0; bit < 8U; bit++)
    {
      crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

/* Layout: sync(2) seq(2) time_ms(4) raw sensor(14) rpm(2) status(1) duty(1) crc(2); multi-byte fields little-endian */
static void Packet_Build(uint8_t *pkt, uint16_t seq, uint32_t timeMs, const uint8_t raw[14], uint8_t status)
{
  pkt[0] = PACKET_SYNC0;
  pkt[1] = PACKET_SYNC1;
  pkt[2] = (uint8_t)(seq & 0xFF);
  pkt[3] = (uint8_t)(seq >> 8);
  pkt[4] = (uint8_t)(timeMs & 0xFF);
  pkt[5] = (uint8_t)(timeMs >> 8);
  pkt[6] = (uint8_t)(timeMs >> 16);
  pkt[7] = (uint8_t)(timeMs >> 24);
  memcpy(&pkt[8], raw, 14);
  pkt[22] = (uint8_t)(fanRpm & 0xFF);
  pkt[23] = (uint8_t)(fanRpm >> 8);
  pkt[24] = status;
  pkt[25] = fanDutyPct;

  uint16_t crc = Crc16_Ccitt(pkt, 26);
  pkt[26] = (uint8_t)(crc & 0xFF);
  pkt[27] = (uint8_t)(crc >> 8);
}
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
