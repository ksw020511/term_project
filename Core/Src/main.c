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
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * [데이터 흐름]
 *   TIM3 TRGO(20kHz) -> ADC1(PA0,PA1 스캔) -> DMA1_CH1(원형) -> 콜백(1kHz, 20스캔 평균)
 *        -> PWM 듀티 갱신(TIM3_CH1, PA6)   : 입력 변화에 1kHz로 반응
 *        -> PA7 토글(계측)
 *   main 루프(GetTick 주기 분리)
 *        -> ADC0 크기 -> LED 막대그래프(PB0~PB2)
 *        -> USART2 출력(ADC, PWM, LED 상태)
 *
 * [CLK 계산 근거]
 *   SYSCLK = HSI(8MHz) / 2 x PLL(16) = 4MHz x 16 = 64 MHz
 *   HCLK   = SYSCLK / AHB(1)  = 64 MHz
 *   PCLK1  = HCLK / APB1(2)   = 32 MHz  -> APB1 타이머 클럭 = PCLK1 x 2 = 64 MHz
 *   PCLK2  = HCLK / APB2(1)   = 64 MHz
 *   ADCCLK = PCLK2 / 6        = 10.667 MHz (<= 14 MHz)
 *   Flash Latency = 2 wait state (48MHz < SYSCLK <= 72MHz)
 *
 * [PWM 계산 근거]  TIM3_CH1 = PA6
 *   식  : f_PWM = f_TIM / ((PSC+1)(ARR+1))
 *   대입: 64 MHz / ((0+1)(3199+1)) = 64 MHz / 3200
 *   결과: 20 kHz
 *   설정: TIM3 PSC = 0, ARR = 3199
 *   듀티: CCR = D(%) x (ARR+1) / 100,  D = 50% -> CCR = 1600
 *   분해능: 1/3200 ~= 11.6 bit
 *
 * [UART 계산 근거]  USART2 = PA2(TX), PA3(RX), APB1 = 32 MHz
 *   식  : USARTDIV = f_PCLK1 / (16 x baud),  BRR = mantissa<<4 | fraction
 *   대입: 32 MHz / (16 x 115200) = 17.361
 *         mantissa = 17 (0x11), fraction = round(0.361 x 16) = 6
 *   결과: BRR = 0x116, 실제 baud = 32 MHz / (16 x 17.375) = 115108 bps
 *         오차 = (115108 - 115200) / 115200 = -0.08 %
 *   설정: 115200 bps, 8 data bit, no parity, 1 stop bit (8N1)
 *   프레임: 10 bit / 115200 = 86.8 us per byte
 *
 * [ADC 계산 근거]  ADC1 IN0(PA0), IN1(PA1), 스캔 모드, 외부 트리거 = TIM3 TRGO
 *   트리거: TIM3 업데이트 이벤트 = PWM 주기 = 20 kHz (50 us 간격)
 *   변환  : (55.5 + 12.5) cycle / 10.667 MHz = 6.375 us/ch
 *           2ch = 12.75 us < 50 us (다음 트리거 전에 변환 완료)
 *   평균  : 20스캔 평균 -> 20 x 50 us = 1 ms -> 채널당 1 kHz로 갱신
 *   DMA   : 원형 버퍼 80 반워드 = 2ch x 20스캔 x 2(반/전체)
 *           반 버퍼(40) 완료마다 콜백 -> 1 ms 주기
 *   분해능: 12 bit, 1 LSB = 3.3 V / 4096 = 0.806 mV
 *
 * [GPIO 설명]
 *   PB0~PB2 : 외부 LED 3개 (막대그래프), PA5 = LD2 하트비트
 *   막대그래프: ADC0 > 1024 -> LED1, > 2048 -> LED2, > 3072 -> LED3 (12bit의 1/4, 2/4, 3/4)
 *   PA7     : 계측용 토글 핀. 1kHz 처리 콜백마다 반전 -> 엣지 간격 1 ms, 주기 2 ms (500 Hz)
 *
 * [연계 계산 근거]  ADC0 -> PWM 듀티
 *   식  : CCR = ADC0 x ARR / 4095
 *   대입: ADC0 = 2048 (약 1.65 V) -> CCR = 2048 x 3199 / 4095 = 1599 (정수 나눗셈)
 *   결과: 듀티 = CCR / (ARR+1) = 1599 / 3200 = 49.97 %
 *   범위: ADC0 = 0 -> 0 %, ADC0 = 4095 -> CCR = 3199 -> 99.97 %
 *   갱신: DMA 콜백(1 ms)마다 CCR 갱신 -> 입력 변화에 1 kHz로 반응
 */
#define PWM_MAX_ARR   3199                  /* TIM3 Period (.ioc 값과 동일해야 함) */
#define UART_PERIOD   300                   /* UART 출력 주기 [ms] */
#define N_CH          2                     /* ADC 채널 수 (PA0, PA1) */
#define N_SCAN        20                    /* 20스캔 평균 -> 1kHz 갱신 */
#define BUF_LEN       (N_CH * N_SCAN * 2)   /* 2ch x 20스캔 x 2(반/전체) = 80 반워드 */
#define LED_PERIOD    20                    /* LED 막대그래프 갱신 주기 [ms] */
#define HB_PERIOD     500                   /* LD2 하트비트 주기 [ms] */
#define TH1           1024                  /* 막대그래프 임계값 (1/4) */
#define TH2           2048                  /* (2/4) */
#define TH3           3072                  /* (3/4) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint16_t adc_buf[BUF_LEN];           /* DMA 원형 버퍼 */
static volatile uint32_t avg_ch[N_CH];      /* 채널별 평균값 */
static volatile uint32_t pwm_pulse;         /* 현재 PWM CCR 값 (출력 표시용) */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint8_t bar_pattern(uint32_t adc0);
static void Set_GPIO_LED3(uint8_t pattern);
static void print_state(uint32_t adc0, uint32_t adc1, uint32_t pwm, uint8_t pattern);
static void process_half(const uint16_t *p);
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* UART 부팅 메시지 */
  const char boot_msg[] = "\r\n=== System Start (ADC 1kHz / PWM 20kHz / UART 115200) ===\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)boot_msg, sizeof(boot_msg) - 1, 100);

  /* ADC 캘리브레이션 -> DMA 수집 시작(트리거 대기) -> TIM3 시작(트리거 발생)
   * PWM 듀티는 DMA 콜백(process_half)이 ADC0 값으로 갱신한다. 초기 CCR = 0 */
  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, BUF_LEN);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

  uint32_t t_led = 0, t_uart = 0, t_hb = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    uint32_t a0 = avg_ch[0];
    uint32_t a1 = avg_ch[1];

    /* ADC0 -> LED 막대그래프 */
    if ((now - t_led) >= LED_PERIOD) {
      t_led = now;
      Set_GPIO_LED3(bar_pattern(a0));
    }

    /* UART 출력: ADC 평균값 + PWM CCR + LED 상태 */
    if ((now - t_uart) >= UART_PERIOD) {
      t_uart = now;
      print_state(a0, a1, pwm_pulse, bar_pattern(a0));
    }

    /* 하트비트 */
    if ((now - t_hb) >= HB_PERIOD) {
      t_hb = now;
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3199;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin PA7 */
  GPIO_InitStruct.Pin = LD2_Pin|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ADC0 크기 -> LED 패턴 (bit0=PB0, bit1=PB1, bit2=PB2) */
static uint8_t bar_pattern(uint32_t adc0)
{
  uint8_t p = 0;
  if (adc0 > TH1) p |= 0x01;
  if (adc0 > TH2) p |= 0x02;
  if (adc0 > TH3) p |= 0x04;
  return p;
}

static void Set_GPIO_LED3(uint8_t pattern)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, (pattern & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, (pattern & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, (pattern & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* USART2로 상태 출력 (snprintf + HAL_UART_Transmit, printf 미사용) */
static void print_state(uint32_t adc0, uint32_t adc1, uint32_t pwm, uint8_t pattern)
{
  const char *bar;
  char line[80];
  switch (pattern) {
    case 0x00: bar = "---"; break;
    case 0x01: bar = "*--"; break;
    case 0x03: bar = "**-"; break;
    case 0x07: bar = "***"; break;
    default:   bar = "???"; break;
  }
  int n = snprintf(line, sizeof(line), "CH0=%4lu CH1=%4lu | PWM=%4lu/%d | LED:%s\r\n",
                   (unsigned long)adc0, (unsigned long)adc1, (unsigned long)pwm,
                   PWM_MAX_ARR, bar);
  if (n > 0) {
    HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)n, 100);
  }
}

/* 1kHz 처리: PA7 토글(계측) -> 20스캔 평균 -> PWM 듀티 갱신 */
static void process_half(const uint16_t *p)
{
  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_7);     /* AD2 계측용 (엣지 간격 1ms) */

  uint32_t sum[N_CH] = {0};
  for (uint32_t i = 0; i < N_SCAN; i++) {
    for (uint32_t c = 0; c < N_CH; c++) {
      sum[c] += p[i * N_CH + c];
    }
  }
  for (uint32_t c = 0; c < N_CH; c++) {
    avg_ch[c] = sum[c] / N_SCAN;
  }

  /* ADC0(0~4095) -> PWM CCR(0~3199): 콜백(1kHz)에서 바로 반영 */
  uint32_t pulse = (avg_ch[0] * PWM_MAX_ARR) / 4095U;
  pwm_pulse = pulse;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
}

/* DMA 반/전체 완료 콜백 (HAL weak 함수 재정의) */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1) process_half(&adc_buf[0]);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1) process_half(&adc_buf[BUF_LEN / 2]);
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