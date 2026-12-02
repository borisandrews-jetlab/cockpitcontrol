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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "queue.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
typedef StaticQueue_t osStaticMessageQDef_t;
/* USER CODE BEGIN PTD */
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z1;
    int16_t z2;
    uint8_t buttons;
    uint8_t alarm;
    TickType_t timestamp;
} JoystickData_t;

typedef struct {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
} CanRxFrame_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define JOY_BTN1_Msk    (1U << 0)
#define JOY_BTN2_Msk    (1U << 1)
#define JOY_BTN3_Msk    (1U << 2)

#define JOY_ALM_Y_Msk   (1U << 0)
#define JOY_ALM_X_Msk   (1U << 1)
#define JOY_ALM_Z1_Msk  (1U << 2)
#define JOY_ALM_Z2_Msk  (1U << 3)
#define JOY_ALM_ANY_Msk (JOY_ALM_Y_Msk | JOY_ALM_X_Msk | JOY_ALM_Z1_Msk | JOY_ALM_Z2_Msk)

#define JOY_DIR_X_AWAY    (1U << 0)   // "от себя" -> будем считать это +
#define JOY_DIR_X_TOWARD  (1U << 1)   // "на себя" -> -
#define JOY_DIR_Y_LEFT    (1U << 2)   // -
#define JOY_DIR_Y_RIGHT   (1U << 3)   // +
#define JOY_DIR_Z2_CW     (1U << 4)   // по часовой -> +
#define JOY_DIR_Z2_CCW    (1U << 5)   // против часовой -> -
#define JOY_DIR_Z1_UP     (1U << 6)   // +
#define JOY_DIR_Z1_DOWN   (1U << 7)   // -

#define SBUS_PERIOD_MS      14      // стандартный SBUS, 71 Гц
#define SBUS_STALE_MS       150     // ~3.75× реального периода CAN (~40мс с учётом alternating-канала)

#define SBUS_START_BYTE     0x0F
#define SBUS_END_BYTE       0x00
#define SBUS_MIN            172
#define SBUS_MID            992
#define SBUS_MAX            1811

#define SBUS_FLAG_FRAMELOST (1U << 2)
#define SBUS_FLAG_FAILSAFE  (1U << 3)

#define JOY_MAG_MAX         255     // максимальная амплитуда оси джойстика (эмпирически подтверждено)

#define ADC_DMA_BUF_SIZE     8       // сэмплов в кольцевом DMA-буфере

// Калибровка под вашу схему делителя (R3=R4=10к, ток через R5 в АЦП пренебрежим):
// рычаг 0.5В/2.5В/4.5В -> на входе АЦП 0.25В/1.25В/2.25В -> коды при Vref=3.3В, 12 бит
#define ADC_CODE_MIN         310
#define ADC_CODE_MID         1551
#define ADC_CODE_MAX         2792

#define HANDLE_EMA_ALPHA_NUM 3       // коэффициент EMA-фильтра = 3/10 = 0.3
#define HANDLE_EMA_ALPHA_DEN 10

#define STACK_WARN_THRESHOLD_WORDS   32   // ~128 байт остатка — ниже уже тревожно
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

CAN_HandleTypeDef hcan;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;

/* Definitions for idleTask */
osThreadId_t idleTaskHandle;
uint32_t idleTaskBuffer[ 128 ];
osStaticThreadDef_t idleTaskControlBlock;
const osThreadAttr_t idleTask_attributes = {
  .name = "idleTask",
  .cb_mem = &idleTaskControlBlock,
  .cb_size = sizeof(idleTaskControlBlock),
  .stack_mem = &idleTaskBuffer[0],
  .stack_size = sizeof(idleTaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SBUS_TX_Task */
osThreadId_t SBUS_TX_TaskHandle;
uint32_t SBUS_TX_TaskBuffer[ 256 ];
osStaticThreadDef_t SBUS_TX_TaskControlBlock;
const osThreadAttr_t SBUS_TX_Task_attributes = {
  .name = "SBUS_TX_Task",
  .cb_mem = &SBUS_TX_TaskControlBlock,
  .cb_size = sizeof(SBUS_TX_TaskControlBlock),
  .stack_mem = &SBUS_TX_TaskBuffer[0],
  .stack_size = sizeof(SBUS_TX_TaskBuffer),
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for CAN_RX_Task */
osThreadId_t CAN_RX_TaskHandle;
uint32_t CAN_RX_TaskBuffer[ 256 ];
osStaticThreadDef_t CAN_RX_TaskControlBlock;
const osThreadAttr_t CAN_RX_Task_attributes = {
  .name = "CAN_RX_Task",
  .cb_mem = &CAN_RX_TaskControlBlock,
  .cb_size = sizeof(CAN_RX_TaskControlBlock),
  .stack_mem = &CAN_RX_TaskBuffer[0],
  .stack_size = sizeof(CAN_RX_TaskBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for ADC_Filter_Task */
osThreadId_t ADC_Filter_TaskHandle;
uint32_t ADC_Filter_TaskBuffer[ 128 ];
osStaticThreadDef_t ADC_Filter_TaskControlBlock;
const osThreadAttr_t ADC_Filter_Task_attributes = {
  .name = "ADC_Filter_Task",
  .cb_mem = &ADC_Filter_TaskControlBlock,
  .cb_size = sizeof(ADC_Filter_TaskControlBlock),
  .stack_mem = &ADC_Filter_TaskBuffer[0],
  .stack_size = sizeof(ADC_Filter_TaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Diag_Task */
osThreadId_t Diag_TaskHandle;
uint32_t Diag_TaskBuffer[ 128 ];
osStaticThreadDef_t Diag_TaskControlBlock;
const osThreadAttr_t Diag_Task_attributes = {
  .name = "Diag_Task",
  .cb_mem = &Diag_TaskControlBlock,
  .cb_size = sizeof(Diag_TaskControlBlock),
  .stack_mem = &Diag_TaskBuffer[0],
  .stack_size = sizeof(Diag_TaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for xJoystickQueue */
osMessageQueueId_t xJoystickQueueHandle;
uint8_t xJoystickQueueBuffer[ 1 * sizeof( JoystickData_t ) ];
osStaticMessageQDef_t xJoystickQueueControlBlock;
const osMessageQueueAttr_t xJoystickQueue_attributes = {
  .name = "xJoystickQueue",
  .cb_mem = &xJoystickQueueControlBlock,
  .cb_size = sizeof(xJoystickQueueControlBlock),
  .mq_mem = &xJoystickQueueBuffer,
  .mq_size = sizeof(xJoystickQueueBuffer)
};
/* Definitions for xHandleQueue */
osMessageQueueId_t xHandleQueueHandle;
uint8_t xHandleQueueBuffer[ 1 * sizeof( uint16_t ) ];
osStaticMessageQDef_t xHandleQueueControlBlock;
const osMessageQueueAttr_t xHandleQueue_attributes = {
  .name = "xHandleQueue",
  .cb_mem = &xHandleQueueControlBlock,
  .cb_size = sizeof(xHandleQueueControlBlock),
  .mq_mem = &xHandleQueueBuffer,
  .mq_size = sizeof(xHandleQueueBuffer)
};
/* Definitions for xCanRawQueue */
osMessageQueueId_t xCanRawQueueHandle;
uint8_t myQueue03Buffer[ 16 * sizeof( CanRxFrame_t ) ];
osStaticMessageQDef_t myQueue03ControlBlock;
const osMessageQueueAttr_t xCanRawQueue_attributes = {
  .name = "xCanRawQueue",
  .cb_mem = &myQueue03ControlBlock,
  .cb_size = sizeof(myQueue03ControlBlock),
  .mq_mem = &myQueue03Buffer,
  .mq_size = sizeof(myQueue03Buffer)
};
/* USER CODE BEGIN PV */
uint16_t adc_dma_buf[ADC_DMA_BUF_SIZE];
volatile uint32_t canQueueOverflowCount = 0;
volatile uint32_t sbusTxBusyCount = 0;
volatile uint32_t stackWarningFlags = 0;   // битовая маска: какая задача просела по стеку
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_CAN_Init(void);
static void MX_USART2_UART_Init(void);
void StartIdleTask(void *argument);
void Start_SBUS_TX_Task(void *argument);
void Start_CAN_RX_Task(void *argument);
void Start_ADC_Filter_Task(void *argument);
void Start_Diag_Task(void *argument);

/* USER CODE BEGIN PFP */
static void CAN_Filter_Config(void);
static uint16_t sbus_scale(int16_t value);
static void sbus_pack_frame(uint8_t frame[25], const uint16_t ch[16], uint8_t flags);
static uint16_t handle_to_sbus(uint16_t adc_code);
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
  MX_CAN_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  CAN_Filter_Config();

  if (HAL_CAN_Start(&hcan) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, ADC_DMA_BUF_SIZE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_CAN_ActivateNotification(&hcan,
        CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE | CAN_IT_BUSOFF |
        CAN_IT_LAST_ERROR_CODE | CAN_IT_ERROR | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of xJoystickQueue */
  xJoystickQueueHandle = osMessageQueueNew (1, sizeof(JoystickData_t), &xJoystickQueue_attributes);
  if (xJoystickQueueHandle == NULL) { Error_Handler(); }

  /* creation of xHandleQueue */
  xHandleQueueHandle = osMessageQueueNew (1, sizeof(uint16_t), &xHandleQueue_attributes);
  if (xHandleQueueHandle == NULL) { Error_Handler(); }

  /* creation of xCanRawQueue */
  xCanRawQueueHandle = osMessageQueueNew (16, sizeof(CanRxFrame_t), &xCanRawQueue_attributes);
  if (xCanRawQueueHandle == NULL) { Error_Handler(); }

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of idleTask */
  idleTaskHandle = osThreadNew(StartIdleTask, NULL, &idleTask_attributes);

  /* creation of SBUS_TX_Task */
  SBUS_TX_TaskHandle = osThreadNew(Start_SBUS_TX_Task, NULL, &SBUS_TX_Task_attributes);

  /* creation of CAN_RX_Task */
  CAN_RX_TaskHandle = osThreadNew(Start_CAN_RX_Task, NULL, &CAN_RX_Task_attributes);

  /* creation of ADC_Filter_Task */
  ADC_Filter_TaskHandle = osThreadNew(Start_ADC_Filter_Task, NULL, &ADC_Filter_Task_attributes);

  /* creation of Diag_Task */
  Diag_TaskHandle = osThreadNew(Start_Diag_Task, NULL, &Diag_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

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
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV8;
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
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 8;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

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
  huart2.Init.BaudRate = 100000;
  huart2.Init.WordLength = UART_WORDLENGTH_9B;
  huart2.Init.StopBits = UART_STOPBITS_2;
  huart2.Init.Parity = UART_PARITY_EVEN;
  huart2.Init.Mode = UART_MODE_TX;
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
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void CAN_Filter_Config(void)
{
  CAN_FilterTypeDef sFilterConfig;

  sFilterConfig.FilterBank = 0;
  sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  sFilterConfig.FilterIdHigh = 0x0000;
  sFilterConfig.FilterIdLow = 0x0000;
  sFilterConfig.FilterMaskIdHigh = 0x0000;
  sFilterConfig.FilterMaskIdLow = 0x0000;
  sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  sFilterConfig.FilterActivation = ENABLE;
  sFilterConfig.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  Масштабирует знаковую величину оси джойстика (-255..255,
  *         направление уже учтено в знаке) в диапазон SBUS-канала.
  */
static uint16_t sbus_scale(int16_t value)
{
  int32_t scaled = SBUS_MID + ((int32_t)value * (SBUS_MAX - SBUS_MID)) / JOY_MAG_MAX;

  if (scaled < SBUS_MIN) scaled = SBUS_MIN;
  if (scaled > SBUS_MAX) scaled = SBUS_MAX;

  return (uint16_t)scaled;
}

/**
  * @brief  Упаковывает 16 каналов (11 бит каждый, без выравнивания по байтам)
  *         в 25-байтный SBUS-кадр.
  */
static void sbus_pack_frame(uint8_t frame[25], const uint16_t ch[16], uint8_t flags)
{
  frame[0] = SBUS_START_BYTE;

  frame[1]  = (uint8_t)(ch[0]);
  frame[2]  = (uint8_t)((ch[0] >> 8) | (ch[1] << 3));
  frame[3]  = (uint8_t)((ch[1] >> 5) | (ch[2] << 6));
  frame[4]  = (uint8_t)(ch[2] >> 2);
  frame[5]  = (uint8_t)((ch[2] >> 10) | (ch[3] << 1));
  frame[6]  = (uint8_t)((ch[3] >> 7) | (ch[4] << 4));
  frame[7]  = (uint8_t)((ch[4] >> 4) | (ch[5] << 7));
  frame[8]  = (uint8_t)(ch[5] >> 1);
  frame[9]  = (uint8_t)((ch[5] >> 9) | (ch[6] << 2));
  frame[10] = (uint8_t)((ch[6] >> 6) | (ch[7] << 5));
  frame[11] = (uint8_t)(ch[7] >> 3);
  frame[12] = (uint8_t)(ch[8]);
  frame[13] = (uint8_t)((ch[8] >> 8) | (ch[9] << 3));
  frame[14] = (uint8_t)((ch[9] >> 5) | (ch[10] << 6));
  frame[15] = (uint8_t)(ch[10] >> 2);
  frame[16] = (uint8_t)((ch[10] >> 10) | (ch[11] << 1));
  frame[17] = (uint8_t)((ch[11] >> 7) | (ch[12] << 4));
  frame[18] = (uint8_t)((ch[12] >> 4) | (ch[13] << 7));
  frame[19] = (uint8_t)(ch[13] >> 1);
  frame[20] = (uint8_t)((ch[13] >> 9) | (ch[14] << 2));
  frame[21] = (uint8_t)((ch[14] >> 6) | (ch[15] << 5));
  frame[22] = (uint8_t)(ch[15] >> 3);

  frame[23] = flags;
  frame[24] = SBUS_END_BYTE;
}
/**
  * @brief  Вызывается HAL из ISR (USB_LP_CAN1_RX0_IRQHandler), когда в FIFO0
  *         появился новый кадр. Забираем сырой кадр целиком (заголовок + 8 байт
  *         данных) и кладём в очередь для разбора в CAN_RX_Task.
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan->Instance == CAN1)
  {
    CanRxFrame_t frame;

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &frame.header, frame.data) == HAL_OK)
    {
      osMessageQueuePut(xCanRawQueueHandle, &frame, 0, 0);
      /* Если очередь полна — osMessageQueuePut вернёт не osOK, кадр будет
         потерян молча. Пока не обрабатываем это отдельно; если после сборки
         увидите нестабильность джойстика — вернёмся и добавим счётчик потерь
         для диагностики. */
    }
  }
}

/**
  * @brief  Переводит сырой код АЦП в SBUS-диапазон по трём калибровочным
  *         точкам (min/mid/max), кусочно-линейно — на случай, если реальная
  *         схема не идеально симметрична (разброс номиналов резисторов и т.п.).
  */
static uint16_t handle_to_sbus(uint16_t adc_code)
{
  int32_t scaled;

  if (adc_code <= ADC_CODE_MIN)
  {
    return SBUS_MIN;
  }
  else if (adc_code >= ADC_CODE_MAX)
  {
    return SBUS_MAX;
  }
  else if (adc_code < ADC_CODE_MID)
  {
    scaled = SBUS_MIN + (int32_t)(adc_code - ADC_CODE_MIN) * (SBUS_MID - SBUS_MIN)
                        / (ADC_CODE_MID - ADC_CODE_MIN);
  }
  else
  {
    scaled = SBUS_MID + (int32_t)(adc_code - ADC_CODE_MID) * (SBUS_MAX - SBUS_MID)
                        / (ADC_CODE_MAX - ADC_CODE_MID);
  }

  return (uint16_t)scaled;
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartIdleTask */
/**
  * @brief  Function implementing the idleTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartIdleTask */
void StartIdleTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
      osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_Start_SBUS_TX_Task */
/**
* @brief Function implementing the SBUS_TX_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_SBUS_TX_Task */
void Start_SBUS_TX_Task(void *argument)
{
  /* USER CODE BEGIN Start_SBUS_TX_Task */
  TickType_t xLastWake = xTaskGetTickCount();
  uint16_t   channels[16];
  uint8_t    frame[25];
  JoystickData_t joy;
  uint8_t    flags;
  BaseType_t joyStale;

  for (;;)
  {
    vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(SBUS_PERIOD_MS));

    if (xQueuePeek((QueueHandle_t)xJoystickQueueHandle, &joy, 0) == pdPASS)
    {
      TickType_t age = xTaskGetTickCount() - joy.timestamp;
      joyStale = (age > pdMS_TO_TICKS(SBUS_STALE_MS));
    }
    else
    {
      joyStale = pdTRUE;   // из очереди ещё вообще ничего не приходило
    }

    uint16_t handleVal;
    if (xQueuePeek((QueueHandle_t)xHandleQueueHandle, &handleVal, 0) != pdPASS)
    {
      handleVal = SBUS_MIN;   // безопасно: пока ADC_Filter_Task не успела отработать — газ на нуле
    }

    channels[0] = sbus_scale(joyStale ? 0 : joy.x);    // Roll
    channels[1] = sbus_scale(joyStale ? 0 : joy.y);    // Pitch
    channels[2] = handleVal;                            // Throttle — ЗАГЛУШКА, см. ниже
    channels[3] = sbus_scale(joyStale ? 0 : joy.z2);   // Yaw
    channels[4] = sbus_scale(joyStale ? 0 : joy.z1);   // резерв
    channels[5] = (!joyStale && (joy.buttons & JOY_BTN1_Msk)) ? SBUS_MAX : SBUS_MIN;
    channels[6] = (!joyStale && (joy.buttons & JOY_BTN2_Msk)) ? SBUS_MAX : SBUS_MIN;
    channels[7] = (!joyStale && (joy.buttons & JOY_BTN3_Msk)) ? SBUS_MAX : SBUS_MIN;

    for (int i = 8; i < 16; i++)
    {
      channels[i] = SBUS_MID;
    }

    flags = 0;
    if (joyStale)                         flags |= SBUS_FLAG_FRAMELOST | SBUS_FLAG_FAILSAFE;
    else if (!joyStale && joy.alarm != 0) flags |= SBUS_FLAG_FAILSAFE;

    sbus_pack_frame(frame, channels, flags);

    HAL_UART_Transmit_DMA(&huart2, frame, 25);
    /* Если вернёт не HAL_OK (например, предыдущая передача почему-то ещё не
       завершилась) — просто пропускаем этот цикл, не валим систему в
       Error_Handler. Следующий кадр уйдёт через 14мс как обычно. */
  }
  /* USER CODE END Start_SBUS_TX_Task */
}

/* USER CODE BEGIN Header_Start_CAN_RX_Task */
/**
* @brief Function implementing the CAN_RX_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_CAN_RX_Task */
void Start_CAN_RX_Task(void *argument)
{
  /* USER CODE BEGIN Start_CAN_RX_Task */
  CanRxFrame_t frame;
  JoystickData_t joy;

  for (;;)
  {
    if (osMessageQueueGet(xCanRawQueueHandle, &frame, NULL, osWaitForever) == osOK)
    {
    	if (frame.header.DLC == 8)
    	{
    	    uint8_t dirFlags = frame.data[1];
    	    uint8_t magX  = frame.data[2];
    	    uint8_t magY  = frame.data[3];
    	    uint8_t magZ2 = frame.data[4];
    	    uint8_t magZ1 = frame.data[5];

    	    joy.alarm = frame.data[0] & JOY_ALM_ANY_Msk;

    	    joy.x  = (dirFlags & JOY_DIR_X_AWAY)   ?  (int16_t)magX  :
    	             (dirFlags & JOY_DIR_X_TOWARD) ? -(int16_t)magX  : 0;

    	    joy.y  = (dirFlags & JOY_DIR_Y_RIGHT)  ?  (int16_t)magY  :
    	             (dirFlags & JOY_DIR_Y_LEFT)   ? -(int16_t)magY  : 0;

    	    joy.z2 = (dirFlags & JOY_DIR_Z2_CW)    ?  (int16_t)magZ2 :
    	             (dirFlags & JOY_DIR_Z2_CCW)   ? -(int16_t)magZ2 : 0;

    	    joy.z1 = (dirFlags & JOY_DIR_Z1_UP)    ?  (int16_t)magZ1 :
    	             (dirFlags & JOY_DIR_Z1_DOWN)  ? -(int16_t)magZ1 : 0;

    	    joy.buttons   = frame.data[6] & (JOY_BTN1_Msk | JOY_BTN2_Msk | JOY_BTN3_Msk);
    	    joy.timestamp = osKernelGetTickCount();

    	    xQueueOverwrite((QueueHandle_t)xJoystickQueueHandle, &joy);
    	}
      /* DLC != 8 — не тот формат кадра, молча игнорируем */
    }
  }
  /* USER CODE END Start_CAN_RX_Task */
}

/* USER CODE BEGIN Header_Start_ADC_Filter_Task */
/**
* @brief Function implementing the ADC_Filter_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_ADC_Filter_Task */
void Start_ADC_Filter_Task(void *argument)
{
  /* USER CODE BEGIN Start_ADC_Filter_Task */
  float ema = (float)ADC_CODE_MID;   // стартуем с середины, чтобы не дёргалось при включении
  uint16_t handleSbus;

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(3));

    // Усредняем весь кольцевой буфер — это дополнительное oversampling
    // поверх аппаратного 239.5-цикл sample time, снижает шум ещё сильнее
    uint32_t sum = 0;
    for (int i = 0; i < ADC_DMA_BUF_SIZE; i++)
    {
      sum += adc_dma_buf[i];
    }
    float avg = (float)sum / ADC_DMA_BUF_SIZE;

    // Экспоненциальное сглаживание между вызовами задачи — убирает
    // остаточный дребезг потенциометра/наводки
    ema = ((float)HANDLE_EMA_ALPHA_NUM * avg
           + (float)(HANDLE_EMA_ALPHA_DEN - HANDLE_EMA_ALPHA_NUM) * ema)
          / (float)HANDLE_EMA_ALPHA_DEN;

    handleSbus = handle_to_sbus((uint16_t)ema);

    xQueueOverwrite((QueueHandle_t)xHandleQueueHandle, &handleSbus);
  }
  /* USER CODE END Start_ADC_Filter_Task */
}

/* USER CODE BEGIN Header_Start_Diag_Task */
/**
* @brief Function implementing the Diag_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Diag_Task */
void Start_Diag_Task(void *argument)
{
  /* USER CODE BEGIN Start_Diag_Task */
  for (;;)
  {
    osDelay(1000);

    UBaseType_t sbusStack = uxTaskGetStackHighWaterMark(SBUS_TX_TaskHandle);
    UBaseType_t canStack  = uxTaskGetStackHighWaterMark(CAN_RX_TaskHandle);
    UBaseType_t adcStack  = uxTaskGetStackHighWaterMark(ADC_Filter_TaskHandle);

    // uxTaskGetStackHighWaterMark всегда возвращает минимальный остаток
    // свободного стека за ВСЁ время жизни задачи (историческое худшее
    // значение), поэтому просто сравниваем текущее чтение с порогом —
    // отдельно копить "минимум за всё время" самим не нужно.
    if (sbusStack < STACK_WARN_THRESHOLD_WORDS) stackWarningFlags |= (1U << 0);
    if (canStack  < STACK_WARN_THRESHOLD_WORDS) stackWarningFlags |= (1U << 1);
    if (adcStack  < STACK_WARN_THRESHOLD_WORDS) stackWarningFlags |= (1U << 2);

    // Точка останова здесь удобна для просмотра всех показателей разом
    // через отладчик (Live Expressions): sbusStack, canStack, adcStack,
    // canQueueOverflowCount, sbusTxBusyCount, stackWarningFlags.
    (void)sbusStack;
    (void)canStack;
    (void)adcStack;
  }
  /* USER CODE END Start_Diag_Task */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
