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
#include <string.h>
#include <math.h>   /* logf() for the NTC Beta equation (libm is linked via CMake) */
#include <stdlib.h> /* strtol() for parsing serial commands                     */
#include <ctype.h>  /* tolower() for case-insensitive commands                  */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* One point of the OCV -> SOC curve: "at this resting voltage, the cell is
 * roughly this full". */
typedef struct
{
  uint32_t ocv_mv;    /* Open-circuit (resting) cell voltage, millivolts */
  uint32_t soc_pct;   /* State of charge at that voltage, 0..100 %        */
} OcvSocPoint_t;

/* BMS operating states (the "brain" of the BMS).
 *   INIT    : power-up, no valid measurement evaluated yet
 *   NORMAL  : everything inside limits, contactor may be closed
 *   WARNING : near a limit (e.g. warm cell) - keep running but derate
 *   FAULT   : a protection limit was crossed - contactor must open */
typedef enum
{
  BMS_STATE_INIT = 0,
  BMS_STATE_NORMAL,
  BMS_STATE_WARNING,
  BMS_STATE_FAULT
} BmsState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---------------------------------------------------------------------------
 * ADC basics
 * ------------------------------------------------------------------------- */
#define ADC_VREF_MV             3300U   /* VDDA on the Nucleo = 3.3 V            */
#define ADC_MAX_COUNTS          4095U   /* 12-bit ADC full scale                 */

/* ADC1 scan order (must match the Rank settings in BMS_FIRMWARE.ioc):
 *   Rank 1 = PA0  (ADC1_IN0)  -> Cell 1 voltage
 *   Rank 2 = internal MCU die temperature sensor
 *   Rank 3 = PA1  (ADC1_IN1)  -> Cell 1 NTC thermistor                    */

/* Firmware version, printed at start-up. Bump it on every release. */
#define FW_VERSION              "0.3.0"

/* ---------------------------------------------------------------------------
 * Timing. TIM6 fires an interrupt every 100 ms:
 *   84 MHz timer clock / (Prescaler 8399 + 1) = 10 kHz
 *   10 kHz / (Period 999 + 1)                 = 10 Hz  -> every 100 ms
 * Every tick: measure, decide, drive outputs, send CAN.
 * Every 10th tick (1 s): print the status line.
 * ------------------------------------------------------------------------- */
#define SAMPLE_PERIOD_MS        100U
#define LOG_EVERY_N_SAMPLES     10U

/* ---------------------------------------------------------------------------
 * CAN (500 kbit/s, standard 11-bit IDs, see can/bms_controller.dbc)
 * BMS_CAN_LOOPBACK = 1: the CAN controller receives its own frames
 *   internally - works with NO transceiver connected (self-test).
 * BMS_CAN_LOOPBACK = 0: normal bus mode - needs a 3.3 V CAN transceiver
 *   (e.g. SN65HVD230) on PB9 (TX, D14) / PB8 (RX, D15) and another node
 *   on the bus to acknowledge frames.
 * ------------------------------------------------------------------------- */
#define BMS_CAN_LOOPBACK        1
#define CAN_ID_BMS_CELL_DATA    0x100U  /* cell voltage, temperature, SOC   */
#define CAN_ID_BMS_STATUS       0x105U  /* state, contactor, fault flags    */
#define CAN_TEMP_INVALID        ((int16_t)0x8000)  /* sent if NTC has failed */

/* ---------------------------------------------------------------------------
 * Outputs (pins labelled in the .ioc / main.h)
 *   LED_GREEN  PB5 (D4)  = NORMAL
 *   LED_YELLOW PB4 (D5)  = WARNING
 *   LED_RED    PB10 (D6) = FAULT
 *   RELAY_CONTACTOR PA8 (D7) = main contactor (energised = closed)
 * Many hobby relay modules switch ON when their input is LOW ("active low").
 * Set RELAY_ACTIVE_HIGH to 0 for such a module.
 * ------------------------------------------------------------------------- */
#define RELAY_ACTIVE_HIGH       1

/* ---------------------------------------------------------------------------
 * Fault injection over the serial console (send 'help')
 * ------------------------------------------------------------------------- */
#define UART_RX_BUF_SIZE        64U     /* ring buffer filled by interrupt   */
#define CMD_LINE_MAX            32U     /* longest accepted command          */

/* Cell 1 voltage sense scaling.
 * The ADC pin can only see 0..3.3 V, but a real Li-ion cell goes up to 4.2 V.
 * NEVER connect a cell above 3.3 V straight to PA0. A real build uses a
 * resistor divider, e.g. two equal resistors -> NUM=2, DEN=1 (0..6.6 V range).
 *
 * Bench setting: the potentiometer's 0..3.3 V is scaled
 * by 13/10 so it represents a 0..4.29 V "cell". That lets the pot reach both
 * the under-voltage (2.5 V) and over-voltage (4.2 V) limits for testing.
 * Set back to 1/1 to log the raw pin voltage instead.                      */
#define CELL_VSENSE_DIV_NUM     13U
#define CELL_VSENSE_DIV_DEN     10U

/* ---------------------------------------------------------------------------
 * NTC thermistor (Cell 1 temperature)
 *   3.3V --- NTC --- PA1 --- 10k fixed --- GND
 * Hotter -> NTC resistance falls -> PA1 voltage RISES.
 * ------------------------------------------------------------------------- */
#define NTC_R0_OHM              10000.0f  /* NTC resistance at T0 (datasheet)    */
#define NTC_T0_K                298.15f   /* T0 = 25 C in kelvin                 */
#define NTC_BETA                3950.0f   /* Beta constant (datasheet, 25/50 C)  */
#define NTC_R_FIXED_OHM         10000.0f  /* Bottom resistor of the divider      */
#define KELVIN_OFFSET           273.15f

/* Returned by Cell1_NtcToTemperature_x10() when the sensor reading is invalid
 * (open or shorted thermistor). In a real BMS a lost temperature sensor is
 * itself a fault: you cannot prove the cell is safe, so you stop charging. */
#define TEMP_SENSOR_FAULT_X10   INT32_MIN

/* ---------------------------------------------------------------------------
 * Li-ion safety thresholds (single cell, generic NMC/NCA chemistry)
 *
 * WHY THESE NUMBERS:
 *  - CELL_UNDER_VOLTAGE_MV 2500: below ~2.5 V the copper anode current
 *    collector starts to dissolve. On the next charge that copper can plate
 *    back out as dendrites -> internal short risk. Over-discharged cells are
 *    normally locked out permanently in automotive packs.
 *  - CELL_OVER_VOLTAGE_MV 4200: the standard full-charge voltage. Above it the
 *    cathode becomes unstable and releases oxygen, the electrolyte oxidises,
 *    and lithium metal can plate on the anode. All of these add heat and are
 *    classic triggers for thermal runaway.
 *  - CELL_CHARGE_MIN_TEMP_C 0: charging below 0 C plates lithium metal on the
 *    anode instead of intercalating it -> permanent capacity loss and
 *    dendrites. Discharge is still allowed when cold.
 *  - CELL_TEMP_WARNING_C 45: typical upper limit of the charge-temperature
 *    window in cell datasheets. Above it, ageing (SEI growth) speeds up a lot,
 *    so a BMS derates current here.
 *  - THERMAL_RUNAWAY_RISK_C 60: most cells are rated to ~60 C max for
 *    discharge. Above it you are approaching SEI breakdown (~80-90 C), which
 *    is the first exothermic step of thermal runaway. A BMS opens the
 *    contactors well before that.
 *
 * These limits are evaluated every 100 ms by Bms_UpdateFaults(), which feeds
 * the NORMAL -> WARNING -> FAULT state machine in Bms_UpdateState().
 *
 * FUTURE (multi-cell pack): CELL BALANCING
 *  In a series string, cells drift apart in SOC because of small differences
 *  in capacity and self-discharge. The weakest cell then limits the whole
 *  pack. The BMS watches the inter-cell voltage delta (max cell - min cell).
 *  When it goes over a threshold (often ~10-30 mV near top of charge), the BMS
 *  balances:
 *    - Passive balancing: bleed the highest cells through a resistor
 *      (simple, cheap, wastes energy as heat). This is what most EVs use.
 *    - Active balancing: move charge from high cells to low cells with an
 *      inductor/capacitor/transformer circuit (efficient, more complex).
 *  Out of scope for this single-cell build.
 * ------------------------------------------------------------------------- */
#define CELL_UNDER_VOLTAGE_MV       2500U
#define CELL_OVER_VOLTAGE_MV        4200U
#define CELL_CHARGE_MIN_TEMP_C      0
#define CELL_TEMP_WARNING_C         45
#define THERMAL_RUNAWAY_RISK_C      60

/* ---------------------------------------------------------------------------
 * Fault / warning flags - one bit per condition, all packed in one uint32_t.
 * Bits 0..7 = FAULTS (latched, open the contactor)
 * Bits 8..15 = WARNINGS (not latched, clear by themselves)
 * Packing them as bits means one number describes every problem at once,
 * and it can later be sent as-is inside a CAN frame.
 * ------------------------------------------------------------------------- */
#define FAULT_CELL_OV           (1UL << 0)  /* Cell 1 over-voltage            */
#define FAULT_CELL_UV           (1UL << 1)  /* Cell 1 under-voltage           */
#define FAULT_CELL_OT           (1UL << 2)  /* Cell 1 thermal-runaway risk    */
#define FAULT_TEMP_SENSOR       (1UL << 3)  /* NTC open/short - temp unknown  */
#define WARN_CELL_HIGH_TEMP     (1UL << 8)  /* Above warning temperature      */
#define WARN_CELL_LOW_TEMP      (1UL << 9)  /* Below 0 C: charging not allowed */
#define FAULT_MASK              0x000000FFUL
#define WARNING_MASK            0x0000FF00UL

/* Debounce: a condition must be seen this many samples IN A ROW (1 sample
 * every 100 ms -> 5 samples = 500 ms) before it is reported. Filters out
 * single noisy readings.                                                   */
#define FAULT_DEBOUNCE_SAMPLES  5U

/* Hysteresis: once tripped, a condition only clears after moving back
 * past a "clear" level that is safely inside the limit. Without it the
 * state would flicker on/off when a reading sits right at the threshold.
 *                    trips at              clears at                     */
#define CELL_OV_CLEAR_MV        4100U   /* trip > 4200 mV, clear < 4100 mV */
#define CELL_UV_CLEAR_MV        2700U   /* trip < 2500 mV, clear > 2700 mV */
#define CELL_OT_CLEAR_C         55      /* trip >= 60 C,   clear < 55 C    */
#define CELL_TEMP_WARN_CLEAR_C  42      /* trip >= 45 C,   clear < 42 C    */
#define CELL_LOW_TEMP_CLEAR_C   2       /* trip < 0 C,     clear >= 2 C    */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* Kept as globals so you can watch them live in the debugger. */
uint32_t adc_voltage_raw = 0;     /* PA0 raw counts                         */
uint32_t adc_temp_raw = 0;        /* internal MCU temp sensor raw counts    */
uint32_t adc_ntc_raw = 0;         /* PA1 raw counts (NTC divider)           */
uint32_t voltage_mv = 0;          /* PA0 pin voltage, mV                    */
uint32_t cell1_voltage_mv = 0;    /* Cell 1 voltage after divider scaling   */
uint32_t ntc_mv = 0;              /* PA1 pin voltage, mV                    */
int32_t  cell1_temp_c_x10 = 0;    /* Cell 1 temperature in 0.1 C units      */
uint32_t cell1_soc_pct = 0;       /* Cell 1 state of charge, %              */
char uart_buf[320];

uint32_t temp_sensor_mv = 0;
int32_t temperature_c = 0;        /* MCU die temperature, C                 */

/* Generic Li-ion (NMC-type) resting-voltage -> SOC curve.
 * The curve is very flat between ~3.6 V and ~3.9 V. A small voltage error
 * there means a big SOC error, which is one reason OCV alone is not enough.
 * Must stay sorted by ocv_mv, ascending.                                    */
static const OcvSocPoint_t ocv_soc_table[] =
{
  { 2500U,   0U },   /* cut-off: empty (= CELL_UNDER_VOLTAGE_MV) */
  { 3000U,   5U },   /* very low                                 */
  { 3400U,  12U },
  { 3600U,  25U },
  { 3700U,  40U },   /* nominal voltage region (mid)             */
  { 3800U,  55U },
  { 3900U,  68U },
  { 4000U,  80U },
  { 4100U,  90U },
  { 4200U, 100U },   /* full (= CELL_OVER_VOLTAGE_MV)            */
};
#define OCV_SOC_TABLE_LEN  (sizeof(ocv_soc_table) / sizeof(ocv_soc_table[0]))

/* ---- BMS state machine variables ---- */
BmsState_t bms_state = BMS_STATE_INIT;
uint32_t live_flags = 0;      /* conditions present RIGHT NOW (after debounce)  */
uint32_t latched_faults = 0;  /* faults that happened; stay set until reset     */

/* One debounce counter per flag bit (index = bit number). */
static uint8_t debounce_count[16];

/* Set by the blue USER button interrupt, handled in the main loop.
 * 'volatile' because it is written inside an interrupt: it tells the
 * compiler to re-read it from memory every time instead of caching it.    */
volatile uint8_t fault_reset_request = 0;

/* ---- Timer tick (set in TIM6 interrupt, consumed in main loop) ---- */
volatile uint8_t  sample_tick = 0;
volatile uint32_t tick_overruns = 0;  /* ticks that arrived before the last one
                                         was processed = loop too slow      */
uint32_t sample_count = 0;

/* ---- CAN statistics ---- */
uint8_t  can_alive_counter = 0;       /* +1 per status frame; receivers use it
                                         to detect a frozen/stuck sender    */
uint32_t can_tx_count = 0;
uint32_t can_rx_count = 0;
uint32_t can_tx_dropped = 0;          /* no free TX mailbox / CAN not running */
uint32_t can_start_failures = 0;      /* HAL_CAN_Start attempts that failed */

/* ---- Fault injection overrides (replace real readings) ---- */
uint8_t  inj_voltage_active = 0;
uint32_t inj_voltage_mv = 0;
uint8_t  inj_temp_active = 0;
int32_t  inj_temp_c_x10 = 0;

/* Serial receive: the UART interrupt drops each byte into this ring buffer,
 * the main loop takes them out and assembles a command line.              */
static volatile uint8_t  rx_ring[UART_RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;   /* written by the interrupt  */
static volatile uint16_t rx_tail = 0;   /* written by the main loop  */
static uint8_t  rx_byte;                /* HAL receives into this    */
static char     cmd_line[CMD_LINE_MAX + 1];
static uint8_t  cmd_len = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */
static uint32_t Adc_RawToMillivolts(uint32_t raw);
static int32_t  Cell1_NtcToTemperature_x10(uint32_t ntc_raw);
static uint32_t Cell1_EstimateSocFromOcv(uint32_t cell_mv);
static void     Bms_CheckCondition(uint32_t flag, uint8_t trip, uint8_t still_present);
static void     Bms_UpdateFaults(void);
static void     Bms_UpdateState(void);
static void     Bms_HandleFaultReset(void);
static const char *Bms_StateName(BmsState_t state);
static void     Uart_Print(const char *text);
static void     Bms_SampleInputs(void);
static void     Outputs_Update(void);
static void     Can_Start(void);
static uint8_t  Can_IsRunning(void);
static void     Can_SendPeriodic(void);
static void     Can_ReadBack(void);
static void     Log_StatusLine(void);
static void     Format_Temp(char *out, size_t len, int32_t t_x10);
static void     Cmd_Poll(void);
static void     Cmd_Execute(char *line);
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
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_CAN1_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  Uart_Print("BMS Controller v" FW_VERSION " started\r\n");
  Uart_Print("Type 'help' + Enter for fault-injection commands\r\n");

  /* Safe start: contactor OPEN and status LEDs off until the first valid
   * evaluation puts the BMS into NORMAL.                                  */
  Outputs_Update();

  Can_Start();                                  /* CAN filter + start    */
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);    /* console RX interrupt  */
  HAL_TIM_Base_Start_IT(&htim6);                /* 100 ms sample tick    */
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* Serial commands are checked continuously, not just every 100 ms,
     * so typing feels instant.                                            */
    Cmd_Poll();

    /* Wait for the next 100 ms tick from TIM6. Until it arrives
     * there is nothing else to do, so go round the loop again.            */
    if (!sample_tick)
    {
      continue;
    }
    sample_tick = 0U;
    sample_count++;

    /* ---- One BMS cycle (every 100 ms) ---- */
    Bms_SampleInputs();       /* 1. ADC -> mV / C / SOC (+ injected values)  */
    Bms_UpdateFaults();       /* 2. which limits are crossed right now?      */
    Bms_HandleFaultReset();   /* 3. button / 'reset' command - safe to clear? */
    Bms_UpdateState();        /* 4. pick NORMAL / WARNING / FAULT             */
    Outputs_Update();         /* 5. LEDs + contactor relay follow the state   */
    Can_ReadBack();           /* 6. count frames that came back (loopback)    */
    Can_SendPeriodic();       /* 7. broadcast cell data + status on CAN       */

    /* ---- Once per second: status line + LD2 heartbeat ---- */
    if ((sample_count % LOG_EVERY_N_SAMPLES) == 0U)
    {
      if (!Can_IsRunning())
      {
        Can_Start();          /* retry a failed CAN start once per second */
      }
      Log_StatusLine();

      /* LD2: blinking = loop alive and no fault; solid ON = FAULT */
      if (bms_state == BMS_STATE_FAULT)
      {
        HAL_GPIO_WritePin(LED2_GPIO_PORT, LED2_PIN, GPIO_PIN_SET);
      }
      else
      {
        HAL_GPIO_TogglePin(LED2_GPIO_PORT, LED2_PIN);
      }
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

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_TEMPSENSOR;
  sConfig.Rank = 2;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 3;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_LOOPBACK;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
#if (BMS_CAN_LOOPBACK == 0)
  /* The .ioc starts CAN in loopback (self-test, no transceiver needed).
   * With a real transceiver and bus, re-initialise in normal mode.      */
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  HAL_GPIO_WritePin(GPIOB, LED_RED_Pin|LED_YELLOW_Pin|LED_GREEN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RELAY_CONTACTOR_GPIO_Port, RELAY_CONTACTOR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : LED_RED_Pin LED_YELLOW_Pin LED_GREEN_Pin */
  GPIO_InitStruct.Pin = LED_RED_Pin|LED_YELLOW_Pin|LED_GREEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : RELAY_CONTACTOR_Pin */
  GPIO_InitStruct.Pin = RELAY_CONTACTOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RELAY_CONTACTOR_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
  * @brief  Convert a 12-bit ADC reading to millivolts at the pin.
  *         mV = raw * 3300 / 4095  (3.3 V reference)
  */
static uint32_t Adc_RawToMillivolts(uint32_t raw)
{
  return (raw * ADC_VREF_MV) / ADC_MAX_COUNTS;
}

/**
  * @brief  Convert the PA1 NTC divider reading to Cell 1 temperature.
  * @param  ntc_raw  12-bit ADC counts from PA1
  * @retval Temperature in tenths of a degree C (e.g. 253 = 25.3 C),
  *         or TEMP_SENSOR_FAULT_X10 if the thermistor is open/shorted.
  *
  * Step 1 - divider -> NTC resistance
  *   3.3V --- R_ntc --- Vpin --- R_fixed --- GND
  *   Vpin = Vref * R_fixed / (R_ntc + R_fixed)
  *   => R_ntc = R_fixed * (Vref - Vpin) / Vpin
  *
  * Step 2 - resistance -> temperature (Beta equation)
  *   1/T = 1/T0 + (1/Beta) * ln(R/R0)        (T in kelvin)
  *   An NTC's resistance falls roughly exponentially with temperature:
  *   R = R0 * exp(Beta * (1/T - 1/T0)). Taking ln() of both sides and solving
  *   for 1/T gives the formula above. Beta is the single constant that
  *   describes how steep that exponential curve is.
  *
  *   LIMITATION: Beta is a fit between two calibration points (usually
  *   25 C and 50 C or 85 C). The real curve is not a perfect exponential,
  *   so far outside that range (e.g. -20 C or +80 C) the result can be off by
  *   a few degrees. Production automotive BMS firmware normally uses the
  *   manufacturer's R-vs-T lookup table (or the 3-term Steinhart-Hart
  *   equation) with interpolation instead.
  */
static int32_t Cell1_NtcToTemperature_x10(uint32_t ntc_raw)
{
  float v_pin_mv = (float)Adc_RawToMillivolts(ntc_raw);

  /* Plausibility check:
   *  ~0 V    -> NTC open circuit (wire off) - R_ntc would be "infinite"
   *  ~3.3 V  -> NTC shorted - R_ntc would be 0
   * Neither gives a real temperature, so report a sensor fault. */
  if ((v_pin_mv < 10.0f) || (v_pin_mv > (float)(ADC_VREF_MV - 10U)))
  {
    return TEMP_SENSOR_FAULT_X10;
  }

  float r_ntc_ohm = NTC_R_FIXED_OHM * ((float)ADC_VREF_MV - v_pin_mv) / v_pin_mv;

  float inv_t_k = (1.0f / NTC_T0_K) + (logf(r_ntc_ohm / NTC_R0_OHM) / NTC_BETA);
  float temp_c  = (1.0f / inv_t_k) - KELVIN_OFFSET;

  /* Round to the nearest 0.1 C (round half away from zero). */
  float x10 = temp_c * 10.0f;
  return (int32_t)((x10 >= 0.0f) ? (x10 + 0.5f) : (x10 - 0.5f));
}

/**
  * @brief  Estimate state of charge (%) from Cell 1 voltage using the
  *         OCV -> SOC lookup table, with linear interpolation between points.
  * @param  cell_mv  Cell voltage in mV
  * @retval SOC 0..100 %
  *
  * SIMPLIFIED STAND-IN: the table is only valid for a cell that has RESTED
  * (no current for ~30+ minutes). Under load, IR drop pulls the terminal
  * voltage down, and while charging it pushes it up, so OCV-based SOC is
  * wrong while current is flowing. Real automotive BMSs use Coulomb counting
  * (integrating measured pack current over time: SOC -= I*dt / capacity) as
  * the main method. They use OCV only to re-anchor SOC after a long rest,
  * often fused with a Kalman filter.
  */
static uint32_t Cell1_EstimateSocFromOcv(uint32_t cell_mv)
{
  /* Clamp outside the table */
  if (cell_mv <= ocv_soc_table[0].ocv_mv)
  {
    return ocv_soc_table[0].soc_pct;
  }
  if (cell_mv >= ocv_soc_table[OCV_SOC_TABLE_LEN - 1U].ocv_mv)
  {
    return ocv_soc_table[OCV_SOC_TABLE_LEN - 1U].soc_pct;
  }

  /* Find the two points that bracket cell_mv and interpolate between them:
   *   soc = soc_lo + (mv - mv_lo) * (soc_hi - soc_lo) / (mv_hi - mv_lo)   */
  for (uint32_t i = 1U; i < OCV_SOC_TABLE_LEN; i++)
  {
    if (cell_mv < ocv_soc_table[i].ocv_mv)
    {
      const OcvSocPoint_t *lo = &ocv_soc_table[i - 1U];
      const OcvSocPoint_t *hi = &ocv_soc_table[i];
      return lo->soc_pct +
             ((cell_mv - lo->ocv_mv) * (hi->soc_pct - lo->soc_pct)) /
             (hi->ocv_mv - lo->ocv_mv);
    }
  }

  return ocv_soc_table[OCV_SOC_TABLE_LEN - 1U].soc_pct;  /* not reached */
}

/**
  * @brief  Debounce + hysteresis for ONE flag.
  * @param  flag           the flag bit, e.g. FAULT_CELL_OV
  * @param  trip           1 if the reading is past the TRIP limit
  * @param  still_present  1 if the reading has not yet come back past the
  *                        CLEAR limit (only used while the flag is set)
  *
  *  Flag not set:  count samples where 'trip' is true. After
  *                 FAULT_DEBOUNCE_SAMPLES in a row -> set the flag.
  *                 Any good sample in between restarts the count.
  *  Flag set:      keep it until 'still_present' becomes false (hysteresis).
  */
static void Bms_CheckCondition(uint32_t flag, uint8_t trip, uint8_t still_present)
{
  /* Turn the bit mask into an array index: (1 << 9) -> 9 */
  uint32_t idx = 0U;
  while (((flag >> idx) & 1UL) == 0UL)
  {
    idx++;
  }

  if (live_flags & flag)
  {
    if (!still_present)
    {
      live_flags &= ~flag;          /* back inside the safe zone -> clear */
    }
  }
  else if (trip)
  {
    if (++debounce_count[idx] >= FAULT_DEBOUNCE_SAMPLES)
    {
      live_flags |= flag;           /* seen N times in a row -> real */
      debounce_count[idx] = 0U;
    }
  }
  else
  {
    debounce_count[idx] = 0U;       /* one good sample restarts the count */
  }
}

/**
  * @brief  Compare the latest Cell 1 readings against the Li-ion limits and
  *         update live_flags / latched_faults.
  */
static void Bms_UpdateFaults(void)
{
  /* ---- Voltage checks ---- */
  Bms_CheckCondition(FAULT_CELL_OV,
                     cell1_voltage_mv > CELL_OVER_VOLTAGE_MV,
                     cell1_voltage_mv >= CELL_OV_CLEAR_MV);

  Bms_CheckCondition(FAULT_CELL_UV,
                     cell1_voltage_mv < CELL_UNDER_VOLTAGE_MV,
                     cell1_voltage_mv <= CELL_UV_CLEAR_MV);

  /* ---- Temperature checks ---- */
  uint8_t sensor_bad = (cell1_temp_c_x10 == TEMP_SENSOR_FAULT_X10);
  Bms_CheckCondition(FAULT_TEMP_SENSOR, sensor_bad, sensor_bad);

  if (!sensor_bad)   /* only judge temperature if the sensor is trustworthy */
  {
    int32_t t = cell1_temp_c_x10;   /* tenths of a degree, so 60 C = 600 */

    Bms_CheckCondition(FAULT_CELL_OT,
                       t >= THERMAL_RUNAWAY_RISK_C * 10,
                       t >= CELL_OT_CLEAR_C * 10);

    Bms_CheckCondition(WARN_CELL_HIGH_TEMP,
                       t >= CELL_TEMP_WARNING_C * 10,
                       t >= CELL_TEMP_WARN_CLEAR_C * 10);

    Bms_CheckCondition(WARN_CELL_LOW_TEMP,
                       t < CELL_CHARGE_MIN_TEMP_C * 10,
                       t < CELL_LOW_TEMP_CLEAR_C * 10);
  }

  /* Faults LATCH: once seen they stay recorded, even if the reading
   * recovers, until someone deliberately resets them (blue button).
   * Warnings are not latched - they simply follow live_flags.          */
  latched_faults |= (live_flags & FAULT_MASK);
}

/**
  * @brief  Blue USER button = "fault reset" request (like a service tool
  *         clearing a fault). Only accepted when no fault is still present.
  */
static void Bms_HandleFaultReset(void)
{
  if (!fault_reset_request)
  {
    return;
  }
  fault_reset_request = 0U;

  if (latched_faults == 0U)
  {
    Uart_Print(">> Reset pressed: no latched faults to clear\r\n");
  }
  else if (live_flags & FAULT_MASK)
  {
    /* Never clear a fault whose cause is still there - that is how real
     * systems avoid re-closing a contactor onto a damaged cell.        */
    Uart_Print(">> Reset REFUSED: fault condition still present\r\n");
  }
  else
  {
    latched_faults = 0U;
    Uart_Print(">> Reset accepted: latched faults cleared\r\n");
  }
}

/**
  * @brief  The state machine. Priority: FAULT > WARNING > NORMAL.
  *         Prints a line whenever the state changes, so transitions are
  *         easy to spot in Tera Term.
  */
static void Bms_UpdateState(void)
{
  BmsState_t new_state;

  if (latched_faults != 0U)
  {
    new_state = BMS_STATE_FAULT;
  }
  else if (live_flags & WARNING_MASK)
  {
    new_state = BMS_STATE_WARNING;
  }
  else
  {
    new_state = BMS_STATE_NORMAL;
  }

  if (new_state != bms_state)
  {
    char line[96];
    snprintf(line, sizeof(line), "*** STATE CHANGE: %s -> %s (flags 0x%04lX) ***\r\n",
             Bms_StateName(bms_state), Bms_StateName(new_state),
             (unsigned long)(live_flags | latched_faults));
    Uart_Print(line);
    bms_state = new_state;
  }
}

static const char *Bms_StateName(BmsState_t state)
{
  switch (state)
  {
    case BMS_STATE_INIT:    return "INIT";
    case BMS_STATE_NORMAL:  return "NORMAL";
    case BMS_STATE_WARNING: return "WARNING";
    case BMS_STATE_FAULT:   return "FAULT";
    default:                return "UNKNOWN";
  }
}

/** @brief Send a text string over USART2 (blocking). */
static void Uart_Print(const char *text)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)text, strlen(text), HAL_MAX_DELAY);
}

/**
  * @brief  EXTI interrupt callback from the HAL. Runs when the blue USER
  *         button (PC13) is pressed. Interrupt code must be SHORT: just set
  *         a flag here and do the real work in the main loop.
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == USER_BUTTON_PIN)
  {
    fault_reset_request = 1U;
  }
}

/* ===========================================================================
 * Measurements
 * =========================================================================== */

/**
  * @brief  Read all three ADC channels and convert them to engineering units.
  *         Injected values replace the real readings AFTER the ADC
  *         read, so the rest of the BMS cannot tell the difference - exactly
  *         how hardware-in-the-loop (HIL) benches test protection logic.
  */
static void Bms_SampleInputs(void)
{
  /* One software-triggered scan: rank 1 PA0, rank 2 MCU temp, rank 3 PA1 */
  HAL_ADC_Start(&hadc1);
  HAL_ADC_PollForConversion(&hadc1, 10);
  adc_voltage_raw = HAL_ADC_GetValue(&hadc1);
  HAL_ADC_PollForConversion(&hadc1, 10);
  adc_temp_raw = HAL_ADC_GetValue(&hadc1);
  HAL_ADC_PollForConversion(&hadc1, 10);
  adc_ntc_raw = HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);

  /* Cell 1 voltage */
  voltage_mv       = Adc_RawToMillivolts(adc_voltage_raw);
  cell1_voltage_mv = (voltage_mv * CELL_VSENSE_DIV_NUM) / CELL_VSENSE_DIV_DEN;
  if (inj_voltage_active)
  {
    cell1_voltage_mv = inj_voltage_mv;
  }
  cell1_soc_pct = Cell1_EstimateSocFromOcv(cell1_voltage_mv);

  /* MCU die temperature (datasheet typicals: 760 mV at 25 C, 2.5 mV/C) */
  temp_sensor_mv = Adc_RawToMillivolts(adc_temp_raw);
  temperature_c  = 25 + (((int32_t)temp_sensor_mv - 760) * 10) / 25;

  /* Cell 1 temperature (NTC on PA1) */
  ntc_mv           = Adc_RawToMillivolts(adc_ntc_raw);
  cell1_temp_c_x10 = Cell1_NtcToTemperature_x10(adc_ntc_raw);
  if (inj_temp_active)
  {
    cell1_temp_c_x10 = inj_temp_c_x10;
  }
}

/* ===========================================================================
 * Outputs: status LEDs + contactor relay
 * =========================================================================== */

/**
  * @brief  Drive the LEDs and the relay from the current BMS state.
  *         The contactor is only CLOSED in NORMAL or WARNING. In INIT (not
  *         yet checked) and FAULT it stays OPEN - "fail safe".
  */
static void Outputs_Update(void)
{
  uint8_t closed = (bms_state == BMS_STATE_NORMAL) || (bms_state == BMS_STATE_WARNING);

  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin,
                    (bms_state == BMS_STATE_NORMAL)  ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin,
                    (bms_state == BMS_STATE_WARNING) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin,
                    (bms_state == BMS_STATE_FAULT)   ? GPIO_PIN_SET : GPIO_PIN_RESET);

  /* Active-high relay: pin HIGH = closed. Active-low relay: pin LOW = closed.
   * (closed == RELAY_ACTIVE_HIGH) picks the right pin level for both.     */
  HAL_GPIO_WritePin(RELAY_CONTACTOR_GPIO_Port, RELAY_CONTACTOR_Pin,
                    (closed == RELAY_ACTIVE_HIGH) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ===========================================================================
 * CAN
 * Frame layouts (little-endian / Intel byte order), also in
 * can/bms_controller.dbc so tools like SavvyCAN can decode them:
 *
 *  0x100 BMS_CellData (6 bytes, every 100 ms)
 *    byte 0-1  Cell 1 voltage      uint16  1 mV/bit
 *    byte 2-3  Cell 1 temperature  int16   0.1 C/bit  (0x8000 = invalid)
 *    byte 4    Cell 1 SOC          uint8   1 %/bit
 *    byte 5    MCU temperature     int8    1 C/bit
 *
 *  0x105 BMS_Status (5 bytes, every 100 ms)
 *    byte 0    BMS state           0=INIT 1=NORMAL 2=WARNING 3=FAULT
 *    byte 1    Contactor closed    0/1
 *    byte 2-3  Flags               uint16  same bits as live|latched flags
 *    byte 4    Alive counter       uint8   +1 every frame (wraps at 255)
 * =========================================================================== */

/** @brief Accept every frame into FIFO0, then start the CAN peripheral. */
static void Can_Start(void)
{
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank           = 0;
  filter.FilterMode           = CAN_FILTERMODE_IDMASK;
  filter.FilterScale          = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh         = 0x0000;   /* mask 0 = "don't care" about */
  filter.FilterIdLow          = 0x0000;   /* any ID bit -> accept all     */
  filter.FilterMaskIdHigh     = 0x0000;
  filter.FilterMaskIdLow      = 0x0000;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation     = ENABLE;
  filter.SlaveStartFilterBank = 14;

  /* HAL_CAN_Start() fails (timeout) if the controller cannot leave init
   * mode, e.g. CAN_RX held dominant. Recover by re-initialising; the main
   * loop retries once per second until the controller is running.        */
  if (hcan1.State == HAL_CAN_STATE_ERROR)
  {
    HAL_CAN_DeInit(&hcan1);
    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
      return;
    }
  }

  if ((HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) ||
      (HAL_CAN_Start(&hcan1) != HAL_OK))
  {
    if (can_start_failures++ == 0U)
    {
      Uart_Print("CAN start failed - retrying every 1 s\r\n");
    }
    return;
  }
  Uart_Print(BMS_CAN_LOOPBACK ? "CAN started: 500 kbit/s, LOOPBACK self-test\r\n"
                              : "CAN started: 500 kbit/s, NORMAL bus mode\r\n");
}

/** @brief 1 if the CAN controller is started and able to transmit. */
static uint8_t Can_IsRunning(void)
{
  return (HAL_CAN_GetState(&hcan1) == HAL_CAN_STATE_LISTENING) ? 1U : 0U;
}

/** @brief Queue one standard-ID data frame; counts drops if CAN is busy. */
static void Can_Send(uint32_t std_id, const uint8_t *data, uint32_t dlc)
{
  CAN_TxHeaderTypeDef header = {0};
  uint32_t mailbox;

  header.StdId              = std_id;
  header.IDE                = CAN_ID_STD;   /* 11-bit identifier */
  header.RTR                = CAN_RTR_DATA;
  header.DLC                = dlc;
  header.TransmitGlobalTime = DISABLE;

  if ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0U) &&
      (HAL_CAN_AddTxMessage(&hcan1, &header, (uint8_t *)data, &mailbox) == HAL_OK))
  {
    can_tx_count++;
  }
  else
  {
    can_tx_dropped++;
  }
}

/** @brief Pack and send both BMS frames (called every 100 ms). */
static void Can_SendPeriodic(void)
{
  uint8_t d[8];

  /* ---- 0x100 BMS_CellData ---- */
  uint16_t mv = (cell1_voltage_mv > 0xFFFFU) ? 0xFFFFU : (uint16_t)cell1_voltage_mv;
  int16_t  t  = (cell1_temp_c_x10 == TEMP_SENSOR_FAULT_X10) ? CAN_TEMP_INVALID
                                                            : (int16_t)cell1_temp_c_x10;
  int32_t  mcu = temperature_c;
  if (mcu > 127)  { mcu = 127; }
  if (mcu < -128) { mcu = -128; }

  d[0] = (uint8_t)(mv & 0xFFU);              /* low byte first (Intel) */
  d[1] = (uint8_t)(mv >> 8);
  d[2] = (uint8_t)((uint16_t)t & 0xFFU);
  d[3] = (uint8_t)((uint16_t)t >> 8);
  d[4] = (uint8_t)cell1_soc_pct;
  d[5] = (uint8_t)(int8_t)mcu;
  Can_Send(CAN_ID_BMS_CELL_DATA, d, 6U);

  /* ---- 0x105 BMS_Status ---- */
  uint16_t flags = (uint16_t)((live_flags | latched_faults) & 0xFFFFU);
  d[0] = (uint8_t)bms_state;
  d[1] = ((bms_state == BMS_STATE_NORMAL) || (bms_state == BMS_STATE_WARNING)) ? 1U : 0U;
  d[2] = (uint8_t)(flags & 0xFFU);
  d[3] = (uint8_t)(flags >> 8);
  d[4] = can_alive_counter++;
  Can_Send(CAN_ID_BMS_STATUS, d, 5U);
}

/** @brief Empty RX FIFO0. In loopback mode these are our own frames. */
static void Can_ReadBack(void)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0U)
  {
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
    {
      can_rx_count++;
    }
  }
}

/* ===========================================================================
 * Logging
 * =========================================================================== */

/** @brief Format tenths of a degree as "-2.5 C" (no float printf needed). */
static void Format_Temp(char *out, size_t len, int32_t t_x10)
{
  if (t_x10 == TEMP_SENSOR_FAULT_X10)
  {
    snprintf(out, len, "SENSOR FAULT");
    return;
  }
  /* Print the sign separately so -0.5 C does not show as "0.5". */
  const char *sign = (t_x10 < 0) ? "-" : "";
  int32_t a = (t_x10 < 0) ? -t_x10 : t_x10;
  snprintf(out, len, "%s%ld.%ld C", sign, (long)(a / 10), (long)(a % 10));
}

/** @brief One status line. "[INJ]" marks values that are injected, not real. */
static void Log_StatusLine(void)
{
  char t[24];
  Format_Temp(t, sizeof(t), cell1_temp_c_x10);

  snprintf(uart_buf, sizeof(uart_buf),
           "Cell 1 Voltage: %lu mV%s (raw %lu) | Cell 1 Temperature: %s%s (raw %lu) | "
           "Cell 1 SOC: %lu %% | MCU Temp: %ld C | State: %s | Flags: 0x%04lX | "
           "Contactor: %s | CAN %s tx %lu rx %lu\r\n",
           (unsigned long)cell1_voltage_mv, inj_voltage_active ? " [INJ]" : "",
           (unsigned long)adc_voltage_raw,
           t, inj_temp_active ? " [INJ]" : "",
           (unsigned long)adc_ntc_raw,
           (unsigned long)cell1_soc_pct,
           (long)temperature_c,
           Bms_StateName(bms_state),
           (unsigned long)(live_flags | latched_faults),
           ((bms_state == BMS_STATE_NORMAL) || (bms_state == BMS_STATE_WARNING)) ? "CLOSED" : "OPEN",
           Can_IsRunning() ? "OK" : "DOWN",
           (unsigned long)can_tx_count, (unsigned long)can_rx_count);
  Uart_Print(uart_buf);
}

/* ===========================================================================
 * Serial command interface for fault injection
 * =========================================================================== */

/** @brief Take received bytes out of the ring buffer and build a line. */
static void Cmd_Poll(void)
{
  while (rx_tail != rx_head)
  {
    uint8_t c = rx_ring[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1U) % UART_RX_BUF_SIZE);

    if ((c == '\r') || (c == '\n'))
    {
      if (cmd_len > 0U)
      {
        Uart_Print("\r\n");
        cmd_line[cmd_len] = '\0';
        Cmd_Execute(cmd_line);
        cmd_len = 0U;
      }
    }
    else if ((c == 0x08U) || (c == 0x7FU))       /* backspace / delete */
    {
      if (cmd_len > 0U)
      {
        cmd_len--;
        Uart_Print("\b \b");
      }
    }
    else if ((c >= 0x20U) && (c < 0x7FU) && (cmd_len < CMD_LINE_MAX))
    {
      cmd_line[cmd_len++] = (char)tolower(c);
      HAL_UART_Transmit(&huart2, &c, 1, 10);     /* echo what was typed */
    }
  }
}

/** @brief Parse a whole number; returns 1 if the text was a valid number. */
static uint8_t Cmd_ParseLong(const char *text, long *value)
{
  char *end;
  *value = strtol(text, &end, 10);
  return (end != text) && (*end == '\0');
}

/**
  * @brief  Run one command. Replies start with "OK" or "ERR" so a test
  *         script can check them automatically.
  */
static void Cmd_Execute(char *line)
{
  char reply[96];
  long v;

  if (strcmp(line, "help") == 0)
  {
    Uart_Print("Commands:\r\n"
               "  status        print the status line now\r\n"
               "  inj v <mV>    inject Cell 1 voltage, e.g. inj v 4300\r\n"
               "  inj t <C>     inject Cell 1 temperature, e.g. inj t 65\r\n"
               "  inj t open    inject a broken (open) temperature sensor\r\n"
               "  inj v off | inj t off | inj off   stop injecting\r\n"
               "  reset         clear latched faults (same as blue button)\r\n");
  }
  else if (strcmp(line, "status") == 0)
  {
    Log_StatusLine();
  }
  else if (strcmp(line, "reset") == 0)
  {
    fault_reset_request = 1U;
    Uart_Print("OK reset requested\r\n");
  }
  else if (strcmp(line, "inj off") == 0)
  {
    inj_voltage_active = 0U;
    inj_temp_active    = 0U;
    Uart_Print("OK injection off - using real sensors\r\n");
  }
  else if (strcmp(line, "inj v off") == 0)
  {
    inj_voltage_active = 0U;
    Uart_Print("OK voltage injection off\r\n");
  }
  else if (strcmp(line, "inj t off") == 0)
  {
    inj_temp_active = 0U;
    Uart_Print("OK temperature injection off\r\n");
  }
  else if (strcmp(line, "inj t open") == 0)
  {
    inj_temp_c_x10  = TEMP_SENSOR_FAULT_X10;
    inj_temp_active = 1U;
    Uart_Print("OK inject temperature sensor OPEN\r\n");
  }
  else if (strncmp(line, "inj v ", 6) == 0)
  {
    if (Cmd_ParseLong(line + 6, &v) && (v >= 0) && (v <= 6000))
    {
      inj_voltage_mv     = (uint32_t)v;
      inj_voltage_active = 1U;
      snprintf(reply, sizeof(reply), "OK inject voltage %ld mV\r\n", v);
      Uart_Print(reply);
    }
    else
    {
      Uart_Print("ERR voltage must be 0..6000 mV\r\n");
    }
  }
  else if (strncmp(line, "inj t ", 6) == 0)
  {
    if (Cmd_ParseLong(line + 6, &v) && (v >= -40) && (v <= 150))
    {
      inj_temp_c_x10  = (int32_t)v * 10;
      inj_temp_active = 1U;
      snprintf(reply, sizeof(reply), "OK inject temperature %ld C\r\n", v);
      Uart_Print(reply);
    }
    else
    {
      Uart_Print("ERR temperature must be -40..150 C or 'open'\r\n");
    }
  }
  else
  {
    Uart_Print("ERR unknown command (type help)\r\n");
  }
}

/* ===========================================================================
 * Interrupt callbacks (keep them SHORT - set a flag / store a byte, return)
 * =========================================================================== */

/** @brief TIM6 update interrupt, every 100 ms. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    if (sample_tick)
    {
      tick_overruns++;   /* previous tick not handled yet: loop too slow */
    }
    sample_tick = 1U;
  }
}

/** @brief One byte received on USART2: store it, listen again. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uint16_t next = (uint16_t)((rx_head + 1U) % UART_RX_BUF_SIZE);
    if (next != rx_tail)          /* drop the byte if the buffer is full */
    {
      rx_ring[rx_head] = rx_byte;
      rx_head = next;
    }
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  }
}

/** @brief UART error (e.g. overrun): HAL stops receiving, so restart it. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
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
