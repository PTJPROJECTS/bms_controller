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
#define ADC_RANKS_WITH_NTC      3U

/* Cell 1 voltage sense scaling.
 * The ADC pin can only see 0..3.3 V, but a real Li-ion cell goes up to 4.2 V.
 * NEVER connect a cell above 3.3 V straight to PA0. A real build uses a
 * resistor divider, e.g. two equal resistors -> NUM=2, DEN=1 (0..6.6 V range).
 * Left at 1/1 so a potentiometer on PA0 reads exactly as before.           */
#define CELL_VSENSE_DIV_NUM     1U
#define CELL_VSENSE_DIV_DEN     1U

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
 * These are only DEFINED for now. The fault state machine
 * (NORMAL -> WARNING -> FAULT) that acts on them is the next roadmap step.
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

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;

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
char uart_buf[192];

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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static uint32_t Adc_RawToMillivolts(uint32_t raw);
static int32_t  Cell1_NtcToTemperature_x10(uint32_t ntc_raw);
static uint32_t Cell1_EstimateSocFromOcv(uint32_t cell_mv);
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
  /* USER CODE BEGIN 2 */
  const char msg[] = "BMS Controller Started\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, sizeof(msg) - 1, HAL_MAX_DELAY);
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

    /* ---- 1. Sample all ADC1 channels (one software-triggered scan) ---- */
    HAL_ADC_Start(&hadc1);

    /* Rank 1: PA0 -> Cell 1 voltage */
    HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
    adc_voltage_raw = HAL_ADC_GetValue(&hadc1);

    /* Rank 2: internal MCU die temperature sensor */
    HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
    adc_temp_raw = HAL_ADC_GetValue(&hadc1);

    /* Rank 3: PA1 -> Cell 1 NTC thermistor.
     * Guard: until PA1 is added to the .ioc and code is regenerated, the scan
     * only has 2 ranks. Polling for a 3rd conversion would then hang forever. */
    uint8_t ntc_present = (hadc1.Init.NbrOfConversion >= ADC_RANKS_WITH_NTC);
    if (ntc_present)
    {
      HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
      adc_ntc_raw = HAL_ADC_GetValue(&hadc1);
    }

    HAL_ADC_Stop(&hadc1);

    /* ---- 2. Convert raw counts to engineering units ---- */
    voltage_mv       = Adc_RawToMillivolts(adc_voltage_raw);
    cell1_voltage_mv = (voltage_mv * CELL_VSENSE_DIV_NUM) / CELL_VSENSE_DIV_DEN;
    cell1_soc_pct    = Cell1_EstimateSocFromOcv(cell1_voltage_mv);

    temp_sensor_mv = Adc_RawToMillivolts(adc_temp_raw);
    temperature_c  = 25 + (((int32_t)temp_sensor_mv - 760) * 10) / 25;

    /* ---- 3. Build the Cell 1 temperature text ----
     * printf("%f") is not available with newlib-nano (nano.specs), so the
     * temperature is kept in tenths of a degree and printed as "int.frac". */
    char temp_str[40];
    if (!ntc_present)
    {
      snprintf(temp_str, sizeof(temp_str), "N/A (add PA1 to .ioc)");
    }
    else
    {
      ntc_mv = Adc_RawToMillivolts(adc_ntc_raw);
      cell1_temp_c_x10 = Cell1_NtcToTemperature_x10(adc_ntc_raw);

      if (cell1_temp_c_x10 == TEMP_SENSOR_FAULT_X10)
      {
        snprintf(temp_str, sizeof(temp_str), "SENSOR FAULT (%lu mV)",
                 (unsigned long)ntc_mv);
      }
      else
      {
        /* Print the sign separately so -0.5 C does not show as "0.5". */
        const char *sign = (cell1_temp_c_x10 < 0) ? "-" : "";
        int32_t abs_x10  = (cell1_temp_c_x10 < 0) ? -cell1_temp_c_x10 : cell1_temp_c_x10;
        snprintf(temp_str, sizeof(temp_str), "%s%ld.%ld C",
                 sign, (long)(abs_x10 / 10), (long)(abs_x10 % 10));
      }
    }

    /* ---- 4. Log one line per sample over USART2 ---- */
    snprintf(uart_buf,
             sizeof(uart_buf),
             "Cell 1 Voltage: %lu mV (raw %lu) | Cell 1 Temperature: %s (raw %lu) | "
             "Cell 1 SOC: %lu %% | MCU Temp: %ld C\r\n",
             (unsigned long)cell1_voltage_mv,
             (unsigned long)adc_voltage_raw,
             temp_str,
             (unsigned long)adc_ntc_raw,
             (unsigned long)cell1_soc_pct,
             (long)temperature_c);
    HAL_UART_Transmit(&huart2,
                      (uint8_t *)uart_buf,
                      strlen(uart_buf),
                      HAL_MAX_DELAY);

    /* Heartbeat LED: blinking = main loop alive */
    HAL_GPIO_TogglePin(LED2_GPIO_PORT, LED2_PIN);
    HAL_Delay(1000);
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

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
