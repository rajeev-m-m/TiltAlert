/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Tilt Detection System (STM32F446ZE + GY-61 + 16x2 I2C LCD)
  *                   Delta (g) from baseline. Yellow LED = tilt detected.
  *                   LCD ALERT (and red LED) when delta > 0.60 g.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Change to (0x3F << 1) if your PCF8574A backpack uses address 0x3F instead of 0x27
#define LCD_ADDR (0x27 << 1)

// Delta thresholds in g (OFF values are lower to prevent flicker)
#define TILT_ON_G     0.35f    // yellow LED on
#define TILT_OFF_G    0.30f
#define ALERT_ON_G    0.60f    // LCD alert (and red LED) on
#define ALERT_OFF_G   0.55f

// 1 = red LED also turns on with the LCD alert, 0 = LCD alert only
#define RED_WITH_ALERT 1

// Number of readings averaged when taking the "steady" baseline
#define BASELINE_SAMPLES 32

// LED pins: PIN HIGH = LED ON (pin -> resistor -> LED -> GND)
// Swap the two blocks if your colors are the other way round.
#define YELLOW_PORT GPIOF
#define YELLOW_PIN  GPIO_PIN_14
#define RED_PORT    GPIOE
#define RED_PIN     GPIO_PIN_11

#define LED_ON  GPIO_PIN_SET
#define LED_OFF GPIO_PIN_RESET
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc3;
DMA_HandleTypeDef hdma_adc3;

I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */
volatile uint16_t adc_buf[3]; // [0]=X (PA3), [1]=Y (PC0), [2]=Z (PF5)

float base_x = 2048.0f;
float base_y = 2048.0f;
float base_z = 2420.0f;

// ADC counts per 1 g. ADXL335 is ratiometric (~10% of supply per g):
// at 3.3 V that is about 0.1 * 4095 = ~410 counts/g.
const float SENSITIVITY = 410.0f;

uint32_t lcd_timer = 0;
char lcd_line[32];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC3_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
void LCD_SendNibble(uint8_t nib);
void LCD_SendCmd(uint8_t cmd);
void LCD_SendData(uint8_t data);
void LCD_Clear(void);
void LCD_SetCursor(uint8_t row, uint8_t col);
void LCD_Print(const char *str);
void LCD_Init(void);
void Record_Baseline(void);
void Set_Yellow(GPIO_PinState state);
void Set_Red(GPIO_PinState state);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void Set_Yellow(GPIO_PinState state)
{
    HAL_GPIO_WritePin(YELLOW_PORT, YELLOW_PIN, state);
}

void Set_Red(GPIO_PinState state)
{
    HAL_GPIO_WritePin(RED_PORT, RED_PIN, state);
}

// Send one 4-bit nibble (used only during LCD start-up)
void LCD_SendNibble(uint8_t nib)
{
    uint8_t d[2];
    d[0] = (uint8_t)((nib << 4) & 0xF0) | 0x0C; // EN=1, RS=0, backlight on
    d[1] = (uint8_t)((nib << 4) & 0xF0) | 0x08; // EN=0, RS=0, backlight on
    HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, d, 2, 100);
}

void LCD_SendCmd(uint8_t cmd)
{
    uint8_t data_u = (cmd & 0xF0);
    uint8_t data_l = ((cmd << 4) & 0xF0);
    uint8_t data_t[4];
    data_t[0] = data_u | 0x0C; // en=1, rs=0, backlight=1
    data_t[1] = data_u | 0x08; // en=0, rs=0, backlight=1
    data_t[2] = data_l | 0x0C;
    data_t[3] = data_l | 0x08;
    HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, data_t, 4, 100);
}

void LCD_SendData(uint8_t data)
{
    uint8_t data_u = (data & 0xF0);
    uint8_t data_l = ((data << 4) & 0xF0);
    uint8_t data_t[4];
    data_t[0] = data_u | 0x0D; // en=1, rs=1, backlight=1
    data_t[1] = data_u | 0x09; // en=0, rs=1, backlight=1
    data_t[2] = data_l | 0x0D;
    data_t[3] = data_l | 0x09;
    HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, data_t, 4, 100);
}

void LCD_Clear(void)
{
    LCD_SendCmd(0x01);
    HAL_Delay(3);
}

void LCD_SetCursor(uint8_t row, uint8_t col)
{
    uint8_t addr = (row == 0) ? (0x80 + col) : (0xC0 + col);
    LCD_SendCmd(addr);
}

void LCD_Print(const char *str)
{
    while (*str)
    {
        LCD_SendData((uint8_t)(*str++));
    }
}

// Datasheet-style 4-bit start-up
void LCD_Init(void)
{
    HAL_Delay(100);              // let the LCD power up fully
    LCD_SendNibble(0x3); HAL_Delay(5);
    LCD_SendNibble(0x3); HAL_Delay(1);
    LCD_SendNibble(0x3); HAL_Delay(1);
    LCD_SendNibble(0x2); HAL_Delay(1);   // switch to 4-bit mode
    LCD_SendCmd(0x28);   HAL_Delay(1);   // 2 lines, 5x8 matrix
    LCD_SendCmd(0x08);   HAL_Delay(1);   // display off
    LCD_SendCmd(0x01);   HAL_Delay(3);   // clear
    LCD_SendCmd(0x06);   HAL_Delay(1);   // entry mode: cursor moves right
    LCD_SendCmd(0x0C);   HAL_Delay(1);   // display on, cursor off
}

// Average several readings to get a stable "steady" reference position
void Record_Baseline(void)
{
    uint32_t sum_x = 0, sum_y = 0, sum_z = 0;
    for (int i = 0; i < BASELINE_SAMPLES; i++)
    {
        sum_x += adc_buf[0];
        sum_y += adc_buf[1];
        sum_z += adc_buf[2];
        HAL_Delay(5);
    }
    base_x = (float)sum_x / BASELINE_SAMPLES;
    base_y = (float)sum_y / BASELINE_SAMPLES;
    base_z = (float)sum_z / BASELINE_SAMPLES;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC3_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  // 0. LED self-test: both LEDs on for 0.3 s, then off
  Set_Yellow(LED_ON);
  Set_Red(LED_ON);
  HAL_Delay(300);
  Set_Yellow(LED_OFF);
  Set_Red(LED_OFF);

  // 1. Initialize 16x2 I2C LCD
  LCD_Init();
  LCD_Clear();
  LCD_SetCursor(0, 0);
  LCD_Print("Tilt Detector v5");
  LCD_SetCursor(1, 0);
  LCD_Print("Calibrating...");

  // 2. Start ADC3 DMA in Circular Mode
  HAL_ADC_Start_DMA(&hadc3, (uint32_t*)adc_buf, 3);
  HAL_Delay(300);

  // 3. Record steady resting baseline (keep breadboard flat & still at power-up)
  Record_Baseline();

  LCD_Clear();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  static uint8_t is_tilted = 0;
  static uint8_t is_alert = 0;

  while (1)
  {
    // 1. Press Blue User Button (PC13) to set the current position as the new zero
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET)
    {
        Record_Baseline();
        while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET)
        {
            HAL_Delay(10); // wait until the button is released
        }
    }

    // 2. Calculate change (delta in g-force) from the steady baseline
    float dx = ((float)adc_buf[0] - base_x) / SENSITIVITY;
    float dy = ((float)adc_buf[1] - base_y) / SENSITIVITY;
    float dz = ((float)adc_buf[2] - base_z) / SENSITIVITY;
    float tilt_delta = sqrtf((dx * dx) + (dy * dy) + (dz * dz));

    // 3. Thresholds with hysteresis
    if (!is_tilted && tilt_delta > TILT_ON_G)   is_tilted = 1;
    if ( is_tilted && tilt_delta < TILT_OFF_G)  is_tilted = 0;
    if (!is_alert  && tilt_delta > ALERT_ON_G)  is_alert = 1;
    if ( is_alert  && tilt_delta < ALERT_OFF_G) is_alert = 0;

    // 4. LEDs
    Set_Yellow(is_tilted ? LED_ON : LED_OFF);
#if RED_WITH_ALERT
    Set_Red(is_alert ? LED_ON : LED_OFF);
#else
    Set_Red(LED_OFF);
#endif

    // 5. Refresh LCD every 200ms (always exactly 16 characters per line)
    if ((HAL_GetTick() - lcd_timer) >= 200)
    {
        lcd_timer = HAL_GetTick();

        // %f does not work in snprintf on STM32 by default, so print integer hundredths
        unsigned int d100 = (unsigned int)(tilt_delta * 100.0f + 0.5f);
        if (d100 > 999U) d100 = 999U;
        snprintf(lcd_line, sizeof(lcd_line), "Delta: %u.%02ug    ",
                 d100 / 100U, d100 % 100U);

        LCD_SetCursor(0, 0);
        if (is_alert)       LCD_Print("EXTREME TILT ALERT ");
        else if (is_tilted) LCD_Print("TILT DETECTED!  ");
        else                LCD_Print("Status: STEADY  ");
        LCD_SetCursor(1, 0);
        LCD_Print(lcd_line);
    }

    HAL_Delay(20);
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

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC3 Initialization Function
  *        Channels: IN3 = PA3 (X), IN10 = PC0 (Y), IN15 = PF5 (Z)
  * @retval None
  */
static void MX_ADC3_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.ScanConvMode = ENABLE;
  hadc3.Init.ContinuousConvMode = ENABLE;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.NbrOfConversion = 3;
  hadc3.Init.DMAContinuousRequests = ENABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_144CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @retval None
  */
static void MX_I2C1_Init(void)
{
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
}

/**
  * Enable DMA controller clock (circular DMA runs without interrupts here)
  */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();
}

/**
  * @brief GPIO Initialization Function
  *        PF14 = yellow LED, PE11 = red LED, PC13 = B1 button
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  // Start with the LED pins LOW (LED off)
  HAL_GPIO_WritePin(YELLOW_PORT, YELLOW_PIN, LED_OFF);
  HAL_GPIO_WritePin(RED_PORT, RED_PIN, LED_OFF);

  // PC13: blue user button (Nucleo has an external pull-down; pressed = HIGH)
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  // PF14: yellow LED
  GPIO_InitStruct.Pin = YELLOW_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(YELLOW_PORT, &GPIO_InitStruct);

  // PE11: red LED
  GPIO_InitStruct.Pin = RED_PIN;
  HAL_GPIO_Init(RED_PORT, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
