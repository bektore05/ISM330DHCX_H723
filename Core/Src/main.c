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
#include "ism330dhcx_reg.h"
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
typedef struct
{
  volatile uint8_t whoami;
  volatile uint8_t ready;
  volatile int32_t init_status;
  volatile int32_t last_status;
  volatile uint32_t samples;
  volatile uint32_t errors;
  volatile float ax_mg;
  volatile float ay_mg;
  volatile float az_mg;
  volatile float gx_mdps;
  volatile float gy_mdps;
  volatile float gz_mdps;
  volatile float temp_c;
} imu_debug_t;

volatile imu_debug_t g_imu_dbg = {0};
static stmdev_ctx_t g_imu_ctx = {0};

static int32_t ISM330_SPI_Write(void *handle, uint8_t reg, const uint8_t *data, uint16_t len);
static int32_t ISM330_SPI_Read(void *handle, uint8_t reg, uint8_t *data, uint16_t len);
static int32_t ISM330_Init(void);
static int32_t ISM330_ReadSample(void);

static int32_t ISM330_SPI_Write(void *handle, uint8_t reg, const uint8_t *data, uint16_t len)
{
  SPI_HandleTypeDef *hspi = (SPI_HandleTypeDef *)handle;
  HAL_StatusTypeDef hal_ret = HAL_OK;
  uint8_t tx[17];
  uint16_t chunk;
  uint16_t offset = 0U;

  if ((hspi == NULL) || (data == NULL) || (len == 0U))
  {
    return -1;
  }

  HAL_GPIO_WritePin(ISM330_CS_GPIO_Port, ISM330_CS_Pin, GPIO_PIN_RESET);

  tx[0] = (uint8_t)(reg & 0x7FU);
  chunk = (len > 16U) ? 16U : len;
  memcpy(&tx[1], data, chunk);
  hal_ret = HAL_SPI_Transmit(hspi, tx, (uint16_t)(chunk + 1U), 100U);
  offset = chunk;

  while ((hal_ret == HAL_OK) && (offset < len))
  {
    chunk = ((len - offset) > 16U) ? 16U : (uint16_t)(len - offset);
    hal_ret = HAL_SPI_Transmit(hspi, (uint8_t *)&data[offset], chunk, 100U);
    offset = (uint16_t)(offset + chunk);
  }

  HAL_GPIO_WritePin(ISM330_CS_GPIO_Port, ISM330_CS_Pin, GPIO_PIN_SET);
  return (hal_ret == HAL_OK) ? 0 : -1;
}

static int32_t ISM330_SPI_Read(void *handle, uint8_t reg, uint8_t *data, uint16_t len)
{
  SPI_HandleTypeDef *hspi = (SPI_HandleTypeDef *)handle;
  HAL_StatusTypeDef hal_ret = HAL_OK;
  uint8_t tx[17];
  uint8_t rx[17];
  uint16_t chunk;
  uint16_t offset = 0U;

  if ((hspi == NULL) || (data == NULL) || (len == 0U))
  {
    return -1;
  }

  HAL_GPIO_WritePin(ISM330_CS_GPIO_Port, ISM330_CS_Pin, GPIO_PIN_RESET);

  tx[0] = (uint8_t)(reg | 0x80U);
  chunk = (len > 16U) ? 16U : len;
  memset(&tx[1], 0, chunk);
  hal_ret = HAL_SPI_TransmitReceive(hspi, tx, rx, (uint16_t)(chunk + 1U), 100U);
  if (hal_ret == HAL_OK)
  {
    memcpy(data, &rx[1], chunk);
  }
  offset = chunk;

  while ((hal_ret == HAL_OK) && (offset < len))
  {
    chunk = ((len - offset) > 16U) ? 16U : (uint16_t)(len - offset);
    memset(tx, 0, chunk);
    hal_ret = HAL_SPI_TransmitReceive(hspi, tx, rx, chunk, 100U);
    if (hal_ret == HAL_OK)
    {
      memcpy(&data[offset], rx, chunk);
    }
    offset = (uint16_t)(offset + chunk);
  }

  HAL_GPIO_WritePin(ISM330_CS_GPIO_Port, ISM330_CS_Pin, GPIO_PIN_SET);
  return (hal_ret == HAL_OK) ? 0 : -1;
}

static int32_t ISM330_Init(void)
{
  uint8_t whoami = 0U;
  uint8_t rst = 1U;
  int32_t ret = 0;

  g_imu_ctx.handle = &hspi1;
  g_imu_ctx.write_reg = ISM330_SPI_Write;
  g_imu_ctx.read_reg = ISM330_SPI_Read;
  g_imu_ctx.mdelay = HAL_Delay;

  HAL_Delay(10);
  ret = ism330dhcx_device_id_get(&g_imu_ctx, &whoami);
  g_imu_dbg.whoami = whoami;
  if ((ret != 0) || (whoami != ISM330DHCX_ID))
  {
    g_imu_dbg.ready = 0U;
    g_imu_dbg.init_status = -101;
    g_imu_dbg.errors++;
    return -101;
  }

  ret |= ism330dhcx_reset_set(&g_imu_ctx, 1U);
  while ((rst != 0U) && (ret == 0))
  {
    ret |= ism330dhcx_reset_get(&g_imu_ctx, &rst);
  }

  ret |= ism330dhcx_block_data_update_set(&g_imu_ctx, 1U);
  ret |= ism330dhcx_auto_increment_set(&g_imu_ctx, 1U);
  ret |= ism330dhcx_i2c_interface_set(&g_imu_ctx, ISM330DHCX_I2C_DISABLE);
  ret |= ism330dhcx_xl_full_scale_set(&g_imu_ctx, ISM330DHCX_4g);
  ret |= ism330dhcx_gy_full_scale_set(&g_imu_ctx, ISM330DHCX_1000dps);
  ret |= ism330dhcx_xl_data_rate_set(&g_imu_ctx, ISM330DHCX_XL_ODR_208Hz);
  ret |= ism330dhcx_gy_data_rate_set(&g_imu_ctx, ISM330DHCX_GY_ODR_208Hz);

  if (ret != 0)
  {
    g_imu_dbg.ready = 0U;
    g_imu_dbg.init_status = -102;
    g_imu_dbg.errors++;
    return -102;
  }

  g_imu_dbg.ready = 1U;
  g_imu_dbg.init_status = 0;
  return 0;
}

static int32_t ISM330_ReadSample(void)
{
  uint8_t xl_drdy = 0U;
  uint8_t gy_drdy = 0U;
  int16_t acc_raw[3] = {0};
  int16_t gyr_raw[3] = {0};
  int16_t temp_raw = 0;
  int32_t ret = 0;

  if (g_imu_dbg.ready == 0U)
  {
    return -110;
  }

  ret |= ism330dhcx_xl_flag_data_ready_get(&g_imu_ctx, &xl_drdy);
  ret |= ism330dhcx_gy_flag_data_ready_get(&g_imu_ctx, &gy_drdy);
  if (ret != 0)
  {
    g_imu_dbg.last_status = -111;
    g_imu_dbg.errors++;
    return -111;
  }

  if ((xl_drdy == 0U) || (gy_drdy == 0U))
  {
    return 1;
  }

  ret |= ism330dhcx_acceleration_raw_get(&g_imu_ctx, acc_raw);
  ret |= ism330dhcx_angular_rate_raw_get(&g_imu_ctx, gyr_raw);
  ret |= ism330dhcx_temperature_raw_get(&g_imu_ctx, &temp_raw);
  if (ret != 0)
  {
    g_imu_dbg.last_status = -112;
    g_imu_dbg.errors++;
    return -112;
  }

  g_imu_dbg.ax_mg = ism330dhcx_from_fs4g_to_mg(acc_raw[0]);
  g_imu_dbg.ay_mg = ism330dhcx_from_fs4g_to_mg(acc_raw[1]);
  g_imu_dbg.az_mg = ism330dhcx_from_fs4g_to_mg(acc_raw[2]);
  g_imu_dbg.gx_mdps = ism330dhcx_from_fs1000dps_to_mdps(gyr_raw[0]);
  g_imu_dbg.gy_mdps = ism330dhcx_from_fs1000dps_to_mdps(gyr_raw[1]);
  g_imu_dbg.gz_mdps = ism330dhcx_from_fs1000dps_to_mdps(gyr_raw[2]);
  g_imu_dbg.temp_c = ism330dhcx_from_lsb_to_celsius(temp_raw);
  g_imu_dbg.samples++;
  g_imu_dbg.last_status = 0;
  return 0;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(ISM330_CS_GPIO_Port, ISM330_CS_Pin, GPIO_PIN_SET);
  g_imu_dbg.init_status = ISM330_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (g_imu_dbg.ready == 0U)
    {
      HAL_Delay(200);
      g_imu_dbg.init_status = ISM330_Init();
    }
    else
    {
      (void)ISM330_ReadSample();
      HAL_Delay(5);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 44;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ISM330_CS_GPIO_Port, ISM330_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : ISM330_CS_Pin */
  GPIO_InitStruct.Pin = ISM330_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ISM330_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ISM330_INT1_Pin */
  GPIO_InitStruct.Pin = ISM330_INT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ISM330_INT1_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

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
