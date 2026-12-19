/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "adc.h"
#include "crc.h"
#include "dma.h"
#include "i2c.h"
#include "ltdc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "fmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "usbd_cdc_if.h"
#include "fmcsdram.h"
#include "wwvb_dsp.h"
#include "wwvb_decoder.h"
#include "wwvb_ui.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define UPLOAD_BUFFER_BYTES		SDRAM_SIZE_BYTES
#define ADC_BUFFER_SIZE 10000

// Global buffer pointer (from SDRAM)
extern uint16_t *sdram_buffer;
uint32_t sdram_offset = 0;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

uint16_t adc_buffer[ADC_BUFFER_SIZE] __attribute__((aligned(4)));


volatile int32_t processing = 0;

uint32_t second_start_tick = 0;
uint32_t loops_per_second = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void wwvb_console_write(const char *buf, uint16_t len)
{
	if (len > 0U) {
		HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 100);
	}
}

void clocks_initialise(void) {
    /// configure SysTick
    HAL_NVIC_DisableIRQ(SysTick_IRQn);
    HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);
    uint32_t freq = HAL_RCC_GetHCLKFreq() / 1000;
    HAL_SYSTICK_Config(freq);
    HAL_NVIC_EnableIRQ(SysTick_IRQn);
}

void ShowClocks(void)
{
	uint32_t hclk_freq = HAL_RCC_GetHCLKFreq();
	uint32_t pclk1_freq = HAL_RCC_GetPCLK1Freq();
	uint32_t pclk2_freq = HAL_RCC_GetPCLK2Freq();
	char buf[100];
	sprintf(buf, "hclk: %lu  pclk1: %lu  pclk2: %lu\r\n", hclk_freq, pclk1_freq, pclk2_freq);
	HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
}

void process_user_button()
{
   static uint32_t prev_user_button = 0;
   //static uint32_t increment = 10;
   static uint32_t button_state_down_tick = 0;
   static uint32_t button_state_up_tick = 0;

	uint32_t user_button = HAL_GPIO_ReadPin(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin);
    if (user_button != prev_user_button) {
    	prev_user_button = user_button;
    	if (user_button)	// if button was pressed
    	{
    		button_state_down_tick = HAL_GetTick();
    	}
    	else	// user button was released
    	{
    		button_state_up_tick = HAL_GetTick();
    		if (button_state_up_tick - button_state_down_tick >= 500)	// long press
    		{
    		}
    		else	// short press
    		{
    		}
    	}
    }
}

static int adc_source = 0;

void WWVB_SelectSource(bool use_internal_crystal)
{
	char buf[60];

	if (adc_source != 0)
	{
		/* 1. Stop both trigger timers first so no new conversions fire */
		HAL_TIM_Base_Stop(&htim2); // Version 1 external-clock timer
		HAL_TIM_Base_Stop(&htim3); // Version 2 internal-clock timer

		/* 2. Stop both ADC DMA streams cleanly */
		HAL_ADC_Stop_DMA(&hadc1);
		HAL_ADC_Stop_DMA(&hadc2);

		__HAL_TIM_SET_COUNTER(&htim2, 0);
		__HAL_TIM_SET_COUNTER(&htim3, 0);
		__HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_OVR);

	}
	adc_source = use_internal_crystal ? 2 : 1;

    /* 3. Reset DSP acquisition state / buffers here if switching at runtime */

    /* 4. Start the selected ADC + Timer into the shared adc_dma_buf */
    if (use_internal_crystal)
    {
  	  if (HAL_ADC_Start_DMA(&hadc2, (uint32_t*)adc_buffer, ADC_BUFFER_SIZE) != HAL_OK)
  	  {
  		sprintf(buf, "ADC2 DMA failed...\r\n");
  		HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
  		Error_Handler();
  	  }

  	  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  	  {
  		  sprintf(buf, "TIM2 base start failed\r\n");
  		  HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
  	  }
    }
    else
    {
	  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, ADC_BUFFER_SIZE) != HAL_OK)
	  {
		sprintf(buf, "ADC1 DMA failed...\r\n");
		HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
		Error_Handler();
	  }
	  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
	  {
		sprintf(buf, "TIM3 start failed\r\n");
		HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
	  }
    }
}


extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t USB_DTR_Ready;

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
  MX_CRC_Init();
  MX_FMC_Init();
  MX_I2C3_Init();
  // MX_SPI5_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  // MX_LTDC_Init();
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */
  char buf[100];
  //static uint32_t this_second = 0;

  ShowClocks();

  int32_t fmcResult = STDemo_FMC_SDRAM_Init();
  int n_to_write = sprintf(buf, "STDemo_FMC_SDRAM_Init()=%ld\r\n", fmcResult);
  HAL_UART_Transmit(&huart1, (uint8_t*)buf, n_to_write, 100);

  fmcResult = STDemo_FMC_SDRAM_Test();
  n_to_write = sprintf(buf, "STDemo_FMC_SDRAM_Test()=%ld\r\n", fmcResult);
  HAL_UART_Transmit(&huart1, (uint8_t*)buf, n_to_write, 100);

  wwvb_ui_init();

  Stream_Init();

  WWVB_SelectSource(1);

  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, GPIO_PIN_RESET);

  wwvb_dsp_init();
  wwvb_decoder_init(0.0);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	process_user_button();
	loops_per_second++;
	wwvb_bin_t bin;
	wwvb_status_t st;
	while (wwvb_dsp_pop_bin(&bin))
	{
	  static bool printed_raw = false;
	  if (!printed_raw) {
		printed_raw = true;
		char rbuf[160];
		int rlen = snprintf(rbuf, sizeof(rbuf),
			"RAW: %u %u %u %u %u %u %u %u | %u %u %u %u %u %u %u %u\r\n",
			adc_buffer[0], adc_buffer[1], adc_buffer[2], adc_buffer[3],
			adc_buffer[4], adc_buffer[5], adc_buffer[6], adc_buffer[7],
			adc_buffer[8], adc_buffer[9], adc_buffer[10], adc_buffer[11],
			adc_buffer[12], adc_buffer[13], adc_buffer[14], adc_buffer[15]);
		HAL_UART_Transmit(&huart1, (uint8_t*)rbuf, (uint16_t)rlen, 100);
	  }

	    if (wwvb_decoder_process_bin(bin, &st))
	    {
	        static uint32_t log_seq = 0;
	        log_seq++;

	        const char *state_tag = "NO_LOCK";
	        if (st.locked) {
	            if (st.holdover) {
	                state_tag = st.ext_mode ? "EXT_HOLD" : "HOLD";
	            } else {
	                state_tag = "SYNC_LOCK";
	            }
	        }

	        char msg[256];
	        int len = snprintf(msg, sizeof(msg),
	            "SEQ=%lu BIN=%02u SNR=%.1fdB PHI=%.1fdeg LOCK=%d STATE=%s VAL=%d CAND=%d %04u-%02u-%02u %02u:%02u:%02uZ ERR=%d NCO=%.5f\r\nBITS=%s\r\n",
	            log_seq, st.best_bin, st.snr_db, st.carrier_deg, st.locked, state_tag, st.valid, st.cand_hit,
				st.year, st.month, st.day, st.hour, st.minute, st.second, st.err_corrected, st.nco_hz,
				st.bits_str);
	        HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)len, 100);

	        wwvb_ui_update(&st, log_seq);

	    }
	    else
	    {
	        static uint8_t acq_sub_bins = 0;
	        if (++acq_sub_bins >= 100U)
	        {
	            acq_sub_bins = 0U;
	            uint32_t rem_s = 25U, blk_n = 1U;
	            if (wwvb_decoder_is_acquiring(&rem_s, &blk_n))
	            {
	                wwvb_ui_show_acquiring(rem_s, blk_n);
	            }
	        }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void ProcessSamples(uint32_t offset, uint32_t n_samples)
{
	if (processing++ == 0)
	{
	  uint32_t now = HAL_GetTick();
	  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_SET);
	  wwvb_dsp_push_samples(&adc_buffer[offset], n_samples);
	  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_RESET);
	  uint32_t later = HAL_GetTick();
	  if (later - now >= 8) {
		char buf[100];
		int32_t ntw = sprintf(buf,"HAL_ADC_ConvHalfCpltCallback(%ld) tick %lu\r\n", processing, later - now);
		HAL_UART_Transmit(&huart1, (uint8_t*)buf, ntw, 100);
	  }
	}
	else
	{
	  char buf[100];
	  int32_t ntw = sprintf(buf,"HAL_ADC_ConvHalfCpltCallback(%ld)\r\n", processing);
	  HAL_UART_Transmit(&huart1, (uint8_t*)buf, ntw, 100);
	  --processing;
	}
	--processing;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc)
{
  ProcessSamples(0, ADC_BUFFER_SIZE / 2);
}


void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
  ProcessSamples(ADC_BUFFER_SIZE / 2, ADC_BUFFER_SIZE / 2);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
	char buf[100];
	sprintf(buf, "ADC ERROR: %lu\r\n", hadc->ErrorCode);
    HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
}

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  // HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_2);

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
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
