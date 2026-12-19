/*
 * fmcsdram.c
 *
 *  Created on: Feb 13, 2026
 *      Author: gwahno
 */
#include "string.h"
#include "fmcsdram.h"
//#include "core_cm4.h"

extern void Error_Handler(void);

#define BOZO_BUF_SIZE	8192

static uint32_t bozo[BOZO_BUF_SIZE] __attribute__((aligned(4)));

// Test SDRAM (optional, call after init to verify)
int32_t SDRAM_Test_16Bit(volatile uint16_t *pSDram, uint32_t n_sdram_bytes, uint16_t *pSram, uint32_t n_sram_elements)
{
  uint32_t mask = n_sram_elements - 1;
  for (uint32_t i = 0; i < n_sram_elements; i++) {
	  pSram[i] = (uint16_t) (i & mask);
  }

  uint32_t n_samples = n_sdram_bytes / sizeof(uint16_t);
  for (uint32_t i = 0; i < n_samples; i++) {
	  pSDram[i] = pSram[i & mask];
	  // __DSB();
	  // __ISB();
  }
  for (uint32_t i = 0; i < n_samples; i++) {
	if (pSDram[i] != pSram[i & mask]) {
		return -1;
    }
  }
  return(0);	// success
}

int32_t SDRAM_Test_32Bit(volatile uint32_t *pSDram, uint32_t n_sdram_bytes, uint32_t *pSram, uint32_t n_sram_elements)
{
  uint32_t n_samples = n_sdram_bytes / sizeof(uint32_t);
  for (uint32_t i = 0; i < n_samples; i++) {
	  pSDram[i] = i;
	  // __DSB();
	  // __ISB();
  }
  for (uint32_t i = 0; i < n_samples; i++) {
	if (pSDram[i] != i) {
		return -1;
    }
  }
  return(0);	// success
}

int32_t SDRAM_Test_memcpy(volatile uint32_t *pSDram, uint32_t n_sdram_bytes, uint32_t *pSram, uint32_t n_sram_elements)
{
  uint32_t n_bytes_per_buffer = n_sram_elements * sizeof(uint32_t);
  uint32_t n_buffers = n_sdram_bytes / n_bytes_per_buffer;
  uint32_t n_samples = n_sdram_bytes / sizeof(uint32_t);

  for (uint32_t i = 0; i < n_sram_elements; i++) {
	  pSram[i] = i;
  }

  volatile uint8_t *psdr = (volatile uint8_t *) pSDram;
  for (uint32_t i = 0; i < n_buffers; i++) {
	  memcpy((void *) psdr, (void *) pSram, n_bytes_per_buffer);
	  psdr += n_bytes_per_buffer;
  }

  uint32_t mask = n_sram_elements - 1;

  for (uint32_t i = 0; i < n_samples; i++) {
	if (pSDram[i] != pSram[i & mask]) {
		if (i == 0)
		{
			return (-1);
		}
		else
		{
			while (1);
			return -((int32_t) i);
		}
    }
  }
  return(0);	// success
}

#define BUFFER_SIZE         ((uint32_t)(0x400))
#define WRITE_READ_ADDR     ((uint32_t)4194304)
#define REFRESH_COUNT       ((uint32_t)0x050C)   /* SDRAM refresh counter (90MHz SDRAM clock) */

SDRAM_HandleTypeDef hsdram;
FMC_SDRAM_TimingTypeDef SDRAM_Timing;
FMC_SDRAM_CommandTypeDef command;

/* Read/Write Buffers */
uint32_t aTxBuffer[BUFFER_SIZE];
uint32_t aRxBuffer[BUFFER_SIZE];

/* Status variables */
__IO uint32_t uwWriteReadStatus = 0;

/* Counter index */
uint32_t uwIndex = 0;

/**
  * @brief  Perform the SDRAM exernal memory inialization sequence
  * @param  hsdram: SDRAM handle
  * @param  Command: Pointer to SDRAM command structure
  * @retval None
  */
static void SDRAM_Initialization_Sequence(SDRAM_HandleTypeDef *hsdram, FMC_SDRAM_CommandTypeDef *Command)
{
  __IO uint32_t tmpmrd =0;
  /* Step 3:  Configure a clock configuration enable command */
  Command->CommandMode 			 = FMC_SDRAM_CMD_CLK_ENABLE;
  Command->CommandTarget 		 = FMC_SDRAM_CMD_TARGET_BANK2;
  Command->AutoRefreshNumber 	 = 1;
  Command->ModeRegisterDefinition = 0;

  /* Send the command */
  HAL_SDRAM_SendCommand(hsdram, Command, 0x1000);

  /* Step 4: Insert 100 ms delay */
  HAL_Delay(100);

  /* Step 5: Configure a PALL (precharge all) command */
  Command->CommandMode 			 = FMC_SDRAM_CMD_PALL;
  Command->CommandTarget 	     = FMC_SDRAM_CMD_TARGET_BANK2;
  Command->AutoRefreshNumber 	 = 1;
  Command->ModeRegisterDefinition = 0;

  /* Send the command */
  HAL_SDRAM_SendCommand(hsdram, Command, 0x1000);

  /* Step 6 : Configure a Auto-Refresh command */
  Command->CommandMode 			 = FMC_SDRAM_CMD_AUTOREFRESH_MODE;
  Command->CommandTarget 		 = FMC_SDRAM_CMD_TARGET_BANK2;
  Command->AutoRefreshNumber 	 = 4;
  Command->ModeRegisterDefinition = 0;

  /* Send the command */
  HAL_SDRAM_SendCommand(hsdram, Command, 0x1000);

  /* Step 7: Program the external memory mode register */
  tmpmrd = (uint32_t)SDRAM_MODEREG_BURST_LENGTH_2          |
                     SDRAM_MODEREG_BURST_TYPE_SEQUENTIAL   |
                     SDRAM_MODEREG_CAS_LATENCY_3           |
                     SDRAM_MODEREG_OPERATING_MODE_STANDARD |
                     SDRAM_MODEREG_WRITEBURST_MODE_SINGLE;

  Command->CommandMode = FMC_SDRAM_CMD_LOAD_MODE;
  Command->CommandTarget 		 = FMC_SDRAM_CMD_TARGET_BANK2;
  Command->AutoRefreshNumber 	 = 1;
  Command->ModeRegisterDefinition = tmpmrd;

  /* Send the command */
  HAL_SDRAM_SendCommand(hsdram, Command, 0x1000);

  /* Step 8: Set the refresh rate counter */
  /* (15.62 us x Freq) - 20 */
  /* Set the device refresh counter */
  HAL_SDRAM_ProgramRefreshRate(hsdram, REFRESH_COUNT);
}

/**
  * @brief  Fills buffer with user predefined data.
  * @param  pBuffer: pointer on the buffer to fill
  * @param  uwBufferLenght: size of the buffer to fill
  * @param  uwOffset: first value to fill on the buffer
  * @retval None
  */
static void Fill_Buffer(uint32_t *pBuffer, uint32_t uwBufferLenght, uint32_t uwOffset)
{
  uint32_t tmpIndex = 0;

  /* Put in global buffer different values */
  for (tmpIndex = 0; tmpIndex < uwBufferLenght; tmpIndex++ )
  {
    pBuffer[tmpIndex] = tmpIndex + uwOffset;
  }
}

int32_t STDemo_FMC_SDRAM_Init(void)
{
	/*##-1- Configure the SDRAM device #########################################*/
	/* SDRAM device configuration */
	hsdram.Instance = FMC_SDRAM_DEVICE;

	/* Timing configuration for 90 MHz of SDRAM clock frequency (180MHz/2) */
	/* TMRD: 2 Clock cycles */
	SDRAM_Timing.LoadToActiveDelay    = 2;
	/* TXSR: min=70ns (6x11.90ns) */
	SDRAM_Timing.ExitSelfRefreshDelay = 7;
	/* TRAS: min=42ns (4x11.90ns) max=120k (ns) */
	SDRAM_Timing.SelfRefreshTime      = 4;
	/* TRC:  min=63 (6x11.90ns) */
	SDRAM_Timing.RowCycleDelay        = 7;
	/* TWR:  2 Clock cycles */
	SDRAM_Timing.WriteRecoveryTime    = 2;
	/* TRP:  15ns => 2x11.90ns */
	SDRAM_Timing.RPDelay              = 2;
	/* TRCD: 15ns => 2x11.90ns */
	SDRAM_Timing.RCDDelay             = 2;

	hsdram.Init.SDBank             = FMC_SDRAM_BANK2;
	hsdram.Init.ColumnBitsNumber   = FMC_SDRAM_COLUMN_BITS_NUM_8;
	hsdram.Init.RowBitsNumber      = FMC_SDRAM_ROW_BITS_NUM_12;
	hsdram.Init.MemoryDataWidth    = SDRAM_MEMORY_WIDTH;
	hsdram.Init.InternalBankNumber = FMC_SDRAM_INTERN_BANKS_NUM_4;
	hsdram.Init.CASLatency         = FMC_SDRAM_CAS_LATENCY_3;
	hsdram.Init.WriteProtection    = FMC_SDRAM_WRITE_PROTECTION_DISABLE;
	hsdram.Init.SDClockPeriod      = SDCLOCK_PERIOD;
	hsdram.Init.ReadBurst          = FMC_SDRAM_RBURST_DISABLE;
	hsdram.Init.ReadPipeDelay      = FMC_SDRAM_RPIPE_DELAY_1;

	/* Initialize the SDRAM controller */
	if(HAL_SDRAM_Init(&hsdram, &SDRAM_Timing) != HAL_OK)
	{
	  /* Initialization Error */
	  Error_Handler();
	}

	/* Program the SDRAM external device */
	SDRAM_Initialization_Sequence(&hsdram, &command);
	return (0);
}

int32_t STDemo_FMC_SDRAM_Test(void)
{
	/*##-2- SDRAM memory read/write access #####################################*/

	/* Fill the buffer to write */
	Fill_Buffer(aTxBuffer, BUFFER_SIZE, 0xA244250F);

	/* Write data to the SDRAM memory */
	for (uwIndex = 0; uwIndex < BUFFER_SIZE; uwIndex++)
	{
	  *(__IO uint32_t*) (SDRAM_BANK_ADDR + WRITE_READ_ADDR + 4*uwIndex) = aTxBuffer[uwIndex];
	}

	/* Read back data from the SDRAM memory */
	for (uwIndex = 0; uwIndex < BUFFER_SIZE; uwIndex++)
	{
	  aRxBuffer[uwIndex] = *(__IO uint32_t*) (SDRAM_BANK_ADDR + WRITE_READ_ADDR + 4*uwIndex);
	 }

	/*##-3- Checking data integrity ############################################*/

	for (uwIndex = 0; (uwIndex < BUFFER_SIZE) && (uwWriteReadStatus == 0); uwIndex++)
	{
	  if (aRxBuffer[uwIndex] != aTxBuffer[uwIndex])
	  {
		uwWriteReadStatus++;
	  }
	}

	if (uwWriteReadStatus)
	{
	  return(-1); // fail
	  /* KO */
	  /* Turn on LED4 */
	  // BSP_LED_On(LED4);
	}
	else
	{
	  /* OK */
	  /* Turn on LED3 */
	  // BSP_LED_On(LED3);
	  int32_t result = SDRAM_Test_16Bit((volatile uint16_t *)SDRAM_BANK_ADDR, SDRAM_SIZE_BYTES, (uint16_t *) bozo, sizeof(bozo) / sizeof(uint16_t));
	  if (result != 0) return(result);
	  result = SDRAM_Test_32Bit((volatile uint32_t *)SDRAM_BANK_ADDR, SDRAM_SIZE_BYTES, bozo, sizeof(bozo) / sizeof(uint32_t));
	  if (result != 0) return(result);
	  result = SDRAM_Test_memcpy((volatile uint32_t *)SDRAM_BANK_ADDR, SDRAM_SIZE_BYTES, bozo, sizeof(bozo) / sizeof(uint32_t));
	  return (result);
	}
}

