#include "stm32f3xx_hal.h"
#include "wwvb_decoder.h"
#include <stdio.h>
#include <string.h>

/* 480.000 kSPS -> 480 samples per 1 ms half-buffer (960 half-words = 1.92 KB in SRAM1!) */
#define F303_SUB_SAMPLES     480U
#define F303_DMA_SAMPLES     (F303_SUB_SAMPLES * 2U)
#define F303_SUBBLOCKS_PER_BIN 10U  /* 10 x 1 ms = 10 ms (100 Hz decoder bin cadence) */

#if defined(STM32F303xC)
#define F303_CCM_BSS __attribute__((section(".ccmram")))
#else
#define F303_CCM_BSS
#endif

static ADC_HandleTypeDef   hadc1;
static DMA_HandleTypeDef   hdma_adc1;
static TIM_HandleTypeDef   htim2;
static UART_HandleTypeDef  huart1;

/* Must stay in SRAM1 (0x20000000) for DMA1 access — only 1.92 KB! */
static uint16_t            adc_dma_buf[F303_DMA_SAMPLES];

/* 8-slot (80 ms) lock-free SPSC bin ring buffer in CCM RAM — absorbs UART TX latency completely */
#define BIN_RING_LEN 16U
F303_CCM_BSS static volatile int32_t  sub_acc_i = 0;
F303_CCM_BSS static volatile int32_t  sub_acc_q = 0;
F303_CCM_BSS static volatile uint8_t  sub_cnt   = 0;
F303_CCM_BSS static wwvb_bin_t        bin_ring[BIN_RING_LEN];
static volatile uint8_t               ring_wr   = 0;
static volatile uint8_t               ring_rd   = 0;

static wwvb_status_t       wwvb_st;
static uint32_t            bin_counter   = 0;
static uint32_t            seq_counter   = 0;

/* 1PPS NCO-disciplined holdover flywheel (2^32 ticks = 1.000000000 s) */
#define PPS_NOMINAL_STEP_1MS   4294967ULL  /* round(2^32 / 1000) */

static uint32_t cap_gps_ticks  = 0U;
static uint32_t cap_wwvb_ticks = 0U;
static uint8_t  has_gps_cap    = 0U;
static uint8_t  has_wwvb_cap   = 0U;

static volatile uint32_t pps_phase_q32     = 0U;
static volatile uint32_t pps_step_1ms_q32  = (uint32_t)PPS_NOMINAL_STEP_1MS;
static volatile uint8_t  pps_flywheel_arm  = 0U;
static volatile uint8_t  pps_hold_ms       = 0U;
static double            flywheel_nco_hz   = 0.0;
static bool              has_flywheel_nco  = false;

void wwvb_console_write(const char *buf, uint16_t len)
{
    if (len > 0U) {
        HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 50);
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void DMA1_Channel1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc1);
}

/* 1 kHz (1 ms) trivial quadrature decimation directly in DMA HT/TC ISR (~8 us @ 72 MHz) */
static inline void decimate_1ms_subblock(const uint16_t *samples)
{
    int32_t acc_i = 0;
    int32_t acc_q = 0;

    for (uint32_t n = 0; n < F303_SUB_SAMPLES; n += 8U) {
        int32_t s0 = (int32_t)samples[n]      - 2048;
        int32_t s1 = (int32_t)samples[n + 1U] - 2048;
        int32_t s2 = (int32_t)samples[n + 2U] - 2048;
        int32_t s3 = (int32_t)samples[n + 3U] - 2048;
        int32_t s4 = (int32_t)samples[n + 4U] - 2048;
        int32_t s5 = (int32_t)samples[n + 5U] - 2048;
        int32_t s6 = (int32_t)samples[n + 6U] - 2048;
        int32_t s7 = (int32_t)samples[n + 7U] - 2048;

        acc_i += (s0 - s4) + ((s1 - s3 - s5 + s7) * 707) / 1000;
        acc_q += (s2 - s6) + ((s1 + s3 - s5 - s7) * 707) / 1000;
    }

    sub_acc_i += acc_i;
    sub_acc_q += acc_q;
    sub_cnt++;

    if (sub_cnt >= F303_SUBBLOCKS_PER_BIN) {
        uint8_t next_wr = (uint8_t)((ring_wr + 1U) & (BIN_RING_LEN - 1U));
        if (next_wr != ring_rd) {
            bin_ring[ring_wr].i = sub_acc_i;
            bin_ring[ring_wr].q = sub_acc_q;
            ring_wr = next_wr;
        }
        sub_acc_i = 0;
        sub_acc_q = 0;
        sub_cnt   = 0;
    }
    /* Advance 1PPS flywheel every 1.000 ms once initial WWVB lock has occurred */
    if (pps_flywheel_arm) {
        uint32_t prev_phase = pps_phase_q32;
        pps_phase_q32 += pps_step_1ms_q32;

        if (pps_phase_q32 < prev_phase) { /* 32-bit wrap = exact 1.000000 s UTC second boundary */
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);   /* PA8 TTL 1PPS high */
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET);   /* PE9 Red LED flash */
            pps_hold_ms = 100U;                                   /* 100 ms pulse width */
        } else if (pps_hold_ms > 0U) {
            pps_hold_ms--;
            if (pps_hold_ms == 80U) {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET); /* 20 ms crisp LED blink */
            }
            if (pps_hold_ms == 0U) {
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET); /* 100 ms TTL pulse end */
            }
        }
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        decimate_1ms_subblock(&adc_dma_buf[0]);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        decimate_1ms_subblock(&adc_dma_buf[F303_SUB_SAMPLES]);
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef pclk = {0};

    /* ST-LINK/V2 MCO provides 8.000 MHz into PF0 (HSE Bypass) -> 8 MHz * 9 = 72.000 MHz */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_BYPASS;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.HSIState       = RCC_HSI_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL     = RCC_PLL_MUL9;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;   /* 72.000 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;     /* 36.000 MHz -> TIM2 runs at 72.000 MHz (x2) */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;     /* 72.000 MHz */
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);

    pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC12 | RCC_PERIPHCLK_USART1;
    pclk.Adc12ClockSelection  = RCC_ADC12PLLCLK_DIV1; /* 72.000 MHz ADC12 PLL clock */
    pclk.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
    HAL_RCCEx_PeriphCLKConfig(&pclk);
}

static void MX_ADC1_Init(void)
{
    __HAL_RCC_ADC12_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_adc1.Instance                 = DMA1_Channel1;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_adc1);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV1; /* 72.000 MHz */
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T3_TRGO;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    HAL_ADC_Init(&hadc1);

     /* Configure Single-Ended Channel 6 (PC0) first, then calibrate */
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel      = ADC_CHANNEL_6;
    ch.Rank         = ADC_REGULAR_RANK_1;
    ch.SingleDiff   = ADC_SINGLE_ENDED;
    ch.SamplingTime = ADC_SAMPLETIME_19CYCLES_5;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    ch.Offset       = 0;
    HAL_ADC_ConfigChannel(&hadc1, &ch);

    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    /* Ensure HAL state/lock is cleared after calibration so HAL_ADC_Start_DMA hooks callbacks */
    __HAL_UNLOCK(&hadc1);
    hadc1.State = HAL_ADC_STATE_READY;
}

static void MX_USART1_Init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);
}

static TIM_HandleTypeDef htim3;

static void MX_TIM3_ADC_Init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    TIM_MasterConfigTypeDef master = {0};

    /* 72.000 MHz / (149 + 1) = 480.000 kHz exact TRGO */
    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = 0;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = 149;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim3);

    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim3, &master);
}

static void MX_TIM2_TIC_Init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    /* Free-running 32-bit counter @ 72.000 MHz (13.8889 ns/tick, wraps every 59.65 s) */
    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 0;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 0xFFFFFFFFU;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_IC_Init(&htim2);

    TIM_IC_InitTypeDef ic = {0};
    ic.ICPolarity  = TIM_INPUTCHANNELPOLARITY_RISING;
    ic.ICSelection = TIM_ICSELECTION_DIRECTTI;
    ic.ICPrescaler = TIM_ICPSC_DIV1;
    ic.ICFilter    = 2; /* ~55 ns digital glitch filter */

    HAL_TIM_IC_ConfigChannel(&htim2, &ic, TIM_CHANNEL_1); /* PA15 = GPS 1PPS */
    HAL_TIM_IC_ConfigChannel(&htim2, &ic, TIM_CHANNEL_2); /* PB3  = WWVB 1PPS */

    HAL_TIM_IC_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_IC_Start(&htim2, TIM_CHANNEL_2);
}

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    /* PE9 = Red LED (1PPS), PE15 = Green LED (SYNC_LOCK) */
    gpio.Pin   = GPIO_PIN_9 | GPIO_PIN_15;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &gpio);

    /* PA8 = 100 ms TTL 1PPS output */
    gpio.Pin   = GPIO_PIN_8;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* PC0 = ADC1_IN6 Single-Ended Analog Input (0 - 3.3 V, 1.65 V bias) */
    gpio.Pin  = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* PB6 = USART1_TX, PB7 = USART1_RX (AF7 @ 115200 baud) */
    gpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PA15 = TIM2_CH1 (GPS 1PPS in), PB3 = TIM2_CH2 (WWVB 1PPS loopback in) */
    gpio.Pin       = GPIO_PIN_15;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLDOWN;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin       = GPIO_PIN_3;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLDOWN;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOB, &gpio);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_Init();
    MX_TIM3_ADC_Init();
    MX_TIM2_TIC_Init();
    MX_ADC1_Init();

    wwvb_decoder_init(0.0);
    memset(&wwvb_st, 0, sizeof(wwvb_st));

    const char *banner = "WWVB STM32F303 Discovery 480kSPS (1ms DMA) Ready\r\n";
    wwvb_console_write(banner, (uint16_t)strlen(banner));

    HAL_StatusTypeDef st_adc = HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, F303_DMA_SAMPLES);
    HAL_TIM_Base_Start(&htim3);
    HAL_Delay(5);

    char diag[128];
    int dlen = snprintf(diag, sizeof(diag),
        "ADC_START=%d CR=0x%08lX CNDTR=%lu ADC0=%u\r\n",
        (int)st_adc,
        (unsigned long)ADC1->CR,
        (unsigned long)DMA1_Channel1->CNDTR,
        (unsigned int)adc_dma_buf[0]);
    if (dlen > 0) wwvb_console_write(diag, (uint16_t)dlen);

    while (1) {
        while (ring_rd != ring_wr) {
            wwvb_bin_t bin = bin_ring[ring_rd];
            ring_rd = (uint8_t)((ring_rd + 1U) & (BIN_RING_LEN - 1U));

            bool sec_tick = wwvb_decoder_process_bin(bin, &wwvb_st);
 
            uint32_t cur_bin = bin_counter % 100U;
            bin_counter++;

            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, wwvb_st.locked ? GPIO_PIN_SET : GPIO_PIN_RESET);

            /* Green LED (PE15): solid on SYNC_LOCK, 100 ms heartbeat pulse during HOLD */
            if (wwvb_st.locked && !wwvb_st.holdover) {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, GPIO_PIN_SET);
            } else if (pps_flywheel_arm) {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, (pps_hold_ms > 50U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            } else {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, GPIO_PIN_RESET);
            }

            /* Discipline 1PPS flywheel rate & phase during active SYNC_LOCK */
            if (wwvb_st.locked && !wwvb_st.holdover) {
                if (!has_flywheel_nco) {
                    flywheel_nco_hz  = wwvb_st.nco_hz;
                    has_flywheel_nco = true;
                } else {
                    flywheel_nco_hz = (0.95 * flywheel_nco_hz) + (0.05 * wwvb_st.nco_hz);
                }

                double scale = 1.0 - (flywheel_nco_hz / 60000.0);
                pps_step_1ms_q32 = (uint32_t)((4294967296.0 / 1000.0) * scale + 0.5);

                /* Expected phase at the end of cur_bin relative to best_bin:
                 * At cur_bin == best_bin, target phase is ~10 ms (10 * pps_step_1ms_q32). */
                uint32_t bins_past = (cur_bin + 100U - (uint32_t)wwvb_st.best_bin) % 100U;
                uint32_t target_q32 = (bins_past + 1U) * 10U * pps_step_1ms_q32;

                if (!pps_flywheel_arm) {
                    pps_phase_q32    = target_q32;
                    pps_flywheel_arm = 1U;
                } else {
                    /* Signed phase error (target - actual); nudge gently by 1/16 per 10 ms bin
                     * (~250 ms time constant) so +/-1 bin chatter never causes step jumps */
                    __disable_irq();
                    int32_t err_q32 = (int32_t)(target_q32 - pps_phase_q32);
                    pps_phase_q32 += (uint32_t)(err_q32 >> 4);
                    __enable_irq();
                }
            }

            if (sec_tick) {
                seq_counter++;
                const char *state_tag = "NO_LOCK";
                if (wwvb_st.locked) {
                    if (wwvb_st.holdover) {
                        state_tag = wwvb_st.ext_mode ? "EXT_HOLD" : "HOLD";
                    } else {
                        state_tag = "SYNC_LOCK";
                    }
                }

                if (TIM2->SR & TIM_SR_CC1IF) {
                    cap_gps_ticks = TIM2->CCR1; /* reading CCR1 clears CC1IF automatically */
                    has_gps_cap   = 1U;
                }
                if (TIM2->SR & TIM_SR_CC2IF) {
                    cap_wwvb_ticks = TIM2->CCR2; /* reading CCR2 clears CC2IF automatically */
                    has_wwvb_cap   = 1U;
                }

                int32_t tie_ns = 0;
                if (has_gps_cap && has_wwvb_cap) {
                    /* Signed difference (WWVB - GPS) in 72 MHz ticks, wrapped to [-0.5s, +0.5s] */
                    int32_t dticks = (int32_t)(cap_wwvb_ticks - cap_gps_ticks);
                    if (dticks >  36000000) dticks -= 72000000;
                    if (dticks < -36000000) dticks += 72000000;
                    tie_ns = (int32_t)(((int64_t)dticks * 1000000000LL) / 72000000LL);
                }


                int snr_x10   = (int)(wwvb_st.snr_db * 10.0f + (wwvb_st.snr_db >= 0.0f ? 0.5f : -0.5f));
                int snr_abs   = (snr_x10 < 0) ? -snr_x10 : snr_x10;
                int phi_x10   = (int)(wwvb_st.carrier_deg * 10.0f + (wwvb_st.carrier_deg >= 0.0f ? 0.5f : -0.5f));
                int phi_abs   = (phi_x10 < 0) ? -phi_x10 : phi_x10;
                int32_t nco_x100k = (int32_t)(wwvb_st.nco_hz * 100000.0 + (wwvb_st.nco_hz >= 0.0 ? 0.5 : -0.5));
                int32_t nco_abs   = (nco_x100k < 0) ? -nco_x100k : nco_x100k;

                char line[240];
                int len = snprintf(line, sizeof(line),
                    "SEQ=%lu BIN=%02u SNR=%s%d.%ddB PHI=%s%d.%ddeg LOCK=%d STATE=%s VAL=%d CAND=%d %04u-%02u-%02u %02u:%02u:%02uZ ERR=%d NCO=%s%ld.%05ld TIE=%ldns\r\nBITS=%s\r\n",
                    (unsigned long)seq_counter,
                    (unsigned int)wwvb_st.best_bin,
                    (snr_x10 < 0) ? "-" : "", snr_abs / 10, snr_abs % 10,
                    (phi_x10 < 0) ? "-" : "", phi_abs / 10, phi_abs % 10,
                    wwvb_st.locked ? 1 : 0,
                    state_tag,
                    wwvb_st.valid ? 1 : 0,
                    wwvb_st.cand_hit ? 1 : 0,
                    (unsigned int)wwvb_st.year,
                    (unsigned int)wwvb_st.month,
                    (unsigned int)wwvb_st.day,
                    (unsigned int)wwvb_st.hour,
                    (unsigned int)wwvb_st.minute,
                    (unsigned int)wwvb_st.second,
                    (int)wwvb_st.err_corrected,
                    (nco_x100k < 0) ? "-" : "", (long)(nco_abs / 100000L), (long)(nco_abs % 100000L),
                    tie_ns,
                    wwvb_st.bits_str);
                if (len > 0) {
                    wwvb_console_write(line, (uint16_t)len);
                }
            }
        }
    }
}
