/*
 * STM32F411 Black Pill 60 kHz WWVB BPSK + -17 dB AM Simulator
 *
 * Carrier generation (zero external RF hardware required):
 *   - SYSCLK = 96.000 MHz from 25 MHz HSE crystal (USB OTG FS = 48.000 MHz)
 *   - TIM1 center-aligned PWM (ARR = 800 -> 2 * 800 = 1600 ticks = 60.000000 kHz exact):
 *       * PA8  (TIM1_CH1)  : 60 kHz TTL carrier -> drive TTL-to-RS-422 + attenuator + loop
 *       * PB13 (TIM1_CH1N) : complementary 60 kHz output (optional direct differential drive)
 *       * Full power (0 dB): CCR1 = 400 (50.0% duty)
 *       * AM dip (-17.0 dB): CCR1 =  36 ( 4.5% duty, sin(pi*0.045) = 0.1409 = -17.02 dB)
 *                            Center-aligned PWM guarantees ZERO AM-to-PM phase shift!
 *       * RF mute / fade   : CCR1 =   0 ( 0.0% duty)
 *       * 180 deg BPSK     : PWM1 (0 deg) <-> PWM2 (180 deg) switched at t = 0.100 s
 *   - TIM2 exact 10.000 Hz (100.000 ms) symbol cadence ISR:
 *       * PB0  : 100 ms active-high 1PPS sync pulse on exact UTC second boundary
 *       * PC13 : onboard active-low blue LED (100 ms blink per second)
 *   - USB CDC Virtual COM Port (115200 baud) interactive CLI + 1 Hz telemetry.
 */

#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "wwvb_encoder.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

/* TIM1 60.000 kHz center-aligned PWM parameters @ 96.000 MHz */
#define SIM_TIM1_ARR        800U  /* 2 * 800 = 1600 ticks @ 96 MHz = 60.000000 kHz exact */
#define SIM_CCR_FULL        400U  /* 50.0% duty -> 0.00 dB fundamental */
#define SIM_CCR_AM_DIP       36U  /*  4.5% duty -> -17.02 dB fundamental, 0 deg phase shift */
#define SIM_CCR_OFF           0U  /*  0.0% duty -> RF muted */

#define RTC_BKP_MAGIC       0x32F2U

typedef enum {
    EXT_POLICY_AUTO = 0,  /* Transmit NIST 6-min Extended Mode at :10..:15 & :40..:45 */
    EXT_POLICY_OFF  = 1   /* Always transmit normal 1-min TOC frames */
} ext_policy_t;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
RTC_HandleTypeDef hrtc;

/* Active & precomputed next-minute frame buffers */
static volatile uint8_t  cur_bpsk[WWVB_ENC_FRAME_BITS];
static volatile uint8_t  cur_am[WWVB_ENC_FRAME_BITS];
static volatile uint8_t  cur_is_ext = 0U;

static wwvb_utc_t        sim_utc = { 2026U, 12U, 19U, 0U, 0U, 0U };
static volatile uint8_t  subsec_tick = 0U;   /* 0..9 (100 ms per tick) */
static volatile uint8_t  sec_event   = 0U;   /* Set in TIM2 ISR every 1.000 s */

/* Control flags */
static volatile uint8_t  rf_enabled      = 1U;
static volatile uint8_t  am_enabled      = 1U;
static volatile uint8_t  quiet_mode      = 0U;
static volatile uint16_t fade_rem_secs   = 0U;
static volatile uint8_t  ext_policy      = (uint8_t)EXT_POLICY_AUTO;
static volatile uint8_t  ext_force_arm   = 0U; /* 1 = start 6-min EXT on next minute */
static volatile uint8_t  ext_force_rem   = 0U; /* 1..6 remaining forced EXT minutes */
static volatile uint8_t  active_bpsk_bit = 0U;
static volatile uint8_t  active_am_sym   = 0U;

/* USB CDC RX ring buffer (written in USB ISR, consumed in main loop) */
#define CLI_RX_RING_SZ  128U
#define CLI_LINE_MAX     96U
static volatile uint8_t  cli_rx_ring[CLI_RX_RING_SZ];
static volatile uint16_t cli_rx_head = 0U;
static volatile uint16_t cli_rx_tail = 0U;

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM1_Carrier_Init(void);
static void MX_TIM2_Tick10Hz_Init(void);

void sim_console_rx(const uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0U; i < len; i++)
    {
        uint16_t next = (uint16_t)((cli_rx_head + 1U) & (CLI_RX_RING_SZ - 1U));
        if (next != cli_rx_tail)
        {
            cli_rx_ring[cli_rx_head] = buf[i];
            cli_rx_head = next;
        }
    }
}

static void cdc_write_blocking(const char *s, uint16_t len)
{
    uint32_t t0 = HAL_GetTick();
    while (CDC_Transmit_FS((uint8_t *)s, len) == USBD_BUSY)
    {
        if ((HAL_GetTick() - t0) > 25U)
        {
            break;
        }
    }
}

static void cdc_puts(const char *s)
{
    size_t len = strlen(s);
    if (len > 0U)
    {
        cdc_write_blocking(s, (uint16_t)len);
    }
}

static void rtc_load_utc(wwvb_utc_t *utc)
{
    if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0) == RTC_BKP_MAGIC)
    {
        RTC_TimeTypeDef t = {0};
        RTC_DateTypeDef d = {0};
        HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
        HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);
        if (d.Month >= 1U && d.Month <= 12U && d.Date >= 1U && d.Date <= 31U)
        {
            utc->year   = (uint16_t)(2000U + d.Year);
            utc->month  = d.Month;
            utc->day    = d.Date;
            utc->hour   = t.Hours;
            utc->minute = t.Minutes;
            utc->second = t.Seconds;
        }
    }
}

static void rtc_save_utc(const wwvb_utc_t *utc)
{
    RTC_TimeTypeDef t = {0};
    RTC_DateTypeDef d = {0};
    t.Hours   = utc->hour;
    t.Minutes = utc->minute;
    t.Seconds = utc->second;
    d.Year    = (uint8_t)(utc->year >= 2000U ? (utc->year - 2000U) : 0U);
    d.Month   = utc->month;
    d.Date    = utc->day;
    d.WeekDay = RTC_WEEKDAY_MONDAY;
    HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_SetDate(&hrtc, &d, RTC_FORMAT_BIN);
    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, RTC_BKP_MAGIC);
}

static void rebuild_current_minute_frame(void)
{
    uint8_t bpsk_tmp[WWVB_ENC_FRAME_BITS];
    uint8_t am_tmp[WWVB_ENC_FRAME_BITS];
    uint8_t is_ext = 0U;
    uint8_t ext_idx = 0U;

    if (ext_force_arm)
    {
        ext_force_arm = 0U;
        ext_force_rem = 6U;
    }

    if (ext_force_rem > 0U)
    {
        is_ext  = 1U;
        ext_idx = (uint8_t)(6U - ext_force_rem);
        ext_force_rem--;
    }
    else if (ext_policy == (uint8_t)EXT_POLICY_AUTO)
    {
        uint8_t m30 = (uint8_t)(sim_utc.minute % 30U);
        if (m30 >= 10U && m30 <= 15U)
        {
            is_ext  = 1U;
            ext_idx = (uint8_t)(m30 - 10U);
        }
    }

    if (is_ext)
    {
        /* Vary PN shift cleanly by half-hour index so every window tests a different LFSR shift */
        uint8_t pn_shift = (uint8_t)(((uint32_t)sim_utc.day * 48U +
                                      (uint32_t)sim_utc.hour * 2U +
                                      (uint32_t)(sim_utc.minute / 30U)) % 124U);
        wwvb_enc_build_extended_frame(&sim_utc, ext_idx, pn_shift, bpsk_tmp, am_tmp);
    }
    else
    {
        wwvb_enc_build_normal_frame(&sim_utc, bpsk_tmp, am_tmp);
    }

    for (uint8_t i = 0U; i < WWVB_ENC_FRAME_BITS; i++)
    {
        cur_bpsk[i] = bpsk_tmp[i];
        cur_am[i]   = am_tmp[i];
    }
    cur_is_ext = is_ext;
}

static inline void carrier_set_phase(uint8_t bit)
{
    /* Switch TIM1 CH1 between PWM1 (0 deg) and PWM2 (180 deg) cleanly in center-aligned mode.
     * Both share the exact same center phase at any duty cycle (0 deg AM-to-PM conversion). */
    uint32_t ccmr1 = TIM1->CCMR1;
    ccmr1 &= ~TIM_CCMR1_OC1M_Msk;
    ccmr1 |= bit ? (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0) /* PWM2 = 180 deg */
                 : (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1);                  /* PWM1 =   0 deg */
    TIM1->CCMR1 = ccmr1;
}

static inline void carrier_set_ccr(uint16_t ccr)
{
    TIM1->CCR1 = ccr;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2)
    {
        return;
    }

    uint8_t rf_live = (rf_enabled && (fade_rem_secs == 0U)) ? 1U : 0U;

    if (subsec_tick == 0U)
    {
        /* Exact UTC second boundary (t = 0.000 s) */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);    /* 1PPS HIGH */
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET); /* LED ON (active-low) */

        uint8_t s = sim_utc.second;
        active_bpsk_bit = cur_bpsk[s];
        active_am_sym   = cur_am[s];

        if (!rf_live)
        {
            carrier_set_ccr(SIM_CCR_OFF);
        }
        else if (am_enabled)
        {
            carrier_set_ccr(SIM_CCR_AM_DIP);
        }
        else
        {
            carrier_set_ccr(SIM_CCR_FULL);
        }

        sec_event = 1U;
    }
    else if (subsec_tick == 1U)
    {
        /* Exact NIST BPSK transition instant (t = 0.100 s, inside the -17 dB AM dip) */
        carrier_set_phase(active_bpsk_bit);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET); /* 1PPS LOW (100 ms pulse) */
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);  /* LED OFF */
    }
    else if (rf_live && am_enabled)
    {
        /* Restore full 0 dB carrier power after legacy AM pulse-width dip */
        if ((active_am_sym == WWVB_AM_ZERO   && subsec_tick == 2U) ||
            (active_am_sym == WWVB_AM_ONE    && subsec_tick == 5U) ||
            (active_am_sym == WWVB_AM_MARKER && subsec_tick == 8U))
        {
            carrier_set_ccr(SIM_CCR_FULL);
        }
    }

    subsec_tick++;
    if (subsec_tick >= 10U)
    {
        subsec_tick = 0U;
        if (fade_rem_secs > 0U)
        {
            fade_rem_secs--;
        }
        wwvb_enc_advance_second(&sim_utc);
        if (sim_utc.second == 0U)
        {
            rebuild_current_minute_frame();
        }
    }
}

static void print_help(void)
{
    cdc_puts(
        "\r\n=== STM32F411 WWVB 60 kHz BPSK/AM Simulator ===\r\n"
        "Pins: PA8=60kHz(CH1), PB13=60kHz_N(CH1N), PB0=1PPS, PC13=LED\r\n"
        "Commands:\r\n"
        "  time YYYY-MM-DD HH:MM:SS  Set UTC time & save to RTC\r\n"
        "  rf on | off               Enable or mute 60 kHz carrier\r\n"
        "  am on | off               Toggle -17 dB legacy AM dip\r\n"
        "  ext auto | now | off      EXT mode (auto=:10/:40, now=next min, off)\r\n"
        "  fade <secs>               Mute RF for <secs> s (test HOLD/LOS)\r\n"
        "  quiet on | off            Toggle 1 Hz telemetry output\r\n"
        "  status                    Print current status & 60-bit frame\r\n"
        "  help                      Show this help\r\n"
    );
}

static void print_status(void)
{
    char buf[220];
    char bits[WWVB_ENC_FRAME_BITS + 1U];
    for (uint8_t i = 0U; i < WWVB_ENC_FRAME_BITS; i++)
    {
        bits[i] = cur_bpsk[i] ? '1' : '0';
    }
    bits[WWVB_ENC_FRAME_BITS] = '\0';

    int len = snprintf(buf, sizeof(buf),
        "SIM %04u-%02u-%02u %02u:%02u:%02uZ MODE=%s RF=%s AM=%s FADE=%us EXT_POL=%s\r\n"
        "FRAME=%s\r\n",
        (unsigned)sim_utc.year, (unsigned)sim_utc.month, (unsigned)sim_utc.day,
        (unsigned)sim_utc.hour, (unsigned)sim_utc.minute, (unsigned)sim_utc.second,
        cur_is_ext ? "EXT" : "NORM",
        (rf_enabled && fade_rem_secs == 0U) ? "ON" : "OFF",
        am_enabled ? "ON(-17dB)" : "OFF",
        (unsigned)fade_rem_secs,
        (ext_policy == (uint8_t)EXT_POLICY_AUTO) ? "AUTO" : "OFF",
        bits);
    if (len > 0)
    {
        cdc_write_blocking(buf, (uint16_t)len);
    }
}

static void handle_cli_line(char *line)
{
    /* Trim leading/trailing whitespace */
    while (*line && isspace((unsigned char)*line)) line++;
    size_t n = strlen(line);
    while (n > 0U && isspace((unsigned char)line[n - 1U])) line[--n] = '\0';
    if (n == 0U) return;

    if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0)
    {
        print_help();
    }
    else if (strcmp(line, "status") == 0)
    {
        print_status();
    }
    else if (strcmp(line, "rf on") == 0)
    {
        rf_enabled = 1U;
        fade_rem_secs = 0U;
        cdc_puts("OK: RF ON\r\n");
    }
    else if (strcmp(line, "rf off") == 0)
    {
        rf_enabled = 0U;
        carrier_set_ccr(SIM_CCR_OFF);
        cdc_puts("OK: RF OFF\r\n");
    }
    else if (strcmp(line, "am on") == 0)
    {
        am_enabled = 1U;
        cdc_puts("OK: AM -17 dB dip ON\r\n");
    }
    else if (strcmp(line, "am off") == 0)
    {
        am_enabled = 0U;
        if (rf_enabled && fade_rem_secs == 0U) carrier_set_ccr(SIM_CCR_FULL);
        cdc_puts("OK: AM dip OFF (pure BPSK)\r\n");
    }
    else if (strcmp(line, "ext auto") == 0)
    {
        ext_policy = (uint8_t)EXT_POLICY_AUTO;
        ext_force_arm = 0U;
        ext_force_rem = 0U;
        cdc_puts("OK: EXT AUTO (:10..:15 & :40..:45)\r\n");
    }
    else if (strcmp(line, "ext off") == 0)
    {
        ext_policy = (uint8_t)EXT_POLICY_OFF;
        ext_force_arm = 0U;
        ext_force_rem = 0U;
        cdc_puts("OK: EXT OFF (normal TOC only)\r\n");
    }
    else if (strcmp(line, "ext now") == 0)
    {
        ext_force_arm = 1U;
        cdc_puts("OK: 6-min EXT frame armed for next minute boundary\r\n");
    }
    else if (strcmp(line, "quiet on") == 0)
    {
        quiet_mode = 1U;
        cdc_puts("OK: 1 Hz telemetry muted\r\n");
    }
    else if (strcmp(line, "quiet off") == 0)
    {
        quiet_mode = 0U;
        cdc_puts("OK: 1 Hz telemetry ON\r\n");
    }
    else if (strncmp(line, "fade ", 5) == 0)
    {
        int secs = atoi(line + 5);
        if (secs < 0) secs = 0;
        if (secs > 3600) secs = 3600;
        fade_rem_secs = (uint16_t)secs;
        if (fade_rem_secs > 0U) carrier_set_ccr(SIM_CCR_OFF);
        char msg[48];
        int len = snprintf(msg, sizeof(msg), "OK: RF fade %u s\r\n", (unsigned)fade_rem_secs);
        if (len > 0) cdc_write_blocking(msg, (uint16_t)len);
    }
    else if (strncmp(line, "time ", 5) == 0)
    {
        unsigned y, mo, d, h, mi, s;
        if (sscanf(line + 5, "%u-%u-%u %u:%u:%u", &y, &mo, &d, &h, &mi, &s) == 6 &&
            y >= 2000U && y <= 2099U && mo >= 1U && mo <= 12U &&
            d >= 1U && d <= 31U && h < 24U && mi < 60U && s < 60U)
        {
            __disable_irq();
            sim_utc.year   = (uint16_t)y;
            sim_utc.month  = (uint8_t)mo;
            sim_utc.day    = (uint8_t)d;
            sim_utc.hour   = (uint8_t)h;
            sim_utc.minute = (uint8_t)mi;
            sim_utc.second = (uint8_t)s;
            subsec_tick    = 0U;
            ext_force_rem  = 0U;
            rebuild_current_minute_frame();
            __enable_irq();
            rtc_save_utc(&sim_utc);
            cdc_puts("OK: UTC updated\r\n");
            print_status();
        }
        else
        {
            cdc_puts("ERR: use 'time YYYY-MM-DD HH:MM:SS'\r\n");
        }
    }
    else
    {
        cdc_puts("ERR: unknown command (type 'help')\r\n");
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_RTC_Init();
    MX_USB_DEVICE_Init();

    rtc_load_utc(&sim_utc);
    rebuild_current_minute_frame();

    MX_TIM1_Carrier_Init();
    MX_TIM2_Tick10Hz_Init();

    HAL_Delay(800);
    print_help();
    print_status();

    char cli_buf[CLI_LINE_MAX];
    uint8_t cli_len = 0U;

    while (1)
    {
        /* Drain USB CDC CLI bytes */
        while (cli_rx_tail != cli_rx_head)
        {
            uint8_t ch = cli_rx_ring[cli_rx_tail];
            cli_rx_tail = (uint16_t)((cli_rx_tail + 1U) & (CLI_RX_RING_SZ - 1U));
            if (ch == '\r' || ch == '\n')
            {
                if (cli_len > 0U)
                {
                    cli_buf[cli_len] = '\0';
                    handle_cli_line(cli_buf);
                    cli_len = 0U;
                }
            }
            else if (cli_len < (CLI_LINE_MAX - 1U))
            {
                cli_buf[cli_len++] = (char)ch;
            }
        }

        if (sec_event)
        {
            sec_event = 0U;
            if (!quiet_mode)
            {
                static const char am_ch[3] = { '0', '1', 'M' };
                char msg[112];
                uint8_t am_i = (active_am_sym <= 2U) ? active_am_sym : 0U;
                int len = snprintf(msg, sizeof(msg),
                    "TX %04u-%02u-%02u %02u:%02u:%02uZ MODE=%s BPSK=%u AM=%c RF=%s\r\n",
                    (unsigned)sim_utc.year, (unsigned)sim_utc.month, (unsigned)sim_utc.day,
                    (unsigned)sim_utc.hour, (unsigned)sim_utc.minute, (unsigned)sim_utc.second,
                    cur_is_ext ? "EXT" : "NORM",
                    (unsigned)active_bpsk_bit,
                    am_enabled ? am_ch[am_i] : '-',
                    (rf_enabled && fade_rem_secs == 0U) ? "ON" : "MUTE");
                if (len > 0)
                {
                    cdc_write_blocking(msg, (uint16_t)len);
                }
            }
        }
    }
}

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* 25 MHz HSE -> 96.000 MHz SYSCLK, 48.000 MHz USB OTG FS */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSI;
    osc.HSEState       = RCC_HSE_ON;
    osc.LSIState       = RCC_LSI_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = 25;
    osc.PLL.PLLN       = 192;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = 4;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;  /* 96 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;    /* 48 MHz -> TIM2 runs at 96 MHz (x2) */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;    /* 96 MHz -> TIM1 runs at 96 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* PC13 = onboard blue LED (active-low) */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);

    /* PB0 = 1PPS output (100 ms active-high pulse) */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    g.Pin   = GPIO_PIN_0;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    /* PA8 = TIM1_CH1 (60.000 kHz primary TTL carrier -> RS-422 driver) */
    g.Pin       = GPIO_PIN_8;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &g);

    /* PB13 = TIM1_CH1N (60.000 kHz complementary output) */
    g.Pin       = GPIO_PIN_13;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOB, &g);
}

static void MX_RTC_Init(void)
{
    __HAL_RCC_RTC_ENABLE();
    HAL_PWR_EnableBkUpAccess();

    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_RTC;
    pclk.RTCClockSelection    = RCC_RTCCLKSOURCE_LSI;
    HAL_RCCEx_PeriphCLKConfig(&pclk);

    hrtc.Instance            = RTC;
    hrtc.Init.HourFormat     = RTC_HOURFORMAT_24;
    hrtc.Init.AsynchPrediv   = 127;
    hrtc.Init.SynchPrediv    = 249;
    hrtc.Init.OutPut         = RTC_OUTPUT_DISABLE;
    HAL_RTC_Init(&hrtc);
}

static void MX_TIM1_Carrier_Init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();

    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 0;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_CENTERALIGNED1;
    htim1.Init.Period            = SIM_TIM1_ARR; /* 96 MHz / (2 * 800) = 60.000000 kHz */
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode       = TIM_OCMODE_PWM1;
    oc.Pulse        = SIM_CCR_FULL;
    oc.OCPolarity   = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode   = TIM_OCFAST_DISABLE;
    oc.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

    __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
}

static void MX_TIM2_Tick10Hz_Init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    /* 96.000 MHz / 9600 / 1000 = 10.000000 Hz (exact 100.000 ms symbol ticks) */
    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 9599;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 999;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();

    HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_TIM_Base_Start_IT(&htim2);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
