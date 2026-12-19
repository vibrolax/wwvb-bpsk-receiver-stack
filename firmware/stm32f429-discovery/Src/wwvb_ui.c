/*
 * wwvb_ui.c
 *
 *  Created on: Nov 30, 2026
 *      Author: gwahno
 */

#include "wwvb_ui.h"
#include "stm32f429i_discovery_lcd.h"
#include <stdio.h>
#include <string.h>

#define UI_BG_COLOR      LCD_COLOR_BLACK
#define UI_PANEL_COLOR   0xFF181C24UL
#define UI_TEXT_DIM      0xFF9AA5B1UL

static bool ui_ready = false;

void wwvb_ui_init(void)
{
    BSP_LCD_Init();
    BSP_LCD_LayerDefaultInit(LCD_BACKGROUND_LAYER, LCD_FRAME_BUFFER);
    BSP_LCD_SelectLayer(LCD_BACKGROUND_LAYER);
    BSP_LCD_DisplayOn();
    BSP_LCD_Clear(UI_BG_COLOR);

    /* Header bar */
    BSP_LCD_SetTextColor(UI_PANEL_COLOR);
    BSP_LCD_FillRect(0, 0, BSP_LCD_GetXSize(), 28);

    BSP_LCD_SetBackColor(UI_PANEL_COLOR);
    BSP_LCD_SetTextColor(LCD_COLOR_CYAN);
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_DisplayStringAt(8, 6, (uint8_t *)"WWVB bpsk", LEFT_MODE);

    ui_ready = true;
    wwvb_ui_show_acquiring(0, 25);
}

void wwvb_ui_show_acquiring(uint32_t rem_sec, uint32_t blk_num)
{
    if (!ui_ready) return;

    char buf[32];
    BSP_LCD_SetTextColor(UI_PANEL_COLOR);
    BSP_LCD_FillRect(115, 2, 122, 24);
    BSP_LCD_SetBackColor(UI_PANEL_COLOR);
    BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
    BSP_LCD_SetFont(&Font16);
    snprintf(buf, sizeof(buf), "ACQ B%lu", (unsigned long)blk_num);
    BSP_LCD_DisplayStringAt(8, 6, (uint8_t *)buf, RIGHT_MODE);

    BSP_LCD_SetTextColor(UI_BG_COLOR);
    BSP_LCD_FillRect(0, 68, BSP_LCD_GetXSize(), 20);

    BSP_LCD_SetBackColor(UI_BG_COLOR);
    BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
    BSP_LCD_SetFont(&Font16);
    snprintf(buf, sizeof(buf), "ACQ CARRIER: %2lus ", (unsigned long)rem_sec);
    BSP_LCD_DisplayStringAt(0, 70, (uint8_t *)buf, CENTER_MODE);
}

void wwvb_ui_update(const wwvb_status_t *st, uint32_t seq)
{
    if (!ui_ready || !st) return;

    char line[48];
    uint16_t w = BSP_LCD_GetXSize();

    /* Clear acquiring banner strip at y=68..87 before painting UTC date */
    BSP_LCD_SetTextColor(UI_BG_COLOR);
    BSP_LCD_FillRect(0, 68, w, 20);
    BSP_LCD_SetTextColor(UI_PANEL_COLOR);
    BSP_LCD_FillRect(115, 2, 122, 24);


    /* 1. Honest 3-state status badge in header (SYNC LOCK / EXT HOLD / NO LOCK) */
    BSP_LCD_SetTextColor(UI_PANEL_COLOR);
    BSP_LCD_SetBackColor(UI_PANEL_COLOR);
    BSP_LCD_SetFont(&Font16);
    if (!st->locked) {
        BSP_LCD_SetTextColor(LCD_COLOR_RED);
        BSP_LCD_DisplayStringAt(8, 6, (uint8_t *)"NO LOCK  ", RIGHT_MODE);
    } else if (st->holdover) {
        BSP_LCD_SetTextColor(LCD_COLOR_ORANGE);
        BSP_LCD_DisplayStringAt(8, 6,
            (uint8_t *)(st->ext_mode ? "EXT HOLD " : "HOLD     "), RIGHT_MODE);
    } else {
        BSP_LCD_SetTextColor(LCD_COLOR_GREEN);
        BSP_LCD_DisplayStringAt(8, 6, (uint8_t *)"SYNC LOCK", RIGHT_MODE);
    }

    /* 2. Main UTC Time & Date (color-matched to lock/holdover/LOS state) */
    uint32_t time_col = st->los      ? LCD_COLOR_RED :
                        st->holdover ? LCD_COLOR_ORANGE :
                        st->locked   ? LCD_COLOR_GREEN : LCD_COLOR_YELLOW;
    BSP_LCD_SetBackColor(UI_BG_COLOR);
    BSP_LCD_SetFont(&Font24);
    BSP_LCD_SetTextColor(time_col);
    snprintf(line, sizeof(line), "%02u:%02u:%02u UTC", st->hour, st->minute, st->second);
    BSP_LCD_DisplayStringAt(0, 38, (uint8_t *)line, CENTER_MODE);

    /* 3. SNR Bar Gauge (-6 dB to +24 dB mapped to bar width) */
    uint16_t bar_x = 12;
    uint16_t bar_y = 96;
    uint16_t bar_w = w - 24;
    uint16_t bar_h = 14;

    BSP_LCD_SetTextColor(UI_PANEL_COLOR);
    BSP_LCD_FillRect(bar_x, bar_y, bar_w, bar_h);

    float norm = (st->snr_db + 6.0f) / 30.0f;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    uint16_t fill_w = (uint16_t)(norm * (float)(bar_w - 4));

    uint32_t bar_col = (st->snr_db >= 6.0f) ? LCD_COLOR_GREEN :
                       (st->snr_db >= 0.0f) ? LCD_COLOR_YELLOW : LCD_COLOR_RED;
    BSP_LCD_SetTextColor(bar_col);
    if (fill_w > 0) {
        BSP_LCD_FillRect(bar_x + 2, bar_y + 2, fill_w, bar_h - 4);
    }

    /* 4. Carrier & Decoder Telemetry */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(LCD_COLOR_LIGHTGRAY);
    snprintf(line, sizeof(line), "SNR:%+5.1fdB   NCO:%+6.3fHz", st->snr_db, st->nco_hz);
    BSP_LCD_DisplayStringAt(12, 118, (uint8_t *)line, LEFT_MODE);

    snprintf(line, sizeof(line), "PHI:%+6.1fdeg  BIN:%02u  ERR:%d",
             st->carrier_deg, st->best_bin, st->err_corrected);
    BSP_LCD_DisplayStringAt(12, 134, (uint8_t *)line, LEFT_MODE);

    /* 5. Live 60-bit Shift Register (2 rows x 30 bits) */
    BSP_LCD_SetTextColor(UI_TEXT_DIM);
    BSP_LCD_DisplayStringAt(12, 156, (uint8_t *)"60s BPSK FRAME:", LEFT_MODE);

    size_t blen = strlen(st->bits_str);
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(LCD_COLOR_CYAN);
    if (blen >= 60) {
        char row1[32], row2[32];
        memcpy(row1, st->bits_str, 30);
        row1[30] = '\0';
        memcpy(row2, st->bits_str + 30, 30);
        row2[30] = '\0';
        BSP_LCD_DisplayStringAt(12, 172, (uint8_t *)row1, LEFT_MODE);
        BSP_LCD_DisplayStringAt(12, 186, (uint8_t *)row2, LEFT_MODE);
    } else {
        BSP_LCD_DisplayStringAt(12, 172, (uint8_t *)"Filling 60s shift register...", LEFT_MODE);
    }
}

