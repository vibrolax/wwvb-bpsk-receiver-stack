/*
 * wwvb.h
 *
 *  Created on: Nov 30, 2026
 *      Author: gwahno
 */

#ifndef WWVB_UI_H
#define WWVB_UI_H

#include "wwvb_decoder.h"
#include <stdint.h>
#include <stdbool.h>

void wwvb_ui_init(void);
void wwvb_ui_show_acquiring(uint32_t elapsed_sec, uint32_t total_sec);
void wwvb_ui_update(const wwvb_status_t *st, uint32_t seq);

#endif /* WWVB_UI_H */
