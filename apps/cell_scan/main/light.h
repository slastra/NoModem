/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The board's RGB LED (one WS2812) as a signal light. */
#pragma once
void light_init(void);            /* without an LED, or on any error, the calls below do nothing */
void light_scanning(int cells);   /* one call per raster point: a slow pulse, blue, or teal with a cell found */
void light_found(void);           /* a white flash */
void light_done(int cells);       /* green: something found; amber: nothing */
void light_snr(float snr_db);     /* red (weak) to green (strong) */
void light_lost(void);            /* off */
