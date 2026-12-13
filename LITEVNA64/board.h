/*
 * DipStick for the LiteVNA 64: what DipStick asks of the board.
 *
 * The hardware layer itself (clocks, USB, synthesizers, sampling, screen) is
 * AetherVNA's, kept unchanged in aether/. Its headers define names DipStick
 * also uses (W, H, CAL_OPEN ...), so dipstick.c sees the board only through
 * this file and board.c is the one file that includes both.
 *
 * GPL v3 or later, like DipStick and AetherVNA.
 */
#pragma once
#include <stdint.h>

#define LV_W 320                       /* the panel, upright */
#define LV_H 480

/* Where settings and calibrations live: the area AetherVNA keeps for saved
 * data, above the program and clear of Zeenko's bootloader. 2 KB sectors. */
#define LV_FLASH_BASE   0x08050000u
#define LV_FLASH_END    0x08080000u
#define LV_FLASH_SECTOR 0x800u

#define LV_NO_CLOCK 1                  /* lv_init: the 24 MHz reference did not start */
#define LV_NO_SYNTH 2                  /* lv_init: the low-band signal source does not answer */
int  lv_init(void);

uint32_t lv_ms(void);                  /* milliseconds since power-on; also keeps USB and the watchdog served */
void lv_sleep_ms(uint32_t ms);
int  lv_usb_busy(void);                /* a computer is setting up the USB link: nothing may block for now */
int  lv_usb_ep0_busy(void);            /* an EP0 control transfer is in flight: poll briefly before capture */

/* Raw reflection at hz (test port / reference). 0 = good, > 0 = measured with
 * a warning (clipping, weak reference), < 0 = no reading (re, im are 0). */
int  lv_measure_s11(uint32_t hz, float *re, float *im);
void lv_sweep_begin(void);
void lv_set_averaging(int n);          /* captures per point; 0 = by frequency */

void lv_lcd_rotation(int alt);         /* 0: ports on top, 1: turned half a turn */
void lv_blit_swapped(int x, int y, int w, int h, uint16_t *px);   /* px: bytes swapped, as DipStick draws; changed in place */
void lv_fill(int x, int y, int w, int h, uint16_t c);
void lv_text(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale);
int  lv_text_width(const char *s, int scale);
void lv_capture(int on);               /* copy everything drawn to the USB console (a screenshot) */
void lv_backlight(int percent);

#define LV_KEY_LEFT  1
#define LV_KEY_RIGHT 2
int  lv_keys(void);                    /* jog directions held now (its push cannot be read on this board) */
int  lv_touch_raw(int *a, int *b);     /* 1 if pressed, with the controller's two 12-bit readings */
int  lv_vbat_mv(void);

int  lv_flash_erase(uint32_t addr, uint32_t len);                   /* both: 1 = done and read back right */
int  lv_flash_write(uint32_t addr, const void *data, uint32_t len);
void lv_bootloader(void);              /* restart in Zeenko's bootloader, ready for a firmware file */

/* dipstick.c */
void dipstick_poll(void);              /* one turn of DipStick: draw, sweep, read the inputs */
void dipstick_screenshot(void);
void dipstick_erase_all(void);
