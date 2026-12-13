/*
 * DipStick for the LiteVNA 64 (Zeenko, 4 inch, 50 kHz - 6.3 GHz).
 *
 * The DipStick screens and analyzer (vna_modules/dt_*.c) are the same files the
 * NanoVNA-H4 build uses. On the H4 they sit on top of NanoVNA-D. This board has
 * no NanoVNA-D port, so this file supplies the part of it that DipStick needs,
 * under the same names: sweeps, the one-port calibration, storage, the jog,
 * touch, the battery reading and the screen. It follows NANOVNA_F_V2/dipstick.c,
 * the NanoVNA-F V2 port. The hardware itself is driven by AetherVNA's open
 * firmware (aether/, reached through board.h).
 *
 * The calibration maths (cal_collect, cal_done, the error terms) follows
 * NanoVNA-D's main.c, by DiSlord, from the original NanoVNA by edy555.
 *
 * No interrupts and no RTOS: AetherVNA's main loop calls dipstick_poll(), which
 * sweeps once, reads the jog and the touch panel, and draws.
 *
 * GPL v3 or later, same as NanoVNA-D.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "board.h"
#include "dt_gfx.h"

//------------------------------------------------------------------------------
// The NanoVNA-D names DipStick is written against
//------------------------------------------------------------------------------
typedef uint64_t freq_t;
typedef uint32_t systime_t;
#define SWEEP_POINTS_MAX 201
#define SWEEP_POINTS_MIN 21
#define SAVEAREA_MAX 6
#define TRACES_MAX 4
#define LCD_WIDTH 480                       // the layout grid on its side: touch_position() answers in this
#define LCD_HEIGHT 320
#define SPI_BUFFER_SIZE (LV_W * 16)         // drawing band: 16 rows
#define FREQUENCY_MIN 50000ULL
#define FREQUENCY_MAX 6300000000ULL         // full LiteVNA 64 hardware range: 50 kHz - 6.3 GHz
#define INFINITY_F INFINITY
#define vna_isinff(x) isinf(x)
#define vna_sqrtf(x) sqrtf(x)
#define vna_atan2f atan2f
#define VNA_PI 3.14159265358979323846f
#define vna_log10f_x_10(x) (10.0f * log10f(x))
#define MS2ST(ms) ((systime_t)(ms))
#define __DT_ANALYZER__
#define __DT_UI__
#define VNA_MODE(x) 0
#define DT_LOG(...) do {} while (0)

enum { ST_START, ST_STOP, ST_CENTER, ST_SPAN, ST_CW };
enum { TRC_LOGMAG = 0, TRC_SMITH = 3, TRC_SWR = 6, TRC_R = 9, TRC_X = 10 };
#define MEASURE_NONE 0
#define MEASURE_DT_ANALYZER 7
#define MEASURE_UPD_SWEEP 1
#define CAL_LOAD 0
#define CAL_OPEN 1
#define CAL_SHORT 2
#define CAL_THRU 3
#define CAL_ISOLN 4
#define ETERM_ED 0                          // directivity, kept where LOAD was read
#define ETERM_ES 1                          // source match, where OPEN was
#define ETERM_ER 2                          // reflection tracking, where SHORT was
#define CALSTAT_LOAD  0x001
#define CALSTAT_OPEN  0x002
#define CALSTAT_SHORT 0x004
#define CALSTAT_THRU  0x008
#define CALSTAT_ISOLN 0x010
#define CALSTAT_ED    CALSTAT_LOAD
#define CALSTAT_ES    0x020
#define CALSTAT_ER    0x040
#define CALSTAT_ET    0x080
#define CALSTAT_APPLY 0x100
#define REDRAW_PLOT 0x01
#define REDRAW_ALL  0x02
#define REDRAW_BATTERY 0x04
#define UI_NORMAL 0
#define OP_NONE  0
#define OP_LEVER 1
#define OP_TOUCH 2
#define EVT_BUTTON_SINGLE_CLICK 0x01
#define EVT_BUTTON_DOWN_LONG    0x04
#define EVT_UP   0x10
#define EVT_DOWN 0x20
#define EVT_TOUCH_NONE     0
#define EVT_TOUCH_DOWN     1
#define EVT_TOUCH_PRESSED  2
#define EVT_TOUCH_RELEASED 3
#define BUTTON_UP   1
#define BUTTON_DOWN 2
#define BUTTON_PUSH 4

// Bands, modes and results: as in nanovna.h
typedef struct { freq_t lo, hi; const char *name; } dt_band_t;
#define DT_BAND_COUNT     29   // with ADS-B 978/1090 and WiFi/SHF
#define DT_BAND_HF_FIRST    0
#define DT_BAND_VU_FIRST   10
#define DT_BAND_LORA_FIRST 16
#define DT_BAND_SVC_FIRST  19
#define DT_BAND_SHF_FIRST  26
enum { DT_MODE_BAND = 0, DT_MODE_CW, DT_MODE_DIGI, DT_MODE_SSB, DT_MODE_AM, DT_MODE_FM, DT_MODE_COUNT };
enum { DT_ITU_R1 = 1, DT_ITU_R2 = 2, DT_ITU_R3 = 3 };
typedef struct { uint8_t flags, stamp; float swr, r, x; freq_t f_dip, bw_lo, bw_hi; } dt_result_t;
extern const dt_band_t dt_bands[DT_BAND_COUNT];
extern int8_t dt_mode;
extern int8_t dt_itu;
freq_t dt_band_lo(int b);
freq_t dt_band_hi(int b);
freq_t dt_band_center(int b);
void dt_mode_apply(void);
void dt_itu_apply(int region);
typedef struct { uint8_t flags; float delay; float loss_lo, loss_hi; freq_t f_lo, f_hi; } dt_cable_t;
#define DT_CABLE_VALID   0x01
#define DT_CABLE_SHORT   0x02
#define DT_CABLE_LOADED  0x04
#define DT_CABLE_ALIAS   0x08
#define DT_CFG_FLAGS_RAW  config._reserved[1]
#define DT_FLAG_Z75       0x10
#define DT_CAL_IMPORTED 0xD1
#define DT_CAL_FROM_SD  0xD2
#define DT_CAL_STARTER  0xD3
float dt_port_z(void);

//------------------------------------------------------------------------------
// What is kept in flash (in the area AetherVNA sets aside for saved data)
//------------------------------------------------------------------------------
#define LV_MAGIC       0x564C5444u                  // "DTLV" (config_t)
#define LV_CAL_MAGIC   0x324C5444u                  // "DTL2" (properties_t with 64-bit freq_t)
#define CONFIG_ADDR    (LV_FLASH_BASE)              // 1 sector
#define RESULTS_ADDR   (LV_FLASH_BASE + 0x0800u)    // 1 sector: saved results
#define SLOT_ADDR(i)   (LV_FLASH_BASE + 0x1000u + (uint32_t)(i) * 0x2000u)   // 4 sectors a calibration
#define STORE_SIZE     (0x1000u + SAVEAREA_MAX * 0x2000u)
#define DT_RESULTS_SIZE 0x800

typedef struct {
  uint32_t magic;
  uint16_t _cal_status, _sweep_points;
  freq_t _cal_frequency0, _cal_frequency1, _frequency0, _frequency1;
  uint16_t _cal_sweep_points;
  uint8_t _reserved, _spare;
  float _cal_data[5][SWEEP_POINTS_MAX][2];
  uint32_t checksum;
} properties_t;
_Static_assert(sizeof(properties_t) <= 0x2000, "a calibration fits its four sectors");
_Static_assert(offsetof(properties_t, checksum) % 4 == 0, "checksum offset word-aligned");

// Touch: screen = a * reading + b on each axis, on the layout grid on its side (480 x 320).
// `touch_swap`: the grid's long axis is the controller's second reading (it is on this board).
typedef struct {
  uint32_t magic;
  uint8_t _reserved[4];                             // DipStick's own settings (theme, flags, band)
  uint8_t _brightness, _band_mode;
  uint8_t touch_swap, _spare;
  float touch_ax, touch_bx, touch_ay, touch_by;
  uint32_t checksum;
} config_t;

static properties_t current_props;
// The touch map to start with is the one AetherVNA measured on its bench unit (its ui.c);
// Settings > Touch calibration replaces it.
static config_t config = {LV_MAGIC, {0}, 100, 0, 1, 0, -0.131839f, 519.89f, 0.094118f, -35.39f, 0};
#define frequency0       current_props._frequency0
#define frequency1       current_props._frequency1
#define sweep_points     current_props._sweep_points
#define cal_frequency0   current_props._cal_frequency0
#define cal_frequency1   current_props._cal_frequency1
#define cal_sweep_points current_props._cal_sweep_points
#define cal_status       current_props._cal_status
#define cal_data         current_props._cal_data

static float measured[2][SWEEP_POINTS_MAX][2];
static struct { bool enabled; int type; } trace[TRACES_MAX];
static int ui_mode = UI_NORMAL;
static uint16_t operation_requested, redraw_request, last_button;
static systime_t last_button_down_ticks;
static uint16_t spi_buffer[SPI_BUFFER_SIZE];

static uint32_t checksum(const void *p, uint32_t len) {
  const uint32_t *w = (const uint32_t *)p;
  uint32_t v = 0;
  for (uint32_t i = 0; i < len / 4; i++) v = ((v << 5) | (v >> 27)) + w[i];
  return v;
}

static int config_save(void) {
  config.magic = LV_MAGIC;
  config.checksum = checksum(&config, offsetof(config_t, checksum));
  return lv_flash_erase(CONFIG_ADDR, LV_FLASH_SECTOR) && lv_flash_write(CONFIG_ADDR, &config, sizeof config) ? 0 : -1;
}
static void config_load(void) {
  const config_t *c = (const config_t *)CONFIG_ADDR;
  if (c->magic == LV_MAGIC && c->checksum == checksum(c, offsetof(config_t, checksum))) config = *c;
}

static const properties_t *get_properties(int id) {
  if (id < 0 || id >= SAVEAREA_MAX) return NULL;
  const properties_t *p = (const properties_t *)SLOT_ADDR(id);
  if (p->magic != LV_CAL_MAGIC || p->checksum != checksum(p, offsetof(properties_t, checksum))) return NULL;
  return p;
}
static bool caldata_verify(int id) { return get_properties(id) != NULL; }
static int caldata_save(int id) {
  if (id < 0 || id >= SAVEAREA_MAX) return -1;
  current_props.magic = LV_CAL_MAGIC;
  current_props.checksum = checksum(&current_props, offsetof(properties_t, checksum));
  return lv_flash_erase(SLOT_ADDR(id), 0x2000) && lv_flash_write(SLOT_ADDR(id), &current_props, sizeof current_props) ? 0 : -1;
}
static int load_properties(int id) {
  const properties_t *p = get_properties(id);
  if (!p) return -1;
  current_props = *p;
  return 0;
}
static int dt_import_old_cal(void) { return 0; }    // nothing from another firmware to bring in

static void dt_results_write(const void *buf) {
  if (lv_flash_erase(RESULTS_ADDR, LV_FLASH_SECTOR)) lv_flash_write(RESULTS_ADDR, buf, DT_RESULTS_SIZE);
}
#define DT_SAVED_AREA ((const dt_saved_t *)RESULTS_ADDR)
#define DT_SAVED_WRITE(buf) dt_results_write(buf)

//------------------------------------------------------------------------------
// Time
//------------------------------------------------------------------------------
static systime_t chVTGetSystemTimeX(void) { return lv_ms(); }
static void chThdSleepMilliseconds(int ms) { lv_sleep_ms((uint32_t)ms); }

//------------------------------------------------------------------------------
// Sweep and calibration
//------------------------------------------------------------------------------
static void input_poll(void);

static freq_t getFrequency(int i) {
  int n = sweep_points > 1 ? sweep_points - 1 : 1;
  return frequency0 + (freq_t)((uint64_t)(frequency1 - frequency0) * (uint32_t)i / (uint32_t)n);
}
static freq_t getFrequencyStep(void) { return sweep_points > 1 ? (frequency1 - frequency0) / (sweep_points - 1) : 0; }
static freq_t get_sweep_frequency(int t) {
  return t == ST_CENTER ? frequency0 / 2 + frequency1 / 2 : t == ST_START ? frequency0 : t == ST_SPAN ? frequency1 - frequency0 : frequency1;
}
static void set_sweep_points(int n) {
  if (n < SWEEP_POINTS_MIN) n = SWEEP_POINTS_MIN;
  if (n > SWEEP_POINTS_MAX) n = SWEEP_POINTS_MAX;
  sweep_points = (uint16_t)n;
}
static void set_sweep_frequency(int t, freq_t f) {
  if (f < FREQUENCY_MIN) f = FREQUENCY_MIN;
  if (f > FREQUENCY_MAX) f = FREQUENCY_MAX;
  if (t == ST_CW) { frequency0 = frequency1 = f; return; }
  if (t == ST_START) { frequency0 = f; if (frequency1 < f) frequency1 = f; }
  else { frequency1 = f; if (frequency0 > f) frequency0 = f; }
}

// S11m' = S11m - Ed;  S11a = S11m' / (Er + Es S11m')
static void apply_error_term(float d[2], float c[3][2]) {
  float mr = d[0] - c[ETERM_ED][0], mi = d[1] - c[ETERM_ED][1];
  float er = c[ETERM_ER][0] + mr * c[ETERM_ES][0] - mi * c[ETERM_ES][1];
  float ei = c[ETERM_ER][1] + mr * c[ETERM_ES][1] + mi * c[ETERM_ES][0];
  float sq = er * er + ei * ei;
  if (sq <= 0) return;
  d[0] = (mr * er + mi * ei) / sq;
  d[1] = (mi * er - mr * ei) / sq;
}
// Error terms at f, from the stored calibration's own frequency grid
static void cal_interpolate(freq_t f, float c[3][2]) {
  int n = cal_sweep_points, i = 0;
  float t = 0;
  if (n < 2 || f <= cal_frequency0) i = 0;
  else if (f >= cal_frequency1) { i = n - 2; t = 1; }
  else {
    uint64_t span = cal_frequency1 - cal_frequency0;
    uint64_t pos = (uint64_t)(f - cal_frequency0) * (uint32_t)(n - 1);
    i = (int)(pos / span);
    t = (float)(pos % span) / (float)span;
    if (i > n - 2) { i = n - 2; t = 1; }
  }
  for (int k = 0; k < 3; k++)
    for (int j = 0; j < 2; j++) {
      float a = cal_data[k][i][j], b = n > 1 ? cal_data[k][i + 1][j] : a;
      c[k][j] = a + (b - a) * t;
    }
}

static float sweep_tmp[SWEEP_POINTS_MAX][2];

// One sweep into measured[0]. Returns false if the jog or a touch cut it short.
static bool sweep(bool break_on_operation) {
  int n = sweep_points;
  bool apply = (cal_status & CALSTAT_APPLY) != 0;
  bool same_grid = cal_frequency0 == frequency0 && cal_frequency1 == frequency1 && cal_sweep_points == n;
  float last[2] = {1.0f, 0.0f};                        // last good raw reading
  bool have_last = false;
  int first_valid = -1;
  lv_sweep_begin();
  for (int i = 0; i < n; i++) {
    // A computer setting up the USB link must be answered within milliseconds, and a reading
    // takes longer than that: let it finish first (it gives up by itself after 1.5 s)
    for (uint32_t t0 = lv_ms(); lv_usb_busy() && lv_ms() - t0 < 3000;) {}
    // Let any in-flight EP0 control transfer finish before entering capture2()
    for (uint32_t t0 = lv_ms(); lv_usb_ep0_busy() && lv_ms() - t0 < 5;) {}
    freq_t f = getFrequency(i);
    float d[2];
    int ok = lv_measure_s11(f, &d[0], &d[1]);
    for (int retry = 0; ok < 0 && retry < 2; retry++) ok = lv_measure_s11(f, &d[0], &d[1]);
    if (ok < 0) {
      if (!have_last) {
        sweep_tmp[i][0] = 1.0f; sweep_tmp[i][1] = 0.0f;  // placeholder until leading points are back-filled
        goto next_point;
      }
      d[0] = last[0]; d[1] = last[1];                  // no reading: repeat the last good raw reading
    } else {
      last[0] = d[0]; last[1] = d[1];
      if (!have_last) { have_last = true; first_valid = i; }
    }
    if (apply) {
      float c[3][2];
      if (same_grid) memcpy(c, (float[3][2]){{cal_data[0][i][0], cal_data[0][i][1]}, {cal_data[1][i][0], cal_data[1][i][1]},
                                             {cal_data[2][i][0], cal_data[2][i][1]}}, sizeof c);
      else cal_interpolate(f, c);
      apply_error_term(d, c);
    }
    sweep_tmp[i][0] = d[0]; sweep_tmp[i][1] = d[1];
  next_point:
    if (break_on_operation) {
      input_poll();
      if (operation_requested) return false;
    }
  }
  if (first_valid > 0) {
    for (int i = 0; i < first_valid; i++) {
      sweep_tmp[i][0] = sweep_tmp[first_valid][0];
      sweep_tmp[i][1] = sweep_tmp[first_valid][1];
    }
  } else if (first_valid < 0) {
    for (int i = 0; i < n; i++) {
      sweep_tmp[i][0] = 1.0f;                          // open / SWR inf, never 0,0 (SWR 1.00)
      sweep_tmp[i][1] = 0.0f;
    }
  }
  memcpy(measured[0], sweep_tmp, (size_t)n * sizeof sweep_tmp[0]);
  return true;
}
static void dt_sweep_now(freq_t lo, freq_t hi, uint16_t points) {
  set_sweep_points(points);
  set_sweep_frequency(ST_START, lo);
  set_sweep_frequency(ST_STOP, hi);
  sweep(false);
}

static void eterm_set(int term, float re, float im) {
  for (int i = 0; i < sweep_points; i++) { cal_data[term][i][0] = re; cal_data[term][i][1] = im; }
}
// Es = (S11mo' + S11ms') / (S11mo' - S11ms'), with S11m' = S11m - Ed
static void eterm_calc_es(void) {
  for (int i = 0; i < sweep_points; i++) {
    float or_ = cal_data[CAL_OPEN][i][0] - cal_data[ETERM_ED][i][0], oi = cal_data[CAL_OPEN][i][1] - cal_data[ETERM_ED][i][1];
    float sr = cal_data[CAL_SHORT][i][0] - cal_data[ETERM_ED][i][0], si = cal_data[CAL_SHORT][i][1] - cal_data[ETERM_ED][i][1];
    float nr = sr + or_, ni = si + oi, dr = or_ - sr, di = oi - si, d = dr * dr + di * di;
    if (d <= 0) d = 1e-12f;
    cal_data[ETERM_ES][i][0] = (nr * dr + ni * di) / d;
    cal_data[ETERM_ES][i][1] = (ni * dr - nr * di) / d;
  }
  cal_status &= ~CALSTAT_OPEN;
  cal_status |= CALSTAT_ES;
}
// Er = sign * (1 - sign * Es) * S11ms'
static void eterm_calc_er(int sign) {
  for (int i = 0; i < sweep_points; i++) {
    float sr = cal_data[CAL_SHORT][i][0] - cal_data[ETERM_ED][i][0], si = cal_data[CAL_SHORT][i][1] - cal_data[ETERM_ED][i][1];
    float esr = cal_data[ETERM_ES][i][0], esi = cal_data[ETERM_ES][i][1];
    if (sign > 0) { esr = -esr; esi = -esi; }
    esr = 1 + esr;
    float err = esr * sr - esi * si, eri = esr * si + esi * sr;
    if (sign < 0) { err = -err; eri = -eri; }
    cal_data[ETERM_ER][i][0] = err;
    cal_data[ETERM_ER][i][1] = eri;
  }
  cal_status &= ~CALSTAT_SHORT;
  cal_status |= CALSTAT_ER;
}
static void cal_collect(int type) {
  static const struct { uint16_t set, clr; } how[] = {
    [CAL_LOAD]  = {CALSTAT_LOAD,  (uint16_t)~(CALSTAT_APPLY)},
    [CAL_OPEN]  = {CALSTAT_OPEN,  (uint16_t)~(CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY)},
    [CAL_SHORT] = {CALSTAT_SHORT, (uint16_t)~(CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY)},
  };
  if (type < 0 || type > CAL_SHORT) return;            // one port: no THRU or ISOLATION here
  if (cal_frequency0 != frequency0 || cal_frequency1 != frequency1 || cal_sweep_points != sweep_points) {
    cal_status = 0;
    cal_frequency0 = frequency0; cal_frequency1 = frequency1; cal_sweep_points = sweep_points;
  }
  cal_status &= how[type].clr;
  cal_status |= how[type].set;
  lv_set_averaging(2);                                 // two readings a point while calibrating
  sweep(false);                                        // APPLY is off: raw readings
  lv_set_averaging(0);
  memcpy(cal_data[type], measured[0], sizeof measured[0]);
}
static void cal_done(void) {
  if (!(cal_status & CALSTAT_LOAD)) eterm_set(ETERM_ED, 0, 0);
  if ((cal_status & CALSTAT_SHORT) && (cal_status & CALSTAT_OPEN)) { eterm_calc_es(); eterm_calc_er(-1); }
  else if (cal_status & CALSTAT_OPEN) {
    memcpy(cal_data[CAL_SHORT], cal_data[CAL_OPEN], sizeof cal_data[0]);
    cal_status &= ~CALSTAT_OPEN;
    eterm_set(ETERM_ES, 0, 0); eterm_calc_er(1);
  } else if (cal_status & CALSTAT_SHORT) { eterm_set(ETERM_ES, 0, 0); eterm_calc_er(-1); }
  cal_status |= CALSTAT_APPLY;
}

// Readouts the analyzer asks the firmware for
static float linear(const float *v) { return sqrtf(v[0] * v[0] + v[1] * v[1]); }
static inline void vna_sincosf(float a, float *sn, float *cs) { a *= 2 * VNA_PI; *sn = sinf(a); *cs = cosf(a); }
static void dt_rereference(const float *v, float *o);   // in dt_analyzer.c
static float swr(int i, const float *v) {
  (void)i;
  float g[2]; dt_rereference(v, g);
  float x = linear(g);
  return x > 0.99f ? INFINITY : (1 + x) / (1 - x);
}
// Z = 50 (1 + G) / (1 - G)
static void z_of(const float *v, float *r, float *x) {
  float dr = 1 - v[0], di = -v[1], d = dr * dr + di * di;
  if (d < 1e-12f) d = 1e-12f;
  *r = 50 * ((1 + v[0]) * dr + v[1] * di) / d;
  *x = 50 * (v[1] * dr - (1 + v[0]) * di) / d;
}
static float resistance(int i, const float *v) { (void)i; float r, x; z_of(v, &r, &x); return r; }
static float reactance(int i, const float *v)  { (void)i; float r, x; z_of(v, &r, &x); return x; }

// Parts of NanoVNA-D that have nothing to do here
static void set_trace_type(int t, int ty, int ch) { (void)ch; trace[t].type = ty; }
static void set_trace_enable(int t, bool e) { trace[t].enabled = e; }
static void plot_set_measure_mode(int m) { (void)m; }
static void request_to_redraw(int f) { redraw_request |= (uint16_t)f; }
static void si5351_set_band_mode(uint16_t t) { (void)t; }
static void lcd_set_flip(bool f) { (void)f; }
static void lcd_setBrightness(int b) { lv_backlight(b); }
static void ui_mode_normal(void) { ui_mode = UI_NORMAL; }

//------------------------------------------------------------------------------
// Battery, screen
//------------------------------------------------------------------------------
static int adc_vbat_read(void) {
  static uint32_t next; static int mv;
  uint32_t t = lv_ms();
  if (!mv || (int32_t)(t - next) >= 0) { mv = lv_vbat_mv(); next = t + 2000; }
  return mv;
}

// DipStick asks for 3 (ports on top) or 1 (the other way up); 0 is the stock screens'
// landscape, which this port never shows (its own touch calibration is drawn upright).
static uint8_t rot_alt;
static void lcd_set_rotation(uint8_t r) {
  if (r == 0) return;
  rot_alt = r == 1;
  lv_lcd_rotation(rot_alt);
}
static void lcd_bulk(int x, int y, int w, int h) { lv_blit_swapped(x, y, w, h, spi_buffer); }

//------------------------------------------------------------------------------
// The jog. Its push cannot be read on this board (AetherVNA's NOTES.md), so, as
// in AetherVNA's own menus: a click left or right moves, holding right is the
// push (select), holding left is the long push (back).
//------------------------------------------------------------------------------
#define KEY_DEBOUNCE_MS 20
#define KEY_HOLD_MS     600
static uint8_t key_wait_up;                 // a hold was acted on: nothing more until the jog is let go
static uint8_t key_hold_left;               // that hold was to the left
static int get_buttons(void) { return 0; }  // nothing counts as "still held": a hold is the push here, not a repeat

static uint16_t btn_check(void) {
  int k = lv_keys();
  if (key_wait_up) { if (!k) key_wait_up = 0; return 0; }
  if (!k) return 0;
  lv_sleep_ms(KEY_DEBOUNCE_MS);
  k = lv_keys();
  if (!k) return 0;
  for (uint32_t t0 = lv_ms(); lv_keys();) {
    if (lv_ms() - t0 >= KEY_HOLD_MS) {
      key_hold_left = (k & LV_KEY_LEFT) != 0;
      key_wait_up = 1;
      return EVT_BUTTON_SINGLE_CLICK;
    }
    lv_sleep_ms(5);
  }
  return (k & LV_KEY_RIGHT) ? EVT_UP : EVT_DOWN;
}
// After btn_check reported the push: was it the long one?
static uint16_t btn_wait_release(void) { return key_hold_left ? EVT_BUTTON_DOWN_LONG : EVT_BUTTON_SINGLE_CLICK; }

//------------------------------------------------------------------------------
// Touch
//------------------------------------------------------------------------------
static int touch_down, touch_lx, touch_ly;  // last position, on the layout grid on its side

static int touch_sample(void) {
  int ra, rb;
  if (!lv_touch_raw(&ra, &rb)) return 0;
  float a = config.touch_swap ? rb : ra, b = config.touch_swap ? ra : rb;
  touch_lx = (int)(config.touch_ax * a + config.touch_bx);
  touch_ly = (int)(config.touch_ay * b + config.touch_by);
  return 1;
}
static bool dt_console_waiting(void) { return false; }
static int touch_check(void) {
  int now = touch_sample();
  if (now && !touch_down) {                 // two readings that agree, so a glitch is not a tap
    int x = touch_lx, y = touch_ly;
    chThdSleepMilliseconds(3);
    if (!touch_sample() || abs(touch_lx - x) > 16 || abs(touch_ly - y) > 16) return EVT_TOUCH_NONE;
    touch_down = 1;
    return EVT_TOUCH_PRESSED;
  }
  if (!now && touch_down) { touch_down = 0; return EVT_TOUCH_RELEASED; }
  return now ? EVT_TOUCH_DOWN : EVT_TOUCH_NONE;
}
// DipStick wants the position on the H4's landscape grid and turns it upright itself
static void touch_position(int *x, int *y) {
  int lx = touch_lx, ly = touch_ly;
  if (lx < 0) lx = 0;
  if (lx > LCD_WIDTH - 1) lx = LCD_WIDTH - 1;
  if (ly < 0) ly = 0;
  if (ly > LCD_HEIGHT - 1) ly = LCD_HEIGHT - 1;
  *x = lx; *y = ly;
}

// Plain screens outside DipStick's own drawing: start-up faults, touch calibration, firmware update
#define C_BG     0x0000
#define C_TEXT   0xFFFF
#define C_MUTED  0xAD55
#define C_ACCENT 0xFE40
#define C_GOOD   0x2ECB
#define C_BAD    0xFA28
static void centred(int y, const char *s, uint16_t fg, int scale) {
  lv_text((LV_W - lv_text_width(s, scale)) / 2, y, s, fg, C_BG, scale);
}

static void cross(int x, int y, uint16_t c) { lv_fill(x - 16, y - 1, 33, 3, c); lv_fill(x - 1, y - 16, 3, 33, c); }
// Three targets on the upright screen: top left, top right, bottom left. The jog skips.
static void ui_touch_cal_exec(void) {
  static const int16_t tx[3] = {40, 280, 40}, ty[3] = {60, 60, 420};
  int raw[3][2];
  lv_fill(0, 0, LV_W, LV_H, C_BG);
  centred(200, "Touch calibration", C_ACCENT, 2);
  centred(236, "Touch the centre of each yellow cross", C_TEXT, 1);
  centred(252, "with a fingernail or a stylus.", C_TEXT, 1);
  centred(284, "Jog left or right: leave it as it was", C_MUTED, 1);
  while (lv_keys()) lv_sleep_ms(10);
  {
    // Opened by a tap on its Settings row: wait for that finger to lift, or the
    // first cross is taken from where the row was (the jog still skips)
    int ra, rb;
    while (lv_touch_raw(&ra, &rb) && !lv_keys()) lv_sleep_ms(10);
    lv_sleep_ms(150);
  }
  for (int s = 0; s < 3; s++) {
    cross(tx[s], ty[s], C_ACCENT);
    int held = 0, x = 0, y = 0;
    while (held < 8) {
      if (lv_keys()) { while (lv_keys()) lv_sleep_ms(10); goto out; }
      int ra, rb;
      if (lv_touch_raw(&ra, &rb)) {
        if (held && (abs(ra - x) > 120 || abs(rb - y) > 120)) held = 0;
        x = ra; y = rb; held++;
      } else held = 0;
      lv_sleep_ms(8);
    }
    raw[s][0] = x; raw[s][1] = y;
    cross(tx[s], ty[s], C_GOOD);
    int ra, rb;
    while (lv_touch_raw(&ra, &rb)) lv_sleep_ms(10);
    lv_sleep_ms(150);
  }
  {
    // The targets on the layout grid on its side, for the way up the screen is now
    int gx[3], gy[3];
    for (int s = 0; s < 3; s++) {
      if (rot_alt) { gx[s] = LCD_WIDTH - 1 - ty[s]; gy[s] = tx[s]; }
      else         { gx[s] = ty[s]; gy[s] = LCD_HEIGHT - 1 - tx[s]; }
    }
    // First to second target moves along the grid's short axis, first to third along its long one:
    // the reading that changed more between the first and third is the long axis's
    int cx = abs(raw[2][1] - raw[0][1]) > abs(raw[2][0] - raw[0][0]) ? 1 : 0, cy = !cx;
    int dx = raw[2][cx] - raw[0][cx], dy = raw[1][cy] - raw[0][cy];
    if (abs(dx) > 400 && abs(dy) > 400) {
      config.touch_swap = (uint8_t)cx;
      config.touch_ax = (float)(gx[2] - gx[0]) / (float)dx; config.touch_bx = (float)gx[0] - config.touch_ax * (float)raw[0][cx];
      config.touch_ay = (float)(gy[1] - gy[0]) / (float)dy; config.touch_by = (float)gy[0] - config.touch_ay * (float)raw[0][cy];
      config_save();
    }
  }
out:
  key_wait_up = lv_keys() != 0;
  touch_down = 0;
  request_to_redraw(REDRAW_ALL);
}

// Settings > Firmware update, pressed twice
static void ui_enter_dfu(void) {
  lv_fill(0, 0, LV_W, LV_H, C_BG);
  centred(200, "Firmware update", C_ACCENT, 2);
  centred(240, "Let go of the jog. The unit restarts in", C_TEXT, 1);
  centred(256, "its bootloader, ready for a firmware file.", C_TEXT, 1);
  centred(288, "Switch off and on to cancel.", C_MUTED, 1);
  // A restart with the jog pressed in would start the chip's own ROM loader instead (AetherVNA's NOTES.md)
  for (uint32_t t0 = lv_ms(); lv_ms() - t0 < 1500 || lv_keys();) lv_sleep_ms(10);
  lv_bootloader();
}

static void input_poll(void) {
  int ra, rb;
  int k = lv_keys();
  if (key_wait_up) { if (!k) key_wait_up = 0; }
  else if (k) operation_requested |= OP_LEVER;
  if (lv_touch_raw(&ra, &rb)) operation_requested |= OP_TOUCH;
}

//------------------------------------------------------------------------------
// The DipStick modules themselves
//------------------------------------------------------------------------------
bool dt_ui_active(void);
bool dt_ui_draw(uint16_t redraw);
void dt_ui_start(void);
void dt_ui_enter(void);
#include "../vna_modules/dt_analyzer.c"
#include "../vna_modules/dt_ui.c"

//------------------------------------------------------------------------------
static uint8_t state;                       // 0 not started, 1 running, 2 stopped on a fault

static void stop(const char *a, const char *b) {
  lv_fill(0, 0, LV_W, LV_H, C_BG);
  centred(190, a, C_BAD, 2);
  centred(226, b, C_TEXT, 1);
  centred(270, "To go back to the stock firmware: switch on", C_MUTED, 1);
  centred(286, "with the jog pressed in, then send the stock", C_MUTED, 1);
  centred(302, "file with the usual update program.", C_MUTED, 1);
  state = 2;                                // the USB console goes on working
}

static void start(void) {
  int hw = lv_init();
  if (hw & LV_NO_CLOCK) { stop("No reference clock", "DipStick cannot measure without it."); return; }
#ifdef LV_INFO_ONLY
  // The "info" file (sh compile.sh info): writes nothing to flash. It is linked with its stack at the
  // top of 224 KB of RAM, as the stock firmware is, so if this screen shows at all, the bootloader
  // starts such an image. It shows the option bytes (EOPB0 at 0x1FFFF810 is the RAM setting), tries
  // the RAM above 96 KB, and shows a checksum and the text found in the bootloader, 0x08000000-0x08003FFF.
  static const char hex[] = "0123456789ABCDEF";
  char line[56]; int n, y = 8;
  #define HEX8(v) for (int k = 28; k >= 0; k -= 4) line[n++] = hex[((v) >> k) & 15]
  centred(y, "Unit info 2 (nothing is written)", C_ACCENT, 1); y += 18;
  for (int i = 0; i < 5; i++) {
    uint32_t v = *(volatile uint32_t *)(0x1FFFF800u + 4u * (uint32_t)i);
    n = 0; line[n++] = 'O'; line[n++] = 'B'; line[n++] = (char)('0' + i); line[n++] = ' '; HEX8(v); line[n] = 0;
    lv_text(8 + (i % 2) * 150, y + (i / 2) * 12, line, C_TEXT, C_BG, 1);
  }
  y += 40;
  volatile uint32_t *hi = (volatile uint32_t *)0x20030000u;      // well above 96 KB, well below the stack
  hi[0] = 0x12345678u; hi[1] = 0xA5A55A5Au;
  int ram_ok = hi[0] == 0x12345678u && hi[1] == 0xA5A55A5Au;
  uint32_t sp_now; __asm volatile ("mov %0, sp" : "=r"(sp_now));
  n = 0; line[n++] = 'S'; line[n++] = 'P'; line[n++] = ' '; HEX8(sp_now); line[n] = 0;
  lv_text(8, y, line, C_TEXT, C_BG, 1);
  lv_text(150, y, ram_ok ? "high RAM OK" : "high RAM BAD", ram_ok ? C_ACCENT : C_BAD, C_BG, 1); y += 14;
  const uint8_t *bl = (const uint8_t *)0x08000000u;
  uint32_t crc = 0xFFFFFFFFu; int used = 0;
  for (int i = 0; i < 0x4000; i++) {
    crc ^= bl[i];
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    if (bl[i] != 0xFF) used = i + 1;
  }
  crc = ~crc;
  n = 0; line[n++] = 'C'; line[n++] = 'R'; line[n++] = 'C'; line[n++] = ' '; HEX8(crc); line[n] = 0;
  lv_text(8, y, line, C_ACCENT, C_BG, 1);
  n = 0; line[n++] = 'e'; line[n++] = 'n'; line[n++] = 'd'; line[n++] = ' '; HEX8((uint32_t)used); line[n] = 0;
  lv_text(150, y, line, C_TEXT, C_BG, 1); y += 12;
  uint32_t v0 = *(const uint32_t *)0x08000000u, v1 = *(const uint32_t *)0x08000004u;
  n = 0; line[n++] = 'v'; line[n++] = 'e'; line[n++] = 'c'; line[n++] = ' '; HEX8(v0); line[n++] = ' '; HEX8(v1); line[n] = 0;
  lv_text(8, y, line, C_TEXT, C_BG, 1); y += 16;
  for (int i = 0; i < 0x4000 && y < LV_H - 12; ) {              // text of 5 or more characters
    int len = 0;
    while (i + len < 0x4000 && bl[i + len] >= 0x20 && bl[i + len] < 0x7F) len++;
    if (len >= 5) {
      n = 0;
      for (int k = 0; k < len && n < 50; k++) line[n++] = (char)bl[i + k];
      line[n] = 0;
      lv_text(8, y, line, C_MUTED, C_BG, 1); y += 11;
    }
    i += len + 1;
  }
  #undef HEX8
  state = 2;
  return;
#endif
#ifdef LV_ERASE_ONLY
  // The "eraser" file (sh compile.sh eraser): clears the whole saved-data area, 0x08050000 to 0x0807FFFF,
  // and stops. For going back to the stock firmware, which did not start on one unit with DipStick's
  // data left there. It does the same as the console's `erase`, without needing the console.
  centred(190, "Erasing saved data...", C_ACCENT, 2);
  int erased = lv_flash_erase(LV_FLASH_BASE, LV_FLASH_END - LV_FLASH_BASE);
  lv_fill(0, 0, LV_W, LV_H, C_BG);
  centred(190, erased ? "Saved data erased" : "ERASE FAILED", erased ? C_ACCENT : C_BAD, 2);
  centred(226, erased ? "Now send the stock firmware file." : "Nothing more was done.", C_TEXT, 1);
  centred(270, "Switch off, then on with the jog pressed in,", C_MUTED, 1);
  centred(286, "and send the file with lv_flash.py.", C_MUTED, 1);
  state = 2;
  return;
#endif
  centred(220, "DipStick", C_ACCENT, 3);
  centred(260, "LiteVNA 64", C_MUTED, 1);
  if (hw & LV_NO_SYNTH) {                   // carry on: the screens can still be tried
    centred(300, "Signal source does not answer", C_BAD, 1);
    lv_sleep_ms(3000);
  }
  config_load();
  if (load_properties(0)) {                 // like NanoVNA-D: start on the first saved calibration, if there is one
    set_sweep_points(101);
    frequency0 = 13825000; frequency1 = 14525000;
  }
  dt_ui_start();
  redraw_request = REDRAW_ALL;
  if (dt_ui_draw(redraw_request)) redraw_request = 0;
  state = 1;
}

void dipstick_poll(void) {
  static uint32_t first;
  if (state == 2) return;
  if (state == 0) {
    // Plugged into a computer at power-on: let it set up the USB link first (the screen start-up
    // and a first flash write would each keep it waiting), but never for long
    uint32_t now = lv_ms();
    if (!first) first = now | 1;
    if (lv_usb_busy() && now - first < 3000) return;
    start();
    return;
  }
  if (lv_usb_busy()) return;
  bool completed = sweep(true);
  input_poll();
  dt_ui_input();
  operation_requested = OP_NONE;
  if (completed) redraw_request |= REDRAW_PLOT;
  redraw_request |= REDRAW_BATTERY;
  if (dt_ui_draw(redraw_request)) redraw_request = 0;
}

// The console's `capture`: draw the screen again with a copy sent over USB
void dipstick_screenshot(void) {
  if (state != 1) return;
  lv_capture(1);
  dt_render();
  lv_capture(0);
}

// The console's `erase`: everything DipStick keeps in flash (before going back to another firmware)
void dipstick_erase_all(void) { lv_flash_erase(LV_FLASH_BASE, STORE_SIZE); }
