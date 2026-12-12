/*****************************************************************************
  | File        :   LVGL_Driver.c
  
  | help        : 
    The provided LVGL library file must be installed first
******************************************************************************/
#include <soc/soc_memory_layout.h>
#include "LVGL_Driver.h"
#include "esp_timer.h"
#include "SD_Card.h"   // SD_MMC -> SPI TF card shim on this board
#include <stdio.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include <WiFi.h>
#include "Display_ST7701.h"   // Set_Backlight, LCD_Backlight

// Screen-off state — defined in main.cpp
extern bool     g_screen_is_off;
extern uint32_t g_last_activity_ms;
// Device setting — defined in network_setup.cpp, loaded before Lvgl_Init()
extern bool display_rotate_180;

// Diagnostic: set to 1 to force byte-swapped (big-endian) drawing path
#define FORCE_BE_DRAW 0

static const char *TAG_LVGL = "LVGL";

lv_disp_drv_t disp_drv;

// LVGL filesystem driver callbacks for SD card access
// LVGL file wrapper that supports either Arduino `File*` (SD_MMC) or POSIX `FILE*` (/sdcard)
typedef struct {
  bool is_posix;
  File *file;   // owned when is_posix == false
  FILE *fp;     // owned when is_posix == true
} lv_file_wrapper_t;

static void * fs_open_cb(lv_fs_drv_t * drv, const char * path, lv_fs_mode_t mode) {
    LV_UNUSED(drv);
    ESP_LOGD(TAG_LVGL, "SD: Opening file: %s", path);

    // LVGL passes paths with a drive-letter prefix like "S:/assets/...".
    // SD_MMC.open() expects paths relative to the SD root (e.g. "/assets/...").
    const char * sd_path = path;
    if (path && strlen(path) > 2 && path[1] == ':' && path[2] == '/') {
      sd_path = path + 2; // skip "S:"
    }

    // Try Arduino SD_MMC first (preferred)
    File* file = new File(SD_MMC.open(sd_path, FILE_READ));
    if (*file) {
      ESP_LOGD(TAG_LVGL, "SD: Successfully opened file via SD_MMC: %s (sd_path=%s size=%d bytes)", path, sd_path, file->size());
      lv_file_wrapper_t *w = (lv_file_wrapper_t*)malloc(sizeof(lv_file_wrapper_t));
      w->is_posix = false;
      w->file = file;
      w->fp = NULL;
      return (void*)w;
    }
    delete file;

    // Fallback: try POSIX fopen on the SDSPI VFS mount at /sdcard
    char alt[256];
    snprintf(alt, sizeof(alt), "/sdcard%s", sd_path);
    FILE *fp = fopen(alt, "rb");
    if (!fp) {
      ESP_LOGW(TAG_LVGL, "SD: Failed to open file via SD_MMC and POSIX fallback: %s (tried %s)", path, alt);
      return NULL;
    }
    ESP_LOGD(TAG_LVGL, "SD: Successfully opened file via POSIX fallback: %s (alt=%s)", path, alt);
    lv_file_wrapper_t *w = (lv_file_wrapper_t*)malloc(sizeof(lv_file_wrapper_t));
    w->is_posix = true;
    w->file = NULL;
    w->fp = fp;
    return (void*)w;
}

static lv_fs_res_t fs_close_cb(lv_fs_drv_t * drv, void * file_p) {
    LV_UNUSED(drv);
    lv_file_wrapper_t *w = (lv_file_wrapper_t*)file_p;
    if (!w) return LV_FS_RES_OK;
    if (w->is_posix) {
      fclose(w->fp);
    } else {
      w->file->close();
      delete w->file;
    }
    free(w);
    return LV_FS_RES_OK;
}

static lv_fs_res_t fs_read_cb(lv_fs_drv_t * drv, void * file_p, void * buf, uint32_t btr, uint32_t * br) {
    LV_UNUSED(drv);
    lv_file_wrapper_t *w = (lv_file_wrapper_t*)file_p;
    if (!w) return LV_FS_RES_UNKNOWN;
    if (w->is_posix) {
      size_t r = fread(buf, 1, btr, w->fp);
      *br = (uint32_t)r;
      return LV_FS_RES_OK;
    } else {
      *br = w->file->read((uint8_t *)buf, btr);
      return (int32_t)(*br) < 0 ? LV_FS_RES_UNKNOWN : LV_FS_RES_OK;
    }
}

static lv_fs_res_t fs_seek_cb(lv_fs_drv_t * drv, void * file_p, uint32_t pos, lv_fs_whence_t whence) {
    LV_UNUSED(drv);
    lv_file_wrapper_t *w = (lv_file_wrapper_t*)file_p;
    if (!w) return LV_FS_RES_UNKNOWN;
    if (w->is_posix) {
      int origin = SEEK_SET;
      if (whence == LV_FS_SEEK_SET) origin = SEEK_SET;
      else if (whence == LV_FS_SEEK_CUR) origin = SEEK_CUR;
      else if (whence == LV_FS_SEEK_END) origin = SEEK_END;
      int rc = fseek(w->fp, (long)pos, origin);
      return (rc == 0) ? LV_FS_RES_OK : LV_FS_RES_UNKNOWN;
    } else {
      SeekMode mode;
      if(whence == LV_FS_SEEK_SET) mode = SeekSet;
      else if(whence == LV_FS_SEEK_CUR) mode = SeekCur;
      else if(whence == LV_FS_SEEK_END) mode = SeekEnd;
      else return LV_FS_RES_UNKNOWN;
      w->file->seek(pos, mode);
      return LV_FS_RES_OK;
    }
}

static lv_fs_res_t fs_tell_cb(lv_fs_drv_t * drv, void * file_p, uint32_t * pos_p) {
    LV_UNUSED(drv);
    lv_file_wrapper_t *w = (lv_file_wrapper_t*)file_p;
    if (!w) return LV_FS_RES_UNKNOWN;
    if (w->is_posix) {
      long p = ftell(w->fp);
      if (p < 0) return LV_FS_RES_UNKNOWN;
      *pos_p = (uint32_t)p;
      return LV_FS_RES_OK;
    } else {
      *pos_p = w->file->position();
      return LV_FS_RES_OK;
    }
}

static lv_disp_draw_buf_t draw_buf;
void* buf1 = NULL;
void* buf2 = NULL;
static volatile uint32_t g_flush_max_us = 0;
static volatile uint32_t g_flush_count = 0;
static lv_area_t g_flush_last = {0, 0, -1, -1};
static lv_area_t g_flush_union = {0, 0, -1, -1};

// "last (x1,y1)-(x2,y2) all (x1,y1)-(x2,y2)": the last area flushed and the
// bounding box of every area since reset_flush_stats(). For finding what
// keeps redrawing.
// ── Skip label updates that don't change the text ───────────────────────
// Linked with -Wl,--wrap=lv_label_set_text (platformio.ini), so every call in
// the firmware comes through here. LVGL redraws a label on every set_text,
// even with identical text, and the display updates set their labels ~10
// times a second whether or not the value moved. Each redraw is copied into
// the PSRAM frame buffer while the panel is reading it, and that constant
// traffic showed as background flicker on solid-colour screens. Passing the
// label's own buffer (LVGL's "refresh" idiom) still goes through.
extern "C" void __real_lv_label_set_text(lv_obj_t* obj, const char* text);
extern "C" void __wrap_lv_label_set_text(lv_obj_t* obj, const char* text) {
  if (obj && text) {
    const char* cur = lv_label_get_text(obj);
    if (cur && cur != text && strcmp(cur, text) == 0) return;
  }
  __real_lv_label_set_text(obj, text);
}

void Lvgl_FlushAreaInfo(char* out, size_t n) {
  snprintf(out, n, "last (%d,%d)-(%d,%d) all (%d,%d)-(%d,%d)",
           g_flush_last.x1, g_flush_last.y1, g_flush_last.x2, g_flush_last.y2,
           g_flush_union.x1, g_flush_union.y1, g_flush_union.x2, g_flush_union.y2);
}

// Pixel remapping support for diagnosing wiring/endian/color issues
// g_remap_table[src_bit] -> target_bit
static bool g_remap_enabled = false;
static uint8_t g_remap_table[16] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15};

void Lvgl_ToggleRemap() {
  g_remap_enabled = !g_remap_enabled;
  ESP_LOGI(TAG_LVGL, "LVGL remap -> %d", g_remap_enabled ? 1 : 0);
}

void Lvgl_EnableRemap(bool en) {
  g_remap_enabled = en;
  ESP_LOGI(TAG_LVGL, "LVGL remap -> %d", g_remap_enabled ? 1 : 0);
}

void Lvgl_SetRemapTable(const uint8_t table[16]) {
  for (int i = 0; i < 16; ++i) g_remap_table[i] = table[i];
  ESP_LOGI(TAG_LVGL, "LVGL remap table set");
}

void Lvgl_PrintRemap() {
  ESP_LOGI(TAG_LVGL, "LVGL remap_enabled=%d", g_remap_enabled ? 1 : 0);
  char buf[256];
  int p = 0;
  p += snprintf(buf + p, sizeof(buf) - p, "remap src->tgt: ");
  for (int i = 0; i < 16; ++i) p += snprintf(buf + p, sizeof(buf) - p, "%d:%d%s", i, g_remap_table[i], (i == 15) ? "" : ",");
  ESP_LOGI(TAG_LVGL, "%s", buf);
}

static inline uint16_t lvgl_remap_pixel(uint16_t v) {
  uint16_t r = 0;
  for (int i = 0; i < 16; ++i) if (v & (1u << i)) r |= (1u << g_remap_table[i]);
  return r;
}

static void lvgl_remap_pixels_inplace(lv_color_t *colors, int pixel_count) {
  uint16_t *p = (uint16_t *)colors;
  for (int i = 0; i < pixel_count; ++i) p[i] = lvgl_remap_pixel(p[i]);
}
// static lv_color_t buf1[ LVGL_BUF_LEN ];
// static lv_color_t buf2[ LVGL_BUF_LEN ];
// static lv_color_t* buf1 = (lv_color_t*) heap_caps_malloc(LVGL_BUF_LEN, MALLOC_CAP_SPIRAM);
// static lv_color_t* buf2 = (lv_color_t*) heap_caps_malloc(LVGL_BUF_LEN, MALLOC_CAP_SPIRAM);
    


/* Serial debugging */
void Lvgl_print(const char * buf)
{
    // Serial.printf(buf);
    // Serial.flush();
}

/*  Display flushing 
    Displays LVGL content on the LCD
    This function implements associating LVGL data to the LCD screen
*/
void Lvgl_Display_LCD( lv_disp_drv_t *disp_drv, const lv_area_t *area, lv_color_t *color_p )
{
  uint32_t t0 = (uint32_t)esp_timer_get_time();
  
  // Optionally remap pixels before sending to panel (diagnostic)
  if (g_remap_enabled) {
    uint32_t w = (uint32_t)(area->x2 - area->x1 + 1);
    uint32_t h = (uint32_t)(area->y2 - area->y1 + 1);
    uint32_t count = w * h;
    lvgl_remap_pixels_inplace(color_p, (int)count);
  }

  // Diagnostics: where on screen LVGL is redrawing (see Lvgl_FlushAreaInfo)
  g_flush_last = *area;
  if (g_flush_count == 0) g_flush_union = *area;
  else _lv_area_join(&g_flush_union, &g_flush_union, area);

  // Try passthrough with correct GPIO pinout
  LCD_addWindow(area->x1, area->y1, area->x2, area->y2, ( uint8_t *)color_p);
  uint32_t dur = (uint32_t)esp_timer_get_time() - t0;
  if (dur > g_flush_max_us) g_flush_max_us = dur;
  g_flush_count++;
  lv_disp_flush_ready( disp_drv );
}
/*Read the touchpad*/
#include "tap_reset.h"
volatile bool g_full_brightness_request = false;
static TapCounter g_tap_counter;
// For buttons that get tapped quickly: this touch isn't one of the 5 taps
void tap_reset_ignore_press() { g_tap_counter.ignore_press(); }
extern lv_obj_t *ui_Settings;
// Taps on the Settings panel are for its controls (brightness slider etc.),
// so they don't count towards the 5-tap reset.
static bool taps_count_here() { return !(ui_Settings && lv_scr_act() == ui_Settings); }

void Lvgl_Touchpad_Read( lv_indev_drv_t * indev_drv, lv_indev_data_t * data )
{
  uint16_t touchpad_x[GT911_LCD_TOUCH_MAX_POINTS] = {0};
  uint16_t touchpad_y[GT911_LCD_TOUCH_MAX_POINTS] = {0};
  uint16_t strength[GT911_LCD_TOUCH_MAX_POINTS]   = {0};
  uint8_t touchpad_cnt = 0;
  Touch_Read_Data();
  uint8_t touchpad_pressed = Touch_Get_XY(touchpad_x, touchpad_y, strength, &touchpad_cnt, GT911_LCD_TOUCH_MAX_POINTS);

  // Touch reports 800x480 panel coordinates and LVGL draws the whole panel,
  // so the offsets are 0; kept so a narrower UI could be centred again.
  bool in_ui = false;
  if (touchpad_pressed && touchpad_cnt > 0) {
    int ux = (int)touchpad_x[0] - UI_X_OFFSET;
    int uy = (int)touchpad_y[0] - UI_Y_OFFSET;
    in_ui = ux >= 0 && ux < LVGL_WIDTH && uy >= 0 && uy < LVGL_HEIGHT;
    touchpad_x[0] = (uint16_t)(ux < 0 ? 0 : ux);
    touchpad_y[0] = (uint16_t)(uy < 0 ? 0 : uy);
  }

  if (touchpad_pressed && touchpad_cnt > 0) {
    // Always update activity timestamp on any touch
    g_last_activity_ms = millis();

    if (g_screen_is_off) {
      // Wake: restore backlight.
      // Swallow this touch so it doesn't trigger a UI action.
      g_screen_is_off = false;
      Set_Backlight(LCD_Backlight);
      Serial.println("[SCREEN] Wake on touch — screen on");
      g_tap_counter.ignore_press();  // the wake touch isn't a tap
      data->state = LV_INDEV_STATE_REL;
      return;
    }

    if (!in_ui) {
      // Off the UI: treat as released so a drag that leaves the UI ends there.
      data->state = LV_INDEV_STATE_REL;
      return;
    }

    data->point.x = touchpad_x[0];
    data->point.y = touchpad_y[0];
    data->state = LV_INDEV_STATE_PR;
    // A touch that starts on the Settings panel (e.g. the swipe up that
    // closes it) never counts, even if it ends on a data screen.
    if (taps_count_here()) g_tap_counter.update(true, touchpad_x[0], touchpad_y[0], millis());
    else { g_tap_counter.reset(); g_tap_counter.ignore_press(); }
    ESP_LOGD(TAG_LVGL, "LVGL : X=%u Y=%u num=%d", touchpad_x[0], touchpad_y[0], touchpad_cnt);
  } else {
    data->state = LV_INDEV_STATE_REL;
    // 5 quick taps anywhere: back to full brightness (handled in loop())
    if (!taps_count_here()) g_tap_counter.reset();
    else if (g_tap_counter.update(false, 0, 0, millis())) g_full_brightness_request = true;
  }
}
void example_increase_lvgl_tick(void *arg)
{
    /* Tell LVGL how many milliseconds has elapsed */
    lv_tick_inc(EXAMPLE_LVGL_TICK_PERIOD_MS);
}
void Lvgl_Init(void)
{
  lv_init();

  // Log LVGL compile-time endianness flags to catch accidental configuration mismatches
#ifdef LV_BIG_ENDIAN_SYSTEM
  ESP_LOGI(TAG_LVGL, "LV_BIG_ENDIAN_SYSTEM=%d", LV_BIG_ENDIAN_SYSTEM);
#else
  ESP_LOGI(TAG_LVGL, "LV_BIG_ENDIAN_SYSTEM not defined (assumed little-endian)");
#endif

  // Set LVGL image cache size (default is 1, increase for better caching)
  lv_img_cache_set_size(8); // Cache up to 8 images in RAM

  // Set up LVGL filesystem driver for SD card
  static lv_fs_drv_t fs_drv;
  lv_fs_drv_init(&fs_drv);
  fs_drv.letter = 'S';  // Drive letter - matches "S:" prefix in image paths
  fs_drv.open_cb = fs_open_cb;
  fs_drv.close_cb = fs_close_cb;
  fs_drv.read_cb = fs_read_cb;
  fs_drv.seek_cb = fs_seek_cb;
  fs_drv.tell_cb = fs_tell_cb;
  lv_fs_drv_register(&fs_drv);
  ESP_LOGI(TAG_LVGL, "LVGL SD card filesystem driver registered (S:)");
  
  // 46080 px: 1/5 of the original 480x480 UI, ~57 rows of the 800 px wide
  // screen. Kept the same size when LVGL went to the full panel width, as it
  // lives in internal RAM (a fifth of 800x480 would take another ~60 KB).
  size_t lv_buf_px = (480 * 480 / 5);
  size_t lv_buf_bytes = lv_buf_px * sizeof(lv_color_t);
  const size_t lv_buf_align = 64;
  // One draw buffer, in internal RAM (fastest to draw into). A second buffer
  // only helps when the flush runs in the background, but here the flush is a
  // plain copy into the panel's frame buffer that finishes before LVGL draws
  // on, so a second one was never used and just cost ~90 KB of internal RAM.
  // (PSRAM+DMA, as this used to ask for first, isn't available on this
  // framework, so that request always fell back to internal RAM anyway.)
  buf1 = (lv_color_t*) heap_caps_aligned_alloc(lv_buf_align, lv_buf_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  if (!buf1) buf1 = (lv_color_t*) heap_caps_aligned_alloc(lv_buf_align, lv_buf_bytes, MALLOC_CAP_SPIRAM);
  buf2 = NULL;
  lv_disp_draw_buf_init(&draw_buf, buf1, NULL, lv_buf_px);
  Serial.printf("[LVGL] draw buffer %u bytes in %s\n", (unsigned)lv_buf_bytes,
                !buf1 ? "NOWHERE (allocation failed)" : esp_ptr_external_ram(buf1) ? "PSRAM" : "internal RAM");

  /*Initialize the display*/
  lv_disp_drv_init( &disp_drv );
  /*Change the following line to your display resolution*/
  disp_drv.hor_res = LVGL_WIDTH;
  disp_drv.ver_res = LVGL_HEIGHT;
  disp_drv.flush_cb = Lvgl_Display_LCD;
  // Use smaller buffers for incremental rendering
  disp_drv.draw_buf = &draw_buf;
  disp_drv.user_data = panel_handle;
  // The 7" panel is mounted upright; "Rotate 180°" on the Device Settings page
  // flips it for upside-down mounting. LVGL rotates each draw buffer in place
  // before the flush, and flips touch points to match, so the flush and touch
  // code here stay in UI coordinates.
  // load_preferences() has run by now (see setup() in main.cpp).
  disp_drv.sw_rotate = 1;
  disp_drv.rotated = display_rotate_180 ? LV_DISP_ROT_180 : LV_DISP_ROT_NONE;
  disp_drv.direct_mode = 0;         // Disable direct mode
  disp_drv.full_refresh = 0;        // Partial refresh
  
  // Register display and optimize for responsiveness
  lv_disp_t * disp = lv_disp_drv_register( &disp_drv );
  lv_disp_set_default(disp);
  
  // NOTE: Refresh timer period is set in lv_conf.h via LV_DISP_DEF_REFR_PERIOD
  // Overriding it here can cause tearing and conflicts
  // lv_timer_t * refr_timer = _lv_disp_get_refr_timer(disp);
  // if (refr_timer != NULL) {
  //   lv_timer_set_period(refr_timer, 5); // Disabled - use lv_conf.h setting
  // }

  /*Initialize the (dummy) input device driver*/
  static lv_indev_drv_t indev_drv;
  lv_indev_drv_init( &indev_drv );
  indev_drv.type = LV_INDEV_TYPE_POINTER;
  indev_drv.read_cb = Lvgl_Touchpad_Read;
  indev_drv.gesture_min_velocity = 3;   // Lower threshold - easier to trigger
  indev_drv.gesture_limit = 30;         // Lower minimum movement distance
  lv_indev_t *indev = lv_indev_drv_register( &indev_drv );
  ESP_LOGD(TAG_LVGL, "Gesture settings: min_vel=%d limit=%d", indev_drv.gesture_min_velocity, indev_drv.gesture_limit);

  /* Create simple label */
  lv_obj_t *label = lv_label_create( lv_scr_act() );
  lv_label_set_text( label, "Hello Ardino and LVGL!");
  lv_obj_align( label, LV_ALIGN_CENTER, 0, 0 );

  const esp_timer_create_args_t lvgl_tick_timer_args = {
    .callback = &example_increase_lvgl_tick,
    .name = "lvgl_tick"
  };
  esp_timer_handle_t lvgl_tick_timer = NULL;
  esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer);
  esp_timer_start_periodic(lvgl_tick_timer, EXAMPLE_LVGL_TICK_PERIOD_MS * 1000);

  // Panel tests disabled: skipping post-LVGL display fill test
  ESP_LOGI(TAG_LVGL, "[DISPLAY-TEST] Panel tests disabled; skipping post-LVGL fill test");

}

  uint32_t get_flush_max_us() {
    return g_flush_max_us;
  }

  uint32_t get_flush_count() {
    return g_flush_count;
  }

  void reset_flush_stats() {
    g_flush_max_us = 0;
    g_flush_count = 0;
  }
void Lvgl_SetRotate180(bool on)
{
  lv_disp_rot_t rot = on ? LV_DISP_ROT_180 : LV_DISP_ROT_NONE;
  if (lv_disp_get_rotation(NULL) == rot) return;
  // Invalidates the whole screen, so the next refresh redraws it the new way up.
  lv_disp_set_rotation(NULL, rot);
  Serial.printf("[LVGL] display rotation -> %s\n", on ? "180" : "0");
}

void Lvgl_Loop(void)
{
  lv_timer_handler(); /* let the GUI do its work */
  // delay( 5 );
}
