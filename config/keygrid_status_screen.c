/*
 * keygrid_status_screen.c
 *
 * ZMK status screen for the nice!view (160x68 Sharp memory LCD), landscape.
 * Draws a 4 x 12 logical key grid with a central profile well and two 2u
 * spacebars on the bottom row:
 *   - released key -> 50 % dither (pattern in keygrid_dither(), i/y based)
 *   - pressed key  -> solid
 *
 * Key state comes from raw zmk_position_state_changed events, i.e. physical
 * key positions. Layers, &mo/&lt/&mt, etc. do not matter: every keydown and
 * keyup on a position is mirrored on the display.
 *
 * Target: ZMK main (Zephyr 4.1 / LVGL 9).
 * SPDX-License-Identifier: MIT
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include <lvgl.h>

#include <zmk/display.h>
#include <zmk/display/status_screen.h>
#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/wpm_state_changed.h>
#include <zmk/wpm.h>

#if IS_ENABLED(CONFIG_ZMK_BLE)
#include <zmk/ble.h>
#include <zmk/events/ble_active_profile_changed.h>
#endif

/* ------------------------------------------------------------------------ */
/* Options                                                                   */
/* ------------------------------------------------------------------------ */

/* 0 = dark keys on light background (stock nice!view look)
 * 1 = light keys on dark background
 * Driven by CONFIG_ZMK_KEYGRID_INVERTED; replace with 0/1 to hardcode. */
#define KEYGRID_INVERTED IS_ENABLED(CONFIG_ZMK_KEYGRID_INVERTED)

/* 1 = reverse landscape (image rotated 180 degrees), 0 = normal landscape.
 * Driven by CONFIG_ZMK_KEYGRID_ROTATE_180; replace with 0/1 to hardcode. */
#define KEYGRID_ROTATE_180 IS_ENABLED(CONFIG_ZMK_KEYGRID_ROTATE_180)

#define KEYGRID_ROWS 4
#define KEYGRID_COLS 12
#define KEYGRID_KEY_SIZE 8  /* px, keys are square                         */
#define KEYGRID_KEY_GAP 3   /* px between neighbouring keys (2 or 3)       */
/* Central profile well: two key pitches wide, between the two 6-key halves. */
#define KEYGRID_CENTER_GAP (2 * KEYGRID_KEY_SIZE + KEYGRID_KEY_GAP)
#define KEYGRID_RELEASE_HOLD_MS 250
#define WPM_HISTORY_LEN 40
#define WPM_SAMPLE_MS 1000
#define WPM_GRAPH_X 42
#define WPM_GRAPH_Y 57
#define WPM_GRAPH_H 9
#define WPM_GRAPH_W (DISP_W - GRID_X - WPM_GRAPH_X) /* match keyboard right margin */
#define WPM_LABEL_X 2
#define WPM_LABEL_Y 56
#define WPM_LABEL_SCALE 1

/* Bottom row, from left to right:
 *   K K K K L [2u spacebar] [2u spacebar] L K K K K
 * The layer keys remain independent physical keys (columns 4 and 7).
 * Each spacebar has exactly one physical position (columns 5 and 6) and
 * extends inward across the central well. */
#define KEYGRID_LEFT_SPACEBAR_COL 5
#define KEYGRID_RIGHT_SPACEBAR_COL 6
#define KEYGRID_LEFT_LAYER_COL 4
#define KEYGRID_RIGHT_LAYER_COL 7

/* ------------------------------------------------------------------------ */
/* Geometry                                                                  */
/* ------------------------------------------------------------------------ */

#define DISP_W 160
#define DISP_H 68

#define KEYGRID_CELLS (KEYGRID_ROWS * KEYGRID_COLS)
#define KEY_PITCH (KEYGRID_KEY_SIZE + KEYGRID_KEY_GAP)

#define GRID_W                                                                                     \
    (KEYGRID_COLS * KEYGRID_KEY_SIZE + (KEYGRID_COLS - 1) * KEYGRID_KEY_GAP + KEYGRID_CENTER_GAP)
#define GRID_H (KEYGRID_ROWS * KEYGRID_KEY_SIZE + (KEYGRID_ROWS - 1) * KEYGRID_KEY_GAP)

/* Centered on the panel */
#define GRID_X ((DISP_W - GRID_W) / 2)
#define GRID_Y 3 /* reserve the bottom 12 px for WPM */

BUILD_ASSERT(GRID_W <= DISP_W && GRID_H <= DISP_H, "key grid does not fit on the nice!view");
BUILD_ASSERT(KEYGRID_CELLS <= 64, "pressed state is kept in a 64-bit mask");

/* ------------------------------------------------------------------------ */
/* Key position -> grid cell                                                 */
/* ------------------------------------------------------------------------ */

/*
 * Index = ZMK key position (the order of bindings in your keymap / matrix
 * transform). Value = grid cell (row * KEYGRID_COLS + col), or -1 to ignore.
 * Positions past the end of the table are ignored.
 * Default: row-major 4x12 physical position map. Bottom-row columns 4 and 7
 * are independent layer keys; columns 5 and 6 are the two spacebar positions.
 */
static const int8_t keygrid_position_map[] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, /* row 0 */
    12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, /* row 1 */
    24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, /* row 2 */
    36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, /* row 3 */
};

static int position_to_cell(uint32_t position) {
    if (position >= ARRAY_SIZE(keygrid_position_map)) {
        return -1;
    }
    int cell = keygrid_position_map[position];
    return (cell >= 0 && cell < KEYGRID_CELLS) ? cell : -1;
}

/* ------------------------------------------------------------------------ */
/* Dithering                                                                 */
/* ------------------------------------------------------------------------ */

/*
 * Pattern for a RELEASED key. Called once per pixel of the key:
 *   i = x inside the key, 0 .. KEYGRID_KEY_SIZE-1 (left -> right)
 *   y = y inside the key, 0 .. KEYGRID_KEY_SIZE-1 (top  -> bottom)
 * Coordinates are as you see them (rotation is applied afterwards).
 * Return true to draw ink on that pixel.
 *
 * Alternatives:
 *   ((i + y) & 1) == 0                      50 % checkerboard (default)
 *   (i & 1) == 0                            50 % vertical lines
 *   (y & 1) == 0                            50 % horizontal lines
 *   ((i | y) & 1) == 0                      25 % dots
 *   ((i + y) % 3) == 0                      33 % diagonals
 *   i == 0 || y == 0 ||
 *   i == KEYGRID_KEY_SIZE - 1 ||
 *   y == KEYGRID_KEY_SIZE - 1               outline only
 */
static bool keygrid_dither(int i, int y) { return ((i + y) & 1) == 0; }

/* ------------------------------------------------------------------------ */
/* Pixel buffer (L8 canvas, same format the stock nice!view widget uses)     */
/* ------------------------------------------------------------------------ */

#define CANVAS_CF LV_COLOR_FORMAT_L8
#define CANVAS_BUF_SIZE                                                                            \
    LV_CANVAS_BUF_SIZE(DISP_W, DISP_H, LV_COLOR_FORMAT_GET_BPP(CANVAS_CF), LV_DRAW_BUF_STRIDE_ALIGN)

/* L8: 0x00 = black, 0xFF = white */
#define LUM_INK (KEYGRID_INVERTED ? 0xFF : 0x00)
#define LUM_PAPER (KEYGRID_INVERTED ? 0x00 : 0xFF)

static uint8_t keygrid_canvas_buf[CANVAS_BUF_SIZE];

/* Display thread only */
static lv_obj_t *keygrid_canvas;
static uint8_t *px_data;
static uint32_t px_stride;
static uint64_t drawn_cells;
static uint8_t wpm_history[WPM_HISTORY_LEN];
static uint8_t wpm_history_head;
static uint8_t current_wpm;
static int64_t last_wpm_sample;
static int64_t released_at[KEYGRID_CELLS];
static struct k_spinlock release_lock;

/* Written from event context, read from display thread */
static ATOMIC_DEFINE(pressed_cells, KEYGRID_CELLS);

static inline void put_px(int x, int y, bool ink) {
    if (x < 0 || y < 0 || x >= DISP_W || y >= DISP_H) {
        return;
    }
    if (KEYGRID_ROTATE_180) {
        x = DISP_W - 1 - x;
        y = DISP_H - 1 - y;
    }
    px_data[(uint32_t)y * px_stride + (uint32_t)x] = ink ? LUM_INK : LUM_PAPER;
}

static inline int key_x(int col) {
    return GRID_X + col * KEY_PITCH + (col >= KEYGRID_COLS / 2 ? KEYGRID_CENTER_GAP : 0);
}

static inline int key_y(int row) { return GRID_Y + row * KEY_PITCH; }

static void draw_key_rect(int x0, int y0, int width, bool pressed) {
    for (int y = 0; y < KEYGRID_KEY_SIZE; y++) {
        for (int i = 0; i < width; i++) {
            bool ink = pressed ? true : keygrid_dither(i, y);
            put_px(x0 + i, y0 + y, ink);
        }
    }
}

static bool spacebar_pressed(uint64_t cells, int col) {
    const int cell = (KEYGRID_ROWS - 1) * KEYGRID_COLS + col;
    return (cells & BIT64(cell)) != 0;
}

static int spacebar_x(int col) {
    /* Center the two 2u bars as a pair, leaving one normal key gap between them. */
    const int bar_width = 2 * KEYGRID_KEY_SIZE + KEYGRID_KEY_GAP;
    const int pair_width = 2 * bar_width + KEYGRID_KEY_GAP;
    const int center_x = (key_x(KEYGRID_LEFT_SPACEBAR_COL) +
                          key_x(KEYGRID_RIGHT_SPACEBAR_COL) + KEYGRID_KEY_SIZE) / 2;
    const int pair_x = center_x - pair_width / 2;
    return col == KEYGRID_RIGHT_SPACEBAR_COL ? pair_x + bar_width + KEYGRID_KEY_GAP : pair_x;
}

static void draw_spacebar(int col, bool pressed) {
    const int width = 2 * KEYGRID_KEY_SIZE + KEYGRID_KEY_GAP;
    draw_key_rect(spacebar_x(col), key_y(KEYGRID_ROWS - 1), width, pressed);
}

/* Compact 5x7 bitmap numerals, drawn directly into the L8 canvas. */
static const uint8_t profile_digits[10][7] = {
    {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}, /* 0 */
    {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}, /* 1 */
    {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}, /* 2 */
    {0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E}, /* 3 */
    {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}, /* 4 */
    {0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E}, /* 5 */
    {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E}, /* 6 */
    {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}, /* 7 */
    {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}, /* 8 */
    {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E}, /* 9 */
};

static void draw_profile(void) {
    /* Erase the well first so disconnects also remove the status underline. */
    const int well_x = key_x(KEYGRID_COLS / 2 - 1) + KEYGRID_KEY_SIZE;
    const int well_right = key_x(KEYGRID_COLS / 2) - 1;
    const int well_y = key_y(0);
    const int well_bottom = key_y(KEYGRID_ROWS - 2) + KEYGRID_KEY_SIZE - 1;
    for (int y = well_y; y <= well_bottom; y++) {
        for (int x = well_x; x <= well_right; x++) {
            put_px(x, y, false);
        }
    }

#if IS_ENABLED(CONFIG_ZMK_BLE)
    const unsigned int profile = (unsigned int)zmk_ble_active_profile_index() + 1U;
    const bool connected = zmk_ble_active_profile_is_connected();
#else
    const unsigned int profile = 1U;
    const bool connected = false;
#endif
    const int center_x = GRID_X + (GRID_W / 2);
    const int glyph_scale = 3;
    const int glyph_w = 5 * glyph_scale;
    const int glyph_h = 7 * glyph_scale;
    const int glyph_x = center_x - glyph_w / 2;
    const int glyph_y = well_y + (well_bottom - well_y + 1 - glyph_h - 5) / 2;
    const unsigned int digit = profile % 10U;

    for (int y = 0; y < 7; y++) {
        for (int x = 0; x < 5; x++) {
            if (profile_digits[digit][y] & (1U << (4 - x))) {
                for (int dy = 0; dy < glyph_scale; dy++) {
                    for (int dx = 0; dx < glyph_scale; dx++) {
                        put_px(glyph_x + x * glyph_scale + dx,
                               glyph_y + y * glyph_scale + dy, true);
                    }
                }
            }
        }
    }

    if (connected) {
        const int line_y = glyph_y + glyph_h + 3;
        for (int y = 0; y < 2; y++) {
            for (int x = center_x - 8; x <= center_x + 7; x++) {
                put_px(x, line_y + y, true);
            }
        }
    }
}

static void draw_key(int cell, bool pressed) {
    const int row = cell / KEYGRID_COLS;
    const int col = cell % KEYGRID_COLS;

    if (row == KEYGRID_ROWS - 1 &&
        (col == KEYGRID_LEFT_SPACEBAR_COL || col == KEYGRID_RIGHT_SPACEBAR_COL)) {
        return; /* each spacebar is drawn separately across two visual units */
    }

    draw_key_rect(key_x(col), key_y(row), KEYGRID_KEY_SIZE, pressed);
}

/* Invalidate only the key's rectangle so the LCD refreshes just those lines */
static void invalidate_key(int cell) {
    int x1 = key_x(cell % KEYGRID_COLS);
    int y1 = key_y(cell / KEYGRID_COLS);
    int x2 = x1 + KEYGRID_KEY_SIZE - 1;
    int y2 = y1 + KEYGRID_KEY_SIZE - 1;

    if (KEYGRID_ROTATE_180) {
        int tx = x1, ty = y1;
        x1 = DISP_W - 1 - x2;
        x2 = DISP_W - 1 - tx;
        y1 = DISP_H - 1 - y2;
        y2 = DISP_H - 1 - ty;
    }

    lv_area_t obj;
    lv_obj_get_coords(keygrid_canvas, &obj);
    lv_area_t area = {obj.x1 + x1, obj.y1 + y1, obj.x1 + x2, obj.y1 + y2};
    lv_obj_invalidate_area(keygrid_canvas, &area);
}

static uint64_t pressed_snapshot(void) {
    uint64_t mask = 0;
    const int64_t now = k_uptime_get();
    k_spinlock_key_t key = k_spin_lock(&release_lock);
    for (int c = 0; c < KEYGRID_CELLS; c++) {
        if (atomic_test_bit(pressed_cells, c) ||
            (released_at[c] != 0 && now - released_at[c] < KEYGRID_RELEASE_HOLD_MS)) {
            mask |= BIT64(c);
        }
    }
    k_spin_unlock(&release_lock, key);
    return mask;
}

/* Tiny 3x5 digits for the bottom-left live WPM readout. */
static const uint8_t small_digits[10][5] = {
    {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},
    {7,4,7,1,7},{7,4,7,5,7},{7,1,1,1,1},{7,5,7,5,7},{7,5,7,1,7}
};

static void draw_wpm(void) {
    /* Clear the complete footer so old bars/digits never remain behind. */
    for (int y = 54; y < DISP_H; y++) {
        for (int x = 0; x < DISP_W; x++) put_px(x, y, false);
    }
    unsigned int value = current_wpm;
    if (value > 999U) value = 999U;
    char digits[4];
    int count = 0;
    do { digits[count++] = (char)('0' + (value % 10U)); value /= 10U; } while (value && count < 3);
    int x = WPM_LABEL_X;
    for (int n = count - 1; n >= 0; n--) {
        const uint8_t *glyph = small_digits[digits[n] - '0'];
        for (int gy = 0; gy < 5; gy++) for (int gx = 0; gx < 3; gx++)
            if (glyph[gy] & (1U << (2 - gx))) put_px(x + gx, WPM_LABEL_Y + gy, true);
        x += 4;
    }
    /* Small WPM marker, separated from the numeric value. */
    put_px(x + 1, WPM_LABEL_Y + 1, true);
    put_px(x, WPM_LABEL_Y + 3, true); put_px(x + 1, WPM_LABEL_Y + 3, true);
    put_px(x + 2, WPM_LABEL_Y + 3, true);

    /* Full-width scrolling one-second history graph, from after the label to edge. */
    const int base_y = WPM_GRAPH_Y + WPM_GRAPH_H - 1;
    for (int i = 0; i < WPM_HISTORY_LEN; i++) {
        int hx = WPM_GRAPH_X + (i * WPM_GRAPH_W) / WPM_HISTORY_LEN;
        int next_x = WPM_GRAPH_X + ((i + 1) * WPM_GRAPH_W) / WPM_HISTORY_LEN;
        int bar_w = MAX(1, next_x - hx - 1);
        unsigned int sample = wpm_history[(wpm_history_head + i) % WPM_HISTORY_LEN];
        int bar_h = (int)((sample > 80U ? 80U : sample) * WPM_GRAPH_H / 80U);
        if (bar_h == 0 && sample > 0) bar_h = 1;
        for (int bx = hx; bx < hx + bar_w && bx < DISP_W; bx++)
            for (int by = 0; by < bar_h; by++) put_px(bx, base_y - by, true);
    }
}

static void draw_all(uint64_t cells) {
    for (int y = 0; y < DISP_H; y++) {
        memset(px_data + (uint32_t)y * px_stride, LUM_PAPER, DISP_W);
    }
    for (int c = 0; c < KEYGRID_CELLS; c++) {
        draw_key(c, (cells & BIT64(c)) != 0);
    }
    draw_spacebar(KEYGRID_LEFT_SPACEBAR_COL,
                  spacebar_pressed(cells, KEYGRID_LEFT_SPACEBAR_COL));
    draw_spacebar(KEYGRID_RIGHT_SPACEBAR_COL,
                  spacebar_pressed(cells, KEYGRID_RIGHT_SPACEBAR_COL));
    draw_profile();
    draw_wpm();
    lv_obj_invalidate(keygrid_canvas);
}

/* ------------------------------------------------------------------------ */
/* Display-thread update                                                     */
/* ------------------------------------------------------------------------ */

static void keygrid_update_work_cb(struct k_work *work) {
    ARG_UNUSED(work);

    if (keygrid_canvas == NULL) {
        return;
    }

    const uint64_t now = pressed_snapshot();
    const uint64_t changed = now ^ drawn_cells;

    bool redraw_left_spacebar = false;
    bool redraw_right_spacebar = false;
    for (int c = 0; c < KEYGRID_CELLS; c++) {
        if (changed & BIT64(c)) {
            const int row = c / KEYGRID_COLS;
            const int col = c % KEYGRID_COLS;
            if (row == KEYGRID_ROWS - 1 && col == KEYGRID_LEFT_SPACEBAR_COL) {
                redraw_left_spacebar = true;
            } else if (row == KEYGRID_ROWS - 1 && col == KEYGRID_RIGHT_SPACEBAR_COL) {
                redraw_right_spacebar = true;
            } else {
                draw_key(c, (now & BIT64(c)) != 0);
                invalidate_key(c);
            }
        }
    }
    if (redraw_left_spacebar) {
        draw_spacebar(KEYGRID_LEFT_SPACEBAR_COL,
                      spacebar_pressed(now, KEYGRID_LEFT_SPACEBAR_COL));
    }
    if (redraw_right_spacebar) {
        draw_spacebar(KEYGRID_RIGHT_SPACEBAR_COL,
                      spacebar_pressed(now, KEYGRID_RIGHT_SPACEBAR_COL));
    }
    if (redraw_left_spacebar || redraw_right_spacebar) {
        lv_obj_invalidate(keygrid_canvas);
    }
    draw_profile();
    const int64_t now_ms = k_uptime_get();
    if (now_ms - last_wpm_sample >= WPM_SAMPLE_MS) {
        wpm_history[wpm_history_head] = current_wpm;
        wpm_history_head = (wpm_history_head + 1) % WPM_HISTORY_LEN;
        last_wpm_sample = now_ms;
    }
    draw_wpm();
    lv_obj_invalidate(keygrid_canvas);
    drawn_cells = now;
}

/* Forward declaration: the work item is defined below with K_WORK_DELAYABLE_DEFINE. */
extern struct k_work_delayable keygrid_refresh_work;

static void keygrid_refresh_work_cb(struct k_work *work) {
    ARG_UNUSED(work);
    if (keygrid_canvas != NULL) {
        keygrid_update_work_cb(NULL);
        k_work_reschedule_for_queue(zmk_display_work_q(), &keygrid_refresh_work,
                                    K_MSEC(50));
    }
}

K_WORK_DEFINE(keygrid_update_work, keygrid_update_work_cb);
K_WORK_DELAYABLE_DEFINE(keygrid_refresh_work, keygrid_refresh_work_cb);

#if IS_ENABLED(CONFIG_ZMK_BLE)
static int keygrid_ble_profile_listener(const zmk_event_t *eh) {
    ARG_UNUSED(eh);
    if (zmk_display_is_initialized()) {
        k_work_submit_to_queue(zmk_display_work_q(), &keygrid_update_work);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(keygrid_ble_profile, keygrid_ble_profile_listener);
ZMK_SUBSCRIPTION(keygrid_ble_profile, zmk_ble_active_profile_changed);
#endif

/* ------------------------------------------------------------------------ */
/* Event listener: raw key positions, independent of layers/behaviors        */
/* ------------------------------------------------------------------------ */

static int keygrid_position_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);
    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    const int cell = position_to_cell(ev->position);
    if (cell >= 0) {
        if (ev->state) {
            atomic_set_bit(pressed_cells, cell);
        } else {
            atomic_clear_bit(pressed_cells, cell);
            k_spinlock_key_t key = k_spin_lock(&release_lock);
            released_at[cell] = k_uptime_get();
            k_spin_unlock(&release_lock, key);
        }

        if (zmk_display_is_initialized()) {
            k_work_submit_to_queue(zmk_display_work_q(), &keygrid_update_work);
            k_work_reschedule_for_queue(zmk_display_work_q(), &keygrid_refresh_work,
                                        K_MSEC(50));
        }
    }

    /* Never consume the event - the keymap still has to see it */
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(keygrid, keygrid_position_listener);
ZMK_SUBSCRIPTION(keygrid, zmk_position_state_changed);

static int keygrid_wpm_listener(const zmk_event_t *eh) {
    ARG_UNUSED(eh);
    current_wpm = zmk_wpm_get_state();
    if (zmk_display_is_initialized()) {
        k_work_submit_to_queue(zmk_display_work_q(), &keygrid_update_work);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(keygrid_wpm, keygrid_wpm_listener);
ZMK_SUBSCRIPTION(keygrid_wpm, zmk_wpm_state_changed);

/* ------------------------------------------------------------------------ */
/* Screen entry point (called by ZMK on the display work queue)              */
/* ------------------------------------------------------------------------ */

lv_obj_t *zmk_display_status_screen(void) {
    lv_obj_t *screen = lv_obj_create(NULL);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_pad_all(screen, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(screen, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(screen, KEYGRID_INVERTED ? lv_color_black() : lv_color_white(),
                              LV_PART_MAIN);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_PART_MAIN);

    keygrid_canvas = lv_canvas_create(screen);
    lv_canvas_set_buffer(keygrid_canvas, keygrid_canvas_buf, DISP_W, DISP_H, CANVAS_CF);
    lv_obj_set_pos(keygrid_canvas, 0, 0);

    /* Use LVGL's (possibly aligned) data pointer and stride */
    lv_draw_buf_t *db = lv_canvas_get_draw_buf(keygrid_canvas);
    px_data = db->data;
    px_stride = db->header.stride;

    drawn_cells = pressed_snapshot();
    current_wpm = zmk_wpm_get_state();
    last_wpm_sample = k_uptime_get();
    draw_all(drawn_cells);
    k_work_reschedule_for_queue(zmk_display_work_q(), &keygrid_refresh_work,
                                K_MSEC(WPM_SAMPLE_MS));

    return screen;
}
