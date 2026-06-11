/*******************************************************************************
 * scentra_ui.cpp  -  UI LVGL ringan untuk ScentraWatch
 *
 * Tiap layar = GAMBAR DESAIN (folder design/) sebagai latar belakang,
 * lalu ANGKA sensor hidup ditimpa di ruang kosongnya.
 * Gambar di-generate jadi array C oleh convert_images.ps1 -> scentra_images.c
 *
 * Posisi angka (offset y) gampang digeser kalau kurang pas -> lihat komentar.
 ******************************************************************************/
#include <Arduino.h>
#include <lvgl.h>
#include "scentra_ui.h"
#include "scentra_images.h"

/* ---- Palet warna teks ---------------------------------------------------- */
#define COL_WHITE    0xFFFFFF
#define COL_GRAY     0x9AA0A6
#define COL_PINK     0xF92C8B
#define COL_PURPLE   0xB06CFF
#define COL_GREEN    0x2ECC71

/* ---- State --------------------------------------------------------------- */
#define SCREEN_COUNT 5              /* 0 jam, 1 HR/SpO2, 2 suhu, 3 aktivitas, 4 GSR */

static lv_obj_t *scr_splash = NULL;
static lv_obj_t *scr[SCREEN_COUNT] = {NULL};
static int  cur = 0;
static bool in_splash = true;
static uint32_t anim_until = 0;   /* sampai kapan animasi geser berlangsung (ms) */

/* Label yang nilainya berubah */
static lv_obj_t *lbl_time = NULL, *lbl_date = NULL, *lbl_ble = NULL, *lbl_batt = NULL;
static lv_obj_t *lbl_hr = NULL,   *lbl_spo2 = NULL;
static lv_obj_t *lbl_temp = NULL, *lbl_amb = NULL;
static lv_obj_t *lbl_act = NULL,  *lbl_stress = NULL, *lbl_gsr = NULL;
static lv_obj_t *lbl_gsr2 = NULL, *lbl_stress2 = NULL;   /* layar GSR khusus */

/* ---- Helper -------------------------------------------------------------- */
static lv_obj_t *make_screen_with_bg(const lv_img_dsc_t *bg) {
    lv_obj_t *s = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_border_width(s, 0, 0);
    lv_obj_set_style_pad_all(s, 0, 0);
    if (bg) {
        lv_obj_t *img = lv_img_create(s);
        lv_img_set_src(img, bg);
        lv_obj_center(img);
    }
    return s;
}

static lv_obj_t *mklabel(lv_obj_t *parent, const lv_font_t *font,
                         uint32_t color, const char *txt, int dy) {
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(l, txt);
    lv_obj_align(l, LV_ALIGN_CENTER, 0, dy);
    return l;
}

/* ---- Pembuat tiap layar (angka ditimpa di atas gambar) ------------------- */
static void build_splash(void) {
    scr_splash = make_screen_with_bg(&img_splash);   /* logo Scentra */
}

static void build_clock(void) {
    scr[0] = make_screen_with_bg(&img_face_clock);
    lbl_batt = mklabel(scr[0], &lv_font_montserrat_16, COL_GRAY,  LV_SYMBOL_BATTERY_FULL " --%", -50);
    lbl_time = mklabel(scr[0], &lv_font_montserrat_44, COL_WHITE, "00:00", -18);
    lbl_date = mklabel(scr[0], &lv_font_montserrat_16, COL_GRAY,  "Senin", 18);
    lbl_ble  = mklabel(scr[0], &lv_font_montserrat_16, COL_GRAY,  LV_SYMBOL_BLUETOOTH, 46);
}

static void build_hr(void) {
    scr[1] = make_screen_with_bg(&img_face_hr);
    /* angka HR di gap bawah "BPM", angka SpO2 di gap antara garis tengah & teks "SpO2"
       (offset gampang digeser kalau masih kurang pas) */
    lbl_hr   = mklabel(scr[1], &lv_font_montserrat_28, COL_WHITE,  "--",       -16);
    /* angka SpO2 di bawah ikon droplet, font dikecilin biar ada jarak & ga nabrak */
    lbl_spo2 = mklabel(scr[1], &lv_font_montserrat_20, COL_PURPLE, "--%",       90);
}

static void build_temp(void) {
    scr[2] = make_screen_with_bg(&img_face_temp);
    lbl_temp = mklabel(scr[2], &lv_font_montserrat_40, COL_WHITE,  "--.-",      -2);
    lbl_amb  = mklabel(scr[2], &lv_font_montserrat_14, COL_GRAY,   "Ruang --.- C", 56);
}

static void build_activity(void) {
    scr[3] = make_screen_with_bg(&img_face_activity);
    // Cuma status aktivitas (DIAM/JALAN/LARI). Stress & GSR DIHAPUS dari halaman ini.
    lbl_act = mklabel(scr[3], &lv_font_montserrat_30, COL_WHITE, "DIAM", 8);
    /* lbl_stress & lbl_gsr sengaja tidak dibuat -> tetap NULL, setter aman (null-check) */
}

/* Layar GSR khusus: angka GSR besar di tengah, stres kecil di bawahnya.
   (offset y gampang digeser kalau kurang pas dgn gambar face_gsr.png) */
static void build_gsr(void) {
    scr[4] = make_screen_with_bg(&img_face_gsr);
    lbl_gsr2    = mklabel(scr[4], &lv_font_montserrat_44, COL_WHITE,  "--%",       2);
    lbl_stress2 = mklabel(scr[4], &lv_font_montserrat_16, COL_PURPLE, "Stres --%", 44);
}

/* ---- API ----------------------------------------------------------------- */
void scentra_ui_init(void) {
    build_splash();
    build_clock();
    build_hr();
    build_temp();
    build_activity();
    build_gsr();
    cur = 0;
    in_splash = true;
    lv_scr_load(scr_splash);
}

bool scentra_is_splash(void) { return in_splash; }

void scentra_finish_splash(void) {
    if (!in_splash) return;
    in_splash = false;
    cur = 0;
    anim_until = millis() + 430;
    lv_scr_load_anim(scr[0], LV_SCR_LOAD_ANIM_FADE_ON, 400, 0, false);
}

/* true selama animasi geser/splash berlangsung (dipakai loop utk skip kerja berat) */
bool scentra_is_animating(void) { return (int32_t)(anim_until - millis()) > 0; }

int scentra_screen_count(void) { return SCREEN_COUNT; }

void scentra_goto(int index) {
    if (in_splash) return;
    if (index < 0) index = 0;
    if (index >= SCREEN_COUNT) index = SCREEN_COUNT - 1;
    if (index == cur) return;
    lv_scr_load_anim_t dir = (index > cur) ? LV_SCR_LOAD_ANIM_MOVE_LEFT
                                           : LV_SCR_LOAD_ANIM_MOVE_RIGHT;
    cur = index;
    anim_until = millis() + 220;
    lv_scr_load_anim(scr[index], dir, 200, 0, false);
}

/* ---- Setter nilai -------------------------------------------------------- */
void scentra_set_time(int h, int m) {
    if (!lbl_time) return;
    char b[6];
    snprintf(b, sizeof(b), "%02d:%02d", h, m);
    lv_label_set_text(lbl_time, b);
}

void scentra_set_date(const char *txt) {
    if (lbl_date && txt) lv_label_set_text(lbl_date, txt);
}

void scentra_set_hr(int hr, bool finger) {
    if (!lbl_hr) return;
    char b[8];
    if (finger && hr > 0) snprintf(b, sizeof(b), "%d", hr);
    else                  snprintf(b, sizeof(b), "--");
    lv_label_set_text(lbl_hr, b);
}

void scentra_set_spo2(int spo2, bool finger) {
    if (!lbl_spo2) return;
    char b[8];
    if (finger && spo2 > 0) snprintf(b, sizeof(b), "%d%%", spo2);
    else                    snprintf(b, sizeof(b), "--%%");
    lv_label_set_text(lbl_spo2, b);
}

void scentra_set_temp(float body, float ambient) {
    if (lbl_temp) {
        char b[10];
        if (body > -100 && body < 150) snprintf(b, sizeof(b), "%.1f", body);
        else                           snprintf(b, sizeof(b), "--.-");
        lv_label_set_text(lbl_temp, b);
    }
    if (lbl_amb) {
        char b[18];
        if (ambient > -100 && ambient < 150) snprintf(b, sizeof(b), "Ruang %.1f C", ambient);
        else                                  snprintf(b, sizeof(b), "Ruang --.- C");
        lv_label_set_text(lbl_amb, b);
    }
}

void scentra_set_activity(const char *status) {
    if (lbl_act && status) lv_label_set_text(lbl_act, status);
}

void scentra_set_stress(int level) {
    if (level < 0) level = 0; if (level > 100) level = 100;
    char b[14];
    if (level > 0) snprintf(b, sizeof(b), "Stres %d%%", level);
    else           snprintf(b, sizeof(b), "Stres --%%");
    if (lbl_stress)  lv_label_set_text(lbl_stress, b);
    if (lbl_stress2) lv_label_set_text(lbl_stress2, b);
}

void scentra_set_battery(int percent) {
    if (!lbl_batt) return;
    if (percent < 0)   percent = 0;
    if (percent > 100) percent = 100;
    const char *icon;
    if      (percent >= 80) icon = LV_SYMBOL_BATTERY_FULL;
    else if (percent >= 55) icon = LV_SYMBOL_BATTERY_3;
    else if (percent >= 30) icon = LV_SYMBOL_BATTERY_2;
    else if (percent >= 10) icon = LV_SYMBOL_BATTERY_1;
    else                    icon = LV_SYMBOL_BATTERY_EMPTY;
    char b[16];
    snprintf(b, sizeof(b), "%s %d%%", icon, percent);
    lv_label_set_text(lbl_batt, b);
    /* warna: hijau kalau penuh, merah kalau lemah */
    lv_obj_set_style_text_color(lbl_batt,
        lv_color_hex(percent <= 15 ? 0xFF4D4D : (percent <= 35 ? 0xFFC04D : 0x9AA0A6)), 0);
}

void scentra_set_gsr(int percent) {
    if (percent < 0)   percent = 0;
    if (percent > 100) percent = 100;
    char b[16];
    snprintf(b, sizeof(b), "GSR %d%%", percent);
    if (lbl_gsr) lv_label_set_text(lbl_gsr, b);
    /* layar GSR khusus: angka besar tanpa kata "GSR" (sudah ada di gambar) */
    if (lbl_gsr2) {
        char b2[8];
        snprintf(b2, sizeof(b2), "%d%%", percent);
        lv_label_set_text(lbl_gsr2, b2);
    }
}

void scentra_set_ble(bool connected, bool advertising) {
    if (!lbl_ble) return;
    if (connected) {
        lv_label_set_text(lbl_ble, LV_SYMBOL_BLUETOOTH " OK");
        lv_obj_set_style_text_color(lbl_ble, lv_color_hex(COL_GREEN), 0);
    } else if (advertising) {
        lv_label_set_text(lbl_ble, LV_SYMBOL_BLUETOOTH);
        lv_obj_set_style_text_color(lbl_ble, lv_color_hex(COL_PINK), 0);
    } else {
        lv_label_set_text(lbl_ble, LV_SYMBOL_BLUETOOTH);
        lv_obj_set_style_text_color(lbl_ble, lv_color_hex(COL_GRAY), 0);
    }
}
