/*******************************************************************************
 * scentra_ui.h  -  UI LVGL ringan untuk ScentraWatch (pengganti EEZ Studio)
 * Layar bulat GC9A01 240x240. Splash -> Jam -> geser antar layar sensor.
 ******************************************************************************/
#ifndef SCENTRA_UI_H
#define SCENTRA_UI_H

#ifdef __cplusplus
extern "C" {
#endif

/* Bangun semua layar lalu tampilkan splash (logo). Panggil sekali di setup(). */
void scentra_ui_init(void);

/* Splash */
bool scentra_is_splash(void);
void scentra_finish_splash(void);   /* pindah dari splash ke layar jam */

/* Navigasi layar (0 = jam, dst) */
int  scentra_screen_count(void);
void scentra_goto(int index);
bool scentra_is_animating(void);   /* true selama animasi geser (loop skip kerja berat) */

/* Update nilai dari sensor (dipanggil dari loop) */
void scentra_set_time(int h, int m);
void scentra_set_date(const char *txt);
void scentra_set_hr(int hr, bool finger);
void scentra_set_spo2(int spo2, bool finger);
void scentra_set_temp(float body, float ambient);
void scentra_set_activity(const char *status);
void scentra_set_stress(int level);
void scentra_set_ble(bool connected, bool advertising);
void scentra_set_battery(int percent);   /* % baterai di layar jam */
void scentra_set_gsr(int percent);       /* % GSR di layar aktivitas */

#ifdef __cplusplus
}
#endif
#endif /* SCENTRA_UI_H */
