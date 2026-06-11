/*******************************************************************************
 * scentra_hr — modul HR & SpO2 akurat untuk ScentraWatch (ESP32-S3)
 *
 * Port algoritma yang sudah dikalibrasi dari sketch esp32c3_2:
 *   - HR via AUTOKORELASI sinyal ber-bandpass (tahan noise & amplitudo)
 *   - SpO2 via algoritma Maxim (ratio-of-ratios) + EMA + median + kalibrasi
 *   - Filter bandpass 0.5-4 Hz (high-pass + low-pass EMA) -> PPG bersih
 *   - Perfusion Index + skor kualitas + gating jari
 *
 * Jalan di Wire1 (bus sensor watch) lewat library SparkFun MAX3010x.
 * Panggil scentra_hr_update() SESERING mungkin di loop (drain FIFO 25Hz).
 ******************************************************************************/
#pragma once
#include <Arduino.h>

void scentra_hr_begin();    // init MAX30102 di Wire1 (panggil setelah Wire1.begin())
bool scentra_hr_ok();       // true bila sensor terdeteksi
void scentra_hr_update();   // drain FIFO + jalankan pipeline (panggil tiap loop)

void scentra_hr_set_still(bool still);  // beritahu modul: tangan diam? (HR cuma valid saat diam)
int  scentra_hr_bpm();      // HR terbaca (0 = belum valid)
int  scentra_hr_spo2();     // SpO2 % terbaca (0 = belum valid)
bool scentra_hr_finger();   // true bila jari terdeteksi
int  scentra_hr_quality();  // skor kualitas sinyal 0..100
