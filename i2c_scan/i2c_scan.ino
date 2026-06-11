/*
 * AUTO I2C Pin Scanner untuk ESP32-C3 (Waveshare)
 * Mencoba banyak kombinasi pin SDA/SCL dan melaporkan mana yang
 * menemukan device I2C. Output lewat USB Serial (115200).
 */
#include <Wire.h>

// Pin kandidat yang aman dipakai I2C di ESP32-C3 Waveshare.
// (Hindari 18/19 = USB D-/D+, dan 20/21 = UART0)
int pins[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
const int N = sizeof(pins) / sizeof(pins[0]);

void scanPair(int sda, int scl) {
  Wire.end();
  Wire.begin(sda, scl);
  delay(20);
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(">>> KETEMU! SDA=GPIO");
      Serial.print(sda);
      Serial.print(", SCL=GPIO");
      Serial.print(scl);
      Serial.print("  -> device di 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
}

void loop() {
  Serial.println();
  Serial.println("=== AUTO I2C Pin Scanner ESP32-C3 (loop) ===");
  Serial.println("Mencoba semua kombinasi pin...");

  for (int i = 0; i < N; i++) {
    for (int j = 0; j < N; j++) {
      if (i == j) continue;
      scanPair(pins[i], pins[j]);
    }
  }
  Serial.println("=== Selesai 1 putaran. (KETEMU 0x3C=OLED, 0x57=MAX30102) ===");
  delay(3000);
}
