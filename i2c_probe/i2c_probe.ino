/*
 * Diagnostik fokus bus I2C di SDA=8 / SCL=9.
 * Scan cepat 0x01..0x7F, cek khusus OLED(0x3C) & MAX30102(0x57).
 * Ulang tiap 2 detik. Output USB Serial 115200.
 */
#include <Wire.h>
#define I2C_SDA 8
#define I2C_SCL 9

void scanOnce(uint32_t hz) {
  Wire.end();
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(hz);
  Wire.setTimeOut(50);
  delay(20);
  Serial.printf("--- scan @ %lu Hz ---\n", (unsigned long)hz);
  int n = 0;
  for (byte a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    byte e = Wire.endTransmission();
    if (e == 0) {
      Serial.printf("  device 0x%02X %s%s\n", a,
        a == 0x3C ? "(OLED)" : "", a == 0x57 ? "(MAX30102)" : "");
      n++;
    }
  }
  Serial.printf("  total device: %d\n", n);
}

// Coba banyak pasangan pin; laporkan yang menemukan device (terutama 0x3C/0x57).
int sdaList[] = {8,9,6,7,4,5,2,3,10,0,1};
int sclList[] = {9,8,7,6,5,4,3,2,8,10,0};

void tryPair(int sda, int scl) {
  Wire.end();
  Wire.begin(sda, scl);
  Wire.setClock(100000);
  Wire.setTimeOut(30);
  delay(15);
  int found = 0; int addrs[8];
  for (byte a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { if (found < 8) addrs[found] = a; found++; }
  }
  if (found > 0 && found < 10) {   // >=10 = bus floating (semua ACK) -> abaikan
    Serial.printf("SDA=%d SCL=%d -> %d device:", sda, scl, found);
    for (int i = 0; i < found && i < 8; i++)
      Serial.printf(" 0x%02X%s%s", addrs[i],
        addrs[i]==0x3C?"(OLED)":"", addrs[i]==0x57?"(MAX)":"");
    Serial.println();
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== I2C PROBE multi-pin ===");
}

void loop() {
  Serial.println("--- putaran ---");
  for (int i = 0; i < (int)(sizeof(sdaList)/sizeof(int)); i++)
    tryPair(sdaList[i], sclList[i]);
  Serial.println("(selesai; kalau kosong = jalur data SDA/SCL tidak nyambung)");
  delay(2500);
}
