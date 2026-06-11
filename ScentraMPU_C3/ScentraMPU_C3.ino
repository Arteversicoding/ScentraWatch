/*******************************************************************************
 * ScentraMPU_C3 — ESP32-C3 pembantu sensor gerak MPU6050 (GY-87)
 *
 *   Baca accel + gyro lewat I2C, lalu KIRIM ke watch ESP32-S3 lewat BLE.
 *   (MPU dipisah ke board sendiri karena kalau digabung di S3 sensor lain mati.)
 *
 * Wiring MPU6050/GY-87 -> ESP32-C3:
 *   VCC -> 3V3, GND -> GND, SDA -> GPIO8, SCL -> GPIO9   (MPU6050 alamat 0x68)
 *
 * BLE (peripheral): device name "ScentraMPU"
 *   Service  f00d0001-1aaa-4bbb-8ccc-1234567890ab
 *   Char     f00d0002-1aaa-4bbb-8ccc-1234567890ab   (NOTIFY)
 *   Payload  12 byte little-endian: ax,ay,az,gx,gy,gz  (6x int16 MENTAH)
 *   Skala MPU6050 default: accel ±2g = 16384 LSB/g, gyro ±250 dps = 131 LSB/dps
 *   (S3 yang membagi 16384 / 131 -> jadi g & dps, lalu klasifikasi DIAM/JALAN/LARI.)
 *
 * Build / upload (CDC supaya Serial muncul di USB native):
 *   arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
 *   arduino-cli upload  -p COMxx --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
 ******************************************************************************/
#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define MPU_SDA   8
#define MPU_SCL   9
#define MPU_ADDR  0x68

#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75
#define REG_ACCEL_XOUT_H 0x3B

#define BLE_NAME    "ScentraMPU"
#define SVC_UUID    "f00d0001-1aaa-4bbb-8ccc-1234567890ab"
#define DATA_UUID   "f00d0002-1aaa-4bbb-8ccc-1234567890ab"

BLECharacteristic* dataChar = nullptr;
volatile bool bleConnected = false;
bool mpuOk = false;

// Offset bias gyro (LSB mentah) — diukur saat boot, sensor harus DIAM.
float gxOff = 0, gyOff = 0, gzOff = 0;

class SrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    bleConnected = true;
    Serial.println("[BLE] watch S3 terhubung");
  }
  void onDisconnect(BLEServer* s) override {
    bleConnected = false;
    Serial.println("[BLE] watch S3 putus, iklan ulang");
    s->getAdvertising()->start();   // langsung advertise lagi biar S3 bisa reconnect
  }
};

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

uint8_t mpuReadReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((int)MPU_ADDR, 1);
  return Wire.read();
}

bool mpuInit() {
  uint8_t who = mpuReadReg(REG_WHO_AM_I);
  Serial.printf("WHO_AM_I = 0x%02X  %s\n", who, who == 0x68 ? "OK" : "GAGAL - cek wiring");
  if (who != 0x68) return false;
  mpuWrite(REG_PWR_MGMT_1, 0x00);   // bangun dari sleep
  delay(100);
  return true;
}

// Baca 1 frame gyro mentah (gx,gy,gz). return false kalau gagal I2C.
bool readGyroRaw(int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  for (int i = 0; i < 8; i++) Wire.read();   // lewati accel(6) + suhu(2)
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

// Ukur bias gyro saat sensor DIAM (rata-rata 256 sampel). Buang offset diam.
void calibrateGyro() {
  Serial.println("[KALIBRASI] gyro... JANGAN gerakkan sensor (~1.5 dtk)");
  long sx = 0, sy = 0, sz = 0;
  int n = 0;
  for (int i = 0; i < 256; i++) {
    int16_t gx, gy, gz;
    if (readGyroRaw(gx, gy, gz)) { sx += gx; sy += gy; sz += gz; n++; }
    delay(5);
  }
  if (n > 0) { gxOff = (float)sx / n; gyOff = (float)sy / n; gzOff = (float)sz / n; }
  Serial.printf("[KALIBRASI] offset gyro LSB: gx=%.0f gy=%.0f gz=%.0f (=%.1f/%.1f/%.1f dps)\n",
                gxOff, gyOff, gzOff, gxOff/131.0f, gyOff/131.0f, gzOff/131.0f);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== ScentraMPU_C3 (MPU6050 -> BLE ke watch) ===");

  Wire.begin(MPU_SDA, MPU_SCL);
  Wire.setClock(400000);
  mpuOk = mpuInit();
  if (mpuOk) calibrateGyro();   // buang bias gyro diam

  // --- BLE peripheral ---
  BLEDevice::init(BLE_NAME);
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService* svc = srv->createService(SVC_UUID);
  dataChar = svc->createCharacteristic(DATA_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  dataChar->addDescriptor(new BLE2902());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] aktif: ScentraMPU (menunggu watch S3)");
}

void loop() {
  static unsigned long last = 0;
  if (millis() - last < 20) return;   // ~50 Hz
  last = millis();

  if (!mpuOk) {                       // wiring baru dibenerin saat hidup? coba lagi
    mpuOk = mpuInit();
    if (mpuOk) calibrateGyro();
    delay(200);
    return;
  }

  // Baca 14 byte mulai dari ACCEL_XOUT_H
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) { mpuOk = false; return; }
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) { mpuOk = false; return; }
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();           // lewati suhu
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();

  // Buang bias gyro hasil kalibrasi (clamp ke rentang int16)
  gx = (int16_t)constrain((long)gx - (long)gxOff, -32768, 32767);
  gy = (int16_t)constrain((long)gy - (long)gyOff, -32768, 32767);
  gz = (int16_t)constrain((long)gz - (long)gzOff, -32768, 32767);

  // Kirim mentah (little-endian) ke S3
  if (bleConnected && dataChar) {
    uint8_t buf[12];
    buf[0]=ax;     buf[1]=ax>>8;  buf[2]=ay;     buf[3]=ay>>8;  buf[4]=az;     buf[5]=az>>8;
    buf[6]=gx;     buf[7]=gx>>8;  buf[8]=gy;     buf[9]=gy>>8;  buf[10]=gz;    buf[11]=gz>>8;
    dataChar->setValue(buf, 12);
    dataChar->notify();
  }

  // Log tiap 1 detik
  static unsigned long lastLog = 0;
  if (millis() - lastLog > 1000) {
    lastLog = millis();
    Serial.printf("ACC[%d %d %d] GYR[%d %d %d] BLE=%s\n",
                  ax, ay, az, gx, gy, gz, bleConnected ? "ON" : "..");
  }
}
