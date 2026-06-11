/*
 * Scentra-2 : MAX30102 Heart Rate + SpO2 -> OLED SSD1306 di ESP32-C3 (Waveshare)
 * + BLE (Nordic UART Service) streaming ke web dgn grafik PPG live.
 *
 * ===== VERSI STABIL (v2) =====
 * Perubahan utama dibanding v1 (alasan teknis ada di tiap blok):
 *  1. HR pakai deteksi BEAT-TO-BEAT (SparkFun checkForBeat) -> tidak lagi
 *     melonjak/drop seperti algoritma jendela Maxim yang dihitung ulang tiap 500ms.
 *  2. Pipeline filter sinyal: DC-removal (high-pass) + low-pass EMA -> waveform
 *     PPG bersih (dikirim ke web), sekaligus dasar deteksi denyut yang stabil.
 *  3. Stabilisasi output: rolling MEDIAN (anti-outlier) + EMA (anti-lonjak) +
 *     penolakan beat yang menyimpang >40% dari median (artefak gerakan).
 *  4. Gating kualitas: nilai HANYA tampil bila jari ada, perfusi cukup, dan
 *     sudah ada >=4 denyut konsisten. Nilai di-"hold" sebentar (tdk drop ke 0).
 *  5. SpO2 dari algoritma Maxim (ratio-of-ratios) TAPI di-smooth (EMA) + median
 *     sesi + hook KALIBRASI linear per-alat (SPO2_CAL_A / SPO2_CAL_B).
 *  6. Skor kualitas sinyal 0..100 dikirim ke web (Excellent/Good/Fair/Poor).
 *
 * Wiring: VIN->3.3V, GND->GND, SDA->GPIO8, SCL->GPIO9
 *         OLED = 0x3C, MAX30102 = 0x57
 * Board:  ESP32C3, USB CDC On Boot: Enabled
 *
 * BLE NUS: Service 6E400001..., TX(notify) 6E400003... Baris CSV (12 kolom):
 *   "status,millis,HR,validHR,SpO2,validSpO2,IR,RED,PPG,QUAL,PIx100,nGood"
 *     status 0=idle, 1=mengukur(live), 2=HASIL rata2 1 orang
 *     PPG = sinyal denyut yg sudah difilter (untuk waveform halus)
 *     QUAL = skor kualitas sinyal 0..100
 */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"
// Catatan: checkForBeat() SparkFun TIDAK dipakai lagi (batas amplitudo keras
// 20..1000 menolak denyut saat sinyal kuat). Diganti detektor adaptif sendiri.

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define I2C_SDA 8
#define I2C_SCL 9

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define OLED_ADDR     0x3C

#define FINGER_THRESHOLD 30000

// ---- BLE NUS (Nordic UART Service) ----
#define BLE_DEVICE_NAME "Scentra-2"
#define SERVICE_UUID   "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_TX_UUID   "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
MAX30105 particleSensor;
bool sensorReady = false;

// Buffer 100 sampel utk algoritma SpO2 Maxim (4 detik @ 25Hz)
uint32_t irBuffer[100];
uint32_t redBuffer[100];
const int32_t bufferLength = 100;

int32_t spo2;          int8_t validSPO2;
int32_t heartRate;     int8_t validHeartRate;   // HR dari Maxim TIDAK dipakai lagi

uint16_t filled = 0;
uint16_t lowStreak = 0;
uint32_t lastCompute = 0;
uint32_t lastOLED = 0;
uint32_t lastStatus = 0;
const uint32_t STATUS_IDLE_MS = 250;
const uint32_t STATUS_MEAS_MS = 40;     // ~25Hz: cukup utk waveform halus

int lastPIx100 = 0;

enum MState { ST_IDLE, ST_MEASURING, ST_DONE };
MState state = ST_IDLE;

#define MEASURE_MS 12000
#define RECOMP_MS  500        // periode hitung ulang SpO2 (Maxim)
#define HR_MIN   40
#define HR_MAX   180          // dilonggarkan; outlier ditolak oleh median, bukan clamp keras
#define SPO2_MIN 80
#define SPO2_MAX 100
#define MIN_GOOD 4
#define MAXSAMP  80
#define LOW_LIMIT 15
#define PI_MIN_HR    25       // perfusi minimum (PIx100) agar HR dipercaya
#define PI_MIN_SPO2  35

// ======================= KALIBRASI SpO2 (per-alat) =======================
// SpO2_terkoreksi = SPO2_CAL_A * SpO2_mentah + SPO2_CAL_B
// Default 1.0 / 0.0 = tanpa koreksi. Cara kalibrasi: lihat catatan di bawah file.
const float SPO2_CAL_A = 1.0f;
const float SPO2_CAL_B = 0.0f;

uint32_t sessionStart = 0;
int      hrSamp[MAXSAMP];    uint16_t nHR = 0;
int      spo2Samp[MAXSAMP];  uint16_t nSpO2 = 0;

int32_t avgHR = 0;   bool avgHRok = false;
int32_t avgSpO2 = 0; bool avgSpO2ok = false;
int      avgQual = 0;

uint32_t lastSampleMs = 0;
#define SENSOR_STALL_MS 1200
uint16_t recoverCount = 0;

// ============== PIPELINE FILTER & DETEKSI DENYUT (inti perbaikan) ==============
// Bandpass 0.5-4 Hz (terpusat di frekuensi jantung) -> buang drift/gerakan (<0.5Hz)
// dan noise (>4Hz). High-pass bentuk selisih (Butterworth orde-1) + low-pass EMA.
float hpPrev = 0.0f, irPrev = 0.0f;        // state high-pass
float acIRlp = 0.0f;                       // sinyal ber-bandpass (untuk waveform & autokorelasi)
const float HP_A = 0.88f;                  // high-pass cutoff ~0.5 Hz @25Hz
const float LP_A = 0.63f;                  // low-pass  cutoff ~4 Hz @25Hz
int   ppgWave = 0;                          // nilai waveform terakhir (dikirim ke web)

// ---- HR via AUTOKORELASI (tahan noise; tak peduli amplitudo besar/kecil) ----
// Cari periode berulang dari sinyal ber-bandpass. Periode -> BPM.
#define AC_N    100                 // jendela 4 detik @25Hz
#define AC_FS   25.0f               // sample rate efektif (Hz)
#define MINLAG  8                   // ~187 bpm
#define MAXLAG  38                  // ~39 bpm
float acBuf[AC_N];  int acIdx = 0;  int acFilled = 0;
uint32_t lastHRcalc = 0;
float lastCorr = 0.0f;              // kekuatan periodisitas 0..1 (untuk kualitas)

// rolling buffer hasil BPM + median + EMA
const uint8_t RATE_SIZE = 8;
long  rates[RATE_SIZE];   uint8_t rateSpot = 0;  uint8_t rateCount = 0;
uint32_t lastBeatMs = 0;
float hrEMA = 0.0f; bool hrEMAinit = false;
const float HR_EMA_ALPHA = 0.35f;          // 0=kaku, 1=loncat; 0.35 = halus tp responsif
#define HR_HOLD_MS 4000                     // tahan nilai terakhir bila HR hilang sesaat

// ---- DETEKSI OTOMATIS (tanpa timer tetap) ----
// Hasil keluar HANYA saat HR & SpO2 sudah valid DAN stabil. Selama jari menempel
// tapi belum stabil -> terus menunggu. Jari diangkat sebelum stabil -> tidak ada hasil.
#define SETTLE_MS     2500    // nilai harus stabil selama ini sebelum difinalisasi
#define SETTLE_SPREAD 6       // rentang HR (bpm) maksimum agar dianggap "stabil"
#define READY_QMIN    45      // skor kualitas minimum agar hasil dipercaya
uint32_t readySince = 0;      // kapan kondisi "siap" mulai terpenuhi (0=belum)
int settleHRmin = 0, settleHRmax = 0;

// SpO2 smoothing
float spo2EMA = 0.0f; bool spo2EMAinit = false;
const float SPO2_EMA_ALPHA = 0.20f;

// ---- BLE state ----
BLEServer         *pServer = nullptr;
BLECharacteristic *pTxChar = nullptr;
volatile bool bleConnected = false;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override { bleConnected = true; }
  void onDisconnect(BLEServer *s) override {
    bleConnected = false;
    s->getAdvertising()->start();
  }
};

void initBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  BLEService *svc = pServer->createService(SERVICE_UUID);
  pTxChar = svc->createCharacteristic(CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTxChar->addDescriptor(new BLE2902());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

// CSV 12 kolom: status,millis,HR,vHR,SpO2,vSpO2,IR,RED,PPG,QUAL,PIx100,nGood
void bleSend(uint8_t status, int32_t hr, int8_t vhr, int32_t o2, int8_t vo2,
             uint32_t ir, uint32_t red, int ppg, int qual, int pix100, int ngood) {
  if (!bleConnected || pTxChar == nullptr) return;
  char buf[112];
  snprintf(buf, sizeof(buf), "%d,%lu,%ld,%d,%ld,%d,%lu,%lu,%d,%d,%d,%d",
           status, (unsigned long)millis(), (long)hr, vhr, (long)o2, vo2,
           (unsigned long)ir, (unsigned long)red, ppg, qual, pix100, ngood);
  pTxChar->setValue((uint8_t *)buf, strlen(buf));
  pTxChar->notify();
}

void showMsg(const char* l1, const char* l2) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("Scentra-2"));
  if (bleConnected) { display.setCursor(120, 0); display.print(F("B")); }
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  display.setCursor(0, 26); display.println(l1);
  display.setCursor(0, 42); display.println(l2);
  display.display();
}

void i2cRecover() {
  Wire.end();
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  pinMode(I2C_SDA, INPUT_PULLUP);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL, LOW);  delayMicroseconds(6);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(6);
  }
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA, LOW);   delayMicroseconds(6);
  digitalWrite(I2C_SCL, HIGH);  delayMicroseconds(6);
  digitalWrite(I2C_SDA, HIGH);  delayMicroseconds(6);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setTimeOut(50);
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  display.setTextColor(SSD1306_WHITE);
}

bool initSensor() {
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) return false;
  // powerLevel=0x24, sampleAvg=4, ledMode=2(Red+IR), sampleRate=100 -> 25Hz keluar,
  // pulseWidth=411us, adcRange=4096
  particleSensor.setup(0x24, 4, 2, 100, 411, 4096);
  particleSensor.setPulseAmplitudeRed(0x24);
  particleSensor.setPulseAmplitudeIR(0x24);
  particleSensor.setPulseAmplitudeGreen(0);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(100);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setTimeOut(50);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println(F("OLED tidak terdeteksi!"));
  }
  display.setTextColor(SSD1306_WHITE);
  showMsg("Inisialisasi...", "BLE & sensor");

  initBLE();
  Serial.println(F("BLE aktif: Scentra-2"));

  sensorReady = initSensor();
  Serial.println(sensorReady ? F("MAX30102 OK (0x57)") : F("MAX30102 TIDAK terdeteksi"));

  lastSampleMs = millis();
  enableLoopWDT();
}

// --- median in-place (insertion sort) ---
int medianInt(int *a, int n) {
  for (int i = 1; i < n; i++) {
    int k = a[i], j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
    a[j + 1] = k;
  }
  return a[n / 2];
}

// median dari ring-buffer denyut yg aktif (utk penolakan outlier)
long currentMedianRate() {
  if (rateCount == 0) return 0;
  long tmp[RATE_SIZE];
  for (uint8_t i = 0; i < rateCount; i++) tmp[i] = rates[i];
  // insertion sort
  for (uint8_t i = 1; i < rateCount; i++) {
    long k = tmp[i]; int j = i - 1;
    while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = k;
  }
  return tmp[rateCount / 2];
}

// Perfusion Index x100 dari buffer IR (AC/DC). Indikator kekuatan denyut.
int computePIx100() {
  uint32_t mn = 0xFFFFFFFF, mx = 0; uint64_t sum = 0;
  for (int i = 0; i < bufferLength; i++) {
    uint32_t v = irBuffer[i];
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    sum += v;
  }
  uint32_t dc = (uint32_t)(sum / bufferLength);
  if (dc < FINGER_THRESHOLD) return 0;
  uint32_t ac = mx - mn;
  uint64_t pi = (uint64_t)ac * 10000ULL / dc;
  if (pi > 2000) pi = 2000;
  return (int)pi;
}

// Skor kualitas 0..100: gabungan perfusi (PIx100) + periodisitas (autokorelasi).
int sigQuality() {
  int q = lastPIx100 / 2;                 // PIx100 200 (PI 2%) -> 100 (dasar: perfusi)
  if (q > 100) q = 100;
  if (rateCount >= 2) {                    // ada HR valid: padukan kekuatan periodisitas
    int qc = (int)(lastCorr * 100.0f); if (qc > 100) qc = 100;
    q = (q + qc) / 2;
  } else {
    q -= 20;                               // belum ada HR valid -> turunkan
  }
  if (q < 0) q = 0; if (q > 100) q = 100;
  return q;
}

// Proses 1 sampel IR mentah: bandpass -> isi buffer autokorelasi.
void processSample(uint32_t ir, bool finger) {
  // 1) High-pass 0.5Hz (bentuk selisih) -> buang DC + drift/gerakan lambat
  float hp = HP_A * (hpPrev + (float)ir - irPrev);
  hpPrev = hp; irPrev = (float)ir;
  // 2) Low-pass 4Hz (EMA) -> buang noise frekuensi tinggi (sisakan denyut)
  acIRlp += LP_A * (hp - acIRlp);
  ppgWave = (int)acIRlp;

  if (!finger) { acFilled = 0; return; }
  acBuf[acIdx] = acIRlp;
  acIdx = (acIdx + 1) % AC_N;
  if (acFilled < AC_N) acFilled++;
}

// HR via autokorelasi: cari lag dgn korelasi tertinggi (= periode denyut).
// Return true bila ditemukan periodisitas kuat. *bpm & *corr diisi.
bool computeHRac(float *bpmOut, float *corrOut) {
  if (acFilled < AC_N) return false;
  static float buf[AC_N];
  static float corr[MAXLAG + 2];
  // salin terurut waktu (terlama dulu) + buang mean
  float mean = 0.0f;
  for (int i = 0; i < AC_N; i++) { buf[i] = acBuf[(acIdx + i) % AC_N]; mean += buf[i]; }
  mean /= AC_N;
  float energy = 0.0f;
  for (int i = 0; i < AC_N; i++) { buf[i] -= mean; energy += buf[i] * buf[i]; }
  if (energy < 1e-3f) return false;

  int bestL = 0; float best = 0.0f;
  for (int L = MINLAG; L <= MAXLAG; L++) {
    float s = 0.0f, e1 = 0.0f, e2 = 0.0f;
    for (int n = L; n < AC_N; n++) {
      s  += buf[n] * buf[n - L];
      e1 += buf[n] * buf[n];
      e2 += buf[n - L] * buf[n - L];
    }
    // cross-correlation ternormalisasi -> [-1..1], tak bias terhadap lag
    float c = s / (sqrtf(e1 * e2) + 1e-6f);
    corr[L] = c;
    if (c > best) { best = c; bestL = L; }
  }
  // interpolasi parabola utk akurasi sub-sampel
  float lag = (bestL > 0) ? (float)bestL : 1.0f;
  if (bestL > MINLAG && bestL < MAXLAG) {
    float cm = corr[bestL - 1], c0 = corr[bestL], cp = corr[bestL + 1];
    float denom = (cm - 2.0f * c0 + cp);
    if (fabs(denom) > 1e-6f) lag = bestL + 0.5f * (cm - cp) / denom;
  }
  *bpmOut  = (bestL > 0) ? (AC_FS * 60.0f / lag) : 0.0f;  // selalu isi kandidat
  *corrOut = best;
  return (bestL > 0 && best >= 0.40f);                    // valid bila periodisitas kuat
}

// Daftarkan 1 hasil BPM ke rolling median + EMA (dgn penolakan outlier).
void pushBPM(float bpm) {
  long med = currentMedianRate();
  bool accept = (rateCount < 2) || (med > 0 && fabs(bpm - (float)med) <= 0.30f * med);
  if (!accept) return;
  rates[rateSpot++] = (long)(bpm + 0.5f);
  rateSpot %= RATE_SIZE;
  if (rateCount < RATE_SIZE) rateCount++;
  if (!hrEMAinit) { hrEMA = bpm; hrEMAinit = true; }
  else hrEMA += HR_EMA_ALPHA * (bpm - hrEMA);
  lastBeatMs = millis();
}

// HR utk ditampilkan: median ring-buffer dipadu EMA, valid bila cukup & belum kedaluwarsa.
bool hrDisplay(int32_t *out) {
  if (rateCount < 3 || !hrEMAinit) return false;
  if (millis() - lastBeatMs > HR_HOLD_MS) return false;  // denyut hilang -> jangan tampil
  long med = currentMedianRate();
  // gabung median (anti-outlier) & EMA (anti-lonjak), bobot 50/50
  *out = (int32_t)((med + hrEMA) * 0.5f + 0.5f);
  return true;
}

void resetMeasurement() {
  nHR = 0; nSpO2 = 0;
  rateCount = 0; rateSpot = 0;
  hrEMAinit = false; spo2EMAinit = false;
  acFilled = 0; acIdx = 0; lastCorr = 0.0f; lastHRcalc = 0;
  hpPrev = 0.0f; irPrev = 0.0f; acIRlp = 0.0f;
  readySince = 0; settleHRmin = settleHRmax = 0;
  lastBeatMs = millis();
}

void loop() {
  feedLoopWDT();

  if (!sensorReady) {
    sensorReady = initSensor();
    showMsg("Sensor tdk ada!", "Cek wiring 0x57");
    Serial.println(F("Menunggu MAX30102..."));
    delay(500);
    return;
  }

  particleSensor.check();
  uint32_t irNow  = irBuffer[bufferLength - 1];
  uint32_t redNow = redBuffer[bufferLength - 1];
  bool gotSample = false;

  while (particleSensor.available()) {
    gotSample = true;
    uint32_t red = particleSensor.getFIFORed();
    uint32_t ir  = particleSensor.getFIFOIR();
    particleSensor.nextSample();

    // geser buffer 100-sampel (utk SpO2 Maxim)
    for (int i = 1; i < bufferLength; i++) {
      redBuffer[i - 1] = redBuffer[i];
      irBuffer[i - 1]  = irBuffer[i];
    }
    redBuffer[bufferLength - 1] = red;
    irBuffer[bufferLength - 1]  = ir;
    irNow = ir; redNow = red;

    bool fingerS = (ir >= FINGER_THRESHOLD);
    if (fingerS) {
      lowStreak = 0;
      if (filled < bufferLength) filled++;
    } else {
      lowStreak++;
      if (lowStreak >= LOW_LIMIT) filled = 0;
    }

    // proses tiap sampel -> filter + deteksi denyut (timing presisi per-sampel)
    processSample(ir, fingerS);
  }

  uint32_t now = millis();
  lastPIx100 = computePIx100();

  // ============ ANTI-FREEZE: deteksi sensor stall + recovery ============
  if (gotSample) {
    lastSampleMs = now;
  } else if (now - lastSampleMs > SENSOR_STALL_MS) {
    recoverCount++;
    Serial.printf("STALL! recovery #%u (heap=%u)\n", recoverCount, (unsigned)ESP.getFreeHeap());
    showMsg("Sensor nyangkut", "Memulihkan...");
    i2cRecover();
    sensorReady = initSensor();
    lastSampleMs = millis();
    return;
  }

  bool finger = irNow >= FINGER_THRESHOLD;
  bool fingerGone = (lowStreak >= LOW_LIMIT);

  // ---- HR via AUTOKORELASI tiap 700ms (saat jari ada & buffer penuh) ----
  static float bpmCand = 0.0f;
  if (finger && acFilled >= AC_N && now - lastHRcalc >= 700) {
    lastHRcalc = now;
    float bpm, corr;
    bool ok = computeHRac(&bpm, &corr);
    lastCorr = corr; bpmCand = bpm;                 // selalu catat utk kualitas & diagnosa
    if (ok && bpm >= HR_MIN && bpm <= HR_MAX && lastPIx100 >= PI_MIN_HR) {
      pushBPM(bpm);
    }
  }

  // nilai HR/SpO2 live utk ditampilkan
  int32_t liveHR = 0; bool liveHRok = hrDisplay(&liveHR);
  int32_t liveSpO2 = 0; bool liveSpO2ok = false;
  if (spo2EMAinit && lastPIx100 >= PI_MIN_SPO2) {
    liveSpO2 = (int32_t)(spo2EMA + 0.5f);
    liveSpO2ok = true;
  }
  int qual = sigQuality();

  static uint32_t lastBeatLog = 0;
  if (now - lastBeatLog >= 1000) {
    lastBeatLog = now;
    Serial.printf("t=%lu st=%d ir=%lu PI=%d cor=%d cand=%d nB=%d HR=%ld(%d) SpO2=%ld(%d) Q=%d rec=%u\n",
                  (unsigned long)now, (int)state, (unsigned long)irNow, lastPIx100,
                  (int)(lastCorr * 100.0f), (int)bpmCand, (int)rateCount,
                  (long)liveHR, liveHRok, (long)liveSpO2, liveSpO2ok, qual, recoverCount);
  }

  switch (state) {
    case ST_IDLE:
      if (finger) {
        state = ST_MEASURING;
        sessionStart = now;
        lastCompute = now;
        resetMeasurement();
      }
      break;

    case ST_MEASURING:
      if (fingerGone) { state = ST_IDLE; break; }

      // hitung ulang SpO2 (Maxim) tiap RECOMP_MS, ambil hanya SpO2-nya
      if (filled >= bufferLength && now - lastCompute >= RECOMP_MS) {
        maxim_heart_rate_and_oxygen_saturation(irBuffer, bufferLength, redBuffer,
            &spo2, &validSPO2, &heartRate, &validHeartRate);
        lastCompute = now;

        // SpO2: validasi + kalibrasi linear + EMA + kumpulkan utk median sesi
        if (validSPO2 && spo2 >= SPO2_MIN && spo2 <= SPO2_MAX
            && lastPIx100 >= PI_MIN_SPO2) {
          float cal = SPO2_CAL_A * (float)spo2 + SPO2_CAL_B;
          if (cal > 100.0f) cal = 100.0f;
          if (!spo2EMAinit) { spo2EMA = cal; spo2EMAinit = true; }
          else spo2EMA += SPO2_EMA_ALPHA * (cal - spo2EMA);
          if (nSpO2 < MAXSAMP) spo2Samp[nSpO2++] = (int)(spo2EMA + 0.5f);
        }
      }

      // kumpulkan HR valid (snapshot) utk median akhir sesi
      if (liveHRok && nHR < MAXSAMP) {
        static uint32_t lastHrSnap = 0;
        if (now - lastHrSnap >= 300) { lastHrSnap = now; hrSamp[nHR++] = liveHR; }
      }

      // ---- DETEKSI OTOMATIS: finalisasi saat data valid & STABIL (bukan timer) ----
      {
        bool ready = liveHRok && liveSpO2ok && rateCount >= 5 && nSpO2 >= 5 && qual >= READY_QMIN;
        if (ready) {
          if (readySince == 0) { readySince = now; settleHRmin = settleHRmax = liveHR; }
          else {
            if (liveHR < settleHRmin) settleHRmin = liveHR;
            if (liveHR > settleHRmax) settleHRmax = liveHR;
            if (settleHRmax - settleHRmin > SETTLE_SPREAD) {
              readySince = now; settleHRmin = settleHRmax = liveHR;   // masih goyang -> reset jendela
            } else if (now - readySince >= SETTLE_MS) {
              // STABIL cukup lama -> keluarkan hasil
              avgHR   = medianInt(hrSamp, nHR);     avgHRok   = true;
              avgSpO2 = medianInt(spo2Samp, nSpO2); avgSpO2ok = true;
              avgQual = qual;
              state = ST_DONE;
              int conf = (nHR < nSpO2) ? nHR : nSpO2;
              bleSend(2, avgHR, 1, avgSpO2, 1, irNow, redNow, ppgWave, avgQual, lastPIx100, conf);
              Serial.printf("HASIL medHR=%ld (n=%d) medSpO2=%ld (n=%d) Q=%d [stabil]\n",
                            (long)avgHR, nHR, (long)avgSpO2, nSpO2, avgQual);
            }
          }
        } else {
          readySince = 0;   // kondisi belum terpenuhi -> tunggu
        }
      }
      break;

    case ST_DONE:
      if (fingerGone) state = ST_IDLE;
      break;
  }

  // ---- streaming status/live ke web ----
  uint32_t statusGap = (state == ST_MEASURING) ? STATUS_MEAS_MS : STATUS_IDLE_MS;
  if (now - lastStatus >= statusGap) {
    lastStatus = now;
    int conf = (nHR < nSpO2) ? nHR : nSpO2;
    if (state == ST_MEASURING)
      bleSend(1, liveHR, liveHRok ? 1 : 0, liveSpO2, liveSpO2ok ? 1 : 0,
              irNow, redNow, ppgWave, qual, lastPIx100, conf);
    else if (state == ST_IDLE)
      bleSend(0, 0, 0, 0, 0, irNow, redNow, ppgWave, qual, lastPIx100, 0);
  }

  // ---- OLED ----
  if (now - lastOLED >= 200) {
    lastOLED = now;
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("Scentra-2"));
    if (bleConnected) { display.setCursor(120, 0); display.print(F("B")); }
    display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

    if (state == ST_IDLE) {
      display.setTextSize(1);
      display.setCursor(0, 22); display.println(F("Letakkan jari"));
      display.setCursor(0, 38); display.print(F("IR:")); display.print(irNow);
    } else if (state == ST_MEASURING) {
      display.setTextSize(1);
      display.setCursor(0, 14);
      if (readySince) display.print(F("Menstabilkan..."));
      else            display.print(F("Tahan diam..."));
      display.setTextSize(2);
      display.setCursor(0, 26); display.print(F("HR:"));
      if (liveHRok) display.print(liveHR); else display.print(F("--"));
      display.setTextSize(1);
      display.setCursor(0, 50); display.print(F("SpO2:"));
      if (liveSpO2ok) { display.print(liveSpO2); display.print(F("%")); } else display.print(F("--"));
      display.setCursor(78, 50); display.print(F("Q:")); display.print(qual);
    } else {
      display.setTextSize(2);
      display.setCursor(0, 12); display.println(F("SELESAI"));
      display.setTextSize(1);
      display.setCursor(0, 32);
      display.print(F("HR "));
      if (avgHRok) display.print(avgHR); else display.print(F("--"));
      display.print(F("  SpO2 "));
      if (avgSpO2ok) { display.print(avgSpO2); display.print(F("%")); } else display.print(F("--"));
      display.setCursor(0, 48);
      if (!avgHRok || !avgSpO2ok) display.print(F("sinyal kurang-ulangi"));
      else                        display.print(F("Lepas jari"));
    }
    display.display();
  }

  delay(5);
}

/* =========================================================================
 * CARA KALIBRASI SpO2 (agar error < 2% vs oksimeter komersial):
 *  1. Ukur 5-8 orang berbeda secara bersamaan dgn alat ini + oksimeter komersial.
 *  2. Catat pasangan (SpO2_alat_ini, SpO2_referensi).
 *  3. Cari garis lurus terbaik: SpO2_ref = A * SpO2_alat + B  (regresi linear).
 *  4. Masukkan nilai A,B ke SPO2_CAL_A / SPO2_CAL_B di atas, lalu flash ulang.
 * Catatan: SpO2 konsumer hanya akurat 80-100%. Di bawah itu jangan dipercaya.
 * ========================================================================= */
