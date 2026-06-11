/*******************************************************************************
 * scentra_hr.cpp — implementasi HR & SpO2 akurat (port dari esp32c3_2)
 * Lihat scentra_hr.h. Pipeline & konstanta sama persis dgn sketch yang sudah
 * dikalibrasi, hanya dibungkus jadi modul + jalan di Wire1.
 ******************************************************************************/
#include "scentra_hr.h"
#include <Wire.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

static MAX30105 particleSensor;
static bool sensorReady = false;

// ====== TUNING PERGELANGAN TANGAN (bukan jari) ======
// PPG di pergelangan jauh lebih lemah & perfusinya rendah dibanding ujung jari.
// Jadi: arus LED dinaikkan (penetrasi), threshold kontak & perfusi diturunkan,
// ambang periodisitas dilonggarkan supaya HR tetap kebaca "se-mantep mungkin".
#define LED_RED_INIT    0x28   // arus LED awal (AGC akan menyetel otomatis)
#define LED_IR_INIT     0x30
#define FINGER_THRESHOLD 12000 // deteksi kontak kulit pergelangan (turun dari 30000)
#define AC_CORR_MIN     0.30f  // ambang periodisitas autokorelasi (turun dari 0.40)
// AGC: jaga DC IR di jendela ini (hindari saturasi 262143 & sinyal terlalu lemah)
#define AGC_DC_HI       210000
#define AGC_DC_LO       70000
static uint8_t ledIR  = LED_IR_INIT;
static uint8_t ledRed = LED_RED_INIT;

// Buffer 100 sampel utk Maxim SpO2 (4 detik @ 25Hz)
static uint32_t irBuf[100];
static uint32_t redBuf[100];
static const int32_t bufferLength = 100;
static int32_t spo2;        static int8_t validSPO2;
static int32_t heartRateMx; static int8_t validHeartRate;  // HR Maxim tdk dipakai
static uint16_t filled = 0;
static uint16_t lowStreak = 0;
static uint32_t lastCompute = 0;
#define RECOMP_MS  500
#define LOW_LIMIT 15
#define HR_MIN   40
#define HR_MAX   180
#define SPO2_MIN 80
#define SPO2_MAX 100
// Perfusi pergelangan SANGAT rendah (terukur PIx100 ~3-5 = 0.03-0.05%) padahal
// autokorelasi nemu denyut jelas (corr 0.5-0.9). Jadi gate perfusi dibuat sangat
// longgar; kualitas denyut dijaga oleh ambang korelasi (AC_CORR_MIN), bukan PI.
#define PI_MIN_HR    2     // perfusi min utk HR (sangat rendah utk pergelangan)
#define PI_MIN_SPO2  2     // perfusi min utk SpO2
static int lastPIx100 = 0;

// Kalibrasi SpO2 per-alat: SpO2_terkoreksi = A*mentah + B (1.0/0.0 = tanpa koreksi)
static const float SPO2_CAL_A = 1.0f;
static const float SPO2_CAL_B = 0.0f;

// ---- Filter bandpass + state deteksi denyut ----
static float hpPrev = 0.0f, irPrev = 0.0f;
static float acIRlp = 0.0f;
static const float HP_A = 0.88f;   // high-pass ~0.5 Hz @25Hz
static const float LP_A = 0.63f;   // low-pass  ~4 Hz @25Hz

// ---- HR via autokorelasi ----
#define AC_N   100
#define AC_FS  25.0f
#define MINLAG 8       // ~187 bpm
#define MAXLAG 38      // ~39 bpm
static float acBuf[AC_N]; static int acIdx = 0; static int acFilled = 0;
static uint32_t lastHRcalc = 0;
static float lastCorr = 0.0f;

// rolling buffer BPM + median + EMA
static const uint8_t RATE_SIZE = 8;
static long rates[RATE_SIZE]; static uint8_t rateSpot = 0; static uint8_t rateCount = 0;
static uint32_t lastBeatMs = 0;
static float hrEMA = 0.0f; static bool hrEMAinit = false;
static const float HR_EMA_ALPHA = 0.35f;
#define HR_HOLD_MS 4000

// SpO2 smoothing
static float spo2EMA = 0.0f; static bool spo2EMAinit = false;
static const float SPO2_EMA_ALPHA = 0.20f;

// ---- nilai hasil yang diekspos ----
static int  outHR = 0;
static int  outSpO2 = 0;
static bool outFinger = false;
static int  outQual = 0;
static float lastBpmCand = 0.0f;   // kandidat BPM terakhir (utk debug)
static bool  gStill = true;        // tangan diam? (di-set dari deteksi aktivitas)
#define HR_DEBUG 0                  // 1 = cetak [HR-DBG] tiap 1s (matikan utk rilis)

void scentra_hr_set_still(bool still) { gStill = still; }

// ============================ util ============================
static long currentMedianRate() {
    if (rateCount == 0) return 0;
    long tmp[RATE_SIZE];
    for (uint8_t i = 0; i < rateCount; i++) tmp[i] = rates[i];
    for (uint8_t i = 1; i < rateCount; i++) {
        long k = tmp[i]; int j = i - 1;
        while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = k;
    }
    return tmp[rateCount / 2];
}

static int computePIx100() {
    uint32_t mn = 0xFFFFFFFF, mx = 0; uint64_t sum = 0;
    for (int i = 0; i < bufferLength; i++) {
        uint32_t v = irBuf[i];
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

static int sigQuality() {
    int q = lastPIx100 / 2;
    if (q > 100) q = 100;
    if (rateCount >= 2) {
        int qc = (int)(lastCorr * 100.0f); if (qc > 100) qc = 100;
        q = (q + qc) / 2;
    } else {
        q -= 20;
    }
    if (q < 0) q = 0; if (q > 100) q = 100;
    return q;
}

static void processSample(uint32_t ir, bool finger) {
    float hp = HP_A * (hpPrev + (float)ir - irPrev);
    hpPrev = hp; irPrev = (float)ir;
    acIRlp += LP_A * (hp - acIRlp);
    if (!finger) { acFilled = 0; return; }
    acBuf[acIdx] = acIRlp;
    acIdx = (acIdx + 1) % AC_N;
    if (acFilled < AC_N) acFilled++;
}

static bool computeHRac(float *bpmOut, float *corrOut) {
    if (acFilled < AC_N) return false;
    static float buf[AC_N];
    static float corr[MAXLAG + 2];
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
        float c = s / (sqrtf(e1 * e2) + 1e-6f);
        corr[L] = c;
        if (c > best) { best = c; bestL = L; }
    }
    float lag = (bestL > 0) ? (float)bestL : 1.0f;
    if (bestL > MINLAG && bestL < MAXLAG) {
        float cm = corr[bestL - 1], c0 = corr[bestL], cp = corr[bestL + 1];
        float denom = (cm - 2.0f * c0 + cp);
        if (fabs(denom) > 1e-6f) lag = bestL + 0.5f * (cm - cp) / denom;
    }
    *bpmOut  = (bestL > 0) ? (AC_FS * 60.0f / lag) : 0.0f;
    *corrOut = best;
    return (bestL > 0 && best >= AC_CORR_MIN);
}

static void pushBPM(float bpm) {
    static uint8_t rejectStreak = 0;
    long med = currentMedianRate();
    bool accept = (rateCount < 2) || (med > 0 && fabs(bpm - (float)med) <= 0.30f * med);
    if (!accept) {
        // Median bisa "ke-racun" nilai ngaco di awal -> nolak denyut asli terus.
        // Kalau nolak >4x beruntun, flush & seed ulang dari kandidat sekarang.
        if (++rejectStreak >= 4) { rateCount = 0; rateSpot = 0; hrEMAinit = false; rejectStreak = 0; }
        else return;
    } else rejectStreak = 0;
    rates[rateSpot++] = (long)(bpm + 0.5f);
    rateSpot %= RATE_SIZE;
    if (rateCount < RATE_SIZE) rateCount++;
    if (!hrEMAinit) { hrEMA = bpm; hrEMAinit = true; }
    else hrEMA += HR_EMA_ALPHA * (bpm - hrEMA);
    lastBeatMs = millis();
}

static bool hrDisplay(int32_t *out) {
    if (rateCount < 3 || !hrEMAinit) return false;
    if (millis() - lastBeatMs > HR_HOLD_MS) return false;
    long med = currentMedianRate();
    *out = (int32_t)((med + hrEMA) * 0.5f + 0.5f);
    return true;
}

static void resetMeasurement() {
    rateCount = 0; rateSpot = 0;
    hrEMAinit = false; spo2EMAinit = false;
    acFilled = 0; acIdx = 0; lastCorr = 0.0f; lastHRcalc = 0;
    hpPrev = 0.0f; irPrev = 0.0f; acIRlp = 0.0f;
    lastBeatMs = millis();
    outHR = 0; outSpO2 = 0;
}

// ============================ API ============================
static bool initSensorHW() {
    if (!particleSensor.begin(Wire1, I2C_SPEED_FAST)) return false;
    // powerLevel=0x24, avg=4, ledMode=2(Red+IR), rate=100 -> 25Hz, pw=411us, adc=4096
    particleSensor.setup(0x24, 4, 2, 100, 411, 4096);
    ledIR = LED_IR_INIT; ledRed = LED_RED_INIT;
    particleSensor.setPulseAmplitudeRed(ledRed);
    particleSensor.setPulseAmplitudeIR(ledIR);          // AGC menyetel ini saat jalan
    particleSensor.setPulseAmplitudeGreen(0);
    return true;
}

void scentra_hr_begin() {
    for (int i = 0; i < bufferLength; i++) { irBuf[i] = 0; redBuf[i] = 0; }
    sensorReady = initSensorHW();
    lastBeatMs = millis();
}

bool scentra_hr_ok() { return sensorReady; }

void scentra_hr_update() {
    if (!sensorReady) {
        // Bus sensor sering longgar (HW). Coba init ulang tiap 2 dtk -> begitu kabel
        // nyambung lagi, HR/SpO2 langsung hidup tanpa perlu reflash/reboot.
        static uint32_t lastTry = 0;
        if (millis() - lastTry >= 2000) {
            lastTry = millis();
            sensorReady = initSensorHW();
            if (sensorReady) { resetMeasurement(); Serial.println("[HR] MAX30102 nyambung lagi"); }
        }
        return;
    }

    particleSensor.check();
    while (particleSensor.available()) {
        uint32_t red = particleSensor.getFIFORed();
        uint32_t ir  = particleSensor.getFIFOIR();
        particleSensor.nextSample();

        for (int i = 1; i < bufferLength; i++) {
            redBuf[i - 1] = redBuf[i];
            irBuf[i - 1]  = irBuf[i];
        }
        redBuf[bufferLength - 1] = red;
        irBuf[bufferLength - 1]  = ir;

        bool fingerS = (ir >= FINGER_THRESHOLD);
        if (fingerS) { lowStreak = 0; if (filled < bufferLength) filled++; }
        else         { lowStreak++; if (lowStreak >= LOW_LIMIT) filled = 0; }

        processSample(ir, fingerS);
    }

    uint32_t now = millis();
    lastPIx100 = computePIx100();

    // ---- AGC: setel arus LED IR/Red biar DC tetap di jendela ideal ----
    // Saturasi (262143) -> PI/corr nol; terlalu lemah -> noise. Adaptif terhadap
    // tekanan kontak pergelangan yg berubah-ubah.
    static uint32_t lastAgc = 0;
    if (now - lastAgc >= 400) {                 // cek cepat (2.5x/dtk)
        lastAgc = now;
        uint64_t s = 0;
        for (int i = 0; i < bufferLength; i++) s += irBuf[i];
        uint32_t dc = (uint32_t)(s / bufferLength);
        int step = 0;
        if (dc >= 255000)        step = -8;     // hampir saturasi -> turun cepat
        else if (dc > AGC_DC_HI) step = -3;
        else if (dc < AGC_DC_LO) step = +3;     // sinyal lemah -> naikkan
        if (step != 0) {
            int v = (int)ledIR + step;  if (v < 0x10) v = 0x10; if (v > 0x60) v = 0x60;
            int r = (int)ledRed + step; if (r < 0x10) r = 0x10; if (r > 0x60) r = 0x60;
            ledIR = (uint8_t)v; ledRed = (uint8_t)r;
            particleSensor.setPulseAmplitudeIR(ledIR);
            particleSensor.setPulseAmplitudeRed(ledRed);
        }
    }

    uint32_t irNow = irBuf[bufferLength - 1];
    bool finger = irNow >= FINGER_THRESHOLD;
    bool fingerGone = (lowStreak >= LOW_LIMIT);
    outFinger = finger;

    // jari baru lepas -> reset supaya pengukuran berikutnya bersih
    static bool wasFinger = false;
    if (wasFinger && fingerGone) resetMeasurement();
    wasFinger = finger;

    if (fingerGone) { outHR = 0; outSpO2 = 0; outQual = 0; return; }

    // ---- HR via autokorelasi tiap 700ms (HANYA saat DIAM: pergelangan kena
    //      artefak gerakan, denyut cuma valid saat tangan diam) ----
    if (finger && gStill && acFilled >= AC_N && now - lastHRcalc >= 700) {
        lastHRcalc = now;
        float bpm, corr;
        bool ok = computeHRac(&bpm, &corr);
        lastCorr = corr; lastBpmCand = bpm;
        if (ok && bpm >= HR_MIN && bpm <= HR_MAX && lastPIx100 >= PI_MIN_HR) pushBPM(bpm);
    }

    // ---- SpO2 via Maxim tiap RECOMP_MS (juga hanya saat DIAM) ----
    if (finger && gStill && filled >= bufferLength && now - lastCompute >= RECOMP_MS) {
        lastCompute = now;
        maxim_heart_rate_and_oxygen_saturation(irBuf, bufferLength, redBuf,
            &spo2, &validSPO2, &heartRateMx, &validHeartRate);
        // Wrist: Maxim sering set valid=0 utk sinyal lemah. Terima nilai asal
        // fisiologis (80-100%) DAN denyut sudah ter-lock (rateCount>=3) + perfusi cukup.
        if ((validSPO2 || rateCount >= 3) && spo2 >= SPO2_MIN && spo2 <= SPO2_MAX
            && lastPIx100 >= PI_MIN_SPO2) {
            float cal = SPO2_CAL_A * (float)spo2 + SPO2_CAL_B;
            if (cal > 100.0f) cal = 100.0f;
            if (!spo2EMAinit) { spo2EMA = cal; spo2EMAinit = true; }
            else spo2EMA += SPO2_EMA_ALPHA * (cal - spo2EMA);
        }
    }

    // ---- nilai live utk ditampilkan ----
    int32_t liveHR = 0;
    if (hrDisplay(&liveHR)) outHR = liveHR; else outHR = 0;
    if (spo2EMAinit && lastPIx100 >= PI_MIN_SPO2) outSpO2 = (int)(spo2EMA + 0.5f);
    else outSpO2 = 0;
    outQual = sigQuality();

#if HR_DEBUG
    static uint32_t lastDbg = 0;
    if (now - lastDbg >= 1000) {
        lastDbg = now;
        Serial.printf("[HR-DBG] ir=%lu led=0x%02X PI=%d corr=%d cand=%d nB=%d HR=%d SpO2=%d Q=%d\n",
            (unsigned long)irNow, ledIR, lastPIx100, (int)(lastCorr * 100.0f),
            (int)lastBpmCand, rateCount, outHR, outSpO2, outQual);
    }
#endif
}

int  scentra_hr_bpm()     { return outHR; }
int  scentra_hr_spo2()    { return outSpO2; }
bool scentra_hr_finger()  { return outFinger; }
int  scentra_hr_quality() { return outQual; }
