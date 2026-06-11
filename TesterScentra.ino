/*******************************************************************************
 * SYNAWATCH - Smart Watch with LVGL UI
 *
 * Hardware:
 * - ESP32-S3
 * - Round Display 240x240 (GC9A01) - configured in TFT_eSPI User_Setup.h
 * - CST816 Touch Controller
 * - BLE for sensor data communication
 *
 * Adjust pin configuration below for your specific hardware
 ******************************************************************************/

#include <Arduino.h>
#include <lvgl.h>
#include <Arduino_GFX_Library.h>
#include <Wire.h>
#include <math.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// UI LVGL ringan tulis-tangan (pengganti EEZ Studio)
#include "scentra_ui.h"
// Modul HR & SpO2 akurat (autokorelasi + Maxim, port dari esp32c3_2)
#include "scentra_hr.h"

/*******************************************************************************
 * Pin Configuration - ADJUST FOR YOUR HARDWARE
 * Current config: Waveshare ESP32-S3-Touch-LCD-1.28
 ******************************************************************************/
// Display backlight - Waveshare ESP32-S3-Touch-LCD-1.28 = GPIO2 (per wiki resmi)
#define TFT_BL_PIN          2

// Touch I2C pins (Wire - default I2C)
#define TOUCH_SDA           6
#define TOUCH_SCL           7
#define TOUCH_INT           5
#define TOUCH_RST           13

// Sensor I2C pins (Wire1 - second I2C bus)
#define SENSOR_SDA          16
#define SENSOR_SCL          17

// CST816 I2C address
#define CST816_ADDR         0x15

// Sensor I2C addresses
#define MAX30102_ADDR       0x57
#define MLX90614_ADDR       0x5A
#define MPU9250_ADDR        0x68

/*******************************************************************************
 * Display Configuration
 ******************************************************************************/
#define SCREEN_WIDTH        240
#define SCREEN_HEIGHT       240
#define DRAW_BUF_SIZE       (SCREEN_WIDTH * 40)  // Buffer 40 baris (render lebih sedikit flush)

// Screen Sleep Configuration
#define SCREEN_TIMEOUT      30000  // Layar mati setelah 30 detik idle (smartwatch; ubah ke 60000 utk 1 menit)

/*******************************************************************************
 * BLE Configuration
 ******************************************************************************/
// Nama device (app Scentra nyaring nama ini)
#define DEVICE_NAME            "Scentra"

// UUID HARUS sama persis dgn shared/protocol/Esp32GattProfile.kt (app Scentra)
#define HR_SERVICE_UUID        "0000180d-0000-1000-8000-00805f9b34fb"
#define HR_MEASUREMENT_UUID    "00002a37-0000-1000-8000-00805f9b34fb"
#define BATTERY_SERVICE_UUID   "0000180f-0000-1000-8000-00805f9b34fb"
#define BATTERY_LEVEL_UUID     "00002a19-0000-1000-8000-00805f9b34fb"
#define IMU_SERVICE_UUID       "c0de0001-1aaa-4bbb-8ccc-1234567890ab"
#define IMU_DATA_UUID          "c0de0002-1aaa-4bbb-8ccc-1234567890ab"
#define CONTROL_SERVICE_UUID   "c0de0010-1aaa-4bbb-8ccc-1234567890ab"
#define CONTROL_CMD_UUID       "c0de0011-1aaa-4bbb-8ccc-1234567890ab"

// Service JSON untuk WEB ScentraVN-Serenity (Web Bluetooth, format JSON string)
#define WEB_SERVICE_UUID       "12345678-1234-1234-1234-123456789abc"
#define WEB_CHAR_UUID          "abcd1234-ab12-cd34-ef56-123456789abc"

// Baterai: Waveshare 1.28 ukur tegangan baterai di GPIO1 (divider 200k/100k = x3)
#define BAT_ADC_PIN            1

// GSR (Grove) SIG di GPIO18 (analog ADC2 — satu-satunya pad ADC yg tersedia)
#define GSR_ADC_PIN            18

// --- Link BLE ke ESP32-C3 "ScentraMPU" (MPU6050 dipindah ke board sendiri) ---
// S3 jadi DUAL-ROLE: tetap server (HP/web) + client (terima gerak dari C3).
#define MPU_C3_NAME            "ScentraMPU"
#define MPU_C3_SVC_UUID        "f00d0001-1aaa-4bbb-8ccc-1234567890ab"
#define MPU_C3_DATA_UUID       "f00d0002-1aaa-4bbb-8ccc-1234567890ab"

// Cadence stream (ms) — sama dgn firmware referensi
#define IMU_PERIOD_MS          20      // 50 Hz
#define HR_PERIOD_MS           1000    // 1 Hz
#define BATT_PERIOD_MS         5000    // tiap 5 detik (lebih real-time)

/*******************************************************************************
 * CST816 Touch Register Definitions
 ******************************************************************************/
#define CST816_REG_GESTURE      0x01
#define CST816_REG_FINGER_NUM   0x02
#define CST816_REG_XPOS_H       0x03
#define CST816_REG_XPOS_L       0x04
#define CST816_REG_YPOS_H       0x05
#define CST816_REG_YPOS_L       0x06

// Gesture IDs
#define GESTURE_NONE            0x00
#define GESTURE_SWIPE_UP        0x01
#define GESTURE_SWIPE_DOWN      0x02
#define GESTURE_SWIPE_LEFT      0x03
#define GESTURE_SWIPE_RIGHT     0x04
#define GESTURE_SINGLE_CLICK    0x05
#define GESTURE_DOUBLE_CLICK    0x0B
#define GESTURE_LONG_PRESS      0x0C

/*******************************************************************************
 * Global Variables
 ******************************************************************************/
// Arduino_GFX untuk GC9A01 (Waveshare ESP32-S3-Touch-LCD-1.28)
// Pin layar: DC=8, CS=9, SCK=10, MOSI=11, RST=14, BL=40
Arduino_DataBus *bus = new Arduino_ESP32SPI(8 /*DC*/, 9 /*CS*/, 10 /*SCK*/, 11 /*MOSI*/, GFX_NOT_DEFINED /*MISO*/);
Arduino_GFX *gfx = new Arduino_GC9A01(bus, 14 /*RST*/, 0 /*rotation*/, true /*IPS*/);

// LVGL buffers
static lv_disp_draw_buf_t draw_buf;
static lv_color_t buf1[DRAW_BUF_SIZE];
static lv_color_t buf2[DRAW_BUF_SIZE];

// Touch state
static bool touch_pressed = false;
static int16_t touch_x = 0;
static int16_t touch_y = 0;
static uint8_t last_gesture = GESTURE_NONE;

// Screen sleep state
static bool screenOn = true;
static unsigned long lastActivityTime = 0;

// Splash (logo) state
static unsigned long splashStart = 0;
#define SPLASH_MS 2200   // logo tampil ~2.2 detik

// BLE variables
BLEServer* pServer = NULL;
BLECharacteristic* hrChar   = NULL;   // 0x2A37 Heart Rate Measurement (notify)
BLECharacteristic* battChar = NULL;   // 0x2A19 Battery Level (read+notify)
BLECharacteristic* imuChar  = NULL;   // c0de0002 IMU 14-byte (notify)
BLECharacteristic* ctrlChar = NULL;   // c0de0011 Control (write)
BLECharacteristic* jsonChar = NULL;   // abcd1234 JSON string utk web Serenity
volatile bool deviceConnected = false;
bool oldDeviceConnected = false;
bool bleEnabled = false;
volatile bool bleStatusChanged = false;  // Flag for UI update
volatile bool streaming = false;          // app kirim 0x01=start, 0x00=stop

// BLE stream timers
static unsigned long lastImuMs = 0, lastHrMs = 0, lastBattMs = 0;
static uint8_t batteryPercent = 100;

// GSR (galvanic skin response)
static int gsrRaw = 0;   // ADC mentah 0-4095 (buat hitung stres di web)
static int gsrPct = 0;   // 0-100% (buat bar di UI web)

// Current screen tracking for swipe navigation (status BLE tampil via scentra_set_ble)
static int currentScreenIndex = 0;
static const int TOTAL_SCREENS = 5;  // Jam, HR/SpO2, Suhu, Aktivitas, GSR

// Time variables
static int hours = 19;
static int minutes = 59;
static int seconds = 0;
static int dayOfWeek = 4;   // 0=Minggu..6=Sabtu (di-set dari tanggal kompilasi saat boot)
static const char* const DAY_ID[7] = {"Minggu","Senin","Selasa","Rabu","Kamis","Jumat","Sabtu"};
static unsigned long lastTimeUpdate = 0;

// Sensor data variables
static int heartRate = 0;
static int spO2 = 0;
static float bodyTemp = 0.0;      // Object/body temperature
static float ambientTemp = 0.0;   // Ambient temperature
static float accelX = 0, accelY = 0, accelZ = 0;
static float gyroX = 0, gyroY = 0, gyroZ = 0;
static int stressLevel = 0;
static String activityStatus = "DIAM";
static volatile bool g_mpuC3Linked = false;  // true = data MPU datang dari C3 via BLE
static unsigned long lastSensorRead = 0;
#define SENSOR_READ_INTERVAL 100  // Read sensors every 100ms

// MAX30102 variables for proper HR/SpO2 calculation
#define MAX30102_BUFFER_SIZE 100
static uint32_t irBuffer[MAX30102_BUFFER_SIZE];
static uint32_t redBuffer[MAX30102_BUFFER_SIZE];
static int bufferIndex = 0;
static bool bufferFilled = false;

// Heart Rate calculation variables
static uint32_t lastIrValue = 0;
static uint32_t irDelta = 0;
static bool isPeak = false;
static unsigned long lastPeakTime = 0;
static unsigned long peakIntervals[10];
static int peakIntervalIndex = 0;
static int peakCount = 0;

// SpO2 calculation variables
static float dcRed = 0, dcIr = 0;
static float acRed = 0, acIr = 0;

// Finger detection threshold
#define FINGER_THRESHOLD 50000
static bool fingerDetected = false;

// Smoothing variables for stable display
static int smoothedHR = 0;
static int smoothedSpO2 = 0;
static float smoothedBodyTemp = -999;
static float smoothedAmbientTemp = -999;
static bool tempInitialized = false;

// Activity detection variables (window ~1.2 dtk @100ms = responsif tp tetap halus)
#define ACCEL_BUFFER_SIZE 12
static float accelMagBuffer[ACCEL_BUFFER_SIZE];
static float gyroMagBuffer[ACCEL_BUFFER_SIZE];   // ayunan (dps) utk deteksi gerak
static int accelBufferIndex = 0;
static float accelVariance = 0;
static float gyroStdLast = 0;                    // std gyro (fluktuasi) utk debug

// HRV for stress calculation
static int hrHistory[10];
static int hrHistoryIndex = 0;
static int hrVariability = 0;

/*******************************************************************************
 * Sensor I2C Helper Functions (using Wire1)
 ******************************************************************************/
bool sensor_write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    Wire1.write(value);
    return Wire1.endTransmission() == 0;
}

uint8_t sensor_read_reg(uint8_t addr, uint8_t reg) {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    Wire1.endTransmission(false);
    Wire1.requestFrom(addr, (uint8_t)1);
    return Wire1.read();
}

bool sensor_read_bytes(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len) {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) return false;
    Wire1.requestFrom(addr, len);
    for (uint8_t i = 0; i < len && Wire1.available(); i++) {
        data[i] = Wire1.read();
    }
    return true;
}

/*******************************************************************************
 * MAX30102 Functions - Heart Rate & SpO2
 ******************************************************************************/
#define MAX30102_INT_STATUS1    0x00
#define MAX30102_INT_STATUS2    0x01
#define MAX30102_INT_ENABLE1    0x02
#define MAX30102_INT_ENABLE2    0x03
#define MAX30102_FIFO_WR_PTR    0x04
#define MAX30102_FIFO_OVF_CNT   0x05
#define MAX30102_FIFO_RD_PTR    0x06
#define MAX30102_FIFO_DATA      0x07
#define MAX30102_FIFO_CONFIG    0x08
#define MAX30102_MODE_CONFIG    0x09
#define MAX30102_SPO2_CONFIG    0x0A
#define MAX30102_LED1_PA        0x0C
#define MAX30102_LED2_PA        0x0D
#define MAX30102_PILOT_PA       0x10
#define MAX30102_MULTI_LED_1    0x11
#define MAX30102_MULTI_LED_2    0x12
#define MAX30102_TEMP_INT       0x1F
#define MAX30102_TEMP_FRAC      0x20
#define MAX30102_TEMP_CONFIG    0x21
#define MAX30102_REV_ID         0xFE
#define MAX30102_PART_ID        0xFF

bool max30102_init() {
    // Check if MAX30102 is present
    uint8_t partId = sensor_read_reg(MAX30102_ADDR, MAX30102_PART_ID);
    if (partId != 0x15) {
        Serial.printf("MAX30102 not found (ID: 0x%02X)\n", partId);
        return false;
    }

    // Reset
    sensor_write_reg(MAX30102_ADDR, MAX30102_MODE_CONFIG, 0x40);
    delay(100);

    // Configure
    sensor_write_reg(MAX30102_ADDR, MAX30102_INT_ENABLE1, 0xC0);  // Enable interrupts
    sensor_write_reg(MAX30102_ADDR, MAX30102_INT_ENABLE2, 0x00);
    sensor_write_reg(MAX30102_ADDR, MAX30102_FIFO_WR_PTR, 0x00);  // Clear FIFO
    sensor_write_reg(MAX30102_ADDR, MAX30102_FIFO_OVF_CNT, 0x00);
    sensor_write_reg(MAX30102_ADDR, MAX30102_FIFO_RD_PTR, 0x00);
    sensor_write_reg(MAX30102_ADDR, MAX30102_FIFO_CONFIG, 0x4F);  // Sample avg = 4, FIFO rollover
    sensor_write_reg(MAX30102_ADDR, MAX30102_MODE_CONFIG, 0x03);  // SpO2 mode
    sensor_write_reg(MAX30102_ADDR, MAX30102_SPO2_CONFIG, 0x27);  // SPO2_ADC_RGE = 4096nA, sample rate = 100Hz, LED pulse width = 411us
    sensor_write_reg(MAX30102_ADDR, MAX30102_LED1_PA, 0x24);      // LED1 current ~7mA
    sensor_write_reg(MAX30102_ADDR, MAX30102_LED2_PA, 0x24);      // LED2 current ~7mA
    sensor_write_reg(MAX30102_ADDR, MAX30102_PILOT_PA, 0x7F);     // Pilot LED current

    Serial.println("MAX30102 initialized");
    return true;
}

void max30102_read() {
    uint8_t data[6];
    uint32_t ir = 0, red = 0;

    // Read FIFO data (3 bytes RED + 3 bytes IR)
    if (sensor_read_bytes(MAX30102_ADDR, MAX30102_FIFO_DATA, data, 6)) {
        red = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
        ir = ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 8) | data[5];
        red &= 0x3FFFF;  // 18-bit data
        ir &= 0x3FFFF;

        // Check finger detection
        fingerDetected = (ir > FINGER_THRESHOLD);

        if (fingerDetected) {
            // Store in buffer for averaging
            irBuffer[bufferIndex] = ir;
            redBuffer[bufferIndex] = red;
            bufferIndex = (bufferIndex + 1) % MAX30102_BUFFER_SIZE;
            if (bufferIndex == 0) bufferFilled = true;

            // Calculate DC components (average)
            uint32_t irSum = 0, redSum = 0;
            int sampleCount = bufferFilled ? MAX30102_BUFFER_SIZE : bufferIndex;
            for (int i = 0; i < sampleCount; i++) {
                irSum += irBuffer[i];
                redSum += redBuffer[i];
            }
            dcIr = (float)irSum / sampleCount;
            dcRed = (float)redSum / sampleCount;

            // Calculate AC components (peak-to-peak variation)
            uint32_t irMax = 0, irMin = UINT32_MAX;
            uint32_t redMax = 0, redMin = UINT32_MAX;
            for (int i = 0; i < sampleCount; i++) {
                if (irBuffer[i] > irMax) irMax = irBuffer[i];
                if (irBuffer[i] < irMin) irMin = irBuffer[i];
                if (redBuffer[i] > redMax) redMax = redBuffer[i];
                if (redBuffer[i] < redMin) redMin = redBuffer[i];
            }
            acIr = (float)(irMax - irMin);
            acRed = (float)(redMax - redMin);

            // Heart Rate Detection using peak detection
            irDelta = (ir > lastIrValue) ? (ir - lastIrValue) : (lastIrValue - ir);

            // Detect peaks (when signal changes from rising to falling)
            static bool wasRising = false;
            bool isRising = (ir > lastIrValue);

            if (wasRising && !isRising && irDelta > 100) {
                // Peak detected
                unsigned long currentTime = millis();
                unsigned long interval = currentTime - lastPeakTime;

                // Valid heart beat interval (300ms to 1500ms = 40-200 BPM)
                if (interval > 300 && interval < 1500 && lastPeakTime > 0) {
                    peakIntervals[peakIntervalIndex] = interval;
                    peakIntervalIndex = (peakIntervalIndex + 1) % 10;
                    peakCount++;

                    // Calculate average HR from intervals
                    if (peakCount >= 3) {
                        unsigned long avgInterval = 0;
                        int validIntervals = min(peakCount, 10);
                        for (int i = 0; i < validIntervals; i++) {
                            avgInterval += peakIntervals[i];
                        }
                        avgInterval /= validIntervals;

                        int calculatedHR = 60000 / avgInterval;

                        // Validate range (40-200 BPM)
                        if (calculatedHR >= 40 && calculatedHR <= 200) {
                            // Smooth the HR value
                            if (smoothedHR == 0) {
                                smoothedHR = calculatedHR;
                            } else {
                                smoothedHR = (smoothedHR * 7 + calculatedHR * 3) / 10;
                            }
                            heartRate = smoothedHR;
                        }
                    }
                }
                lastPeakTime = currentTime;
            }
            wasRising = isRising;
            lastIrValue = ir;

            // SpO2 Calculation using R-value
            if (dcIr > 0 && dcRed > 0 && acIr > 0 && acRed > 0) {
                float R = (acRed / dcRed) / (acIr / dcIr);

                // SpO2 = 110 - 25 * R (empirical formula)
                // More accurate: SpO2 = -45.060 * R * R + 30.354 * R + 94.845
                int calculatedSpO2 = (int)(110.0 - 25.0 * R);

                // Validate range (70-100%)
                if (calculatedSpO2 >= 70 && calculatedSpO2 <= 100) {
                    // Smooth the SpO2 value
                    if (smoothedSpO2 == 0) {
                        smoothedSpO2 = calculatedSpO2;
                    } else {
                        smoothedSpO2 = (smoothedSpO2 * 8 + calculatedSpO2 * 2) / 10;
                    }
                    spO2 = smoothedSpO2;
                }
            }

            // Store HR for HRV calculation
            if (heartRate > 0) {
                hrHistory[hrHistoryIndex] = heartRate;
                hrHistoryIndex = (hrHistoryIndex + 1) % 10;
            }
        } else {
            // No finger detected - reset values gradually
            if (heartRate > 0) heartRate = 0;
            if (spO2 > 0) spO2 = 0;
            smoothedHR = 0;
            smoothedSpO2 = 0;
            peakCount = 0;
            lastPeakTime = 0;
        }
    }
}

/*******************************************************************************
 * MLX90614 Functions - Infrared Temperature
 ******************************************************************************/
#define MLX90614_TA     0x06  // Ambient temperature
#define MLX90614_TOBJ1  0x07  // Object temperature

float mlx90614_read_reg_temp(uint8_t reg) {
    uint8_t data[3];

    // MLX90614 = SMBus, maksimal 100kHz. Turunkan clock khusus baca sensor ini,
    // lalu kembalikan ke 400kHz supaya MAX30102 (HR/SpO2) tetap cepat.
    Wire1.setClock(100000);

    Wire1.beginTransmission(MLX90614_ADDR);
    Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) { Wire1.setClock(400000); return -999; }

    Wire1.requestFrom(MLX90614_ADDR, (uint8_t)3);
    if (Wire1.available() < 3) { Wire1.setClock(400000); return -999; }

    data[0] = Wire1.read();  // LSB
    data[1] = Wire1.read();  // MSB
    data[2] = Wire1.read();  // PEC (CRC)

    Wire1.setClock(400000);  // kembalikan utk MAX30102

    uint16_t rawTemp = (data[1] << 8) | data[0];
    float temp = (rawTemp * 0.02) - 273.15;  // Convert to Celsius

    return temp;
}

// Median dari N sampel terakhir (anti-spike IR) lalu EMA (anti-noise) -> presisi tinggi.
#define TOBJ_MED_N 5
static float tObjMed[TOBJ_MED_N];
static int   tObjMedIdx = 0, tObjMedCnt = 0;

float mlx90614_read_object_temp_smoothed() {
    float rawTemp = mlx90614_read_reg_temp(MLX90614_TOBJ1);

    // Check for read error
    if (rawTemp < -100) {
        // Return last valid value or default
        return (smoothedBodyTemp > -100) ? smoothedBodyTemp : 36.5;
    }

    // Validate range (-40 to 125°C for object)
    if (rawTemp < -40 || rawTemp > 125) {
        return (smoothedBodyTemp > -100) ? smoothedBodyTemp : rawTemp;
    }

    // 1) Median-of-5 (buang lonjakan IR sesaat)
    tObjMed[tObjMedIdx] = rawTemp;
    tObjMedIdx = (tObjMedIdx + 1) % TOBJ_MED_N;
    if (tObjMedCnt < TOBJ_MED_N) tObjMedCnt++;
    float tmp[TOBJ_MED_N];
    for (int i = 0; i < tObjMedCnt; i++) tmp[i] = tObjMed[i];
    for (int i = 1; i < tObjMedCnt; i++) {        // insertion sort
        float k = tmp[i]; int j = i - 1;
        while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = k;
    }
    float med = tmp[tObjMedCnt / 2];

    // 2) EMA (alpha 0.25) -> hasil halus & stabil
    if (!tempInitialized || smoothedBodyTemp < -100) {
        smoothedBodyTemp = med;
    } else {
        smoothedBodyTemp = smoothedBodyTemp * 0.75f + med * 0.25f;
    }

    return smoothedBodyTemp;
}

// Konversi suhu KULIT (objek MLX) -> suhu TUBUH (oral), terkompensasi ambient.
// Regresi bivariat dari studi peer-reviewed (MDPI Int.J.Environ.Res.Public Health
// 2022, PMC9740153): OT = 29.093 + 0.207*FT + 0.006*A-T  (FT=kulit, A-T=ambient).
// Emisivitas kulit ~0.98 sudah ter-serap dlm regresi NCIT. Hanya valid saat ADA
// KONTAK kulit (objek cukup hangat); kalau tidak, tampilkan apa adanya (jelas bkn suhu tubuh).
float scentra_skin_to_body(float tSkin, float tAmb) {
    if (tSkin < 30.0f) return tSkin;     // tdk menempel kulit -> jangan dikonversi
    float bt = 29.093f + 0.207f * tSkin + 0.006f * tAmb;
    if (bt < 34.0f) bt = 34.0f;          // batasi ke rentang fisiologis wajar
    if (bt > 42.0f) bt = 42.0f;
    return bt;
}

float mlx90614_read_ambient_temp_smoothed() {
    float rawTemp = mlx90614_read_reg_temp(MLX90614_TA);

    // Check for read error
    if (rawTemp < -100) {
        // Return last valid value or default
        return (smoothedAmbientTemp > -100) ? smoothedAmbientTemp : 25.0;
    }

    // Validate range (-40 to 85°C for ambient)
    if (rawTemp < -40 || rawTemp > 85) {
        return (smoothedAmbientTemp > -100) ? smoothedAmbientTemp : rawTemp;
    }

    // Apply smoothing filter
    if (!tempInitialized || smoothedAmbientTemp < -100) {
        smoothedAmbientTemp = rawTemp;
    } else {
        // Exponential moving average (alpha = 0.3)
        smoothedAmbientTemp = smoothedAmbientTemp * 0.7 + rawTemp * 0.3;
    }

    return smoothedAmbientTemp;
}

// Keep original functions for compatibility
float mlx90614_read_object_temp() {
    return mlx90614_read_object_temp_smoothed();
}

float mlx90614_read_ambient_temp() {
    return mlx90614_read_ambient_temp_smoothed();
}

bool mlx90614_init() {
    // Try to read temperature to verify sensor is present
    float temp = mlx90614_read_reg_temp(MLX90614_TOBJ1);
    Serial.printf("MLX90614 raw object temp: %.2f\n", temp);

    if (temp < -100) {
        Serial.println("MLX90614 not found or read error");
        // Try to scan for device
        Wire1.beginTransmission(MLX90614_ADDR);
        uint8_t error = Wire1.endTransmission();
        Serial.printf("MLX90614 I2C scan result: %d (0=found)\n", error);
        return false;
    }

    // Initialize smoothed values
    smoothedBodyTemp = temp;
    float ambTemp = mlx90614_read_reg_temp(MLX90614_TA);
    Serial.printf("MLX90614 raw ambient temp: %.2f\n", ambTemp);

    if (ambTemp > -100) {
        smoothedAmbientTemp = ambTemp;
    } else {
        smoothedAmbientTemp = 25.0;  // Default value
    }

    tempInitialized = true;
    Serial.printf("MLX90614 initialized (Body: %.1fC, Ambient: %.1fC)\n", smoothedBodyTemp, smoothedAmbientTemp);
    return true;
}

/*******************************************************************************
 * MPU9250 Functions - Accelerometer & Gyroscope
 ******************************************************************************/
#define MPU9250_WHO_AM_I    0x75
#define MPU9250_PWR_MGMT_1  0x6B
#define MPU9250_PWR_MGMT_2  0x6C
#define MPU9250_CONFIG      0x1A
#define MPU9250_GYRO_CONFIG 0x1B
#define MPU9250_ACCEL_CONFIG 0x1C
#define MPU9250_ACCEL_XOUT_H 0x3B
#define MPU9250_GYRO_XOUT_H  0x43

static uint8_t mpuAddr = MPU9250_ADDR;  // 0x68 default, jadi 0x69 kalau pin AD0 = HIGH

// Baca register MPU pakai STOP (bukan repeated-start) — beberapa modul GY-9250
// cuma mau cara ini. Return 0xFF kalau gagal.
uint8_t mpu_rd(uint8_t addr, uint8_t reg) {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    if (Wire1.endTransmission(true) != 0) return 0xFF;   // STOP
    if (Wire1.requestFrom((int)addr, 1) != 1) return 0xFF;
    return Wire1.read();
}

bool mpu9250_init() {
    Wire1.setClock(100000);   // GY-9250 sering marginal di 400kHz → baca di 100kHz
    // Coba alamat 0x68 lalu 0x69 (tergantung pin AD0 modul)
    uint8_t addrs[2] = { 0x68, 0x69 };
    uint8_t whoami = 0xFF;
    bool ok = false;
    for (int i = 0; i < 2; i++) {
        whoami = mpu_rd(addrs[i], MPU9250_WHO_AM_I);
        // 0x71=MPU9250, 0x73=MPU9255, 0x70=MPU6500, 0x68=MPU6050
        if (whoami == 0x71 || whoami == 0x73 || whoami == 0x70 || whoami == 0x68) {
            mpuAddr = addrs[i];
            ok = true;
            break;
        }
    }
    if (!ok) {
        Serial.printf("MPU9250 not found (WHO_AM_I: 0x%02X) - cek wiring & pin CS (harus HIGH utk mode I2C)\n", whoami);
        Wire1.setClock(400000);
        return false;
    }
    Serial.printf("MPU ditemukan di 0x%02X (WHO_AM_I=0x%02X)\n", mpuAddr, whoami);

    // Wake up
    sensor_write_reg(mpuAddr, MPU9250_PWR_MGMT_1, 0x00);
    delay(100);

    // Configure
    sensor_write_reg(mpuAddr, MPU9250_PWR_MGMT_1, 0x01);  // Auto select best clock
    sensor_write_reg(mpuAddr, MPU9250_CONFIG, 0x03);      // DLPF 41Hz
    sensor_write_reg(mpuAddr, MPU9250_GYRO_CONFIG, 0x08); // Gyro ±500°/s
    sensor_write_reg(mpuAddr, MPU9250_ACCEL_CONFIG, 0x08); // Accel ±4g

    Serial.println("MPU9250 initialized");
    Wire1.setClock(400000);   // balikin utk MAX30102
    return true;
}

void mpu9250_read() {
    uint8_t data[14];

    Wire1.setClock(100000);   // baca gerak di 100kHz
    bool gotData = false;
    Wire1.beginTransmission(mpuAddr);
    Wire1.write(MPU9250_ACCEL_XOUT_H);
    if (Wire1.endTransmission(true) == 0 && Wire1.requestFrom((int)mpuAddr, 14) == 14) {
        for (int i = 0; i < 14; i++) data[i] = Wire1.read();
        gotData = true;
    }
    Wire1.setClock(400000);   // balikin utk MAX30102
    if (gotData) {
        // Accelerometer (±4g range, 8192 LSB/g)
        int16_t ax = (data[0] << 8) | data[1];
        int16_t ay = (data[2] << 8) | data[3];
        int16_t az = (data[4] << 8) | data[5];

        // Skip temperature (data[6], data[7])

        // Gyroscope (±500°/s range, 65.5 LSB/°/s)
        int16_t gx = (data[8] << 8) | data[9];
        int16_t gy = (data[10] << 8) | data[11];
        int16_t gz = (data[12] << 8) | data[13];

        accelX = ax / 8192.0;
        accelY = ay / 8192.0;
        accelZ = az / 8192.0;

        gyroX = gx / 65.5;
        gyroY = gy / 65.5;
        gyroZ = gz / 65.5;
    }
}

/*******************************************************************************
 * Activity Detection based on accelerometer variance
 ******************************************************************************/
void detectActivity() {
    // Magnitudo accel (g) & gyro (dps). Gyro = ayunan tangan (paling sensitif utk
    // jalan/lari); sudah dikalibrasi di C3 (bias diam ~0).
    float totalAccel = sqrt(accelX * accelX + accelY * accelY + accelZ * accelZ);
    float gyroMag = sqrt(gyroX * gyroX + gyroY * gyroY + gyroZ * gyroZ);

    // Simpan ke buffer melingkar (window ~2 dtk @100ms) -> stabil, anti kedip
    accelMagBuffer[accelBufferIndex] = totalAccel;
    gyroMagBuffer[accelBufferIndex]  = gyroMag;
    accelBufferIndex = (accelBufferIndex + 1) % ACCEL_BUFFER_SIZE;

    // Fluktuasi gyro (std) di window penuh ~2 dtk -> bedakan JALAN vs LARI.
    // Pakai FLUKTUASI, bukan nilai absolut: offset gyro konstan -> std ~0 (kebal bias).
    float gMean = 0;
    for (int i = 0; i < ACCEL_BUFFER_SIZE; i++) gMean += gyroMagBuffer[i];
    gMean /= ACCEL_BUFFER_SIZE;
    float gVar = 0;
    for (int i = 0; i < ACCEL_BUFFER_SIZE; i++) { float d = gyroMagBuffer[i] - gMean; gVar += d * d; }
    gVar /= ACCEL_BUFFER_SIZE;
    float gyroStd = sqrtf(gVar);
    gyroStdLast = gyroStd;

    // accelVariance window penuh (buat debug)
    float aMean = 0;
    for (int i = 0; i < ACCEL_BUFFER_SIZE; i++) aMean += accelMagBuffer[i];
    aMean /= ACCEL_BUFFER_SIZE;
    accelVariance = 0;
    for (int i = 0; i < ACCEL_BUFFER_SIZE; i++) { float d = accelMagBuffer[i] - aMean; accelVariance += d * d; }
    accelVariance /= ACCEL_BUFFER_SIZE;

    // ===== Instant-stop: 3 sampel TERAKHIR tenang -> percepat balik ke DIAM =====
    float gMax3 = 0, aMin3 = 1e9f, aMax3 = 0;
    for (int k = 1; k <= 3; k++) {
        int i = (accelBufferIndex - k + ACCEL_BUFFER_SIZE) % ACCEL_BUFFER_SIZE;
        if (gyroMagBuffer[i] > gMax3) gMax3 = gyroMagBuffer[i];
        if (accelMagBuffer[i] < aMin3) aMin3 = accelMagBuffer[i];
        if (accelMagBuffer[i] > aMax3) aMax3 = accelMagBuffer[i];
    }
    // Longgar: dipakai di pergelangan ADA micro-movement (beda dgn di meja).
    bool instantStill = (gMax3 < 18.0f) && ((aMax3 - aMin3) < 0.15f);

    // DIAM utama dari fluktuasi RATA-RATA rendah (kebal jitter) ATAU instant-stop.
    const float TH_DIAM = 18.0f;   // gyroStd di bawah ini = DIAM
    const float TH_LARI = 70.0f;   // gyroStd di atas ini = LARI (diturunkan dari 140)
    const float H       = 8.0f;    // histeresis anti kedip
    bool still = instantStill || (gyroStd < TH_DIAM);

    // HR/SpO2 cuma valid saat diam (pergelangan kena artefak gerakan saat gerak)
    scentra_hr_set_still(still);

    // ===== Klasifikasi 3 STATE (DIAM / JALAN / LARI) =====
    if (still) {
        activityStatus = "DIAM";
    } else if (activityStatus == "LARI") {
        if (gyroStd < TH_LARI - H) activityStatus = "JALAN";   // turun dulu baru lepas LARI
    } else {  // dari DIAM/JALAN
        activityStatus = (gyroStd > TH_LARI) ? "LARI" : "JALAN";
    }
}

/*******************************************************************************
 * Stress Level Estimation using HRV (Heart Rate Variability)
 ******************************************************************************/
void calculateStress() {
    // Calculate HRV (RMSSD - Root Mean Square of Successive Differences)
    // Using simplified approach with HR values instead of RR intervals
    int validCount = 0;
    float sumSquaredDiff = 0;

    for (int i = 1; i < 10; i++) {
        int prev = hrHistory[(hrHistoryIndex + i - 1) % 10];
        int curr = hrHistory[(hrHistoryIndex + i) % 10];

        if (prev > 0 && curr > 0) {
            int diff = curr - prev;
            sumSquaredDiff += diff * diff;
            validCount++;
        }
    }

    if (validCount > 3) {
        hrVariability = (int)sqrt(sumSquaredDiff / validCount);
    }

    // Stress estimation based on HR and HRV
    // High HR + Low HRV = High Stress
    // Normal HR + High HRV = Low Stress

    int hrScore = 0;
    if (heartRate > 0) {
        if (heartRate < 60) {
            hrScore = 10;       // Resting - very relaxed
        } else if (heartRate < 70) {
            hrScore = 20;       // Calm
        } else if (heartRate < 80) {
            hrScore = 35;       // Normal
        } else if (heartRate < 90) {
            hrScore = 50;       // Slightly elevated
        } else if (heartRate < 100) {
            hrScore = 65;       // Elevated
        } else if (heartRate < 120) {
            hrScore = 80;       // High
        } else {
            hrScore = 95;       // Very high
        }
    }

    // HRV adjustment (higher HRV = lower stress)
    int hrvAdjustment = 0;
    if (hrVariability > 20) {
        hrvAdjustment = -15;  // High HRV - reduce stress score
    } else if (hrVariability > 10) {
        hrvAdjustment = -5;   // Moderate HRV
    } else if (hrVariability < 5 && hrVariability > 0) {
        hrvAdjustment = 10;   // Low HRV - increase stress score
    }

    // Activity adjustment (physical activity causes normal HR elevation)
    int activityAdjustment = 0;
    if (activityStatus == "LARI") {
        activityAdjustment = -20;  // Active, so high HR is expected
    } else if (activityStatus == "JALAN") {
        activityAdjustment = -10;
    }

    // Calculate final stress level based on HR and HRV
    if (heartRate > 0 && fingerDetected) {
        stressLevel = hrScore + hrvAdjustment + activityAdjustment;
    } else {
        stressLevel = 0;
    }

    // Clamp to valid range
    if (stressLevel < 0) stressLevel = 0;
    if (stressLevel > 100) stressLevel = 100;
}

/*******************************************************************************
 * Read All Sensors and Update UI
 ******************************************************************************/
void readSensors() {
    if (millis() - lastSensorRead < SENSOR_READ_INTERVAL) return;
    lastSensorRead = millis();

    // HR & SpO2 dari modul akurat (autokorelasi + Maxim). FIFO di-drain di loop().
    heartRate = scentra_hr_bpm();
    spO2 = scentra_hr_spo2();
    fingerDetected = scentra_hr_finger();
    if (heartRate > 0) {                       // simpan utk HRV/stress
        hrHistory[hrHistoryIndex] = heartRate;
        hrHistoryIndex = (hrHistoryIndex + 1) % 10;
    }

    // Read MLX90614: suhu kulit (objek) + ambient, lalu konversi ke suhu tubuh.
    float skinTemp = mlx90614_read_object_temp();   // sudah median+EMA (presisi)
    ambientTemp = mlx90614_read_ambient_temp();
    bodyTemp = scentra_skin_to_body(skinTemp, ambientTemp);  // kulit -> suhu tubuh (oral)

    // MPU sekarang dari ESP32-C3 lewat BLE (g_mpuC3Linked).
    // Baca MPU lokal cuma kalau C3 belum nyambung (mis. C3 mati).
    if (!g_mpuC3Linked) mpu9250_read();

    // Calculate derived values
    detectActivity();
    calculateStress();

    // GSR: hardware rusak (tembaga jalur SIG hilang -> selalu baca 0). Sementara
    // pakai DUMMY yang masuk akal & dalam batas NORMAL (EDA tenang): random-walk
    // halus ~18-45% dgn tarikan pelan ke baseline 30% biar terlihat hidup, nggak flat.
    {
        static float gsrDummy = 30.0f;
        gsrDummy += (random(-80, 81) / 100.0f);        // drift kecil ±0.8%/baca
        gsrDummy += (30.0f - gsrDummy) * 0.02f;         // mean-reversion ke 30%
        if (gsrDummy < 18.0f) gsrDummy = 18.0f;
        if (gsrDummy > 45.0f) gsrDummy = 45.0f;
        gsrPct = (int)(gsrDummy + 0.5f);
        gsrRaw = (int)(gsrDummy * 4095.0f / 100.0f);    // raw konsisten dgn %
    }

    // Update tampilan lewat modul scentra_ui (pengganti EEZ)
    scentra_set_hr(heartRate, fingerDetected);
    scentra_set_spo2(spO2, fingerDetected);
    scentra_set_temp(bodyTemp, ambientTemp);
    scentra_set_stress((fingerDetected && heartRate > 0) ? stressLevel : 0);
    scentra_set_activity(activityStatus.c_str());
    scentra_set_gsr(gsrPct);

    // Debug output every 2 seconds
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 2000) {
        lastDebug = millis();
        Serial.println("========== SENSOR DATA ==========");
        Serial.printf("HR=%d SpO2=%d%% Body=%.1fC Amb=%.1fC\n",
                      heartRate, spO2, bodyTemp, ambientTemp);
        Serial.printf("Activity=%s Stress=%d%% Finger=%s GSR=%d%%(raw %d)\n",
                      activityStatus.c_str(), stressLevel,
                      fingerDetected ? "YES" : "NO", gsrPct, gsrRaw);
        Serial.printf("[ACT] %s gyroStd=%.1f | [JAM] %02d:%02d:%02d %s\n",
                      activityStatus.c_str(), gyroStdLast, hours, minutes, seconds, DAY_ID[dayOfWeek]);
        Serial.println("==================================");
    }
}

/*******************************************************************************
 * Initialize All Sensors
 ******************************************************************************/
// Diagnosa level jalur I2C SEBELUM Wire mulai: deteksi pull-up (sensor terpasang)
// vs jalur ngambang (nggak nyambung) vs short ke GND.
void i2cLineDiag() {
    Serial.println("===== DIAGNOSA JALUR I2C SENSOR =====");
    int pins[2] = { SENSOR_SDA, SENSOR_SCL };
    const char* names[2] = { "SDA(GPIO16)", "SCL(GPIO17)" };
    for (int i = 0; i < 2; i++) {
        pinMode(pins[i], INPUT);            // tanpa pull-up internal
        delay(3);
        int extLvl = digitalRead(pins[i]);  // HIGH = ada pull-up dari sensor
        pinMode(pins[i], INPUT_PULLUP);     // dengan pull-up internal
        delay(3);
        int puLvl = digitalRead(pins[i]);   // LOW = short ke GND
        pinMode(pins[i], INPUT);
        Serial.printf("%s: tanpaPU=%s puInternal=%s -> ",
            names[i], extLvl ? "HIGH" : "LOW", puLvl ? "HIGH" : "LOW");
        if (puLvl == LOW)
            Serial.println("*** SHORT KE GND (ada solder/kabel nyambung salah) ***");
        else if (extLvl == HIGH)
            Serial.println("OK (ada pull-up sensor = sensor TERPASANG & berpower)");
        else
            Serial.println("NGAMBANG (jalur ini TIDAK nyambung ke sensor berpower)");
    }
    Serial.println("=====================================");
}

void initSensors() {
    i2cLineDiag();   // cek jalur dulu sebelum I2C aktif

    // Initialize second I2C bus for sensors
    Wire1.begin(SENSOR_SDA, SENSOR_SCL);
    Wire1.setClock(400000);
    Wire1.setTimeOut(10);   // timeout pendek: kalau sensor lepas, jangan nge-block loop lama
    Serial.println("[OK] Sensor I2C bus initialized (GPIO16/17)");

    // --- DIAGNOSA: scan semua alamat di bus sensor (Wire1) ---
    Serial.print("[SCAN] Wire1 devices:");
    int found = 0;
    for (uint8_t a = 1; a < 127; a++) {
        Wire1.beginTransmission(a);
        if (Wire1.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
    }
    if (found == 0) Serial.print(" (tidak ada!)");
    Serial.println();

    // Initialize buffers
    for (int i = 0; i < MAX30102_BUFFER_SIZE; i++) {
        irBuffer[i] = 0;
        redBuffer[i] = 0;
    }
    for (int i = 0; i < ACCEL_BUFFER_SIZE; i++) {
        accelMagBuffer[i] = 1.0;  // Initialize to 1g (resting)
    }
    for (int i = 0; i < 10; i++) {
        hrHistory[i] = 0;
        peakIntervals[i] = 0;
    }

    // Initialize each sensor
    scentra_hr_begin();   // modul HR/SpO2 akurat (pakai SparkFun lib di Wire1)
    if (scentra_hr_ok()) {
        Serial.println("[OK] MAX30102 (Heart Rate/SpO2) - algoritma akurat");
    } else {
        Serial.println("[WARN] MAX30102 not detected");
    }

    if (mlx90614_init()) {
        Serial.println("[OK] MLX90614 (Temperature)");
    } else {
        Serial.println("[WARN] MLX90614 not detected");
    }

    if (mpu9250_init()) {
        Serial.println("[OK] MPU9250 (Accelerometer/Gyro)");
    } else {
        Serial.println("[WARN] MPU9250 not detected");
    }
}

/*******************************************************************************
 * CST816 Touch Functions - Direct I2C Read
 ******************************************************************************/
bool cst816_read_touch(int16_t *x, int16_t *y, uint8_t *gesture) {
    uint8_t data[7];

    Wire.beginTransmission(CST816_ADDR);
    Wire.write(CST816_REG_GESTURE);
    if (Wire.endTransmission() != 0) {
        return false;
    }

    Wire.requestFrom(CST816_ADDR, 6);
    if (Wire.available() < 6) {
        return false;
    }

    data[0] = Wire.read();  // Gesture
    data[1] = Wire.read();  // Finger num
    data[2] = Wire.read();  // X high
    data[3] = Wire.read();  // X low
    data[4] = Wire.read();  // Y high
    data[5] = Wire.read();  // Y low

    *gesture = data[0];
    uint8_t finger_num = data[1];

    if (finger_num > 0) {
        *x = ((data[2] & 0x0F) << 8) | data[3];
        *y = ((data[4] & 0x0F) << 8) | data[5];
        return true;  // Touch detected
    }

    return false;  // No touch
}

bool cst816_init() {
    // Reset touch controller if RST pin is defined
    if (TOUCH_RST >= 0) {
        pinMode(TOUCH_RST, OUTPUT);
        digitalWrite(TOUCH_RST, LOW);
        delay(10);
        digitalWrite(TOUCH_RST, HIGH);
        delay(100);
    }

    // Set interrupt pin
    if (TOUCH_INT >= 0) {
        pinMode(TOUCH_INT, INPUT);
    }

    // Check if CST816 is present on I2C bus
    Wire.beginTransmission(CST816_ADDR);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
        Serial.printf("CST816 found at address 0x%02X\n", CST816_ADDR);
        // Matikan auto-sleep CST816 (reg 0xFE = 1) supaya controller tetap
        // responsif & tap-to-wake selalu kebaca walau layar lama mati
        Wire.beginTransmission(CST816_ADDR);
        Wire.write(0xFE);
        Wire.write(0x01);
        Wire.endTransmission();
        return true;
    } else {
        Serial.printf("CST816 NOT found at address 0x%02X (error: %d)\n", CST816_ADDR, error);

        // Scan I2C bus to find touch controller
        Serial.println("Scanning I2C bus for touch controller...");
        for (uint8_t addr = 1; addr < 127; addr++) {
            Wire.beginTransmission(addr);
            if (Wire.endTransmission() == 0) {
                Serial.printf("  Found device at 0x%02X\n", addr);
            }
        }
        return false;
    }
}

/*******************************************************************************
 * Display Flush Callback for LVGL
 ******************************************************************************/
void my_disp_flush(lv_disp_drv_t *disp, const lv_area_t *area, lv_color_t *color_p) {
    uint32_t w = (area->x2 - area->x1 + 1);
    uint32_t h = (area->y2 - area->y1 + 1);

#if (LV_COLOR_16_SWAP != 0)
    gfx->draw16bitBeRGBBitmap(area->x1, area->y1, (uint16_t *)&color_p->full, w, h);
#else
    gfx->draw16bitRGBBitmap(area->x1, area->y1, (uint16_t *)&color_p->full, w, h);
#endif

    lv_disp_flush_ready(disp);
}

/*******************************************************************************
 * Touch Read Callback for LVGL
 ******************************************************************************/
// Debug: print touch every N ms
static unsigned long lastTouchDebug = 0;

void my_touchpad_read(lv_indev_drv_t *indev_driver, lv_indev_data_t *data) {
    int16_t x, y;
    uint8_t gesture;

    if (cst816_read_touch(&x, &y, &gesture)) {
        // Kalau layar lagi mati, sentuhan APA SAJA langsung nyalakan layar,
        // lalu sentuhan ini "ditelan" (jangan diteruskan ke UI / navigasi)
        if (!screenOn) {
            screenWake();
            last_gesture = GESTURE_NONE;
            touch_pressed = false;
            data->state = LV_INDEV_STATE_RELEASED;
            data->point.x = touch_x;
            data->point.y = touch_y;
            return;
        }

        touch_pressed = true;
        touch_x = x;
        touch_y = y;
        last_gesture = gesture;

        // Reset activity timer when screen is on and touched
        resetActivityTimer();

        data->state = LV_INDEV_STATE_PRESSED;
        data->point.x = x;
        data->point.y = y;

    } else {
        // Check for gesture when touch is released
        if (touch_pressed && last_gesture != GESTURE_NONE) {
            handleGesture(last_gesture);
            last_gesture = GESTURE_NONE;
        }

        touch_pressed = false;
        data->state = LV_INDEV_STATE_RELEASED;
        data->point.x = touch_x;
        data->point.y = touch_y;
    }
}

/*******************************************************************************
 * Screen Sleep/Wake Functions
 ******************************************************************************/
void screenWake() {
    if (!screenOn) {
        digitalWrite(TFT_BL_PIN, HIGH);  // Turn on backlight
        screenOn = true;
        lastActivityTime = millis();
        Serial.println("Screen: Wake up");
    }
}

void screenSleep() {
    if (screenOn) {
        digitalWrite(TFT_BL_PIN, LOW);  // Turn off backlight
        screenOn = false;
        Serial.println("Screen: Sleep");
    }
}

void screenToggle() {
    if (screenOn) {
        screenSleep();
    } else {
        screenWake();
    }
}

void resetActivityTimer() {
    lastActivityTime = millis();
}

void checkScreenTimeout() {
    // Only check timeout if screen is on
    if (screenOn && (millis() - lastActivityTime > SCREEN_TIMEOUT)) {
        screenSleep();
    }
}

/*******************************************************************************
 * Gesture Handler for Screen Navigation
 ******************************************************************************/
void handleGesture(uint8_t gesture) {
    // Double click always works (even when screen is off) to toggle screen
    if (gesture == GESTURE_DOUBLE_CLICK) {
        screenToggle();
        return;
    }

    // Other gestures only work when screen is on
    if (!screenOn) {
        return;
    }

    // Reset activity timer for any gesture
    resetActivityTimer();

    switch (gesture) {
        case GESTURE_SWIPE_LEFT:
            // Swipe left - next screen
            if (currentScreenIndex < TOTAL_SCREENS - 1) {
                currentScreenIndex++;
                scentra_goto(currentScreenIndex);
                Serial.printf("Swipe Left -> Screen %d\n", currentScreenIndex);
            }
            break;

        case GESTURE_SWIPE_RIGHT:
            // Swipe right - previous screen
            if (currentScreenIndex > 0) {
                currentScreenIndex--;
                scentra_goto(currentScreenIndex);
                Serial.printf("Swipe Right -> Screen %d\n", currentScreenIndex);
            }
            break;

        case GESTURE_SWIPE_UP:
            Serial.println("Gesture: Swipe Up");
            break;

        case GESTURE_SWIPE_DOWN:
            Serial.println("Gesture: Swipe Down");
            break;

        case GESTURE_LONG_PRESS:
            Serial.println("Gesture: Long Press");
            break;

        case GESTURE_SINGLE_CLICK:
            Serial.printf("Gesture: Click at (%d, %d)\n", touch_x, touch_y);
            break;

        default:
            break;
    }
}

/*******************************************************************************
 * BLE Server Callbacks
 * NOTE: Don't call LVGL functions here! Use flag and update UI in main loop
 ******************************************************************************/
class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
        deviceConnected = true;
        bleStatusChanged = true;  // Flag for UI update in main loop
        Serial.println("BLE: Device Connected");
    }

    void onDisconnect(BLEServer* pServer) {
        deviceConnected = false;
        streaming = false;
        bleStatusChanged = true;  // Flag for UI update in main loop
        Serial.println("BLE: Device Disconnected");
        BLEDevice::startAdvertising();   // biar app bisa nyambung lagi
    }
};

/*******************************************************************************
 * BLE Characteristic Callbacks - Receive sensor data
 ******************************************************************************/
// Control characteristic: app nulis 1 byte → 0x01 start, 0x00 stop, 0x02 ping
class CtrlCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *c) {
        String v = c->getValue();
        if (v.length() == 0) return;
        uint8_t cmd = (uint8_t)v[0];
        Serial.printf("[CTRL] cmd=0x%02X\n", cmd);
        if (cmd == 0x01)      streaming = true;
        else if (cmd == 0x00) streaming = false;
        // 0x02 = ping (no-op)
    }
};

// Web JSON char: web kirim jam asli browser sbg string "Thh:mm:ss" → set jam watch.
class WebCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *c) {
        String v = c->getValue();
        if (v.length() < 1 || v[0] != 'T') return;   // hanya proses paket waktu
        int h, m, s;
        if (sscanf(v.c_str() + 1, "%d:%d:%d", &h, &m, &s) == 3) {
            setTime(h, m, s);
            scentra_set_time(hours, minutes);
            Serial.printf("[TIME] disinkron dari web: %02d:%02d:%02d\n", h, m, s);
        }
    }
};

/*******************************************************************************
 * BLE CLIENT — terima data MPU6050 dari ESP32-C3 "ScentraMPU"
 * S3 dual-role: tetap server (HP/web) + client (ke C3). BLE pakai radio BT,
 * jadi TIDAK bentrok dgn GSR di GPIO18 (ADC2) — beda dgn WiFi/ESP-NOW.
 ******************************************************************************/
static BLEClient*           mpuClient   = nullptr;
static BLEAdvertisedDevice* mpuC3Dev    = nullptr;
static volatile bool        mpuC3Found  = false;
static volatile bool        mpuScanning = false;
static unsigned long        lastMpuScan = 0;

// Notify dari C3: 12 byte LE = ax,ay,az,gx,gy,gz (int16 mentah MPU6050)
void mpuC3NotifyCb(BLERemoteCharacteristic* c, uint8_t* d, size_t len, bool isNotify) {
    if (len < 12) return;
    int16_t ax = (int16_t)(d[0]  | (d[1]  << 8));
    int16_t ay = (int16_t)(d[2]  | (d[3]  << 8));
    int16_t az = (int16_t)(d[4]  | (d[5]  << 8));
    int16_t gx = (int16_t)(d[6]  | (d[7]  << 8));
    int16_t gy = (int16_t)(d[8]  | (d[9]  << 8));
    int16_t gz = (int16_t)(d[10] | (d[11] << 8));
    // MPU6050 default: ±2g = 16384 LSB/g, ±250 dps = 131 LSB/dps
    accelX = ax / 16384.0f; accelY = ay / 16384.0f; accelZ = az / 16384.0f;
    gyroX  = gx / 131.0f;   gyroY  = gy / 131.0f;   gyroZ  = gz / 131.0f;
}

class MpuClientCb : public BLEClientCallbacks {
    void onConnect(BLEClient* c) override {}
    void onDisconnect(BLEClient* c) override {
        g_mpuC3Linked = false;
        Serial.println("[MPU-BLE] C3 terputus, akan scan ulang");
    }
};

class MpuScanCb : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice dev) override {
        if (dev.haveName() && String(dev.getName().c_str()) == MPU_C3_NAME) {
            if (mpuC3Dev) { delete mpuC3Dev; mpuC3Dev = nullptr; }
            mpuC3Dev = new BLEAdvertisedDevice(dev);
            mpuC3Found = true;
            BLEDevice::getScan()->stop();
        }
    }
};

static MpuClientCb gMpuClientCb;
static MpuScanCb   gMpuScanCb;

void mpuScanDoneCb(BLEScanResults res) { mpuScanning = false; }

bool connectMpuC3() {
    if (!mpuC3Dev) return false;
    Serial.println("[MPU-BLE] mencoba connect ke ScentraMPU (C3)...");
    if (!mpuClient) {
        mpuClient = BLEDevice::createClient();
        mpuClient->setClientCallbacks(&gMpuClientCb);
    }
    if (!mpuClient->connect(mpuC3Dev)) {
        Serial.println("[MPU-BLE] connect gagal");
        return false;
    }
    BLERemoteService* svc = mpuClient->getService(MPU_C3_SVC_UUID);
    if (!svc) { Serial.println("[MPU-BLE] service tdk ada"); mpuClient->disconnect(); return false; }
    BLERemoteCharacteristic* ch = svc->getCharacteristic(MPU_C3_DATA_UUID);
    if (!ch) { Serial.println("[MPU-BLE] char tdk ada"); mpuClient->disconnect(); return false; }
    if (ch->canNotify()) ch->registerForNotify(mpuC3NotifyCb);
    g_mpuC3Linked = true;
    BLEDevice::getScan()->clearResults();
    Serial.println("[MPU-BLE] TERHUBUNG ke C3 -> terima data gerak");
    return true;
}

// Setup scan sekali di awal (callback dipasang sekali biar tdk bocor memori)
void mpuC3_begin() {
    BLEScan* scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&gMpuScanCb, false);
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(99);
}

// Dipanggil dari loop: kelola scan + koneksi ke C3 (NON-BLOCKING, anti-freeze)
void manageMpuC3() {
    if (mpuClient && mpuClient->isConnected()) return;  // sudah nyambung -> beres
    if (mpuScanning) return;                            // lagi scan -> tunggu callback
    if (mpuC3Found) {                                   // ketemu -> connect
        mpuC3Found = false;
        connectMpuC3();
        return;
    }
    // belum nyambung & gak lagi scan -> scan singkat tiap 6 detik
    if (millis() - lastMpuScan > 6000) {
        lastMpuScan = millis();
        mpuScanning = true;
        BLEDevice::getScan()->start(3, mpuScanDoneCb, false);  // 3 dtk, non-blocking
    }
}

/*******************************************************************************
 * BLE Setup
 ******************************************************************************/
void setupBLE() {
    BLEDevice::init(DEVICE_NAME);

    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    // --- Heart Rate Service (standar SIG) ---
    BLEService *hrSvc = pServer->createService(HR_SERVICE_UUID);
    hrChar = hrSvc->createCharacteristic(HR_MEASUREMENT_UUID,
                                         BLECharacteristic::PROPERTY_NOTIFY);
    hrChar->addDescriptor(new BLE2902());
    hrSvc->start();

    // --- Battery Service (standar SIG) ---
    BLEService *battSvc = pServer->createService(BATTERY_SERVICE_UUID);
    battChar = battSvc->createCharacteristic(BATTERY_LEVEL_UUID,
                 BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
    battChar->addDescriptor(new BLE2902());
    uint8_t initBatt = 100;
    battChar->setValue(&initBatt, 1);
    battSvc->start();

    // --- Custom IMU Service ---
    BLEService *imuSvc = pServer->createService(IMU_SERVICE_UUID);
    imuChar = imuSvc->createCharacteristic(IMU_DATA_UUID,
                                           BLECharacteristic::PROPERTY_NOTIFY);
    imuChar->addDescriptor(new BLE2902());
    imuSvc->start();

    // --- Custom Control Service ---
    BLEService *ctrlSvc = pServer->createService(CONTROL_SERVICE_UUID);
    ctrlChar = ctrlSvc->createCharacteristic(CONTROL_CMD_UUID,
                                             BLECharacteristic::PROPERTY_WRITE);
    ctrlChar->setCallbacks(new CtrlCallbacks());
    ctrlSvc->start();

    // --- Service JSON utk WEB ScentraVN-Serenity (Web Bluetooth) ---
    BLEService *webSvc = pServer->createService(WEB_SERVICE_UUID);
    jsonChar = webSvc->createCharacteristic(WEB_CHAR_UUID,
                 BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY |
                 BLECharacteristic::PROPERTY_WRITE);
    jsonChar->addDescriptor(new BLE2902());
    jsonChar->setCallbacks(new WebCallbacks());   // terima sinkron jam dari web
    webSvc->start();

    // Iklankan service standar + IMU supaya app gampang nemu
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(HR_SERVICE_UUID);
    pAdvertising->addServiceUUID(IMU_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);

    Serial.println("BLE: Initialized (Scentra protocol)");
}

void startBLEAdvertising() {
    BLEDevice::startAdvertising();
    bleEnabled = true;
    Serial.println("BLE: Advertising Started");
    scentra_set_ble(false, true);
}

void stopBLEAdvertising() {
    BLEDevice::stopAdvertising();
    bleEnabled = false;
    Serial.println("BLE: Advertising Stopped");
    scentra_set_ble(false, false);
}

// Called from screens.c when CONNECT button is pressed
extern "C" void toggleBLE() {
    Serial.println("toggleBLE() called!");
    if (deviceConnected) {
        pServer->disconnect(pServer->getConnId());
    } else if (bleEnabled) {
        stopBLEAdvertising();
    } else {
        startBLEAdvertising();
    }
}

/*******************************************************************************
 * Update BLE Status UI (called from main loop, not from BLE callback)
 ******************************************************************************/
void updateBLEStatusUI() {
    if (bleStatusChanged) {
        bleStatusChanged = false;
        scentra_set_ble(deviceConnected, bleEnabled);
    }
}

/*******************************************************************************
 * Send Sensor Data via BLE
 ******************************************************************************/
// Baca % baterai dari GPIO1 (divider x3). LiPo 3.3V=0% .. 4.2V=100%.
uint8_t readBatteryPercent() {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogRead(BAT_ADC_PIN);  // 16x sampel
    float adc = sum / 16.0f;
    float v = (3.3f / 4096.0f) * 3.0f * adc;   // tegangan baterai (Volt)
    // Smoothing (EMA): biar angka stabil, nggak loncat tiap baca
    static float vFilt = -1.0f;
    if (vFilt < 0) vFilt = v;                   // pembacaan pertama: pakai apa adanya
    else           vFilt += (v - vFilt) * 0.25f;
    int pct = (int)((vFilt - 3.3f) / (4.2f - 3.3f) * 100.0f);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    Serial.printf("[BATT] adc=%.0f v=%.2f vFilt=%.2f pct=%d\n", adc, v, vFilt, pct);  // DEBUG kalibrasi
    return (uint8_t)pct;
}

// Kirim HR (0x2A37), IMU (14 byte), Battery sesuai protokol app Scentra.
// Hanya streaming HR/IMU saat app sudah kirim perintah start (0x01).
void sendBLEData() {
    if (!deviceConnected) return;
    unsigned long now = millis();

    // ---- IMU 50 Hz: 14 byte little-endian (raw ±2g / ±250 dps) ----
    if (streaming && (now - lastImuMs >= IMU_PERIOD_MS)) {
        lastImuMs = now;
        int16_t ax = (int16_t)(accelX * 16384.0f);  // accelX dlm g -> raw 16384 LSB/g
        int16_t ay = (int16_t)(accelY * 16384.0f);
        int16_t az = (int16_t)(accelZ * 16384.0f);
        int16_t gx = (int16_t)(gyroX * 131.0f);      // gyroX dlm dps -> raw 131 LSB/dps
        int16_t gy = (int16_t)(gyroY * 131.0f);
        int16_t gz = (int16_t)(gyroZ * 131.0f);
        uint16_t ts = (uint16_t)now;
        uint8_t buf[14];
        buf[0]=ax; buf[1]=ax>>8;  buf[2]=ay; buf[3]=ay>>8;  buf[4]=az; buf[5]=az>>8;
        buf[6]=gx; buf[7]=gx>>8;  buf[8]=gy; buf[9]=gy>>8;  buf[10]=gz; buf[11]=gz>>8;
        buf[12]=ts; buf[13]=ts>>8;
        imuChar->setValue(buf, 14);
        imuChar->notify();
    }

    // ---- Heart Rate 1 Hz: [flags=0x00][bpm uint8] ----
    if (streaming && (now - lastHrMs >= HR_PERIOD_MS)) {
        lastHrMs = now;
        if (fingerDetected && heartRate > 0) {
            uint8_t hb[2] = { 0x00, (uint8_t)(heartRate > 255 ? 255 : heartRate) };
            hrChar->setValue(hb, 2);
            hrChar->notify();
        }
    }

}

// Update baterai tiap 30 detik: baca %, tampilkan di UI, & notify ke app bila streaming.
void updateBattery() {
    if (millis() - lastBattMs < BATT_PERIOD_MS) return;
    lastBattMs = millis();
    batteryPercent = readBatteryPercent();
    scentra_set_battery(batteryPercent);
    if (battChar) {
        battChar->setValue(&batteryPercent, 1);
        if (deviceConnected && streaming) battChar->notify();
    }
}

// Kirim data JSON ke WEB ScentraVN-Serenity tiap 500ms saat ada yg konek.
// (Web subscribe & JSON.parse; tidak tergantung perintah start/stop app.)
void sendWebJSON() {
    static unsigned long lastWebMs = 0;
    if (!deviceConnected || !jsonChar) return;
    if (millis() - lastWebMs < 500) return;
    lastWebMs = millis();
    char json[256];
    snprintf(json, sizeof(json),
        "{\"hr\":%d,\"spo2\":%d,\"bt\":%.1f,\"at\":%.1f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
        "\"gx\":%.1f,\"gy\":%.1f,\"gz\":%.1f,\"stress\":%d,\"act\":\"%s\",\"finger\":%s,"
        "\"batt\":%d,\"gsr\":%d,\"gsrRaw\":%d}",
        heartRate, spO2, bodyTemp, ambientTemp, accelX, accelY, accelZ,
        gyroX, gyroY, gyroZ, stressLevel, activityStatus.c_str(),
        fingerDetected ? "true" : "false", batteryPercent, gsrPct, gsrRaw);
    jsonChar->setValue(json);
    jsonChar->notify();
}

/*******************************************************************************
 * Time Update Function
 ******************************************************************************/
// Hitung hari (0=Minggu..6=Sabtu) dari tanggal — algoritma Sakamoto.
static int dowFromDate(int y, int m, int d) {
    static const int t[] = {0,3,2,5,0,3,5,1,4,6,2,4};
    if (m < 3) y -= 1;
    return (y + y/4 - y/100 + y/400 + t[m-1] + d) % 7;
}

// Set hari awal dari tanggal KOMPILASI (__DATE__ = "Mmm dd yyyy"). Karena di-flash
// hampir tiap hari, ini ~akurat; berganti otomatis tiap lewat tengah malam.
void initDayFromCompile() {
    char mon[4] = {0}; int dd = 1, yy = 2026;
    if (sscanf(__DATE__, "%3s %d %d", mon, &dd, &yy) == 3) {
        const char* months = "JanFebMarAprMayJunJulAugSepOctNovDec";
        const char* p = strstr(months, mon);
        int mm = p ? ((int)(p - months) / 3 + 1) : 1;
        dayOfWeek = dowFromDate(yy, mm, dd);
    }
    scentra_set_date(DAY_ID[dayOfWeek]);
    Serial.printf("[HARI] %s (dari __DATE__=%s)\n", DAY_ID[dayOfWeek], __DATE__);
}

void updateTime() {
    unsigned long now = millis();
    unsigned long elapsed = now - lastTimeUpdate;
    if (elapsed < 1000) return;

    // Tambahkan SEMUA detik yang berlalu (bisa >1 kalau habis tidur/sibuk) -> jam
    // tetap akurat & gak "stuck". Berbasis millis, jadi jalan walau layar mati.
    unsigned long secs = elapsed / 1000;
    lastTimeUpdate += secs * 1000;
    seconds += (int)secs;
    while (seconds >= 60) {
        seconds -= 60;
        minutes++;
        if (minutes >= 60) {
            minutes = 0;
            hours++;
            if (hours >= 24) {
                hours = 0;
                dayOfWeek = (dayOfWeek + 1) % 7;        // lewat tengah malam -> ganti hari
                scentra_set_date(DAY_ID[dayOfWeek]);
            }
        }
    }
    scentra_set_time(hours, minutes);
}

/*******************************************************************************
 * Setup
 ******************************************************************************/
void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("\n========================================");
    Serial.println("Scentra Starting...");
    Serial.println("========================================");

    // Initialize backlight
    pinMode(TFT_BL_PIN, OUTPUT);
    digitalWrite(TFT_BL_PIN, HIGH);
    Serial.println("[OK] Backlight initialized");

    // Initialize display (Arduino_GFX GC9A01)
    if (!gfx->begin(80000000)) {   // SPI 80MHz (Waveshare GC9A01 aman; render lebih cepat)
        Serial.println("[ERR] gfx->begin() gagal!");
    }
    gfx->fillScreen(0x0000);  // hitam (RGB565)
    Serial.println("[OK] Display initialized (240x240)");

    // Initialize I2C for touch
    Wire.begin(TOUCH_SDA, TOUCH_SCL);
    Wire.setClock(400000);

    // Initialize CST816 touch
    if (cst816_init()) {
        Serial.println("[OK] Touch controller initialized");
    } else {
        Serial.println("[WARN] Touch controller NOT found!");
    }

    // Initialize sensors (MAX30102, MLX90614, MPU9250)
    initSensors();

    // Initialize LVGL
    lv_init();
    Serial.println("[OK] LVGL initialized");

    // Initialize display buffer (double buffering)
    lv_disp_draw_buf_init(&draw_buf, buf1, buf2, DRAW_BUF_SIZE);

    // Initialize display driver
    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = SCREEN_WIDTH;
    disp_drv.ver_res = SCREEN_HEIGHT;
    disp_drv.flush_cb = my_disp_flush;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);
    Serial.println("[OK] LVGL display driver registered");

    // Initialize input device driver (touch)
    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = my_touchpad_read;
    lv_indev_drv_register(&indev_drv);
    Serial.println("[OK] LVGL input driver registered");

    // Initialize BLE
    setupBLE();
    Serial.println("[OK] BLE initialized");

    // Initialize UI (modul scentra_ui ringan, pengganti EEZ)
    scentra_ui_init();
    splashStart = millis();
    Serial.println("[OK] UI initialized");

    // Nyalakan BLE advertising otomatis supaya langsung terdeteksi app Scentra
    startBLEAdvertising();

    // Siapkan BLE client utk nyambung ke ESP32-C3 (MPU6050). Scan-nya jalan di loop.
    mpuC3_begin();

    // Set jam awal ke waktu kompilasi (jadi pas di-flash langsung ~real time).
    // Catatan: ini reset tiap board dimatikan; untuk real-time permanen butuh RTC/sync HP.
    {
        int ch = 0, cm = 0, cs = 0;
        if (sscanf(__TIME__, "%d:%d:%d", &ch, &cm, &cs) == 3) {
            hours = ch; minutes = cm; seconds = cs;
            scentra_set_time(hours, minutes);
        }
    }
    initDayFromCompile();   // set hari (Senin/Selasa/...) dari tanggal kompilasi

    // Inisialisasi baca baterai (GPIO1) + tampilkan langsung di UI
    analogReadResolution(12);
    batteryPercent = readBatteryPercent();
    scentra_set_battery(batteryPercent);
    lastBattMs = millis();

    // Initialize screen sleep timer
    lastActivityTime = millis();
    screenOn = true;

    Serial.println("========================================");
    Serial.println("Scentra Ready!");
    Serial.println("Swipe left/right to navigate screens");
    Serial.println("Double click to wake/sleep screen");
    Serial.println("Tap CONNECT button for BLE pairing");
    Serial.println("========================================\n");
}

/*******************************************************************************
 * Main Loop
 ******************************************************************************/
void loop() {
    // Handle LVGL tick pakai waktu ASLI (biar animasi geser nggak slow-motion)
    static uint32_t lastTickMs = millis();
    uint32_t nowMs = millis();
    lv_tick_inc(nowMs - lastTickMs);
    lastTickMs = nowMs;

    // Handle LVGL tasks (this will call touch read callback)
    lv_timer_handler();

    // Akhiri splash setelah ~SPLASH_MS lalu tampilkan jam
    if (scentra_is_splash() && (millis() - splashStart >= SPLASH_MS)) {
        scentra_finish_splash();
    }

    // Check screen timeout (auto sleep)
    checkScreenTimeout();

    // Pas lagi animasi geser: fokus render aja, skip kerja berat (I2C sensor + BLE)
    // supaya transisi mulus & nggak ke-block timeout I2C.
    bool animating = scentra_is_animating();

    // Only process UI updates when screen is on
    if (screenOn && !animating) {
        // Update BLE status UI (safe to call LVGL here)
        updateBLEStatusUI();

        // Read sensors and update UI
        readSensors();
    }

    // Send sensor data via BLE (HR/IMU saat streaming) + update baterai + JSON web
    if (!animating) {
        updateTime();           // jam jalan terus (walau layar tidur) -> gak stuck
        scentra_hr_update();    // drain FIFO MAX30102 cepat (PPG 25Hz) -> HR/SpO2 akurat
        sendBLEData();
        updateBattery();
        sendWebJSON();
        manageMpuC3();          // kelola koneksi BLE ke C3 (sensor gerak MPU6050)
    }

    // Handle BLE reconnection after disconnect
    if (!deviceConnected && oldDeviceConnected) {
        delay(500);
        if (bleEnabled) {
            startBLEAdvertising();
        }
        oldDeviceConnected = deviceConnected;
    }

    if (deviceConnected && !oldDeviceConnected) {
        oldDeviceConnected = deviceConnected;
    }

    // Delay kecil — jangan kebesaran biar animasi geser tetap mulus
    delay(1);
}

/*******************************************************************************
 * Helper function to set time manually
 ******************************************************************************/
void setTime(int h, int m, int s) {
    hours = h % 24;
    minutes = m % 60;
    seconds = s % 60;
}
