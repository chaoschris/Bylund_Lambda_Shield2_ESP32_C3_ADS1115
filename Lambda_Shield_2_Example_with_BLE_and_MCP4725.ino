/*
 * Lambda Shield 2 Sketch für ESP32-C3 + ADS1115 + SSD1306 + MCP4725 + NimBLE
 * Basiert auf den Sketches von Bylund Automotive AB.
 *
 * Benötigte Bibliotheken:
 * - Adafruit ADS1X15
 * - Adafruit MCP4725
 * - U8g2
 * - NimBLE-Arduino (v2.x)
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <U8g2lib.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_MCP4725.h>
#include <NimBLEDevice.h>

// ---------------- Pin-Definitionen ----------------
#define CJ125_CS_PIN                10      /* Chip Select SPI für CJ125 */
#define SDCARD_CS_PIN               2       /* Chip Select SPI für SD-Karte (Achtung: ESP32-C3 Strapping-Pin) */
#define LED_STATUS_POWER            7       /* Status-LED Power */
#define LED_STATUS_HEATER           6       /* Status-LED Heater */
#define HEATER_OUTPUT_PIN           5       /* PWM-Ausgang Sensorheizung */

// Analogeingänge am ADS1115
#define UB_ANALOG_INPUT_PIN         2       /* ADS1115 AIN2: Versorgungsspannung UB */
#define UR_ANALOG_INPUT_PIN         1       /* ADS1115 AIN1: Temperatur / UR */
#define UA_ANALOG_INPUT_PIN         0       /* ADS1115 AIN0: Lambda / UA */

// I2C- und SPI-Bus-Pins für ESP32-C3
#define I2C_SDA_PIN                 8
#define I2C_SCL_PIN                 9

#define SPI_SCK_PIN                 4
#define SPI_MISO_PIN                1
#define SPI_MOSI_PIN                0

// ---------------- MCP4725 Analogausgang (0.5V @ AFR 10 .. 4.5V @ AFR 20) ----------------
#define MCP4725_I2C_ADDR            0x60    /* Standard-I2C-Adresse MCP4725 (alternativ 0x62) */
#define DAC_VCC_VOLTS               5.0f    /* Exakte 5V-Versorgungsspannung am MCP4725 messen & eintragen */
#define STOICH_AFR                  14.7f   /* Stöchiometrisches Verhältnis für Benzin */

// ---------------- BLE UUIDs & Parameter (Bylund App) ----------------
#define SERVICE_UUID                "C664F3C0-81B3-4E7B-A2F6-EA96181A2E71"
#define CHARACTERISTIC_UUID         "C83C027E-F105-4E0D-AA8F-801AC553D5C1"
#define HARDWARE_ID                 0x01    /* 0x01 = Lambda Shield 2 */

// ---------------- Spannungsfaktoren & Parameter ----------------
const float SCALE_UA = 1.0f;
const float SCALE_UR = 1.0f;
const float SCALE_UB = 5.0f;                // Spannungsteiler auf UB

#define SERIAL_RATE                 2       /* Serial refresh rate in Hz (1-100) */
#define BLE_REFRESH_MS              100     /* BLE Sendeintervall in ms (10 Hz) */
#define OLED_REFRESH_MS             200     /* Display-Aktualisierung in ms */
#define UBAT_MIN_VOLTS              9.0f    /* Mindestspannung UB in Volt für Heizung/Betrieb */

#define HEATER_PWM_FREQ             250     /* PWM-Frequenz für Heizung (Hz) */
#define PWM_RES_BITS                8       /* 8-Bit Auflösung (0..255) */

// ---------------- CJ125 Register & Befehle ----------------
#define CJ125_IDENT_REG_REQUEST        0x4800
#define CJ125_DIAG_REG_REQUEST         0x7800
#define CJ125_INIT_REG1_REQUEST        0x6C00
#define CJ125_INIT_REG2_REQUEST        0x7E00
#define CJ125_INIT_REG1_MODE_CALIBRATE 0x569D
#define CJ125_INIT_REG1_MODE_NORMAL_V8 0x5688
#define CJ125_INIT_REG1_MODE_NORMAL_V17 0x5689
#define CJ125_DIAG_REG_STATUS_OK       0x28FF
#define CJ125_DIAG_REG_STATUS_NOPOWER  0x2855
#define CJ125_DIAG_REG_STATUS_NOSENSOR 0x287F
#define CJ125_INIT_REG1_STATUS_0       0x2888
#define CJ125_INIT_REG1_STATUS_1       0x2889

// ---------------- Hardware- & NimBLE-Objekte ----------------
Adafruit_ADS1115 ads;
Adafruit_MCP4725 dac;
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

bool dacConnected = false;

NimBLEServer* pServer = nullptr;
NimBLECharacteristic* pOxygenLevelChar = nullptr;
bool deviceConnected = false;

class MyServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    deviceConnected = true;
  }
  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    deviceConnected = false;
    NimBLEDevice::startAdvertising();
  }
};

// ---------------- Messwerte & Zustand ----------------
int16_t rawADS_UA = 0;
int16_t rawADS_UR = 0;
int16_t rawADS_UB = 0;

float volts_UA = 0.0f;
float volts_UR = 0.0f;
float volts_UB = 0.0f;

int adcValue_UA = 0;            // Skaliert auf 0..1023 (5V-Bezug) für App & Lookup-Tabelle
int adcValue_UR = 0;
int adcValue_UB = 0;

int adcValue_UA_Optimal = 0;
int adcValue_UR_Optimal = 0;
bool calibrated = false;

int heaterOutput = 0;           // 0..255
int HeaterStatus = 0;           // 0 = Aus, 1 = Aufheizen, 2 = Betrieb/PID (für App GUI)
uint16_t CJ125_Status = 0;
float currentLambda = 0.0f;

unsigned long lastSerialMs = 0;
unsigned long lastOledMs = 0;
unsigned long lastBleMs = 0;

// PID-Regler für Sensorheizung
int iState = 0;
const int iMax = 2550;
const float pGain = 5.0f;
const float iGain = 0.1f;

// Lambda Conversion Lookup Table (ADC 39..854 -> 816 Einträge)
const float Lambda_Conversion[816] = {
  0.750, 0.751, 0.752, 0.752, 0.753, 0.754, 0.755, 0.755, 0.756, 0.757, 0.758, 0.758, 0.759, 0.760, 0.761, 0.761, 0.762, 0.763, 0.764, 0.764,
  0.765, 0.766, 0.766, 0.767, 0.768, 0.769, 0.769, 0.770, 0.771, 0.772, 0.772, 0.773, 0.774, 0.774, 0.775, 0.776, 0.777, 0.777, 0.778, 0.779,
  0.780, 0.780, 0.781, 0.782, 0.782, 0.783, 0.784, 0.785, 0.785, 0.786, 0.787, 0.787, 0.788, 0.789, 0.790, 0.790, 0.791, 0.792, 0.793, 0.793,
  0.794, 0.795, 0.796, 0.796, 0.797, 0.798, 0.799, 0.799, 0.800, 0.801, 0.802, 0.802, 0.803, 0.804, 0.805, 0.805, 0.806, 0.807, 0.808, 0.808,
  0.809, 0.810, 0.811, 0.811, 0.812, 0.813, 0.814, 0.815, 0.815, 0.816, 0.817, 0.818, 0.819, 0.820, 0.820, 0.821, 0.822, 0.823, 0.824, 0.825,
  0.825, 0.826, 0.827, 0.828, 0.829, 0.830, 0.830, 0.831, 0.832, 0.833, 0.834, 0.835, 0.836, 0.837, 0.837, 0.838, 0.839, 0.840, 0.841, 0.842,
  0.843, 0.844, 0.845, 0.846, 0.846, 0.847, 0.848, 0.849, 0.850, 0.851, 0.852, 0.853, 0.854, 0.855, 0.855, 0.856, 0.857, 0.858, 0.859, 0.860,
  0.861, 0.862, 0.863, 0.864, 0.865, 0.865, 0.866, 0.867, 0.868, 0.869, 0.870, 0.871, 0.872, 0.873, 0.874, 0.875, 0.876, 0.877, 0.878, 0.878,
  0.879, 0.880, 0.881, 0.882, 0.883, 0.884, 0.885, 0.886, 0.887, 0.888, 0.889, 0.890, 0.891, 0.892, 0.893, 0.894, 0.895, 0.896, 0.897, 0.898,
  0.899, 0.900, 0.901, 0.902, 0.903, 0.904, 0.905, 0.906, 0.907, 0.908, 0.909, 0.910, 0.911, 0.912, 0.913, 0.915, 0.916, 0.917, 0.918, 0.919,
  0.920, 0.921, 0.922, 0.923, 0.924, 0.925, 0.926, 0.927, 0.928, 0.929, 0.931, 0.932, 0.933, 0.934, 0.935, 0.936, 0.937, 0.938, 0.939, 0.940,
  0.941, 0.942, 0.944, 0.945, 0.946, 0.947, 0.948, 0.949, 0.950, 0.951, 0.952, 0.953, 0.954, 0.955, 0.957, 0.958, 0.959, 0.960, 0.961, 0.962,
  0.963, 0.965, 0.966, 0.967, 0.969, 0.970, 0.971, 0.973, 0.974, 0.976, 0.977, 0.979, 0.980, 0.982, 0.983, 0.985, 0.986, 0.987, 0.989, 0.990,
  0.991, 0.992, 0.994, 0.995, 0.996, 0.998, 0.999, 1.001, 1.003, 1.005, 1.008, 1.010, 1.012, 1.015, 1.017, 1.019, 1.022, 1.024, 1.026, 1.028,
  1.030, 1.032, 1.035, 1.037, 1.039, 1.041, 1.043, 1.045, 1.048, 1.050, 1.052, 1.055, 1.057, 1.060, 1.062, 1.064, 1.067, 1.069, 1.072, 1.075,
  1.077, 1.080, 1.082, 1.085, 1.087, 1.090, 1.092, 1.095, 1.098, 1.100, 1.102, 1.105, 1.107, 1.110, 1.112, 1.115, 1.117, 1.120, 1.122, 1.124,
  1.127, 1.129, 1.132, 1.135, 1.137, 1.140, 1.142, 1.145, 1.148, 1.151, 1.153, 1.156, 1.159, 1.162, 1.165, 1.167, 1.170, 1.173, 1.176, 1.179,
  1.182, 1.185, 1.188, 1.191, 1.194, 1.197, 1.200, 1.203, 1.206, 1.209, 1.212, 1.215, 1.218, 1.221, 1.224, 1.227, 1.230, 1.234, 1.237, 1.240,
  1.243, 1.246, 1.250, 1.253, 1.256, 1.259, 1.262, 1.266, 1.269, 1.272, 1.276, 1.279, 1.282, 1.286, 1.289, 1.292, 1.296, 1.299, 1.303, 1.306,
  1.310, 1.313, 1.317, 1.320, 1.324, 1.327, 1.331, 1.334, 1.338, 1.342, 1.345, 1.349, 1.352, 1.356, 1.360, 1.364, 1.367, 1.371, 1.375, 1.379,
  1.382, 1.386, 1.390, 1.394, 1.398, 1.401, 1.405, 1.409, 1.413, 1.417, 1.421, 1.425, 1.429, 1.433, 1.437, 1.441, 1.445, 1.449, 1.453, 1.457,
  1.462, 1.466, 1.470, 1.474, 1.478, 1.483, 1.487, 1.491, 1.495, 1.500, 1.504, 1.508, 1.513, 1.517, 1.522, 1.526, 1.531, 1.535, 1.540, 1.544,
  1.549, 1.554, 1.558, 1.563, 1.568, 1.572, 1.577, 1.582, 1.587, 1.592, 1.597, 1.601, 1.606, 1.611, 1.616, 1.621, 1.627, 1.632, 1.637, 1.642,
  1.647, 1.652, 1.658, 1.663, 1.668, 1.674, 1.679, 1.684, 1.690, 1.695, 1.701, 1.707, 1.712, 1.718, 1.724, 1.729, 1.735, 1.741, 1.747, 1.753,
  1.759, 1.765, 1.771, 1.777, 1.783, 1.790, 1.796, 1.802, 1.809, 1.815, 1.822, 1.829, 1.835, 1.842, 1.849, 1.856, 1.863, 1.870, 1.877, 1.884,
  1.892, 1.899, 1.906, 1.914, 1.922, 1.929, 1.937, 1.945, 1.953, 1.961, 1.969, 1.977, 1.986, 1.994, 2.003, 2.011, 2.020, 2.029, 2.038, 2.047,
  2.056, 2.066, 2.075, 2.085, 2.094, 2.104, 2.114, 2.124, 2.134, 2.144, 2.155, 2.165, 2.176, 2.187, 2.198, 2.209, 2.220, 2.232, 2.243, 2.255,
  2.267, 2.279, 2.291, 2.304, 2.316, 2.329, 2.342, 2.355, 2.368, 2.382, 2.396, 2.410, 2.424, 2.438, 2.453, 2.468, 2.483, 2.498, 2.514, 2.530,
  2.546, 2.562, 2.579, 2.596, 2.613, 2.631, 2.649, 2.667, 2.685, 2.704, 2.723, 2.742, 2.762, 2.782, 2.803, 2.824, 2.845, 2.867, 2.889, 2.911,
  2.934, 2.957, 2.981, 3.005, 3.030, 3.055, 3.081, 3.107, 3.133, 3.160, 3.188, 3.216, 3.245, 3.274, 3.304, 3.334, 3.365, 3.397, 3.429, 3.462,
  3.496, 3.530, 3.565, 3.601, 3.637, 3.675, 3.713, 3.752, 3.792, 3.833, 3.874, 3.917, 3.960, 4.005, 4.050, 4.097, 4.144, 4.193, 4.243, 4.294,
  4.346, 4.400, 4.454, 4.510, 4.568, 4.627, 4.687, 4.749, 4.812, 4.877, 4.944, 5.012, 5.082, 5.154, 5.228, 5.304, 5.382, 5.462, 5.544, 5.629,
  5.716, 5.805, 5.897, 5.991, 6.088, 6.188, 6.290, 6.396, 6.504, 6.616, 6.731, 6.849, 6.971, 7.096, 7.225, 7.358, 7.495, 7.635, 7.780, 7.929,
  8.083, 8.241, 8.404, 8.572, 8.745, 8.923, 9.107, 9.296, 9.491, 9.692, 9.900, 10.114, 10.335, 10.562, 10.796, 11.038, 11.287, 11.544, 11.809, 12.082,
  12.364, 12.655, 12.955, 13.265, 13.585, 13.915, 14.256, 14.608, 14.972, 15.347, 15.735, 16.135, 16.549, 16.976, 17.417, 17.873
};
// ---------------- Hilfsfunktionen ----------------
uint16_t cj125SpiTransfer(uint16_t cmd) {
SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
digitalWrite(CJ125_CS_PIN, LOW);
uint16_t response = SPI.transfer16(cmd);
digitalWrite(CJ125_CS_PIN, HIGH);
SPI.endTransaction();
return response;
}
int voltsToScale1023(float scaledVolts) {
if (scaledVolts < 0.0f) scaledVolts = 0.0f;
if (scaledVolts > 5.0f) scaledVolts = 5.0f;
return (int)((scaledVolts / 5.0f) * 1023.0f + 0.5f);
}
void readAnalogSensors() {
rawADS_UA = ads.readADC_SingleEnded(UA_ANALOG_INPUT_PIN);
rawADS_UR = ads.readADC_SingleEnded(UR_ANALOG_INPUT_PIN);
rawADS_UB = ads.readADC_SingleEnded(UB_ANALOG_INPUT_PIN);
volts_UA = ads.computeVolts(rawADS_UA) * SCALE_UA;
volts_UR = ads.computeVolts(rawADS_UR) * SCALE_UR;
volts_UB = ads.computeVolts(rawADS_UB) * SCALE_UB;
adcValue_UA = voltsToScale1023(volts_UA);
adcValue_UR = voltsToScale1023(volts_UR);
adcValue_UB = voltsToScale1023(volts_UB);
if (adcValue_UA > 854) adcValue_UA = 854;
}
float lookupLambda(int adc10) {
int idx = adc10 - 39;
if (idx < 0) idx = 0;
if (idx >= 816) idx = 815;
return Lambda_Conversion[idx];
}
void updateHeaterPID() {
if (volts_UB < UBAT_MIN_VOLTS || !calibrated || CJ125_Status != CJ125_DIAG_REG_STATUS_OK) {
heaterOutput = 0;
HeaterStatus = 0;
iState = 0;
return;
}
if (adcValue_UR > adcValue_UR_Optimal + 20) {
HeaterStatus = 1;
} else {
HeaterStatus = 2;
}
int error = adcValue_UR_Optimal - adcValue_UR;
iState += error;
if (iState > iMax) iState = iMax;
if (iState < -iMax) iState = -iMax;
float pTerm = pGain * (float)error;
float iTerm = iGain * (float)iState;
int output = (int)(pTerm + iTerm);
if (output < 0) output = 0;
if (output > 255) output = 255;
heaterOutput = output;
}
float mapfloat(float x, float in_min, float in_max, float out_min, float out_max) {
return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
void writeOutputs() {
// 1. Sensorheizung ansteuern
ledcWrite(HEATER_OUTPUT_PIN, heaterOutput);
digitalWrite(LED_STATUS_HEATER, heaterOutput > 0 ? HIGH : LOW);
// 2. MCP4725 Analogausgang: 0.5V @ AFR 10.0 bis 4.5V @ AFR 20.0
float currentAFR = currentLambda * STOICH_AFR;
float clampedAFR = constrain(currentAFR, 10.0f, 20.0f);
float targetVolts = mapfloat(clampedAFR, 10.0f, 20.0f, 0.5f, 4.5f);
if (dacConnected) {
uint16_t dacValue = (uint16_t)constrain((targetVolts / DAC_VCC_VOLTS) * 4095.0f + 0.5f, 0.0f, 4095.0f);
dac.setVoltage(dacValue, false);
}
}
// ---------------- NimBLE Ausgabe (Bylund App Protokoll) ----------------
void updateBLEOutput() {
if (deviceConnected) {
int ble_UB = (int)constrain(((volts_UB / 11.0f) / 5.0f) * 1023.0f + 0.5f, 0.0f, 1023.0f);
uint16_t checksum = HeaterStatus + HARDWARE_ID + CJ125_Status + adcValue_UA + adcValue_UR + ble_UB;
String txString = String(HeaterStatus) + "," +
String(HARDWARE_ID) + "," +
String(CJ125_Status) + "," +
String(adcValue_UA) + "," +
String(adcValue_UR) + "," +
String(ble_UB) + "," +
String(checksum) + "\n";
// Pakete auf 20 Bytes aufteilen (Standard BLE MTU)
const size_t chunkSize = 20;
for (size_t i = 0; i < txString.length(); i += chunkSize) {
String chunk = txString.substring(i, i + chunkSize);
pOxygenLevelChar->setValue((uint8_t*)chunk.c_str(), chunk.length());
pOxygenLevelChar->notify();
}
}
}
// ---------------- OLED Ausgabe ----------------
void updateOLED() {
u8g2.firstPage();
do {
u8g2.setFont(u8g2_font_ncenB08_tr);
char buf[32];
snprintf(buf, sizeof(buf), "Lambda: %.3f", currentLambda);
u8g2.drawStr(0, 15, buf);
snprintf(buf, sizeof(buf), "AFR:    %.2f", currentLambda * STOICH_AFR);
u8g2.drawStr(0, 30, buf);
snprintf(buf, sizeof(buf), "UB:     %.1f V", volts_UB);
u8g2.drawStr(0, 45, buf);
snprintf(buf, sizeof(buf), "Heat:   %d%%", (heaterOutput * 100) / 255);
u8g2.drawStr(0, 60, buf);
} while (u8g2.nextPage());
}
// ---------------- Setup & Loop ----------------
void setup() {
Serial.begin(115200);
delay(1000);
pinMode(CJ125_CS_PIN, OUTPUT);
pinMode(SDCARD_CS_PIN, OUTPUT);
pinMode(LED_STATUS_POWER, OUTPUT);
pinMode(LED_STATUS_HEATER, OUTPUT);
digitalWrite(CJ125_CS_PIN, HIGH);
digitalWrite(SDCARD_CS_PIN, HIGH);
digitalWrite(LED_STATUS_POWER, HIGH);
// I2C starten
Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
Wire.setClock(400000);
// SPI starten
SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, CJ125_CS_PIN);
// ADS1115 starten
ads.begin();
ads.setGain(GAIN_TWOTHIRDS); // +/- 6.144V
// DAC (MCP4725) starten
if (dac.begin(MCP4725_I2C_ADDR)) {
dacConnected = true;
dac.setVoltage(0, false);
}
// OLED starten
u8g2.begin();
// PWM für Heizung konfigurieren (ESP32 Arduino v3.x API)
ledcAttach(HEATER_OUTPUT_PIN, HEATER_PWM_FREQ, PWM_RES_BITS);
ledcWrite(HEATER_OUTPUT_PIN, 0);
// CJ125 initialisieren
cj125SpiTransfer(CJ125_INIT_REG1_REQUEST);
cj125SpiTransfer(CJ125_INIT_REG1_MODE_CALIBRATE);
cj125SpiTransfer(CJ125_INIT_REG2_REQUEST);
// NimBLE initialisieren
NimBLEDevice::init("LambdaShield2");
pServer = NimBLEDevice::createServer();
pServer->setCallbacks(new MyServerCallbacks());
NimBLEService* pService = pServer->createService(SERVICE_UUID);
pOxygenLevelChar = pService->createCharacteristic(
CHARACTERISTIC_UUID,
NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
);
pService->start();
NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
pAdvertising->addServiceUUID(SERVICE_UUID);
pAdvertising->start();
// Beispiel-Kalibrierungswerte setzen (oder durch Autokalibrierung ersetzen)
adcValue_UR_Optimal = 400;
calibrated = true;
}
void loop() {
unsigned long now = millis();
readAnalogSensors();
CJ125_Status = cj125SpiTransfer(CJ125_DIAG_REG_REQUEST);
currentLambda = lookupLambda(adcValue_UA);
updateHeaterPID();
writeOutputs();
if (now - lastBleMs >= BLE_REFRESH_MS) {
lastBleMs = now;
updateBLEOutput();
}
if (now - lastOledMs >= OLED_REFRESH_MS) {
lastOledMs = now;
updateOLED();
}
if (now - lastSerialMs >= (1000 / SERIAL_RATE)) {
lastSerialMs = now;
Serial.print("Lambda: ");
Serial.print(currentLambda, 3);
Serial.print(" | AFR: ");
Serial.print(currentLambda * STOICH_AFR, 2);
Serial.print(" | UB: ");
Serial.print(volts_UB, 2);
Serial.print(" V | HeatOut: ");
Serial.println(heaterOutput);
}
}
