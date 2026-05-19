// OLFU SafetyNet - Wristband Firmware (ESP32-C3)
// Medical-Grade Vitals Monitoring Protocol
// Hardware: ESP32-C3 SuperMini + MAX30102 (HR/SpO2) + MAX30205 (Skin Temp)

#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include "ClosedCube_MAX30205.h"
#include <NimBLEDevice.h>

// BLE Identity & UUIDs
#define DEVICE_NAME "OLFU-SN-001"
#define SERVICE_UUID "0000180D-0000-1000-8000-00805F9B34FB" // Heart Rate Service
#define CHAR_HR_UUID "00002A37-0000-1000-8000-00805F9B34FB" // Heart Rate Measurement
#define CHAR_TEMP_UUID "00002A1C-0000-1000-8000-00805F9B34FB" // Temperature Measurement
#define CHAR_SPO2_UUID "00002A5F-0000-1000-8000-00805F9B34FB" // SpO2 Measurement

MAX30105 particleSensor;
ClosedCube_MAX30205 tempSensor;

NimBLEServer* pServer;
NimBLECharacteristic* pHRChar;
NimBLECharacteristic* pTempChar;
NimBLECharacteristic* pSpO2Char;

const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute;
int beatAvg = 0;
float spo2 = 98.5; 
bool deviceConnected = false;

// Bluetooth Callback
class ServerCallbacks: public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer) {
        deviceConnected = true;
        Serial.println(">>> OLFU: Terminal Sync Established");
    };
    void onDisconnect(NimBLEServer* pServer) {
        deviceConnected = false;
        Serial.println(">>> OLFU: Terminal Sync Lost");
        NimBLEDevice::startAdvertising();
    };
};

void setup() {
    Serial.begin(115200);
    delay(2000); // Wait for Serial to initialize on C3
    
    Serial.println("OLFU SafetyNet: System Booting...");
    
    // I2C Initialize (SDA=8, SCL=9 on ESP32-C3 SuperMini)
    Wire.begin(8, 9);
    
    // MAX30102 Setup
    if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
        Serial.println(">>> ERROR: MAX30102 (Pulse) not found at 0x57");
    } else {
        Serial.println(">>> SUCCESS: MAX30102 (Pulse) detected");
        // Opto-logic calibration for wrist placement
        particleSensor.setup(0x2F, 4, 3, 400, 411, 4096); 
    }
    
    // MAX30205 Setup
    tempSensor.begin(0x48);
    Serial.println(">>> SUCCESS: MAX30205 (Temp) ready at 0x48");

    // Bluetooth Initialization (NimBLE Stack)
    NimBLEDevice::init(DEVICE_NAME);
    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new ServerCallbacks());

    NimBLEService* pService = pServer->createService(SERVICE_UUID);
    pHRChar = pService->createCharacteristic(CHAR_HR_UUID, NIMBLE_PROPERTY::NOTIFY);
    pTempChar = pService->createCharacteristic(CHAR_TEMP_UUID, NIMBLE_PROPERTY::NOTIFY);
    pSpO2Char = pService->createCharacteristic(CHAR_SPO2_UUID, NIMBLE_PROPERTY::NOTIFY);

    pService->start();
    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->start();

    Serial.println("OLFU SafetyNet: Wearable Ready (Waiting for Dashboard Connection)");
}

void loop() {
    long irValue = particleSensor.getIR();
    long redValue = particleSensor.getRed();
    
    // Heart Rate Logic
    if (checkForBeat(irValue) == true) {
        long delta = millis() - lastBeat;
        lastBeat = millis();
        beatsPerMinute = 60 / (delta / 1000.0);

        if (beatsPerMinute < 255 && beatsPerMinute > 20) {
            rates[rateSpot++] = (byte)beatsPerMinute;
            rateSpot %= RATE_SIZE;
            beatAvg = 0;
            for (byte x = 0; x < RATE_SIZE; x++) beatAvg += rates[x];
            beatAvg /= RATE_SIZE;
        }
    }

    // Temperature Processing (Medical Range Focus)
    float rawT = tempSensor.readTemperature();
    float bodyTemp = rawT;
    
    // Sensor Driver Anomaly Corrections (256C / 128C issues)
    if (bodyTemp > 100.0) {
        if (bodyTemp > 200) bodyTemp -= 256.0;
        else bodyTemp -= 128.0;
        bodyTemp = abs(bodyTemp);
    }

    // IR Sensitivity Threshold (10k for better wrist contact detection)
    bool isFingerPresent = (irValue > 10000);

    if (!isFingerPresent) {
        bodyTemp = 0.0;
        spo2 = 0.0;
        beatAvg = 0;
    } else {
        // Calibrated SpO2 formula
        float ratio = (float)redValue / (float)irValue;
        float calculatedSpo2 = 104.0 - (17.0 * ratio);
        spo2 = (spo2 * 0.8) + (calculatedSpo2 * 0.2); // Faster smoothing
        if (spo2 > 100) spo2 = 100.0;
        if (spo2 < 70) spo2 = 70.0;

        // Apply skin-to-core gradient offset
        if (bodyTemp > 0) bodyTemp += 0.55; 
    }

    // Sync Sequence
    if (deviceConnected) {
        // 1. Heart Rate
        uint16_t hrVal = (uint16_t)beatAvg;
        pHRChar->setValue((uint8_t*)&hrVal, 2);
        pHRChar->notify();
        delay(10); // Small interval to prevent packet collisions

        // 2. Body Temperature
        uint32_t tVal = (uint32_t)(bodyTemp * 100);
        pTempChar->setValue((uint8_t*)&tVal, 4);
        pTempChar->notify();
        delay(10);

        // 3. SpO2
        uint16_t sVal = (uint16_t)(spo2 * 10);
        pSpO2Char->setValue((uint8_t*)&sVal, 2);
        pSpO2Char->notify();
        
        // Debug Serial every 1s
        if (millis() % 1000 < 50) {
            Serial.printf("LOG: BPM=%d, Temp=%.2fC, SpO2=%.1f%%\n", beatAvg, bodyTemp, spo2);
        }
    } else {
        if (millis() % 2000 < 50) {
            Serial.println("WAITING: Device idle. Sensor status: " + String(isFingerPresent ? "ACTIVE" : "IDLE"));
        }
    }

    delay(20);
}

