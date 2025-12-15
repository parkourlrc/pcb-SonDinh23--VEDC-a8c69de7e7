#include "BLEController.h"

void BLEController::getStringPref(Preferences& pref, 
    const char* key, char* data, size_t maxLen, const char* defaultVal) {
    
    size_t len = pref.getBytes(key, data, maxLen);
    if (len == 0) {
      len = strlen(defaultVal);
      memcpy(data, defaultVal, len);
    }
    data[len] = '\0';
}

BLEController::~BLEController()
{
}

BLEController::BLEController(NimBLEService* service, WearableSensor& pWearableSensor): 
    BLEServiceManager(service), wearableSensor(pWearableSensor) {    
    addReadWrite(MODE_CHAR_UUID, 
        authed([this](NimBLECharacteristic* p) {onReadMode(p);}), 
        authed([this](NimBLECharacteristic* p) {onWriteMode(p);}), false);

    addReadWrite(EMG_IMU_CHAR_UUID, 
        authed([this](NimBLECharacteristic* p) {onReadEMG_IMU(p);}), NULL, true);

    addReadWrite(ECG_CHAR_UUID, 
        authed([this](NimBLECharacteristic* p) {onReadECG(p);}), NULL, true);

    addReadWrite(PPG_CHAR_UUID, 
        authed([this](NimBLECharacteristic* p) {onReadPPG(p);}), NULL, true);
    addReadWrite(BATTERY_CHAR_UUID, 
        authed([this](NimBLECharacteristic* p) {onReadBattery(p);}), NULL, true);
}

void BLEController::begin() {
    BLEServiceManager::begin();
    Serial.println("BLE Controller started");
}

void BLEController::onReadMode(NimBLECharacteristic *pChar) {
    mode = wearableSensor.getModeWearableSensor();
    pChar->setValue((uint8_t*)&mode, sizeof(uint8_t));
}

void BLEController::onWriteMode(NimBLECharacteristic *pChar) {
    const char* data = pChar->getValue().c_str();
    if (data == nullptr) return;
    mode = (mode_wearable_sensor_t)atoi(data);
    wearableSensor.setModeWearableSensor(mode);
}

void BLEController::onReadEMG_IMU(NimBLECharacteristic *pChar) {

}

void BLEController::onReadECG(NimBLECharacteristic *pChar)
{

}

void BLEController::onReadPPG(NimBLECharacteristic *pChar)
{

}

void BLEController::onReadBattery(NimBLECharacteristic *pChar)
{

}

void BLEController::onNotifyEMG_IMU(void)
{
    NimBLECharacteristic* pCharacteristic = service->getCharacteristic(EMG_IMU_CHAR_UUID);
    pCharacteristic->setValue(wearableSensor.bufferNotifyEMG_IMU, SIZE_ONE_PACKET_EMG_IMU_ENCODE);
    pCharacteristic->notify();
}

void BLEController::onNotifyECG(void)
{
    NimBLECharacteristic* pCharacteristic = service->getCharacteristic(ECG_CHAR_UUID);
    pCharacteristic->setValue(wearableSensor.bufferNotifyECG, SIZE_ONE_PACKET_ECG_ENCODE);
    pCharacteristic->notify();
}

void BLEController::onNotifyPPG(void)
{
    NimBLECharacteristic* pCharacteristic = service->getCharacteristic(PPG_CHAR_UUID);
    pCharacteristic->setValue(wearableSensor.bufferNotifyPPG, SIZE_ONE_PACKET_PPG_ENCODE);
    pCharacteristic->notify();
}

void BLEController::onNotifyBattery(uint8_t battery)
{
    NimBLECharacteristic* pCharacteristic = service->getCharacteristic(BATTERY_CHAR_UUID);
    if (batteryPercent != battery) {
        pCharacteristic->setValue(battery);
        pCharacteristic->notify();
        batteryPercent = battery;
    }
}

