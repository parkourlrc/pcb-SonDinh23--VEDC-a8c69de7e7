#include "BLEInformation.h"

void BLEInformation::getStringPref(Preferences& pref, 
    const char* key, char* data, size_t maxLen, const char* defaultVal) {
    
    size_t len = pref.getBytes(key, data, maxLen);
    if (len == 0) {
      len = strlen(defaultVal);
      memcpy(data, defaultVal, len);
    }
    data[len] = '\0';
}

BLEInformation::BLEInformation(NimBLEService* service, WearableSensor& pWearableSensor): BLEServiceManager(service), wearableSensor(pWearableSensor) {
  addReadWrite(OTA_CHAR_UUID,
    authed([this](NimBLECharacteristic* p) {onReadOTA(p);}),
    authed([this](NimBLECharacteristic* p) {onWriteOTA(p);}), true);

  addReadWrite(NAME_CHAR_UUID, 
    authed([this](NimBLECharacteristic* p) {onReadName(p);}),
    authed([this](NimBLECharacteristic* p) {onWriteName(p);}));

  addReadWrite(HARDWARE_CHAR_UUID,
    authed([this](NimBLECharacteristic* p) {onReadHardware(p);}),
    authed([this](NimBLECharacteristic* p) {onWriteHardware(p);}));
}

void BLEInformation::begin() {
    BLEServiceManager::begin();
    SPIFFS.begin(true);

    updateInProgress = false;

    pref.begin("ble-info", false);

    Serial.printf("Version: %s\n", VERSION);

    getStringPref(pref, "name", name, MAX_NAME_LENGTH, INIT_NAME);
    Serial.printf("Name Hand: %s\n",name);
    
    getStringPref(pref, "hardware", hardware, MAX_HARDWARE_LENGTH, INIT_HARDWARE);
    Serial.printf("Hardware Hand: %s\n",hardware);
}

const char* BLEInformation::getName() {
    return name;
}

const char* BLEInformation::getHardware() {
    return hardware;
}

const char* BLEInformation::getVersion() {
    return version;
}

void BLEInformation::onReadOTA(NimBLECharacteristic* pChar) {
  Serial.println(String(VERSION));
	pChar->setValue(VERSION);
}

void BLEInformation::onWriteOTA(NimBLECharacteristic* pChar) {
  // OTA save on esp_ota
  std::string rxData = pChar->getValue();
  if (rxData == UPDATE_START_MSG)
  {
    updateInProgress = true;
    //   ringState.notifyConfirm(true);
    Serial.println("Begin OTA");
    const esp_partition_t *partition = esp_ota_get_next_update_partition(NULL);
    Serial.println("Found partition");
    esp_err_t result = esp_ota_begin(partition, OTA_SIZE_UNKNOWN, &otaHandler);
    if (result == ESP_OK)
    {
      Serial.println("OTA operation commenced successfully");
    }
    else
    {
      Serial.print("Failed to commence OTA operation, error: ");
      Serial.println(result);
      resetOTA();
      return;
    }
    packageCounter = 0;
    //   ringState.setLed(255, 255, 255);
    Serial.println("Begin OTA done");
  }
  else if (rxData == UPDATE_END_MSG)
  {
    Serial.println("OTA: Upload completed");
    esp_err_t result = esp_ota_end(otaHandler);
    if (result == ESP_OK)
    {
      Serial.println("Newly written OTA app image is valid.");
    }
    else
    {
      Serial.print("Failed to validate OTA app image, error: ");
      Serial.println(result);
      resetOTA();
      return;
    }
    if (esp_ota_set_boot_partition(esp_ota_get_next_update_partition(NULL)) == ESP_OK)
    {
      // ringState.setLed(0, 255, 0);
      delay(1000);
      esp_restart();
    }
    else
    {
      Serial.println("OTA Error: Invalid boot partition");
      // ringState.setLed(255, 0, 0);
      delay(1000);
      // ringState.setLed(0, 0, 0);
      resetOTA();
      return;
    }
  }
  else
  {
    Serial.print(rxData.length());
    Serial.print("\t");

    if (esp_ota_write(otaHandler, rxData.c_str(), rxData.length()) == ESP_OK)
    {
      packageCounter++;
    }
    else
    {
      Serial.println("OTA is Fail, please try again!!!");
      packageCounter = UINT16_MAX;
    }
    Serial.println(packageCounter);
    onNotifyOTA(packageCounter);
    // Make the writes much more reliable
    vTaskDelay(1);
  }
}

void BLEInformation::onNotifyOTA(uint32_t stateOTA) {
  NimBLECharacteristic* pCharacteristic = service->getCharacteristic(OTA_CHAR_UUID);
  pCharacteristic->setValue(stateOTA);
  pCharacteristic->notify();
}

bool BLEInformation::isOnOTA() {
    return updateInProgress;
}

void BLEInformation::resetOTA()
{
  updateInProgress = false;
}

void BLEInformation::onWriteName(NimBLECharacteristic* pChar) {
  const char* s = pChar->getValue().c_str();
  if (strlen(s) > 0) {
    memcpy(name, s, strlen(s) + 1);
    pref.putBytes("name", s, strlen(s));
    Serial.printf("Name: %s\n", name);
    wearableSensor.buzzer->playSound(play_success);
  }
  else {
    wearableSensor.buzzer->playSound(play_error);
  }
}

void BLEInformation::onReadName(NimBLECharacteristic* pChar) {
  pChar->setValue(name);
  Serial.println(String(name));
  wearableSensor.buzzer->playSound(play_beep);
}

void BLEInformation::onWriteHardware(NimBLECharacteristic* pChar) {
  const char* s = pChar->getValue().c_str();
  if (strlen(s) > 0) {
    memcpy(hardware, s, strlen(s) + 1);
    pref.putBytes("hardware", s, strlen(s));
    Serial.printf("Hardware: %s\n", hardware);
    wearableSensor.buzzer->playSound(play_success);
  }
  else {
    wearableSensor.buzzer->playSound(play_error);
  }
}

void BLEInformation::onReadHardware(NimBLECharacteristic* pChar) {
  pChar->setValue(hardware);
  Serial.println(String(hardware));
  wearableSensor.buzzer->playSound(play_beep);
}
