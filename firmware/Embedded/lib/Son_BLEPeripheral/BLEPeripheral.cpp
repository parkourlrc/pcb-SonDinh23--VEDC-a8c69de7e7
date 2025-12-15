#include "BLEPeripheral.h"

BLEPeripheral::BLEPeripheral(WearableSensor& pWearableSensor):wearableSensor(pWearableSensor) {
}

BLEPeripheral::~BLEPeripheral()
{
    free(informationService);
    free(controllerService);
}

void BLEPeripheral::onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) {
  stateConnect = true;
  Serial.println("Connected to APP");
  Serial.print("MTU: ");
  Serial.println(connInfo.getMTU());
  pServer->updateConnParams(connInfo.getConnHandle(), 0x10, 0x20, 0, 400);
	wearableSensor.buzzer->playSound(play_beep_double);
}

void BLEPeripheral::onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) {
  stateConnect = false;
  Serial.println("Disconnected");
  informationService->resetOTA();
  wearableSensor.buzzer->playSound(play_warning);
}

void BLEPeripheral::onMTUChange(uint16_t MTU, NimBLEConnInfo &connInfo) {
  Serial.printf("MTU updated: %u for connection ID: %u\n", MTU, connInfo.getConnHandle());
}

void BLEPeripheral::setPower()
{
  NimBLEDevice::setPowerLevel(ESP_PWR_LVL_P9, ESP_BLE_PWR_TYPE_DEFAULT);
  NimBLEDevice::setPowerLevel(ESP_PWR_LVL_P9, ESP_BLE_PWR_TYPE_ADV);
  NimBLEDevice::setPowerLevel(ESP_PWR_LVL_P9, ESP_BLE_PWR_TYPE_SCAN);
}

void BLEPeripheral::setupAdvertising() {
  Serial.println("setupAdvertising");
    //get Name saved
    strncpy(name, informationService->getName(), sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0'; // Ensure null-termination
  
    // Main advertising data
    NimBLEAdvertisementData mainAdcData;
    mainAdcData.setPartialServices(BLEUUID(WEARABLE_INFORMATION_SERVICE_UUID));

    // Scan response data
    NimBLEAdvertisementData scanAdcData;
    scanAdcData.setName(name);

    BLEAdvertising *advertising = BLEDevice::getAdvertising();
    advertising->enableScanResponse(true);
    advertising->setMinInterval(48),
    advertising->setMaxInterval(96);
    advertising->setAdvertisementData(mainAdcData);
    advertising->setScanResponseData(scanAdcData);
}

void BLEPeripheral::startAdvertising() {
    char _name[ADV_NAME_LENGTH - 1];
    strncpy(_name, informationService->getName(), sizeof(name) - 1);
    _name[sizeof(_name) - 1] = '\0'; // Ensure null-termination
    
    if (strcmp(name, _name) != 0) {
      setupAdvertising();
      Serial.println("Name had been changed");
    }
    // Serial.println("start Advertising");
    NimBLEDevice::startAdvertising();
}

void BLEPeripheral::stopAdvertising() {
    NimBLEDevice::stopAdvertising();
}

void BLEPeripheral::startServer() {
  NimBLEDevice::init("");
  NimBLEDevice::setMTU(517);
  server = NimBLEDevice::createServer();
  server->setCallbacks(this);

  informationService = new BLEInformation(server->createService(WEARABLE_INFORMATION_SERVICE_UUID), wearableSensor);
  controllerService = new BLEController(server->createService(WEARABLE_CONTROLLER_SERVICE_UUID), wearableSensor);

  informationService->begin();
  controllerService->begin();

  // Restore original name after firmware upgrade
  strcpy(name, informationService->getName());

  NimBLEDevice::setDeviceName(name);

  Serial.println("BLE started");
}

void BLEPeripheral::begin() {
    startServer();
    setPower();
    setupAdvertising();
    NimBLEDevice::startAdvertising();
}

bool BLEPeripheral::waitConnect(uint8_t _pinTurnOff, uint16_t _checkTimeWakeup) {
	uint32_t lastTime = millis();
	while ((millis() - lastTime < TIME_CONNECT) && (!stateConnect)) {
	  esp_task_wdt_reset();
	  wearableSensor.pixels->setPixelColor(0, wearableSensor.pixels->Color(255, 255, 255));
	  wearableSensor.pixels->show();
	  wearableSensor.buzzer->playSound(play_beep_short);
	  delay(300);
	  wearableSensor.pixels->clear();
	  wearableSensor.pixels->show();
	  wearableSensor.buzzer->playSound(play_beep_short);
	  delay(1000);
  
	  uint32_t timeWakeUp;
	  if (!digitalRead(_pinTurnOff)) {
		timeWakeUp = millis();
		wearableSensor.buzzer->playSound(play_beep);
		vTaskDelay(100);
	  }
  
	  while (!digitalRead(_pinTurnOff)) {
		if (millis() - timeWakeUp > _checkTimeWakeup) {
		  wearableSensor.pixels->setPixelColor(0, wearableSensor.pixels->Color(255, 0, 0));
		  wearableSensor.pixels->show();
		  while(!digitalRead(_pinTurnOff)){
			esp_task_wdt_reset();
			vTaskDelay(10);
		  }
		  return stateConnect;
		  wearableSensor.buzzer->playSound(play_beep_long);
		  vTaskDelay(100);
		}
		esp_task_wdt_reset();
	  }
	}
  
	if (stateConnect) {
	  esp_task_wdt_reset();
	  wearableSensor.pixels->setPixelColor(0, wearableSensor.pixels->Color(0, 255, 0));
	  wearableSensor.pixels->show();
	  delay(200);
	  wearableSensor.pixels->clear();
	  wearableSensor.pixels->show();
	  delay(500);
	  wearableSensor.pixels->setPixelColor(0, wearableSensor.pixels->Color(0, 255, 0));
	  wearableSensor.pixels->show();
	  wearableSensor.buzzer->playSound(play_melody);
	  delay(200);
	}
	return stateConnect;
}

bool BLEPeripheral::isOnOTA() {
    return informationService->isOnOTA();
}

void BLEPeripheral::notifyData(mode_wearable_sensor_t mode) {
  if (!stateConnect) return;
  switch (mode) {
    case MODE_WEARABLE_EMG_IMU:
      controllerService->onNotifyEMG_IMU();
      break;
    case MODE_WEARABLE_ECG:
      controllerService->onNotifyECG();
      break;
    case MODE_WEARABLE_PPG:
      controllerService->onNotifyPPG();
      break;
    case MODE_WEARABLE_ALL:
      // controllerService->onNotifyIMU();
      break;
    default:
      break;
  }
}

void BLEPeripheral::notifyBattery(uint8_t battery) {
  if (!stateConnect) return;
  controllerService->onNotifyBattery(battery);
}

uint8_t BLEPeripheral::getCountDevice() {
  return server->getConnectedCount();
}