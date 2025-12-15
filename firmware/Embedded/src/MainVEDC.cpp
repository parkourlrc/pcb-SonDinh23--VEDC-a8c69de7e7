#include <Arduino.h>
#include <esp_task_wdt.h>
#include <Adafruit_NeoPixel.h>
#include "esp_adc_cal.h"
#include "freertos/FreeRTOS.h"
#include "BLEPeripheral.h"
#include "WearableSensor.h"
#include "BuzzerMusic.h"

#define DEBUG
#define WDT_TIMEOUT   120

#define SPI_CS    	15 		   // SPI slave select
#define ADC_CLK     8000000  // SPI clock 8MHz

#define PIN_LDO_CE      27
#define PIN_BUTTON      35

#define PIN_CHARGER     34
#define PIN_CHR_BAT     36
#define PIN_STD_BAT     37
#define PIN_BAT         38

#define PIN_BITMASK     0x400000000 // 2^33 in hex

#define PIN_RGB           4
#define PIN_LED_EN        32

#define TIME_WAKEUP   1500
#define BATTERY_MAX   4150
#define BATTERY_MIN   3200

SPIClass spiMCP3204(HSPI);
MCP3204 adc(ADC_VREF, SPI_CS, &spiMCP3204);

Adafruit_NeoPixel pixels = Adafruit_NeoPixel(1, PIN_RGB, NEO_GRB + NEO_KHZ800);
BuzzerMusic buzzer;
WearableSensor wearableSensor(adc, pixels, buzzer);
BLEPeripheral ble(wearableSensor);

TaskHandle_t task_handle_read_sensor_EMG_IMU;
TaskHandle_t task_handle_read_sensor_ECG;
TaskHandle_t task_handle_read_sensor_PPG;
TaskHandle_t task_handle_read_sensor;
TaskHandle_t task_handle_synchronized;
TaskHandle_t task_handle_manager;

/*
  @brief isRunningTaskSystem: Array to track the running state of system tasks
  @param Index 0: EMG_IMU sensor reading task
  @param Index 1: ECG sensor reading task
  @param Index 2: PPG sensor reading task
  @param Index 3: General sensor reading task
  @param Index 4: BLE synchronization task
  @param Index 5: Manager task
*/
bool isRunningTaskSystem[6] = {false, false, false, false, false, false};

bool stateSleep = true;
uint8_t connectedCountBLE = 0;
float Vin = 0;

void onSleep(bool _stateSleep);
void onWakeUp(void);
void deepSleep(void);
void onPower(void);
void onCharger(void);
uint8_t getBattery(void);

void ReadSensorEMG_IMU_OP(void *pParameter) {
  vTaskSuspend(NULL);
  while (1) {
    // Serial.println("Reading sensor EMG_IMU...");
    if (isRunningTaskSystem[0]) vTaskSuspend(NULL);
    wearableSensor.readSensorEMG_IMU();
    vTaskDelay(1);
  }  
}

void ReadSensorECG_OP(void *pParameter) {
  vTaskSuspend(NULL);
  while (1) {
    // Serial.println("Reading sensor ECG...");
    if (isRunningTaskSystem[1]) vTaskSuspend(NULL);
    wearableSensor.readSensorECG();
    vTaskDelay(1);
  }  
}

void ReadSensorPPG_OP(void *pParameter) {
  vTaskSuspend(NULL);
  while (1) {
    // Serial.println("Reading sensor PPG...");
    if (isRunningTaskSystem[2]) vTaskSuspend(NULL);
    wearableSensor.readSensorPPG();
    vTaskDelay(1);
  }  
}

void ReadSensorOP(void *pParameter) {
  vTaskSuspend(NULL);
  while (1) {
    // Serial.println("Reading sensor...");
    if (isRunningTaskSystem[3]) vTaskSuspend(NULL);
    wearableSensor.readSensorAll();
    vTaskDelay(1);
  }  
}

void SyncBLEOP(void *pParameter) {
  vTaskSuspend(NULL);
  while (1) {
    // Serial.println("Syncing BLE...");
    if (isRunningTaskSystem[4]) vTaskSuspend(NULL);
    ble.notifyData(wearableSensor.getModeWearableSensor());
    vTaskDelay(3);
  }
}

void ManagerOP(void *pParameter) {
  static mode_wearable_sensor_t currentMode = MODE_WEARABLE_NONE;
  while (1) {
    // Serial.println("Managing...");
    connectedCountBLE = ble.getCountDevice();
    if ((connectedCountBLE != 0) && (!ble.isOnOTA())) {
      if (currentMode != wearableSensor.getModeWearableSensor()) {
        currentMode = wearableSensor.getModeWearableSensor();
        switch (wearableSensor.getModeWearableSensor())
        {
        case MODE_WEARABLE_EMG_IMU:
          Serial.println("Set mode EMG_IMU");
          pixels.setPixelColor(0, pixels.Color(255, 200, 0));
          pixels.show();
          isRunningTaskSystem[0] = false;
          isRunningTaskSystem[1] = true;
          isRunningTaskSystem[2] = true;
          isRunningTaskSystem[3] = true;
          vTaskResume(task_handle_read_sensor_EMG_IMU);
          vTaskResume(task_handle_synchronized);
          break;

        case MODE_WEARABLE_ECG:
          Serial.println("Set mode ECG");
          pixels.setPixelColor(0, pixels.Color(0, 255, 200));
          pixels.show();
          isRunningTaskSystem[0] = true;
          isRunningTaskSystem[1] = false;
          isRunningTaskSystem[2] = true;
          isRunningTaskSystem[3] = true;
          vTaskResume(task_handle_read_sensor_ECG);
          vTaskResume(task_handle_synchronized);
          break;

        case MODE_WEARABLE_PPG:
          Serial.println("Set mode PPG");
          pixels.setPixelColor(0, pixels.Color(255, 0, 200));
          pixels.show();
          isRunningTaskSystem[0] = true;
          isRunningTaskSystem[1] = true;
          isRunningTaskSystem[2] = false;
          isRunningTaskSystem[3] = true;
          vTaskResume(task_handle_read_sensor_PPG);
          vTaskResume(task_handle_synchronized);
          break;

        case MODE_WEARABLE_ALL:
          Serial.println("Set mode ALL");
          pixels.setPixelColor(0, pixels.Color(100, 50, 200));
          pixels.show();
          isRunningTaskSystem[0] = true;
          isRunningTaskSystem[1] = true;
          isRunningTaskSystem[2] = true;
          isRunningTaskSystem[3] = false;
          vTaskResume(task_handle_read_sensor);
          vTaskResume(task_handle_synchronized);
          break;
      
        default:
          break;
        }
      }
    }else {
      memset(isRunningTaskSystem, 1, sizeof(isRunningTaskSystem - 1));
      currentMode = MODE_WEARABLE_NONE;
    }
    onPower();
    vTaskDelay(150);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("This is project VEDC");
  pinMode(PIN_LED_EN, OUTPUT);
  pinMode(PIN_LDO_CE, OUTPUT);
  pinMode(SPI_CS, OUTPUT);
  pinMode(PIN_CHARGER, INPUT_PULLDOWN);
  pinMode(PIN_BUTTON, INPUT);
  pinMode(PIN_CHR_BAT, INPUT);
  pinMode(PIN_STD_BAT, INPUT);

  digitalWrite(PIN_LDO_CE, HIGH);
  digitalWrite(PIN_LED_EN, HIGH);
  digitalWrite(SPI_CS, HIGH);

  buzzer.begin();

  pixels.begin();
  pixels.setBrightness(30);
  pixels.clear();
  pixels.show();

  Serial.printf("State Sleep: %s\n", stateSleep ? "True" : "False");

  onWakeUp();

  SPISettings settings(ADC_CLK, MSBFIRST, SPI_MODE0);
  spiMCP3204.begin();
  spiMCP3204.beginTransaction(settings);
  
  wearableSensor.begin();

  ble.begin();
  stateSleep = !ble.waitConnect(PIN_BUTTON, TIME_WAKEUP);

  Serial.println("Start Wearable Sensor");

  xTaskCreatePinnedToCore(ReadSensorEMG_IMU_OP, "ReadSensor_EMG_IMU", 3000, NULL, 2, &task_handle_read_sensor_EMG_IMU, 1);
  xTaskCreatePinnedToCore(ReadSensorECG_OP, "ReadSensor_ECG", 3000, NULL, 2, &task_handle_read_sensor_ECG, 1);
  xTaskCreatePinnedToCore(ReadSensorPPG_OP, "ReadSensor_PPG", 3000, NULL, 2, &task_handle_read_sensor_PPG, 1);
  xTaskCreatePinnedToCore(ReadSensorOP, "ReadSensor", 5000, NULL, 1, &task_handle_read_sensor, 1);
  xTaskCreatePinnedToCore(SyncBLEOP, "SyncBLE", 5000, NULL, 1, &task_handle_synchronized, 0);
  xTaskCreatePinnedToCore(ManagerOP, "Manager", 4000, NULL, 1, &task_handle_manager, 0);
  vTaskDelete(NULL);
}

void loop() {

}

void onSleep(bool _stateSleep) {
  if (!_stateSleep) return;
  Serial.println("On deep sleep");
  esp_task_wdt_reset();

  digitalWrite(PIN_LED_EN, HIGH);
  pixels.setPixelColor(0, pixels.Color(255, 0 , 0));
  pixels.show();
  vTaskDelay(250);
  pixels.clear();
  pixels.show();
  vTaskDelay(250);

  pixels.setPixelColor(0, pixels.Color(255, 0 , 0));
  pixels.show();
  buzzer.playSound(play_shutdown);
  vTaskDelay(250);
  pixels.clear();
  pixels.show();

  digitalWrite(PIN_LED_EN, LOW);
  digitalWrite(PIN_LDO_CE, LOW);
  buzzer.offBuzzer();

  gpio_deep_sleep_hold_en();  

  deepSleep();
}

void onWakeUp(void) {
    #ifndef DEBUG
    while (digitalRead(PIN_CHARGER)) {
      onCharger();
      delay(1000);
      esp_task_wdt_reset();
    }
  #endif

  uint32_t timeWakeUp = 0;
  if (!digitalRead(PIN_BUTTON)) {
    timeWakeUp = millis();
    buzzer.playSound(play_beep);
    vTaskDelay(100);
  }
  while (!digitalRead(PIN_BUTTON)) {
    esp_task_wdt_reset();
    if (millis() - timeWakeUp > TIME_WAKEUP) {
      stateSleep = !stateSleep;
      Serial.printf("State sleep: %d\n",stateSleep);
      pixels.setPixelColor(0, pixels.Color(255, 0, 0));
      pixels.show();
      while(!digitalRead(PIN_BUTTON)) {
        esp_task_wdt_reset();
        vTaskDelay(10);
      }
      buzzer.playSound(play_beep_long);
      vTaskDelay(100);
    }
  }
  onSleep(stateSleep);
}

void deepSleep(void) {
    // enable RCT_IO wakeup
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_35, 0);

  #ifndef DEBUG
    esp_sleep_enable_ext1_wakeup(PIN_BITMASK, ESP_EXT1_WAKEUP_ANY_HIGH);
  #endif
  esp_task_wdt_delete(NULL);

  //start sleep
  esp_deep_sleep_start();
}

void onPower(void) {
  #ifndef DEBUG
    if (digitalRead(PIN_CHARGER)) esp_cpu_reset(1);
  #endif

  uint32_t timeWakeUp = 0;
  if (!digitalRead(PIN_BUTTON)) {
    timeWakeUp = millis();
    buzzer.playSound(play_beep);
    vTaskDelay(100);
  }
  
  while (!digitalRead(PIN_BUTTON)) {
    if (millis() - timeWakeUp > TIME_WAKEUP) {
      stateSleep = !stateSleep;
      Serial.printf("State sleep: %d\n",stateSleep);
      pixels.setPixelColor(0, pixels.Color(255, 0, 0));
      pixels.show();
      while(!digitalRead(PIN_BUTTON)) {
        esp_task_wdt_reset();
        vTaskDelay(10);
      }
      buzzer.playSound(play_beep_long);
      vTaskDelay(100);
    }
    esp_task_wdt_reset();
  }

  if (!stateSleep) {
    switch (connectedCountBLE)
    {
    case 0:
      ble.startAdvertising();
      stateSleep = !ble.waitConnect(PIN_BUTTON, TIME_WAKEUP);
      break;
    
    default:
      ble.stopAdvertising();
      break;
    }
  }

  static uint32_t lastTimeBattery = millis();
  if (millis() - lastTimeBattery > 1000) {
    uint8_t batteryPersent = getBattery();
    if (batteryPersent < 15) {
      for (uint8_t i = 0; i < 3; i++) {
        pixels.setPixelColor(0, pixels.Color(255, 0, 0));
        pixels.show();
        buzzer.playSound(play_beep_short);
        vTaskDelay(200);

        pixels.clear();
        pixels.show();
        buzzer.playSound(play_beep_short);
        vTaskDelay(200);
      }
      if (batteryPersent < 5) {
        pixels.setPixelColor(0, pixels.Color(255, 0, 0));
        pixels.show();
        buzzer.playSound(play_warning);
        vTaskDelay(2000);
        stateSleep = true;
      }
    }   
    lastTimeBattery = millis();
  }

  onSleep(stateSleep);
}

uint8_t getBattery(void) {
  Vin = analogReadMilliVolts(PIN_BAT) * 2.0; // Voltage divider of 100k and 100k
  UTILS_LOW_PASS_FILTER(Vin, analogReadMilliVolts(PIN_BAT) * 2.0, 0.005);
  int16_t batteryPercent = (Vin - BATTERY_MIN) / (BATTERY_MAX - BATTERY_MIN) * 100;
  batteryPercent = constrain(batteryPercent, 0, 102);
  return (uint8_t)batteryPercent;
}

void onCharger(void) {
  uint8_t batteryPercent = getBattery();
  Serial.printf("Charging... Battery: %d%% - Vin: %.2f mV\n", batteryPercent, Vin);

  if (digitalRead(PIN_CHR_BAT) == LOW) {
    pixels.setPixelColor(0, pixels.Color(255, 0 , 0));
  }else {
    pixels.setPixelColor(0, pixels.Color(0, 255 , 0));
  }
  pixels.show();
}