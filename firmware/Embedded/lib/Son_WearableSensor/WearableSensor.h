#pragma once

#include <esp_task_wdt.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <SimpleKalmanFilter.h>
#include <Adafruit_LIS3MDL.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"
#include "MAX30105.h"
#include "Mcp320x.h"
#include "SPIFFS.h"
#include "KickFiltersRT.h"
#include "Son_Utils.h"
#include "BuzzerMusic.h"
#include "LSM6DSL.h"

#define FS                    		    1000
#define CYCLE                    	    1000

#define THRESHOLD_SETUP 			    80
#define THRESHOLD_MAX   			    1000

#define TIME_READY 					    3000
#define TIME_SETUP_SENSOR			    30000

#define ADC_VREF    				    3300    				// 3.3V Vref

#define PIN_LO_POSITIVE_ECG				25
#define PIN_LO_NEGATIVE_ECG				26

// Get value from training model logistic
#define A1_logistic  -0.01136
#define A2_logistic  -0.06097
#define A3_logistic  7.62655

// Get value from training model exponential
#define A1_exponential  0.01568
#define A2_exponential  0.00069
#define A3_exponential  0.03901

#define EMG_IMU_CHANNELS     				(1 + 3)	// Number of EMG channels + IMU channels (Roll, Pitch, Yaw)
#define EMG_IMU_TIME_CYCLE               	1    		// Time cycle (ms)
#define EMG_IMU_DATA_LENGTH              	(EMG_IMU_CHANNELS + EMG_IMU_TIME_CYCLE)
#define SIZE_ONE_PACKET_EMG_IMU           	(EMG_IMU_CHANNELS * sizeof(float_t))   + (EMG_IMU_TIME_CYCLE * sizeof(uint16_t)) 
#define SIZE_ONE_PACKET_EMG_IMU_ENCODE      (EMG_IMU_CHANNELS * sizeof(uint16_t)) + (EMG_IMU_TIME_CYCLE * sizeof(uint16_t))

#define ECG_DETECH_LO_POSITIVE			1
#define ECG_DETECH_LO_NEGATIVE			1
#define ECG_DATA_ANALOG					1
#define ECG_HEART_RATE					1
#define ECG_DATA_LENGTH            		(ECG_DETECH_LO_POSITIVE + ECG_DETECH_LO_NEGATIVE + ECG_DATA_ANALOG + ECG_HEART_RATE)
#define SIZE_ONE_PACKET_ECG            	((ECG_DETECH_LO_POSITIVE * sizeof(bool)) \
										+ (ECG_DETECH_LO_NEGATIVE * sizeof(bool)) \
										+ (ECG_DATA_ANALOG * sizeof(float_t))	\
										+ (ECG_HEART_RATE * sizeof(float_t)))
#define SIZE_ONE_PACKET_ECG_ENCODE      ((ECG_DETECH_LO_POSITIVE * sizeof(bool)) \
										+ (ECG_DETECH_LO_NEGATIVE * sizeof(bool)) \
										+ (ECG_DATA_ANALOG * sizeof(uint16_t))	\
											+ (ECG_HEART_RATE * sizeof(uint16_t)))											

#define PPG_DATA_RED				1
#define PPG_DATA_IR					1
#define PPG_HEART_RATE				1
#define PPG_SPO2_VALUE				1
#define PPG_SMO2_VALUE				1
#define PPG_DATA_LENGTH				(PPG_DATA_RED + PPG_DATA_IR + PPG_HEART_RATE + PPG_SPO2_VALUE + PPG_SMO2_VALUE)
#define SIZE_ONE_PACKET_PPG			((PPG_DATA_RED + PPG_DATA_IR) * sizeof(uint32_t) \
										+ (PPG_HEART_RATE + PPG_SPO2_VALUE + PPG_SMO2_VALUE) * sizeof(float_t))
#define SIZE_ONE_PACKET_PPG_ENCODE	((PPG_DATA_RED + PPG_DATA_IR) * sizeof(uint32_t) \
										+ (PPG_HEART_RATE + PPG_SPO2_VALUE + PPG_SMO2_VALUE) * sizeof(uint16_t))

static constexpr uint16_t PPG_BUFFER_LENGTH = 100; // ~4s window
static constexpr uint8_t PPG_UPDATE_STRIDE = 25;   // recompute every 25 samples
static constexpr float PPG_HR_MIN_BPM = 40.0f;     // guard rails for HR output
static constexpr float PPG_HR_MAX_BPM = 180.0f;
static constexpr float PPG_HR_EMA_ALPHA = 0.8f;
static constexpr uint8_t PPG_DECIMATION_FACTOR = 4; // convert 100 sps -> 25 sps
/*
	@brief Wearable Sensor Mode
	@param MODE_WEARABLE_NONE: No sensor
	@param MODE_WEARABLE_EMG_IMU: EMG + IMU sensor
	@param MODE_WEARABLE_ECG: ECG sensor
	@param MODE_WEARABLE_PPG: PPG sensor
	@param MODE_WEARABLE_ALL: All sensor
*/
typedef enum {
	MODE_WEARABLE_NONE,
	MODE_WEARABLE_EMG_IMU,
	MODE_WEARABLE_ECG,
	MODE_WEARABLE_PPG,
	MODE_WEARABLE_ALL,
}mode_wearable_sensor_t;

/*
	@brief Encode Sensor Mode
	@param ENCODE_NONE: No encoding
	@param ENCODE_EMG_IMU: EMG + IMU encoding
	@param ENCODE_ECG: ECG encoding
	@param ENCODE_PPG: PPG encoding
	@param ENCODE_ALL: All encoding
*/
typedef enum {
	ENCODE_NONE,
	ENCODE_EMG_IMU,
	ENCODE_ECG,
	ENCODE_PPG,
	ENCODE_ALL,
} encode_sensor_t;

class WearableSensor
{
	public:
		WearableSensor(MCP3204 &_adc, Adafruit_NeoPixel &_pixels, BuzzerMusic &_buzzer);
		~WearableSensor();

		void begin();

		Adafruit_NeoPixel* pixels;
		BuzzerMusic* buzzer;

		void setModeWearableSensor(mode_wearable_sensor_t mode);
		mode_wearable_sensor_t getModeWearableSensor();
		
		void readSensorEMG_IMU(void);
		void readSensorECG(void);
		void readSensorPPG(void);
		void readSensorAll(void);

		uint8_t bufferNotifyEMG_IMU[SIZE_ONE_PACKET_EMG_IMU_ENCODE] = {0};
		uint8_t bufferNotifyECG[SIZE_ONE_PACKET_ECG_ENCODE] = {0};
		uint8_t bufferNotifyPPG[SIZE_ONE_PACKET_PPG_ENCODE] = {0};

	private:
		Preferences pref;
        MCP3204 &adc;
		LSM6DSL imu = LSM6DSL(LSM6DSL_MODE_I2C, 0x6A);
		Adafruit_LIS3MDL lis3mdl;            // magnetometer
		MAX30105 ppgSensor;

		mode_wearable_sensor_t modeWearableSensor = MODE_WEARABLE_NONE;
		encode_sensor_t encodeSensor = ENCODE_NONE;

		uint16_t rawDataEMG = 0;
		float filteredEMG = 0;
		SimpleKalmanFilter kalmanEMG =  SimpleKalmanFilter(2, 2, 0.1);
		float q0, q1, q2, q3;
    	float beta;
		float magOffset[3] = {-47.03, 0.10, 28.64};
		float magScale[3] = {1.985, 0.551, 1.470}; // optional
		// float magOffset[3] = {0.0f, 0.0f, 0.0f};
		// float magScale[3] = {1.0f, 1.0f, 1.0f}; // optional
		float fusedYaw = 0.0f;					// degrees
		float yawGyro = 0.0f;					// integrated gyro yaw (deg)
		// float gyroOffset[3] = {0}; // gx, gy, gz
		float gyroOffset[3] = {2.80, -4.06, -0.21}; // gx, gy, gz
		float rawDataIMU[3] = {0}; // Roll, Pitch, Yaw
		SimpleKalmanFilter kalmanIMURoll =  SimpleKalmanFilter(2, 2, 0.003);
		SimpleKalmanFilter kalmanIMUPitch =  SimpleKalmanFilter(2, 2, 0.003);
		SimpleKalmanFilter kalmanIMUYaw =  SimpleKalmanFilter(2, 2, 0.0002);
		float dataEMG_IMU[EMG_IMU_DATA_LENGTH] = {0};  // chanels + timeCycle
		void beginIMU(float beta = 0.1f);
		void calibrateIMU(void);
		// gx,gy,gz in deg/s (will be converted), ax,ay,az in g, dt in seconds
		void updateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt);
		float getRollDeg() const;
		float getPitchDeg() const;
		float getYawDeg() const;
		void beginMag(); // existing
		void calibrateMag(uint16_t samples = 500);
		void readMag(float &mx, float &my, float &mz); // returns µT calibrated
		void updateYawWithMag(float gz_deg_s, float roll_deg, float pitch_deg, float mx, float my, float mz, float dt, float alpha);
		float getYawDegMag() const;					   // fused yaw
		bool beginPPG();
		float logistic_model(float HR, float SpO2);

		uint16_t rawDataECG = 0;
		float filteredECG = 0;
		SimpleKalmanFilter kalmanECG =  SimpleKalmanFilter(2, 2, 0.5);
		float dataECG[ECG_DATA_LENGTH] = {0}; // IOs + Analog + Heart Rate
		float dataPPG[PPG_DATA_LENGTH] = {0}; // Red, IR, HR, SpO2, SmO2
		static constexpr uint16_t ECG_MWI_SAMPLES = 150;          // ~180 ms @1kHz (mượt hơn)
		static constexpr uint8_t ECG_RR_BUFFER_SIZE = 8;
		static constexpr uint32_t ECG_REFRACTORY_US = 300000;     // 300 ms (giảm double-count)
		static constexpr uint32_t ECG_MIN_RR_US = 300000;         // 200 bpm upper limit
		static constexpr uint32_t ECG_MAX_RR_US = 2000000;        // 30 bpm lower limit
		static constexpr float ECG_HP_ALPHA = 0.995f;
		static constexpr float ECG_SIGNAL_ALPHA = 0.10f;
		static constexpr float ECG_NOISE_ALPHA = 0.10f;
		static constexpr float ECG_THRESHOLD_SCALE = 0.20f;
		static constexpr float ECG_HR_EMA_ALPHA = 0.85f;
		bool ecgProcessingReady = false;
		float ecgHpState = 0.0f;
		float ecgPrevSample = 0.0f;
		float ecgDerivPrev = 0.0f;
		float ecgMwiBuffer[ECG_MWI_SAMPLES] = {0.0f};
		uint16_t ecgMwiIndex = 0;
		float ecgMwiSum = 0.0f;
		float ecgSignalPeak = 0.0f;
		float ecgNoisePeak = 0.0f;
		float ecgThreshold = 0.0f;
		uint32_t ecgLastRTime = 0;
		uint32_t ecgRrBuffer[ECG_RR_BUFFER_SIZE] = {0};
		uint8_t ecgRrIndex = 0;
		uint8_t ecgRrCount = 0;
		bool ecgAboveThreshold = false;
		float heartRateBpm = 0.0f;
		bool heartRateValid = false;

		bool ppgReady = false;
		uint32_t ppgRedBuffer[PPG_BUFFER_LENGTH] = {0};
		uint32_t ppgIrBuffer[PPG_BUFFER_LENGTH] = {0};
		uint16_t ppgWriteIndex = 0;
		uint16_t ppgNewSamples = 0;
		bool ppgBufferFilled = false;
		int32_t ppgSpo2 = 0;
		int8_t ppgSpo2Valid = 0;
		int32_t ppgHeartRate = 0;
		int8_t ppgHeartRateValid = 0;
		float ppgHeartRateFiltered = 0.0f;
		bool ppgHeartRateFilteredValid = false;
		float ppgSmo2 = 0.0f;
		bool ppgSmo2Valid = false;
		uint64_t ppgRedAccumulator = 0;
		uint64_t ppgIrAccumulator = 0;
		uint8_t ppgDecimationCount = 0;
		uint32_t lastPpgComputeMs = 0;


		/*
		* stateReadySensor[0]: EMG_IMU
		* stateReadySensor[1]: ECG
		* stateReadySensor[2]: PPG
		* stateReadySensor[3]: ALL
		*/
		bool stateReadySensor[4] = {false, false, false, false};

		KickFiltersRT<float> ftHighSensor;

		void converHaftFloat(encode_sensor_t encode);
		void converHaftFloatEMG_IMU(void);
		void converHaftFloatECG(void);
		void converHaftFloatPPG(void);
		void converHaftFloatALL(void);

		void updateSensorEMG_IMU(void);
		void updateSensorECG(void);
		void updateSensorPPG(void);
		// void updateSensorAll(void);

		void processSensorEMG_IMU(void);
		void processSensorECG(void);
		void processSensorPPG(void);
		// void processSensorAll(void);
		void resetEcgProcessing();
		void processEcgSample(float sample, uint32_t timestampUs);

		

};

// /******************************************ECG**********************************************/
// #define ECG_DETECH_LO_POSITIVE			1
// #define ECG_DETECH_LO_NEGATIVE			1
// #define ECG_DATA_ANALOG					1
// #define ECG_CHANNEL                   	(ECG_DETECH_LO_POSITIVE + ECG_DETECH_LO_NEGATIVE + ECG_DATA_ANALOG)
// #define ECG_SIZE_DETECH_LO_POSITIVE		ECG_DETECH_LO_POSITIVE * sizeof(bool)
// #define ECG_SIZE_DETECH_LO_NEGATIVE		ECG_DETECH_LO_NEGATIVE * sizeof(bool)
// #define ECG_SIZE_DATA_ANALOG			ECG_DATA_ANALOG * sizeof(uint16_t)	
// #define SIZE_ONE_PACKET_ECG             (ECG_SIZE_DETECH_LO_POSITIVE + ECG_SIZE_DETECH_LO_NEGATIVE + ECG_SIZE_DATA_ANALOG)
// /*******************************************************************************************/

// /******************************************PPG**********************************************/
// #define PPG_HEART_RATE              	1
// #define PPG_HEART_RATE_PLOTTING       	1
// #define PPG_SPO2                    	1
// #define PPG_TEMPERATURE               	1
// #define PPG_CHANNEL                   	(PPG_HEART_RATE + PPG_HEART_RATE_PLOTTING + PPG_SPO2 + PPG_TEMPERATURE)
// #define PPG_SIZE_CHANNEL              	(PPG_CHANNEL * sizeof(float_t))
// #define SIZE_ONE_PACKET_PPG          	PPG_SIZE_CHANNEL
// #define SIZE_ONE_PACKET_PPG_ENCODE   	(PPG_CHANNEL * sizeof(uint16_t))
// /*******************************************************************************************/

// /******************************************IMU**********************************************/
// #define IMU_CHANNEL_ACCELEROMETER       3
// #define IMU_CHANNEL_GYROSCOPE           3
// #define IMU_CHANNEL_MAGNETOMETER        3

// #define IMU_SIZE_ACCELEROMETER          (IMU_CHANNEL_ACCELEROMETER * sizeof(float_t))
// #define IMU_SIZE_GYROSCOPE              (IMU_CHANNEL_GYROSCOPE * sizeof(float_t))
// #define IMU_SIZE_MAGNETOMETER           (IMU_CHANNEL_MAGNETOMETER * sizeof(float_t))

// #define IMU_SIZE_ACCELEROMETER_ENCODE          (IMU_CHANNEL_ACCELEROMETER * sizeof(uint16_t))
// #define IMU_SIZE_GYROSCOPE_ENCODE              (IMU_CHANNEL_GYROSCOPE * sizeof(uint16_t))
// #define IMU_SIZE_MAGNETOMETER_ENCODE           (IMU_CHANNEL_MAGNETOMETER * sizeof(uint16_t))

// #define IMU_ANGLE_ROLL					sizeof(float_t)
// #define IMU_ANGLE_PITCH					sizeof(float_t)
// #define IMU_ANGLE_YAW					sizeof(float_t)

// #define IMU_ANGLE_ROLL_ENCODE			sizeof(uint16_t)
// #define IMU_ANGLE_PITCH_ENCODE			sizeof(uint16_t)
// #define IMU_ANGLE_YAW_ENCODE			sizeof(uint16_t)

// #define SIZE_ONE_PACKET_IMU				(IMU_SIZE_ACCELEROMETER + IMU_SIZE_GYROSCOPE + IMU_SIZE_MAGNETOMETER) + (IMU_ANGLE_ROLL + IMU_ANGLE_PITCH + IMU_ANGLE_YAW)
// #define SIZE_ONE_PACKET_IMU_ENCODE		(IMU_SIZE_ACCELEROMETER_ENCODE + IMU_SIZE_GYROSCOPE_ENCODE + IMU_SIZE_MAGNETOMETER_ENCODE) + (IMU_ANGLE_ROLL_ENCODE + IMU_ANGLE_PITCH_ENCODE + IMU_ANGLE_YAW_ENCODE)
/*******************************************************************************************/

// typedef enum {
// 	ENCODE_NONE = 0,
// 	ENCODE_EMG_IMU = 1,
// 	ENCODE_ECG = 2,
// 	ENCODE_PPG = 3,
// 	ENCODE_DASHBOARD = 4,
// } encode_sensor_t;

// class WearableSensor
// {
// 	public:
// 		WearableSensor(MCP3204 &_adc, Adafruit_NeoPixel &_pixels, BuzzerMusic &_buzzer);
// 		~WearableSensor();

// 		bool begin();
// 		bool isReady();

// 		uint8_t bufferNotifyEMG[SIZE_ONE_PACKET_EMG_ENCODE];
// 		uint8_t bufferNotifyECG[SIZE_ONE_PACKET_ECG];
// 		uint8_t bufferNotifyPPG[SIZE_ONE_PACKET_PPG_ENCODE];
// 		uint8_t bufferNotifyIMU[SIZE_ONE_PACKET_IMU_ENCODE];

// 		float dataEMG[EMG_SIZE_CHANNELS] = {0};  // chanels + timeCycle
// 		float dataECG[ECG_CHANNEL] = {0};
// 		float dataPPG[PPG_CHANNEL] = {0};
// 		float dataIMU[IMU_CHANNEL_ACCELEROMETER + IMU_CHANNEL_GYROSCOPE + IMU_CHANNEL_MAGNETOMETER + 3] = {0};  // chanels + angleRoll + anglePitch + angleYaw

// 		Adafruit_NeoPixel* pixels;
// 		BuzzerMusic* buzzer;

// 	private:
// 		Preferences pref;
//         MCP3204 &adc;

// 		KickFiltersRT<float> ftHighSensor;
// 		KickFiltersRT<float> ftLowSensor;

// 		SimpleKalmanFilter kalmanEMG =  SimpleKalmanFilter(2, 2, 0.01);

// 		SimpleKalmanFilter kalmanECG =  SimpleKalmanFilter(2, 2, 0.01);

// 		SimpleKalmanFilter kalmanRoll =  SimpleKalmanFilter(2, 2, 0.01);
// 		SimpleKalmanFilter kalmanPitch =  SimpleKalmanFilter(2, 2, 0.01);
// 		SimpleKalmanFilter kalmanYaw =  SimpleKalmanFilter(2, 2, 0.01);

// 		bool stateReady = false;

// 		uint32_t timeCycle_EMG;
// 		uint16_t sensor_EMG;
// 		float value_EMG;
// 		float valueAbs_EMG;
// 		float valueOut_EMG;

// 		bool stateWait = false;

//         bool isGetOnHand();
// 		void converHaftFloat(encode_sensor_t encode);
// 		void converHaftFloatEMG(void);
// 		void converHaftFloatECG(void);
// 		void converHaftFloatPPG(void);
// 		void converHaftFloatIMU(void);

// 		void firstReadSensorEMG();
// 		void readSensorEMG();
// 		void filterSensorEMG();

// 		bool waitSensorEMG(uint16_t threshold, uint16_t waitTime);
// 		bool waitRelaxEMG(uint16_t maxTimeWait = 0);
// };
