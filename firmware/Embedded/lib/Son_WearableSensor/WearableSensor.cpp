#include "WearableSensor.h"

WearableSensor::WearableSensor(MCP3204 &_adc, Adafruit_NeoPixel &_pixels, BuzzerMusic &_buzzer):
	adc(_adc),
	pixels(&_pixels),
	buzzer(&_buzzer)
{
}

WearableSensor::~WearableSensor()
{
}

void WearableSensor::begin() {
	pinMode(PIN_LO_POSITIVE_ECG, INPUT);
	pinMode(PIN_LO_NEGATIVE_ECG, INPUT);
	imu.begin();
	buzzer->playSound(play_startup);
	ftHighSensor.inithighpass(0, 5, FS);
	pref.begin("WearableSensor", false);
    esp_task_wdt_reset();
	SPIFFS.begin(true);
	
	modeWearableSensor = (mode_wearable_sensor_t)pref.getUChar("modeWearable", MODE_WEARABLE_NONE);
	setModeWearableSensor(modeWearableSensor);
	
	beginIMU(0.12f);
	// calibrateIMU();
	
	beginMag();
    resetEcgProcessing();
    ppgReady = beginPPG();

	Serial.println("Setup Myo Biology");
}

void WearableSensor::setModeWearableSensor(mode_wearable_sensor_t mode) {
	Serial.printf("Set mode wearable sensor: %d\n", mode);
	if (mode == modeWearableSensor) return;
	modeWearableSensor = mode;
	switch (modeWearableSensor)
	{
		case MODE_WEARABLE_EMG_IMU:
			encodeSensor = ENCODE_EMG_IMU;
			break;
		case MODE_WEARABLE_ECG:
			encodeSensor = ENCODE_ECG;
			break;
		case MODE_WEARABLE_PPG:
			encodeSensor = ENCODE_PPG;
			break;
		case MODE_WEARABLE_ALL:
			encodeSensor = ENCODE_ALL;
			break;
		default:
			encodeSensor = ENCODE_NONE;
			break;
	}
	pref.putUChar("modeWearable", (uint8_t)modeWearableSensor);
}

mode_wearable_sensor_t WearableSensor::getModeWearableSensor() {
	return modeWearableSensor;
}

void WearableSensor::readSensorEMG_IMU(void) {
	processSensorEMG_IMU();
}

void WearableSensor::readSensorECG(void) {
	processSensorECG();
}

void WearableSensor::readSensorPPG(void) {
    processSensorPPG();
}

void WearableSensor::readSensorAll(void) {

}

void WearableSensor::updateSensorEMG_IMU(void) {
	// static uint32_t lastTimeLog = millis();
	static uint32_t lastTimeCycle = micros();
	static uint32_t lastTimeIMU = micros();
	static uint8_t magCounter = 0;                 // read mag every N IMU cycles
    const uint8_t MAG_SKIP = 5;                    // tune: read mag every 5 IMU samples
    const uint32_t IMU_PERIOD_US = 1000;           // min IMU sample period (1 ms)
    const float ALPHA = 0.99995f;                     // yaw complementary alpha

	uint32_t now = micros();
	if (now - lastTimeCycle < CYCLE) return; // limit to ~1 kHz
	uint32_t elapsedCycle = now - lastTimeCycle;
	lastTimeCycle = now;

	rawDataEMG = adc.read(MCP3204::Channel::SINGLE_2);
	UTILS_LOW_PASS_FILTER_2(filteredEMG, ftHighSensor.highpass(rawDataEMG), 0.04f, 0.4f);
	dataEMG_IMU[0] = kalmanEMG.updateEstimate(filteredEMG);

	uint32_t diffUs = now - lastTimeIMU;
	if (diffUs >= CYCLE) {
		lastTimeIMU = now;
		float dt = diffUs * 1e-6f; // seconds
		if (dt <= 0.0f) dt = 0.001f;
		if (dt > 0.1f) dt = 0.05f; // clamp max to 50ms (tune as required)
		float ax = imu.readFloatAccelX();
		float ay = imu.readFloatAccelY();
		float az = imu.readFloatAccelZ();
		float gx = imu.readFloatGyroX() - gyroOffset[0];
		float gy = imu.readFloatGyroY() - gyroOffset[1];
		float gz = imu.readFloatGyroZ() - gyroOffset[2];
		updateIMU(gx, gy, gz, ax, ay, az, dt);
		float roll = kalmanIMURoll.updateEstimate(getRollDeg());
		float pitch = kalmanIMUPitch.updateEstimate(getPitchDeg());

        if (++magCounter >= MAG_SKIP) {
            magCounter = 0;
            float mx, my, mz;
            readMag(mx, my, mz);
            updateYawWithMag(gz, roll, pitch, mx, my, mz, dt, ALPHA);
        } else {
            // short-term integrate gyro yaw if no mag sample
            yawGyro += gz * dt;
            // keep fusedYaw following integrated gyro until next mag fusion
            fusedYaw = yawGyro;
        }

		dataEMG_IMU[1] = roll;
		dataEMG_IMU[2] = pitch;
		dataEMG_IMU[3] = kalmanIMUYaw.updateEstimate(getYawDegMag());		
	}

	dataEMG_IMU[EMG_IMU_DATA_LENGTH - 1] = elapsedCycle;	//timeCycle

	// if (millis() - lastTimeLog >= 5) {
	// 	// Serial.printf("%.2f\t%.2f\n", filteredEMG, dataEMG_IMU[0]);
	// 	// Serial.printf("Roll: %.2f, Pitch: %.2f, Yaw: %.2f\n", dataEMG_IMU[1], dataEMG_IMU[2], dataEMG_IMU[3]);
	// 	// Serial.printf("EMG: %.2f\tTime: %u us\tRoll: %.2f\tPitch: %.2f\tYaw: %.2f", dataEMG_IMU[0], elapsedCycle, dataEMG_IMU[1], dataEMG_IMU[2], dataEMG_IMU[3]);
	// 	Serial.printf("IMU Roll: %.2f, Pitch: %.2f, EMG: %.2f\t Time: %u\n", dataEMG_IMU[1], dataEMG_IMU[2], dataEMG_IMU[0], elapsedCycle);
	// 	lastTimeLog = millis();
	// }
}

void WearableSensor::processSensorEMG_IMU(void) {
	updateSensorEMG_IMU();
	converHaftFloat(ENCODE_EMG_IMU);
}

void WearableSensor::beginIMU(float _beta) {
	q0 = 1.0f; q1 = q2 = q3 = 0.0f;
    beta = _beta;
}

void WearableSensor::calibrateIMU(void) {
	const int N = 500;
    long sx=0, sy=0, sz=0;
    for (int i=0;i<N;i++) {
        sx += imu.readRawGyroX();
        sy += imu.readRawGyroY();
        sz += imu.readRawGyroZ();
        delay(2);
    }
    // convert raw -> deg/s
    gyroOffset[0] = imu.convertGyro((int16_t)(sx/N));
    gyroOffset[1] = imu.convertGyro((int16_t)(sy/N));
    gyroOffset[2] = imu.convertGyro((int16_t)(sz/N));
    Serial.printf("Gyro offsets: %.2f %.2f %.2f\n", gyroOffset[0], gyroOffset[1], gyroOffset[2]);
}

// gx,gy,gz in deg/s (will be converted), ax,ay,az in g, dt in seconds
void WearableSensor::updateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
	if (dt <= 0.0f) return;

    // convert gyro deg/s -> rad/s
    gx *= DEG_TO_RAD; gy *= DEG_TO_RAD; gz *= DEG_TO_RAD;

    // Normalize accel
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm == 0.0f) return;
    ax /= norm; ay /= norm; az /= norm;

    // Auxiliary variables
    float _2q0 = 2.0f * q0;
    float _2q1 = 2.0f * q1;
    float _2q2 = 2.0f * q2;
    float _2q3 = 2.0f * q3;
    float _4q0 = 4.0f * q0;
    float _4q1 = 4.0f * q1;
    float _4q2 = 4.0f * q2;
    float _8q1 = 8.0f * q1;
    float _8q2 = 8.0f * q2;
    float q0q0 = q0 * q0;
    float q1q1 = q1 * q1;
    float q2q2 = q2 * q2;
    float q3q3 = q3 * q3;

    // Gradient descent algorithm corrective step
    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    // normalize step
    norm = sqrtf(s0*s0 + s1*s1 + s2*s2 + s3*s3);
    if (norm > 0.0f) {
        s0 /= norm; s1 /= norm; s2 /= norm; s3 /= norm;
    }

    // Rate of change of quaternion from gyroscope
    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - beta * s0;
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) - beta * s1;
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) - beta * s2;
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) - beta * s3;

    // Integrate
    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    // Normalize quaternion
    norm = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 /= norm; q1 /= norm; q2 /= norm; q3 /= norm;
}

float WearableSensor::getRollDeg() const {
	return atan2f(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2)) * RAD_TO_DEG;
}

float WearableSensor::getPitchDeg() const {
	float v = 2.0f*(q0*q2 - q3*q1);
    if (v > 1.0f) v = 1.0f; if (v < -1.0f) v = -1.0f;
    return asinf(v) * RAD_TO_DEG;
}

float WearableSensor::getYawDeg() const {
	return atan2f(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)) * RAD_TO_DEG;
}

void WearableSensor::beginMag() {
	if (!lis3mdl.begin_I2C()) {
        Serial.println("LIS3MDL not found");
    } else {
        lis3mdl.setDataRate(LIS3MDL_DATARATE_155_HZ);
        lis3mdl.setRange(LIS3MDL_RANGE_4_GAUSS);
    }
    // calibrate mag (optional: run once while device is rotated)
    // calibrateMag(1000);
}

bool WearableSensor::beginPPG() {
    if (!ppgSensor.begin(Wire, I2C_SPEED_FAST)) {
        Serial.println("MAX30105 not found");
        return false;
    }
    uint8_t ledBrightness = 50; // 0..255 => 0..50mA
    uint8_t sampleAverage = 10;
    uint8_t ledMode = 2; // Red + IR
    uint8_t sampleRate = 100; // sps
    int pulseWidth = 411;
    int adcRange = 4096;
    ppgSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
    ppgSensor.enableDIETEMPRDY();
    ppgWriteIndex = 0;
    ppgNewSamples = 0;
    ppgBufferFilled = false;
    ppgHeartRate = 0;
    ppgHeartRateValid = 0;
    ppgHeartRateFiltered = 0.0f;
    ppgHeartRateFilteredValid = false;
    ppgSpo2 = 0;
    ppgSpo2Valid = 0;
    ppgSmo2 = 0.0f;
    ppgSmo2Valid = false;
    ppgRedAccumulator = 0;
    ppgIrAccumulator = 0;
    ppgDecimationCount = 0;
    lastPpgComputeMs = millis();
    for (uint8_t i = 0; i < PPG_DATA_LENGTH; i++) {
        dataPPG[i] = 0.0f;
    }
    Serial.println("MAX30105 ready");
    return true;
}

void WearableSensor::calibrateMag(uint16_t samples) {
	float mx_min=1e6f, my_min=1e6f, mz_min=1e6f;
    float mx_max=-1e6f, my_max=-1e6f, mz_max=-1e6f;
    sensors_event_t event;
    unsigned long t0 = millis();
    for (uint16_t i=0;i<samples;i++) {
        lis3mdl.getEvent(&event);
        float mx = event.magnetic.x;
        float my = event.magnetic.y;
        float mz = event.magnetic.z;
        if (mx < mx_min) mx_min = mx;
        if (my < my_min) my_min = my;
        if (mz < mz_min) mz_min = mz;
        if (mx > mx_max) mx_max = mx;
        if (my > my_max) my_max = my;
        if (mz > mz_max) mz_max = mz;
        delay(10); // small delay to allow movement
    }
    // hard-iron offset
    magOffset[0] = (mx_max + mx_min) * 0.5f;
    magOffset[1] = (my_max + my_min) * 0.5f;
    magOffset[2] = (mz_max + mz_min) * 0.5f;
    // optional soft-iron scale (simple)
    float dx = (mx_max - mx_min) * 0.5f;
    float dy = (my_max - my_min) * 0.5f;
    float dz = (mz_max - mz_min) * 0.5f;
    float avg = (dx + dy + dz) / 3.0f;
    if (dx>0) magScale[0] = avg / dx;
    if (dy>0) magScale[1] = avg / dy;
    if (dz>0) magScale[2] = avg / dz;
    Serial.printf("Mag calib offset: %.2f %.2f %.2f\n", magOffset[0], magOffset[1], magOffset[2]);
    Serial.printf("Mag calib scale:  %.3f %.3f %.3f\n", magScale[0], magScale[1], magScale[2]);
}

void WearableSensor::readMag(float &mx, float &my, float &mz) {
	sensors_event_t event;
    lis3mdl.getEvent(&event);
    mx = (event.magnetic.x - magOffset[0]) * magScale[0];
    my = (event.magnetic.y - magOffset[1]) * magScale[1];
    mz = (event.magnetic.z - magOffset[2]) * magScale[2];
}

// compute tilt-compensated heading and fuse with gyro
void WearableSensor::updateYawWithMag(float gz_deg_s, float roll_deg, float pitch_deg, float mx, float my, float mz, float dt, float alpha) {
    // integrate gyro yaw
    yawGyro += gz_deg_s * dt; // degrees
    // normalize yawGyro to [-180,180]
    if (yawGyro > 180.0f) yawGyro -= 360.0f;
    if (yawGyro < -180.0f) yawGyro += 360.0f;

    // convert roll/pitch to radians
    float roll = roll_deg * DEG_TO_RAD;
    float pitch = pitch_deg * DEG_TO_RAD;

    // tilt compensation
    float mx2 =  mx * cosf(pitch) + mz * sinf(pitch);
    float my2 =  mx * sinf(roll)*sinf(pitch) + my * cosf(roll) - mz * sinf(roll)*cosf(pitch);

    float heading = atan2f(-my2, mx2) * RAD_TO_DEG; // degrees
    // normalize heading
    if (heading > 180.0f) heading -= 360.0f;
    if (heading < -180.0f) heading += 360.0f;

    // complementary fuse: trust gyro short-term, mag long-term
    fusedYaw = alpha * yawGyro + (1.0f - alpha) * heading;

    // keep in [-180,180]
    if (fusedYaw > 180.0f) fusedYaw -= 360.0f;
    if (fusedYaw < -180.0f) fusedYaw += 360.0f;

    // optionally correct yawGyro to avoid large drift mismatch
    yawGyro = fusedYaw;
}

float WearableSensor::getYawDegMag() const {
	return fusedYaw;
}

void WearableSensor::updateSensorECG(void) {
    static uint32_t lastTimeCycle = micros();
    static uint32_t lastTimeECGLog = millis();
    uint32_t nowTime = micros();
    if (nowTime - lastTimeCycle < CYCLE) return; // limit to ~1 kHz
    lastTimeCycle = nowTime;

    dataECG[0] = digitalRead(PIN_LO_POSITIVE_ECG);
    dataECG[1] = digitalRead(PIN_LO_NEGATIVE_ECG);
    rawDataECG = adc.read(MCP3204::Channel::SINGLE_3);
    UTILS_LOW_PASS_FILTER_2(filteredECG, rawDataECG, 0.006f, 0.1f);
    float ecgValue = kalmanECG.updateEstimate(filteredECG);
    dataECG[2] = ecgValue;
    processEcgSample(ecgValue, nowTime);
    dataECG[3] = heartRateBpm;

    // if (millis() - lastTimeECGLog >= 50) {
    //     // Serial.printf("ECG raw:%d\tfiltered:%.2f\tHR:%.1f bpm\n", rawDataECG, ecgValue, heartRateBpm);
    //      Serial.printf("ECG raw:%d\tfiltered:%.2f\n", rawDataECG, ecgValue);
    //     lastTimeECGLog = millis();
    // }
}

void WearableSensor::resetEcgProcessing() {
    ecgProcessingReady = true;
    ecgHpState = 0.0f;
    ecgPrevSample = 0.0f;
    ecgDerivPrev = 0.0f;
    ecgMwiSum = 0.0f;
    ecgMwiIndex = 0;
    for (uint16_t i = 0; i < ECG_MWI_SAMPLES; i++) {
        ecgMwiBuffer[i] = 0.0f;
    }
    ecgSignalPeak = 0.0f;
    ecgNoisePeak = 0.0f;
    ecgThreshold = 0.0f;
    ecgLastRTime = 0;
    ecgRrIndex = 0;
    ecgRrCount = 0;
    for (uint8_t i = 0; i < ECG_RR_BUFFER_SIZE; i++) {
        ecgRrBuffer[i] = 0;
    }
    ecgAboveThreshold = false;
    heartRateBpm = 0.0f;
	heartRateValid = false;
}

void WearableSensor::processEcgSample(float sample, uint32_t timestampUs) {
    if (!ecgProcessingReady) {
        resetEcgProcessing();
    }
    // simple 1st-order high-pass to remove baseline
    float hp = ECG_HP_ALPHA * (ecgHpState + sample - ecgPrevSample);
    ecgPrevSample = sample;
    ecgHpState = hp;

    // derivative + squaring + moving window integrator
    float derivative = hp - ecgDerivPrev;
    ecgDerivPrev = hp;
    float squared = derivative * derivative;
    ecgMwiSum -= ecgMwiBuffer[ecgMwiIndex];
    ecgMwiBuffer[ecgMwiIndex] = squared;
    ecgMwiSum += squared;
    ecgMwiIndex++;
    if (ecgMwiIndex >= ECG_MWI_SAMPLES) ecgMwiIndex = 0;
    float integrated = ecgMwiSum / static_cast<float>(ECG_MWI_SAMPLES);

    // adaptive thresholding (Pan-Tompkins style)
    if (integrated > ecgThreshold) {
        ecgSignalPeak = ECG_SIGNAL_ALPHA * integrated + (1.0f - ECG_SIGNAL_ALPHA) * ecgSignalPeak;
        if (!ecgAboveThreshold) {
            uint32_t sinceLast = timestampUs - ecgLastRTime;
            if (ecgLastRTime == 0 || sinceLast > ECG_REFRACTORY_US) {
                if (ecgLastRTime != 0) {
                    uint32_t rr = sinceLast;
                    if (rr >= ECG_MIN_RR_US && rr <= ECG_MAX_RR_US) {
                        ecgRrBuffer[ecgRrIndex] = rr;
                        ecgRrIndex = (ecgRrIndex + 1) % ECG_RR_BUFFER_SIZE;
                        if (ecgRrCount < ECG_RR_BUFFER_SIZE) ecgRrCount++;
                        uint64_t sum = 0;
                        for (uint8_t i = 0; i < ecgRrCount; i++) sum += ecgRrBuffer[i];
                        if (sum > 0) {
                            float avgRr = static_cast<float>(sum) / ecgRrCount;
                            float instantHr = 60e6f / avgRr;
                            if (heartRateValid) {
                                heartRateBpm = ECG_HR_EMA_ALPHA * heartRateBpm + (1.0f - ECG_HR_EMA_ALPHA) * instantHr;
                            } else {
                                heartRateBpm = instantHr;
                                heartRateValid = true;
                            }
                        }
                    }
                }
                ecgLastRTime = timestampUs;
            }
        }
        ecgAboveThreshold = true;
    } else {
        ecgNoisePeak = ECG_NOISE_ALPHA * integrated + (1.0f - ECG_NOISE_ALPHA) * ecgNoisePeak;
        ecgAboveThreshold = false;
    }
    float peakSpan = ecgSignalPeak - ecgNoisePeak;
    if (peakSpan < 1e-6f) peakSpan = 1e-6f;
    ecgThreshold = ecgNoisePeak + ECG_THRESHOLD_SCALE * peakSpan;
}

void WearableSensor::processSensorECG(void) {
	updateSensorECG();
	converHaftFloat(ENCODE_ECG);
}

void WearableSensor::updateSensorPPG(void) {
    if (!ppgReady) {
        return;
    }

    ppgSensor.check();
    bool aggregatedSample = false;
    while (ppgSensor.available()) {
        uint32_t red = ppgSensor.getRed();
        uint32_t ir = ppgSensor.getIR();
        ppgSensor.nextSample();
        ppgRedAccumulator += red;
        ppgIrAccumulator += ir;
        if (++ppgDecimationCount >= PPG_DECIMATION_FACTOR) {
            uint32_t avgRed = static_cast<uint32_t>(ppgRedAccumulator / PPG_DECIMATION_FACTOR);
            uint32_t avgIr = static_cast<uint32_t>(ppgIrAccumulator / PPG_DECIMATION_FACTOR);
            ppgRedAccumulator = 0;
            ppgIrAccumulator = 0;
            ppgDecimationCount = 0;

            ppgRedBuffer[ppgWriteIndex] = avgRed;
            ppgIrBuffer[ppgWriteIndex] = avgIr;
            ppgWriteIndex = (ppgWriteIndex + 1) % PPG_BUFFER_LENGTH;
            if (!ppgBufferFilled && ppgWriteIndex == 0) {
                ppgBufferFilled = true;
            }
            ppgNewSamples++;
            aggregatedSample = true;
            if (ppgNewSamples >= PPG_UPDATE_STRIDE) {
                break;
            }
        }
    }

    if (!aggregatedSample) {
        return;
    }

    if (ppgBufferFilled && ppgNewSamples >= PPG_UPDATE_STRIDE) {
        uint32_t irWindow[PPG_BUFFER_LENGTH];
        uint32_t redWindow[PPG_BUFFER_LENGTH];
        for (uint16_t i = 0; i < PPG_BUFFER_LENGTH; i++) {
            uint16_t idx = (ppgWriteIndex + i) % PPG_BUFFER_LENGTH;
            irWindow[i] = ppgIrBuffer[idx];
            redWindow[i] = ppgRedBuffer[idx];
        }
        maxim_heart_rate_and_oxygen_saturation(irWindow, PPG_BUFFER_LENGTH, redWindow,
            &ppgSpo2, &ppgSpo2Valid, &ppgHeartRate, &ppgHeartRateValid);
        ppgNewSamples = 0;
        lastPpgComputeMs = millis();

        bool hrCandidateValid = (ppgHeartRateValid == 1) &&
            (ppgHeartRate >= static_cast<int32_t>(PPG_HR_MIN_BPM)) &&
            (ppgHeartRate <= static_cast<int32_t>(PPG_HR_MAX_BPM));
        if (hrCandidateValid) {
            float hrSample = static_cast<float>(ppgHeartRate);
            if (ppgHeartRateFilteredValid) {
                ppgHeartRateFiltered = PPG_HR_EMA_ALPHA * ppgHeartRateFiltered +
                    (1.0f - PPG_HR_EMA_ALPHA) * hrSample;
            } else {
                ppgHeartRateFiltered = hrSample;
                ppgHeartRateFilteredValid = true;
            }
        } else {
            ppgHeartRateFiltered = 0.0f;
            ppgHeartRateFilteredValid = false;
        }
    }

    if (ppgBufferFilled) {
        uint16_t latestIdx = (ppgWriteIndex + PPG_BUFFER_LENGTH - 1) % PPG_BUFFER_LENGTH;
        dataPPG[0] = static_cast<float>(ppgRedBuffer[latestIdx]);
        dataPPG[1] = static_cast<float>(ppgIrBuffer[latestIdx]);
    } else {
        dataPPG[0] = dataPPG[1] = 0.0f;
    }

    if (ppgHeartRateFilteredValid) {
        dataPPG[2] = ppgHeartRateFiltered;
    } else {
        dataPPG[2] = 0.0f;
    }
    if (ppgSpo2Valid) {
        dataPPG[3] = static_cast<float>(ppgSpo2);
    } else {
        dataPPG[3] = 0.0f;
    }

    if (ppgHeartRateFilteredValid && ppgSpo2Valid) {
        ppgSmo2 = logistic_model(dataPPG[2], dataPPG[3]) * 100.0f; // convert probability to percent
        ppgSmo2Valid = true;
        dataPPG[4] = ppgSmo2;
    } else {
        ppgSmo2Valid = false;
        dataPPG[4] = 0.0f;
    }

    // static uint32_t lastPpgLog = 0;
    // uint32_t nowMs = millis();
    // if (nowMs - lastPpgLog >= 100) {
    //     Serial.printf("PPG red:%lu\tIR:%lu",
    //         static_cast<unsigned long>(dataPPG[0]),
    //         static_cast<unsigned long>(dataPPG[1]));
    //     if (ppgHeartRateFilteredValid) {
    //         Serial.printf("\tHR:%.1f bpm", dataPPG[2]);
    //     } else {
    //         Serial.print("\tHR:--");
    //     }
    //     if (ppgSpo2Valid) {
    //         Serial.printf("\tSpO2:%.1f%%", dataPPG[3]);
    //     } else {
    //         Serial.print("\tSpO2:--");
    //     }
    //     if (ppgSmo2Valid) {
    //         Serial.printf("\tSmO2:%.1f%%", dataPPG[4]);
    //     } else {
    //         Serial.print("\tSmO2:--");
    //     }
    //     Serial.println();
    //     lastPpgLog = nowMs;
    // }
}

float WearableSensor::logistic_model(float HR, float SpO2) {
    return 1.0 / (1.0 + expf(-(A1_logistic * HR + A2_logistic * SpO2 + A3_logistic)));
}

void WearableSensor::processSensorPPG(void) {
    updateSensorPPG();
    converHaftFloat(ENCODE_PPG);
}

void WearableSensor::converHaftFloat(encode_sensor_t encode) {
	switch (encode)
	{
		case ENCODE_EMG_IMU:
			converHaftFloatEMG_IMU();
			break;
		case ENCODE_ECG:
			converHaftFloatECG();
			break;
		case ENCODE_PPG:
			converHaftFloatPPG();
			break;
		case ENCODE_ALL:
			converHaftFloatALL();
			break;
	default:
		break;
	}
}

void WearableSensor::converHaftFloatEMG_IMU(void) {
	for (uint8_t i = 0; i < EMG_IMU_DATA_LENGTH; i++)
	{
		uint16_t haftFloat = floatToHaft(dataEMG_IMU[i]);
		bufferNotifyEMG_IMU[i * 2] = haftFloat & 0xff;
		bufferNotifyEMG_IMU[i * 2 + 1] = haftFloat >> 8;
	}
}

void WearableSensor::converHaftFloatECG(void) {
    // Layout: [0]=LO+, [1]=LO-, [2-3]=analog, [4-5]=HR
    bufferNotifyECG[0] = dataECG[0] > 0.5f ? 1 : 0;
    bufferNotifyECG[1] = dataECG[1] > 0.5f ? 1 : 0;

    uint16_t haftAnalog = floatToHaft(dataECG[2]);
    bufferNotifyECG[2] = haftAnalog & 0xff;
    bufferNotifyECG[3] = haftAnalog >> 8;

    uint16_t haftHr = floatToHaft(dataECG[3]);
    bufferNotifyECG[4] = haftHr & 0xff;
    bufferNotifyECG[5] = haftHr >> 8;
}

void WearableSensor::converHaftFloatPPG(void) {
    uint8_t offset = 0;

    // Raw LED channels (32-bit little-endian)
    for (uint8_t i = 0; i < PPG_DATA_RED + PPG_DATA_IR; i++) {
        uint32_t raw = static_cast<uint32_t>(dataPPG[i]);
        bufferNotifyPPG[offset++] = raw & 0xff;
        bufferNotifyPPG[offset++] = (raw >> 8) & 0xff;
        bufferNotifyPPG[offset++] = (raw >> 16) & 0xff;
        bufferNotifyPPG[offset++] = (raw >> 24) & 0xff;
    }

    // Remaining metrics encoded as half-floats
    for (uint8_t i = PPG_DATA_RED + PPG_DATA_IR; i < PPG_DATA_LENGTH; i++) {
        uint16_t haftFloat = floatToHaft(dataPPG[i]);
        bufferNotifyPPG[offset++] = haftFloat & 0xff;
        bufferNotifyPPG[offset++] = haftFloat >> 8;
    }
}

void WearableSensor::converHaftFloatALL(void) {

}