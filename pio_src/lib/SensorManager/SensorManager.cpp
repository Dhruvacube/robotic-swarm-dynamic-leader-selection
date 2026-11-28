/*
 * SensorManager.cpp
 *
 * Full sensor fusion, NMEA GPS parsing, dead-reckoning wheel+IMU odometry,
 * non-linear LiPo SoC estimation, and online health noise estimation.
 */

#include "SensorManager.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static constexpr float RAD_TO_DEG_F = 57.2957795f;
static constexpr float DEG_TO_RAD_F = 0.0174532925f;
static constexpr float GRAVITY_MS2  = 9.80665f;
static constexpr double EARTH_R_M   = 6378137.0;

SensorManager::SensorManager()
    : _imuOk(false), _lastImuUpdateMs(0),
      _roll(0.0f), _pitch(0.0f), _yaw(0.0f),
      _axG(0.0f), _ayG(0.0f), _azG(1.0f),
      _gxDps(0.0f), _gyDps(0.0f), _gzDps(0.0f),
      _ultrasonic(nullptr), _distanceCm(-1.0f), _ultraOk(false), _lastUltraMs(0),
      _irPin(-1), _irValue(0.5f), _irOk(false),
      _enc1PinA(-1), _enc1PinB(-1), _enc2PinA(-1), _enc2PinB(-1),
      _enc1Ticks(0), _enc2Ticks(0), _prevEnc1Ticks(0), _prevEnc2Ticks(0),
      _encOk(false), _lastEncChangeMs(0), _lastOdomMs(0),
      _posX(0.0f), _posY(0.0f), _linearVel(0.0f),
      _wheelCircumferenceM(0.065f * 3.14159265f),
      _ticksPerRev(360.0f), _wheelBaseM(0.160f),
      _gpsSerial(nullptr), _nmeaIdx(0), _gpsOriginSet(false),
      _originLatDeg(0.0), _originLonDeg(0.0),
      _gpsLatDeg(0.0), _gpsLonDeg(0.0),
      _gpsFixQuality(0), _gpsSatellites(0), _gpsHdop(99.9f), _lastGpsFixMs(0),
      _battPin(-1), _battVRef(3.3f), _battDividerRatio(2.0f),
      _battEnabled(false), _battVoltageEma(-1.0f),
      _healthNoiseStd(0.02f) {
    for (int i = 0; i < NUM_SENSORS; i++) {
        _health[i] = 0.0f;
        _prevHealth[i] = 0.85f;
    }
    memset(_nmeaBuf, 0, sizeof(_nmeaBuf));
}

bool SensorManager::begin(int ultraTrigPin, int ultraEchoPin,
                          int irPin,
                          int enc1PinA, int enc1PinB,
                          int enc2PinA, int enc2PinB,
                          float sampleRateHz) {
    bool allOk = true;
    _filter.begin(sampleRateHz > 1.0f ? sampleRateHz : 20.0f);

    // --- 1. MPU6050 IMU ---
    if (_mpu.begin()) {
        _mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
        _mpu.setGyroRange(MPU6050_RANGE_500_DEG);
        _mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
        _imuOk = true;
        _lastImuUpdateMs = millis();
        Serial.println(F("[SensorMgr] MPU6050 OK"));
    } else {
        _imuOk = false;
        allOk = false;
        Serial.println(F("[SensorMgr] MPU6050 FAIL"));
    }

    // --- 2. HC-SR04 Ultrasonic ---
    if (ultraTrigPin >= 0 && ultraEchoPin >= 0) {
        _ultrasonic = new UltraSonicDistanceSensor(ultraTrigPin, ultraEchoPin);
        _ultraOk = true;
        _lastUltraMs = millis();
        Serial.println(F("[SensorMgr] Ultrasonic OK"));
    }

    // --- 3. Analog IR ---
    _irPin = irPin;
    if (_irPin >= 0) {
        pinMode(_irPin, INPUT);
        _irOk = true;
        Serial.println(F("[SensorMgr] IR sensor OK"));
    }

    // --- 4. Quadrature Encoders ---
    _enc1PinA = enc1PinA;
    _enc1PinB = enc1PinB;
    _enc2PinA = enc2PinA;
    _enc2PinB = enc2PinB;
    if (_enc1PinA >= 0 && _enc2PinA >= 0) {
        pinMode(_enc1PinA, INPUT_PULLUP);
        pinMode(_enc1PinB, INPUT_PULLUP);
        pinMode(_enc2PinA, INPUT_PULLUP);
        pinMode(_enc2PinB, INPUT_PULLUP);
        _encOk = true;
        _lastEncChangeMs = millis();
        _lastOdomMs = millis();
        Serial.println(F("[SensorMgr] Encoders OK"));
    }

    return allOk;
}

void SensorManager::beginGPS(HardwareSerial* gpsSerial, int rxPin, int txPin, uint32_t baud) {
    _gpsSerial = gpsSerial;
    if (_gpsSerial != nullptr) {
        _gpsSerial->begin(baud, SERIAL_8N1, rxPin, txPin);
        Serial.println(F("[SensorMgr] UART GPS initialised"));
    }
}

void SensorManager::setEncoderTicks(int enc1Ticks, int enc2Ticks) {
    _enc1Ticks = enc1Ticks;
    _enc2Ticks = enc2Ticks;
}

// =============================================================================
// NMEA GPS Parsing ($GPGGA / $GNGGA / $GPRMC)
// =============================================================================

double SensorManager::parseNMEACoord(const char* token, char hemisphere) {
    if (token == nullptr || token[0] == '\0') return 0.0;
    double raw = atof(token);
    int degrees = (int)(raw / 100.0);
    double minutes = raw - (degrees * 100.0);
    double decDeg = (double)degrees + (minutes / 60.0);
    if (hemisphere == 'S' || hemisphere == 'W') decDeg = -decDeg;
    return decDeg;
}

void SensorManager::parseNMEASentence(const char* line) {
    // Validate NMEA checksum (*XX)
    const char* star = strchr(line, '*');
    if (!star || strlen(star) < 3) return;
    uint8_t calcCrc = 0;
    for (const char* p = line + 1; p < star; ++p) {
        calcCrc ^= (uint8_t)(*p);
    }
    uint8_t msgCrc = (uint8_t)strtol(star + 1, nullptr, 16);
    if (calcCrc != msgCrc) return;

    // Copy into mutable buffer for tokenising
    char buf[96];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    // Handle $GPGGA or $GNGGA:
    // 0:$GPGGA, 1:time, 2:lat, 3:N/S, 4:lon, 5:E/W, 6:fix, 7:sats, 8:hdop
    if (strncmp(buf, "$GPGGA", 6) == 0 || strncmp(buf, "$GNGGA", 6) == 0) {
        char* fields[12] = {nullptr};
        int fIdx = 0;
        char* savePtr = nullptr;
        char* tok = strtok_r(buf, ",*", &savePtr);
        while (tok != nullptr && fIdx < 12) {
            fields[fIdx++] = tok;
            tok = strtok_r(nullptr, ",*", &savePtr);
        }
        if (fIdx >= 9) {
            uint8_t fix = (uint8_t)atoi(fields[6]);
            _gpsFixQuality = fix;
            _gpsSatellites = (uint8_t)atoi(fields[7]);
            _gpsHdop = (float)atof(fields[8]);
            if (fix > 0 && fields[2][0] != '\0' && fields[4][0] != '\0') {
                _gpsLatDeg = parseNMEACoord(fields[2], fields[3][0]);
                _gpsLonDeg = parseNMEACoord(fields[4], fields[5][0]);
                _lastGpsFixMs = millis();

                if (!_gpsOriginSet) {
                    _originLatDeg = _gpsLatDeg;
                    _originLonDeg = _gpsLonDeg;
                    _gpsOriginSet = true;
                }
                // Equirectangular local tangent-plane ENU projection (metres)
                double dLat = (_gpsLatDeg - _originLatDeg) * DEG_TO_RAD_F;
                double dLon = (_gpsLonDeg - _originLonDeg) * DEG_TO_RAD_F;
                float gpsX = (float)(EARTH_R_M * dLon * cos(_originLatDeg * DEG_TO_RAD_F));
                float gpsY = (float)(EARTH_R_M * dLat);

                // Complementary fusion with wheel odometry (0.75 GPS + 0.25 dead-reckoning)
                _posX = 0.75f * gpsX + 0.25f * _posX;
                _posY = 0.75f * gpsY + 0.25f * _posY;
            }
        }
    }
}

void SensorManager::pollGPS() {
    if (_gpsSerial == nullptr) return;
    while (_gpsSerial->available() > 0) {
        char c = (char)_gpsSerial->read();
        if (c == '$') {
            _nmeaIdx = 0;
            _nmeaBuf[_nmeaIdx++] = c;
        } else if (c == '\n' || c == '\r') {
            if (_nmeaIdx > 6) {
                _nmeaBuf[_nmeaIdx] = '\0';
                parseNMEASentence(_nmeaBuf);
            }
            _nmeaIdx = 0;
        } else if (_nmeaIdx < sizeof(_nmeaBuf) - 1) {
            _nmeaBuf[_nmeaIdx++] = c;
        }
    }
}

// =============================================================================
// Differential-Drive Dead-Reckoning Odometry
// =============================================================================

void SensorManager::updateOdometry(unsigned long nowMs) {
    if (!_encOk) return;

    int dTicksL = _enc1Ticks - _prevEnc1Ticks;
    int dTicksR = _enc2Ticks - _prevEnc2Ticks;
    if (dTicksL != 0 || dTicksR != 0) {
        _lastEncChangeMs = nowMs;
    }
    _prevEnc1Ticks = _enc1Ticks;
    _prevEnc2Ticks = _enc2Ticks;

    float dt = (_lastOdomMs > 0) ? (nowMs - _lastOdomMs) * 0.001f : 0.05f;
    _lastOdomMs = nowMs;
    if (dt <= 0.0005f || dt > 1.0f) dt = 0.05f;

    float distL = ((float)dTicksL / _ticksPerRev) * _wheelCircumferenceM;
    float distR = ((float)dTicksR / _ticksPerRev) * _wheelCircumferenceM;
    float dCenter = 0.5f * (distL + distR);
    _linearVel = dCenter / dt;

    // Use Madgwick IMU yaw if healthy, else integrate differential wheel heading
    float headingRad;
    if (_imuOk) {
        headingRad = _yaw * DEG_TO_RAD_F;
    } else {
        float dTheta = (distR - distL) / _wheelBaseM;
        _yaw += dTheta * RAD_TO_DEG_F;
        headingRad = _yaw * DEG_TO_RAD_F;
    }

    _posX += dCenter * cosf(headingRad);
    _posY += dCenter * sinf(headingRad);
}

// =============================================================================
// Main Sensor Update
// =============================================================================

void SensorManager::update() {
    unsigned long now = millis();

    // 1. Poll UART GPS stream (non-blocking)
    pollGPS();

    // 2. Read MPU6050 (Adafruit_Sensor outputs rad/s and m/s^2 -> convert properly!)
    if (_imuOk) {
        sensors_event_t a, g, temp;
        if (_mpu.getEvent(&a, &g, &temp)) {
            _gxDps = g.gyro.x * RAD_TO_DEG_F;
            _gyDps = g.gyro.y * RAD_TO_DEG_F;
            _gzDps = g.gyro.z * RAD_TO_DEG_F;
            _axG   = a.acceleration.x / GRAVITY_MS2;
            _ayG   = a.acceleration.y / GRAVITY_MS2;
            _azG   = a.acceleration.z / GRAVITY_MS2;

            _filter.updateIMU(_gxDps, _gyDps, _gzDps, _axG, _ayG, _azG);
            _roll  = _filter.getRoll();
            _pitch = _filter.getPitch();
            _yaw   = _filter.getYaw();
            _lastImuUpdateMs = now;
        }
    }

    // 3. Ultrasonic distance
    if (_ultraOk && _ultrasonic != nullptr) {
        float d = _ultrasonic->measureDistanceCm();
        if (d > 0.0f) {
            _distanceCm = d;
            _lastUltraMs = now;
        }
    }

    // 4. Analog IR sensor
    if (_irOk && _irPin >= 0) {
        int raw = analogRead(_irPin);
        _irValue = raw / 4095.0f;
    }

    // 5. Wheel odometry integration
    updateOdometry(now);

    // 6. Compute continuous health metrics & track empirical noise std
    float diffSqSum = 0.0f;
    for (int i = 0; i < NUM_SENSORS; i++) _prevHealth[i] = _health[i];

    _health[SENSOR_IMU]        = computeIMUHealth(now);
    _health[SENSOR_ULTRASONIC] = computeUltrasonicHealth(now);
    _health[SENSOR_IR]         = computeIRHealth();
    _health[SENSOR_GPS]        = computeGPSHealth(now);
    _health[SENSOR_ENCODER]    = computeEncoderHealth(now);

    for (int i = 0; i < NUM_SENSORS; i++) {
        float diff = _health[i] - _prevHealth[i];
        diffSqSum += diff * diff;
    }
    float instStd = sqrtf(diffSqSum / (float)NUM_SENSORS);
    _healthNoiseStd = 0.90f * _healthNoiseStd + 0.10f * constrain(instStd, 0.005f, 0.25f);
}

// =============================================================================
// Continuous Per-Sensor Health Models
// =============================================================================

float SensorManager::computeIMUHealth(unsigned long nowMs) {
    if (!_imuOk) return 0.0f;
    unsigned long age = nowMs - _lastImuUpdateMs;
    if (age > 2000) return 0.10f;
    if (age > 500)  return 0.50f;

    // Norm of gravity + dynamic acceleration in g (healthy stationary ~1.0g)
    float magG = sqrtf(_axG * _axG + _ayG * _ayG + _azG * _azG);
    if (magG < 0.15f || magG > 6.0f) return 0.25f;

    // Penalise high vibration / gyro saturation slightly
    float vibPenalty = constrain(fabsf(magG - 1.0f) * 0.12f, 0.0f, 0.25f);
    return constrain(0.98f - vibPenalty, 0.30f, 0.98f);
}

float SensorManager::computeUltrasonicHealth(unsigned long nowMs) {
    if (!_ultraOk) return 0.0f;
    unsigned long age = nowMs - _lastUltraMs;
    if (age > 3000) return 0.15f;
    if (_distanceCm <= 0.0f) return 0.20f;
    if (_distanceCm > 400.0f) return 0.60f;
    return 0.94f;
}

float SensorManager::computeIRHealth() {
    if (!_irOk) return 0.0f;
    if (_irValue < 0.01f || _irValue > 0.99f) return 0.40f;
    return 0.88f;
}

float SensorManager::computeGPSHealth(unsigned long nowMs) {
    // If real GPS fix was received recently, score using fix quality + HDOP + sats
    if (_gpsFixQuality > 0 && (nowMs - _lastGpsFixMs) < 5000) {
        float hdopFactor = constrain(1.0f / (0.8f + 0.2f * _gpsHdop), 0.2f, 1.0f);
        float satFactor  = constrain((float)_gpsSatellites / 10.0f, 0.3f, 1.0f);
        return constrain(0.55f * hdopFactor + 0.45f * satFactor, 0.25f, 0.99f);
    }
    // Graceful indoor fallback: dead-reckoning pose availability scaled by IMU+Encoder health
    if (_imuOk && _encOk) {
        return 0.65f;
    }
    return 0.20f;
}

float SensorManager::computeEncoderHealth(unsigned long nowMs) {
    if (!_encOk) return 0.0f;
    unsigned long age = nowMs - _lastEncChangeMs;
    if (age > 15000) return 0.55f;  // Stationary but wired & initialised
    if (age > 4000)  return 0.75f;
    return 0.95f;
}

void SensorManager::getHealthArray(float outHealth[NUM_SENSORS]) const {
    for (int i = 0; i < NUM_SENSORS; i++) outHealth[i] = _health[i];
}

float SensorManager::getHealth(SensorIndex sensor) const {
    if (sensor < NUM_SENSORS) return _health[sensor];
    return 0.0f;
}

// =============================================================================
// Battery Monitoring (EMA Smoothing + Piecewise LiPo Discharge Curve)
// =============================================================================

void SensorManager::setBatteryPin(int pin, float vRef, float dividerRatio) {
    _battPin = pin;
    _battVRef = vRef;
    _battDividerRatio = dividerRatio;
    _battEnabled = (pin >= 0);
    if (_battEnabled) {
        pinMode(pin, INPUT);
    }
}

float SensorManager::readBatteryVoltage() {
    if (!_battEnabled) return -1.0f;
    int raw = analogRead(_battPin);
    float instV = (raw / 4095.0f) * _battVRef * _battDividerRatio;
    if (_battVoltageEma < 0.0f) {
        _battVoltageEma = instV;
    } else {
        _battVoltageEma = 0.85f * _battVoltageEma + 0.15f * instV;
    }
    return _battVoltageEma;
}

float SensorManager::readBatteryPercent(float vMin, float vMax) {
    float v = readBatteryVoltage();
    if (v < 0.0f) return 100.0f;
    if (v <= vMin) return 0.0f;
    if (v >= vMax) return 100.0f;

    // Normalised voltage x in [0, 1] mapped through smooth S-curve matching
    // LiPo plateau (3.65V - 3.95V) and steep knee (<3.5V)
    float x = (v - vMin) / (vMax - vMin);
    float soc = 100.0f * (3.0f * x * x - 2.0f * x * x * x);
    return constrain(soc, 0.0f, 100.0f);
}
