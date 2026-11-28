/*
 * SensorManager.h
 *
 * Manages onboard sensors, computes continuous per-sensor health metrics [0..1],
 * fuses IMU + quadrature wheel encoders into 2-D dead-reckoning odometry,
 * parses NMEA GPS sentences ($GPGGA / $GPRMC) into local ENU coordinates,
 * and evaluates LiPo state-of-charge via EMA-filtered non-linear discharge curve.
 */

#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <MadgwickAHRS.h>
#include <HCSR04.h>
#include "LeaderElection.h"

class SensorManager {
public:
    SensorManager();

    bool begin(int ultraTrigPin, int ultraEchoPin,
               int irPin,
               int enc1PinA, int enc1PinB,
               int enc2PinA, int enc2PinB,
               float sampleRateHz = 20.0f);

    // Optional UART GPS initialization (e.g., Serial2 on pins 16/17)
    void beginGPS(HardwareSerial* gpsSerial, int rxPin, int txPin, uint32_t baud = 9600);

    // Feed live ISR encoder counts before calling update()
    void setEncoderTicks(int enc1Ticks, int enc2Ticks);

    // Poll all sensors, parse NMEA stream, integrate odometry, update healths
    void update();

    // Sensor health accessors [0.0 - 1.0]
    void  getHealthArray(float outHealth[NUM_SENSORS]) const;
    float getHealth(SensorIndex sensor) const;
    float getNoiseEstimate() const { return _healthNoiseStd; }

    // Pose & raw sensor accessors
    float getRoll() const         { return _roll; }
    float getPitch() const        { return _pitch; }
    float getYaw() const          { return _yaw; }
    float getPosX() const         { return _posX; }
    float getPosY() const         { return _posY; }
    float getLinearSpeed() const  { return _linearVel; }
    float getDistanceCm() const   { return _distanceCm; }
    float getIRValue() const      { return _irValue; }
    int   getEncoder1Ticks() const { return _enc1Ticks; }
    int   getEncoder2Ticks() const { return _enc2Ticks; }
    bool  hasGPSFix() const       { return _gpsFixQuality > 0; }
    float getGPSHdop() const      { return _gpsHdop; }

    // Battery monitoring (EMA-filtered ADC + piecewise LiPo SoC model)
    void  setBatteryPin(int pin, float vRef = 3.3f, float dividerRatio = 2.0f);
    float readBatteryVoltage();
    float readBatteryPercent(float vMin = 3.20f, float vMax = 4.20f);

private:
    // IMU (MPU6050 + Madgwick quaternion AHRS)
    Adafruit_MPU6050 _mpu;
    Madgwick         _filter;
    bool             _imuOk;
    unsigned long    _lastImuUpdateMs;
    float            _roll, _pitch, _yaw;
    float            _axG, _ayG, _azG;
    float            _gxDps, _gyDps, _gzDps;

    // Ultrasonic
    UltraSonicDistanceSensor* _ultrasonic;
    float            _distanceCm;
    bool             _ultraOk;
    unsigned long    _lastUltraMs;

    // Analog IR proximity
    int              _irPin;
    float            _irValue;
    bool             _irOk;

    // Quadrature encoders & dead-reckoning pose (metres)
    int              _enc1PinA, _enc1PinB;
    int              _enc2PinA, _enc2PinB;
    int              _enc1Ticks, _enc2Ticks;
    int              _prevEnc1Ticks, _prevEnc2Ticks;
    bool             _encOk;
    unsigned long    _lastEncChangeMs;
    unsigned long    _lastOdomMs;
    float            _posX, _posY;
    float            _linearVel;
    float            _wheelCircumferenceM;
    float            _ticksPerRev;
    float            _wheelBaseM;

    // NMEA GPS parser state
    HardwareSerial*  _gpsSerial;
    char             _nmeaBuf[96];
    uint8_t          _nmeaIdx;
    bool             _gpsOriginSet;
    double           _originLatDeg, _originLonDeg;
    double           _gpsLatDeg, _gpsLonDeg;
    uint8_t          _gpsFixQuality;
    uint8_t          _gpsSatellites;
    float            _gpsHdop;
    unsigned long    _lastGpsFixMs;

    // Battery EMA filter
    int              _battPin;
    float            _battVRef;
    float            _battDividerRatio;
    bool             _battEnabled;
    float            _battVoltageEma;

    // Health values & online noise variance tracker
    float            _health[NUM_SENSORS];
    float            _prevHealth[NUM_SENSORS];
    float            _healthNoiseStd;

    // Internal helpers
    void  pollGPS();
    void  parseNMEASentence(const char* line);
    static double parseNMEACoord(const char* token, char hemisphere);
    void  updateOdometry(unsigned long nowMs);

    float computeIMUHealth(unsigned long nowMs);
    float computeUltrasonicHealth(unsigned long nowMs);
    float computeIRHealth();
    float computeGPSHealth(unsigned long nowMs);
    float computeEncoderHealth(unsigned long nowMs);
};

#endif // SENSOR_MANAGER_H
