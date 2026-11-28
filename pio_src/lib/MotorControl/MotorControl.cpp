/*
 * MotorControl.cpp
 *
 * Differential-drive PWM motor control and PD heading controller.
 */

#include "MotorControl.h"

MotorControl::MotorControl(int leftPin1, int leftPin2, int rightPin1, int rightPin2)
    : _pinL1(leftPin1), _pinL2(leftPin2), _pinR1(rightPin1), _pinR2(rightPin2),
      _pwm(nullptr), _chLeft(0), _chRight(1),
      _leftSpeed(0), _rightSpeed(0), _prevYawErr(0.0f), _lastTrackMs(0) {
    pinMode(_pinL1, OUTPUT);
    pinMode(_pinL2, OUTPUT);
    pinMode(_pinR1, OUTPUT);
    pinMode(_pinR2, OUTPUT);
    stop();
}

void MotorControl::attachPWMDriver(Adafruit_PWMServoDriver* pwmDriver,
                                   uint8_t leftChannel,
                                   uint8_t rightChannel) {
    _pwm = pwmDriver;
    _chLeft = leftChannel;
    _chRight = rightChannel;
}

float MotorControl::wrapAngleDeg(float angleDeg) {
    while (angleDeg > 180.0f)  angleDeg -= 360.0f;
    while (angleDeg < -180.0f) angleDeg += 360.0f;
    return angleDeg;
}

void MotorControl::applyMotor(int pinFwd, int pinRev, int pwmCh, int16_t speed) {
    int16_t clamped = constrain(speed, -255, 255);
    if (clamped > 0) {
        digitalWrite(pinFwd, HIGH);
        digitalWrite(pinRev, LOW);
    } else if (clamped < 0) {
        digitalWrite(pinFwd, LOW);
        digitalWrite(pinRev, HIGH);
    } else {
        digitalWrite(pinFwd, LOW);
        digitalWrite(pinRev, LOW);
    }

    if (_pwm != nullptr) {
        // Map [0..255] to 12-bit PCA9685 duty cycle [0..4095]
        uint16_t duty = (uint16_t)((abs(clamped) * 4095UL) / 255UL);
        _pwm->setPWM(pwmCh, 0, duty);
    }
}

void MotorControl::setDifferentialSpeed(int16_t leftSpeed, int16_t rightSpeed) {
    _leftSpeed  = constrain(leftSpeed, -255, 255);
    _rightSpeed = constrain(rightSpeed, -255, 255);
    applyMotor(_pinL1, _pinL2, _chLeft, _leftSpeed);
    applyMotor(_pinR1, _pinR2, _chRight, _rightSpeed);
}

void MotorControl::trackHeading(float currentYawDeg, float targetYawDeg, int16_t baseSpeed) {
    unsigned long now = millis();
    float dt = (_lastTrackMs > 0) ? (now - _lastTrackMs) * 0.001f : 0.05f;
    if (dt <= 0.001f || dt > 1.0f) dt = 0.05f;
    _lastTrackMs = now;

    float err = wrapAngleDeg(targetYawDeg - currentYawDeg);
    float dErr = (err - _prevYawErr) / dt;
    _prevYawErr = err;

    // PD steering gains tuned for differential-drive chassis
    const float kp = 2.2f;
    const float kd = 0.25f;
    int16_t steer = (int16_t)constrain(kp * err + kd * dErr, -140.0f, 140.0f);

    setDifferentialSpeed(baseSpeed - steer, baseSpeed + steer);
}

void MotorControl::forward(uint8_t speed) {
    setDifferentialSpeed(speed, speed);
}

void MotorControl::backward(uint8_t speed) {
    setDifferentialSpeed(-(int16_t)speed, -(int16_t)speed);
}

void MotorControl::left(uint8_t speed) {
    // Gentle arc turn left
    setDifferentialSpeed((int16_t)(speed / 3), (int16_t)speed);
}

void MotorControl::right(uint8_t speed) {
    // Gentle arc turn right
    setDifferentialSpeed((int16_t)speed, (int16_t)(speed / 3));
}

void MotorControl::left90(uint8_t speed) {
    // Zero-radius pivot turn left
    setDifferentialSpeed(-(int16_t)speed, (int16_t)speed);
}

void MotorControl::right90(uint8_t speed) {
    // Zero-radius pivot turn right
    setDifferentialSpeed((int16_t)speed, -(int16_t)speed);
}

void MotorControl::stop() {
    setDifferentialSpeed(0, 0);
}
