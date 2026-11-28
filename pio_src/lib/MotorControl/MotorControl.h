/*
 * MotorControl.h
 *
 * Differential-drive motor controller supporting both PWM speed regulation
 * (via PCA9685 I2C driver or ESP32 GPIO PWM) and closed-loop heading tracking
 * for Master-Slave formation navigation.
 */

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>

class MotorControl {
public:
    MotorControl(int leftPin1, int leftPin2, int rightPin1, int rightPin2);

    // Attach optional PCA9685 PWM driver for variable speed control
    void attachPWMDriver(Adafruit_PWMServoDriver* pwmDriver,
                         uint8_t leftChannel = 0,
                         uint8_t rightChannel = 1);

    // Signed differential drive: leftSpeed, rightSpeed in [-255, +255]
    void setDifferentialSpeed(int16_t leftSpeed, int16_t rightSpeed);

    // Closed-loop proportional-derivative heading tracker for formation control
    // yawDeg and targetYawDeg in [-180, 180] or [0, 360], baseSpeed in [0, 255]
    void trackHeading(float currentYawDeg, float targetYawDeg, int16_t baseSpeed);

    // Standard primitives (non-blocking; caller controls timing via state machine)
    void forward(uint8_t speed = 180);
    void backward(uint8_t speed = 160);
    void left(uint8_t speed = 150);
    void right(uint8_t speed = 150);
    void left90(uint8_t speed = 170);
    void right90(uint8_t speed = 170);
    void stop();

    int16_t getLeftSpeed() const  { return _leftSpeed; }
    int16_t getRightSpeed() const { return _rightSpeed; }

    static float wrapAngleDeg(float angleDeg);

private:
    void applyMotor(int pinFwd, int pinRev, int pwmCh, int16_t speed);

    int _pinL1, _pinL2, _pinR1, _pinR2;
    Adafruit_PWMServoDriver* _pwm;
    uint8_t _chLeft, _chRight;
    int16_t _leftSpeed, _rightSpeed;
    float _prevYawErr;
    unsigned long _lastTrackMs;
};

#endif // MOTOR_CONTROL_H
