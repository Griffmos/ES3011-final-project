#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>

SimpleSmartMotor leftMotor(Wire, 0x0A);
SimpleSmartMotor rightMotor(Wire, 0x0B);

const float WHEEL_DIAMETER = 0.060;                 // meters
const float WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * M_PI;
const float AT_TARGET_THRESHOLD = 0.01;             // meters

const float targetPos = 1.0;                        // meters
const float targetRPM = 30.0;

const unsigned long PRINT_DELAY = 20;               // ms

float currentPos = 0.0;
bool atTarget = false;

unsigned long lastPrintTime = 0;
unsigned long lastLoopTime = 0;

// RPM -> linear velocity (m/s)
float rpmToVelocity(float rpm) {
    return (rpm / 60.0f) * WHEEL_CIRCUMFERENCE;
}

void setDesiredRobotVel() {
    leftMotor.write_rpm(targetRPM);
    rightMotor.write_rpm(-targetRPM);   // this motor is inverted
}

void stopRobot() {
    leftMotor.write_rpm(0);
    rightMotor.write_rpm(0);
}

void setup() {
    Serial.begin(9600);
    while (!Serial);

    Wire.begin();
    leftMotor.begin();
    rightMotor.begin();

    leftMotor.tune_vel_pid(6.0f, 0.0f, 0.0f);
    rightMotor.tune_vel_pid(6.0f, 0.0f, 0.0f);

    stopRobot();
    delay(1000);

    setDesiredRobotVel();
    lastLoopTime = millis();
    lastPrintTime = millis();
}

void printOuts(float lRPM, float rRPM) {
    Serial.print(lRPM);       Serial.print('\t');
    Serial.print(rRPM);       Serial.print('\t');
    Serial.println(currentPos);
    lastPrintTime = millis();
}

void loop() {
    unsigned long now = millis();
    float dt = (now - lastLoopTime) / 1000.0f;   // seconds
    lastLoopTime = now;

    float lRPM = leftMotor.read_feedback();
    float rRPM = -rightMotor.read_feedback();

    // Average both wheels for better straight-line odometry
    float avgRPM = (lRPM + rRPM) / 2.0f;
    currentPos += rpmToVelocity(avgRPM) * dt;

    if (!atTarget && currentPos >= targetPos - AT_TARGET_THRESHOLD) {
        stopRobot();
        atTarget = true;
    }

    if (now - lastPrintTime >= PRINT_DELAY) {
        printOuts(lRPM, rRPM);
    }
}