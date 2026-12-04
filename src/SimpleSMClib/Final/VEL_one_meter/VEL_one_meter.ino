#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>

SimpleSmartMotor leftMotor(Wire, 0x0A);
SimpleSmartMotor rightMotor(Wire, 0x0B);

const float WHEEL_DIAMETER = 0.070;                 // meters
const float WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * M_PI;
const float TRACK_WIDTH = 0.116;                     //mm, measured 0.116

const float AT_TARGET_THRESHOLD = 0.01;             // meters
const float AT_ANGLE_THRESHOLD = 0.01;              //rots

const float maxRPM = 80.0;

const float targetPos = 1.0;                        // meters
float targetRPM = 40.0;
const float targetRotations = 0.5;                   //rotations for 180 deg turn

const unsigned long PRINT_DELAY = 20;               // ms

const float rampDistance = 0.25;

float currentPos = 0.0;
bool completedRotation = false;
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

void turnRotations(float headingRotations) {

    resetTune();

    float lRots = 0;
    float rRots = 0; 

    float targetWheelRots = headingRotations * TRACK_WIDTH/WHEEL_DIAMETER;

    leftMotor.tune_vel_pid(7+.0f, 0.0f, 0.05f);
    rightMotor.tune_vel_pid(7.0f, 0.0f, 0.05f);

    leftMotor.write_rpm(30);
    rightMotor.write_rpm(30);

    while (fabs(lRots - targetWheelRots) > AT_ANGLE_THRESHOLD || fabs(rRots - targetWheelRots) > AT_ANGLE_THRESHOLD ){
        unsigned long now = millis();
        float dt = (now - lastLoopTime) / 1000.0f;   // seconds
        lastLoopTime = now;

        float lRPM = leftMotor.read_feedback();
        float rRPM = rightMotor.read_feedback();

        if (fabs(lRots - targetWheelRots) <= AT_ANGLE_THRESHOLD ){
            leftMotor.write_rpm(0);
        }
        if (fabs(rRots - targetWheelRots) <= AT_ANGLE_THRESHOLD) {
            rightMotor.write_rpm(0);
        }

        lRots = lRots += lRPM/60.0f * dt; 
        rRots = rRots += rRPM/60.0f * dt;

        // Serial.print(lRots);
        // Serial.print("\t");
        // Serial.println(rRots);



    }

    stopRobot();

}

void stopRobot() {
    leftMotor.write_rpm(0);
    rightMotor.write_rpm(0);
}

void resetTune(){

    leftMotor.tune_vel_pid(12.0f, 0.0f, 0.0f);
    rightMotor.tune_vel_pid(12.0f, 0.0f, 0.0f);
}

void setup() {
    Serial.begin(9600);
    while (!Serial);

    Wire.begin();
    leftMotor.begin();
    rightMotor.begin();

    resetTune();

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
}

void serialPlot(float lRPM, float rRPM){
    Serial.print("targetPos:");
    Serial.print(targetPos);
    Serial.print(",");
    Serial.print("currentPos:");
    Serial.print(currentPos);
    Serial.print(",");
    Serial.print("targetRPM:");
    Serial.print(targetRPM);
    Serial.print(",");
    Serial.print("lRPM:");
    Serial.print(lRPM);
    Serial.print(",");
    Serial.print("rRPM:");
    Serial.println(rRPM);
    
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

    if (atTarget && !completedRotation){
        turnRotations(targetRotations);
        completedRotation=true;

        resetTune();
        atTarget = false;
        currentPos = 0;

        setDesiredRobotVel();


    }
    else if (atTarget && completedRotation){
        stopRobot();

    }


    // ramping up
    if (currentPos < rampDistance){

        Serial.println("HERE");

        targetRPM = maxRPM * currentPos/rampDistance + 40;

        setDesiredRobotVel();
    }

    // ramping down
    else if (currentPos > (targetPos - rampDistance)){

        targetRPM = maxRPM * (targetPos - currentPos)/rampDistance;

        setDesiredRobotVel();
    }



    if (now - lastPrintTime >= PRINT_DELAY) {
        // printOuts(lRPM, rRPM);
        serialPlot(lRPM, rRPM);
        lastPrintTime = millis();

    }
}