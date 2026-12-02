#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>

SimpleSmartMotor leftMotor(Wire,0x0A); // Declare leftMotor object
SimpleSmartMotor rightMotor(Wire,0x0B); // Declare rightMotor object

const float WHEEL_DIAMETER = 0.060;


const float AT_POS_THRESHOLD = 10;
const float OFF_ANGLE_THRESHOLD = 50; //encoder units
const float OFF_ANGLE_MOVEMENT_FACTOR = 100; //encoder units

float targetPos = 1; //meter

const float printDelay = 20; //ms

//meters to degrees of wheel rotation
float distanceToDegrees(float meters){
    return meters/(WHEEL_DIAMETER * M_PI) * 360;
}
void setDesiredRobotPos(float meters){
    float degs = distanceToDegrees(meters);

    leftMotor.write_angle(distanceToDegrees(targetPos)); // Set target angle
    rightMotor.write_angle(-distanceToDegrees(targetPos)); // this motor is inverted
}

void correctHeading(float lPos, float rPos){

    float desiredLPos = lPos + OFF_ANGLE_MOVEMENT_FACTOR;
    float desiredRPos = - (rPos + OFF_ANGLE_MOVEMENT_FACTOR);


    leftMotor.write_angle(desiredLPos);
    rightMotor.write_angle(desiredRPos);

    while (abs(leftMotor.read_feedback()- desiredLPos) > AT_POS_THRESHOLD
         || abs(rightMotor.read_feedback() - desiredRPos) > AT_POS_THRESHOLD){
            //keep stuck in loop
    }
}

void setup() {
    Serial.begin(9600);
    while(!Serial);

    Wire.begin(); // Init master i2c device
    leftMotor.begin(); // Init smartmotor
    rightMotor.begin();
    
    leftMotor.tune_pos_pid(2.0f,0.0f,0.0f); //  Set position controller gains
    rightMotor.tune_pos_pid(2.0f,0.0f,0.0f); //  Set position controller gains

    
    delay(5000); // Wait for 5 seconds

    setDesiredRobotPos(targetPos);

}

void printOuts() {
    Serial.print(distanceToDegrees(targetPos)); // Print target angle
    Serial.print(" <- L: ");
    Serial.print(leftMotor.read_feedback());
    Serial.print(" R: ");
    Serial.println(rightMotor.read_feedback());
}

float lastPrintTime = millis(); 

void loop() {

    float lPos = leftMotor.read_feedback();
    float rPos = -rightMotor.read_feedback();

    if (lPos - rPos > OFF_ANGLE_THRESHOLD){ //we have too much left motor position
        correctHeading(lPos, lPos);
        setDesiredRobotPos(targetPos);
    }

    else if (rPos - lPos > OFF_ANGLE_THRESHOLD){ //we have too much right motor position
        correctHeading(rPos, rPos);
        setDesiredRobotPos(targetPos);
    }


    //delaying printing only
    if (millis() - lastPrintTime > printDelay){
        printOuts();
    }

} 