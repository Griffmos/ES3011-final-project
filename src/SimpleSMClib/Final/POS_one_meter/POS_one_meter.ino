#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>

SimpleSmartMotor leftMotor(Wire,0x0A); // Declare leftMotor object
SimpleSmartMotor rightMotor(Wire,0x0B); // Declare rightMotor object

const float WHEEL_DIAMETER = 0.060;
const float TRACK_WIDTH = 0.0948; //mm


const float AT_POS_THRESHOLD = 10;
const float OFF_ANGLE_THRESHOLD = 50; //encoder units
const float OFF_ANGLE_MOVEMENT_FACTOR = 100; //encoder units

float targetDist = 1; //meters

float targetPosL = 0;
float targetPosR = 0;



bool rotatingComplete = false;

const float printDelay = 20; //ms

//meters to degrees of wheel rotation
float distanceToDegrees(float meters){
    return meters/(WHEEL_DIAMETER * M_PI) * 360;
}

//degrees to meters of wheel rotation
float degreesToDistance(float degrees){
    return degrees/360 * (WHEEL_DIAMETER * M_PI);
}


void setDesiredRobotPos(float targetPosL, float targetPosR){ //meters
    float lDegs = distanceToDegrees(targetPosL);
    float rDegs = distanceToDegrees(targetPosR);


    leftMotor.write_angle(lDegs); // Set target angle
    rightMotor.write_angle(-rDegs); // this motor is inverted
}

//1 is forward, -1 is backward
void correctHeading(float lPos, float rPos, int dir){

    float desiredLPos = lPos + dir * OFF_ANGLE_MOVEMENT_FACTOR;
    float desiredRPos = - (rPos + dir * OFF_ANGLE_MOVEMENT_FACTOR);


    leftMotor.write_angle(desiredLPos);
    rightMotor.write_angle(desiredRPos);

    while (abs(leftMotor.read_feedback()- desiredLPos) > AT_POS_THRESHOLD
         || abs(rightMotor.read_feedback() - desiredRPos) > AT_POS_THRESHOLD){
            //keep stuck in loop
    }
}

void rotateDegrees(float degrees){
    
    float wheelDist = TRACK_WIDTH/2 * (degrees * M_PI/180);

    float desiredLPos = distanceToDegrees(wheelDist) + leftMotor.read_feedback();
    float desiredRPos = distanceToDegrees(wheelDist) + rightMotor.read_feedback();

    leftMotor.write_angle(desiredLPos);
    rightMotor.write_angle(desiredRPos);


    while (fabs(leftMotor.read_feedback() - desiredLPos) > AT_POS_THRESHOLD
         || fabs(rightMotor.read_feedback() - desiredRPos) > AT_POS_THRESHOLD){
            //keep stuck in loop
            Serial.print(fabs(leftMotor.read_feedback() - desiredLPos));
            Serial.print(" : ");
            Serial.println(fabs(rightMotor.read_feedback() - desiredRPos));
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

    targetPosL = targetDist;
    targetPosR = targetDist;

    setDesiredRobotPos(targetPosL, targetPosR);


}

float lastPrintTime = millis(); 


void printOuts() {
    Serial.print(distanceToDegrees(targetPosL)); // Print target angle
    Serial.print(" <- L: ");
    Serial.print(leftMotor.read_feedback());
    Serial.print(" R: ");
    Serial.println(rightMotor.read_feedback());

    // Serial.print( (abs(lPos - distanceToDegrees(targetPosL)) < AT_POS_THRESHOLD));
    // Serial.print((abs(rPos + distanceToDegrees(targetPosR)) < AT_POS_THRESHOLD));

    // Serial.println(rotatingComplete)

    lastPrintTime = millis();
}


void loop() {

    float lPos = leftMotor.read_feedback();
    float rPos = -rightMotor.read_feedback();

    if (!rotatingComplete && (fabs(lPos - distanceToDegrees(targetPosL)) < AT_POS_THRESHOLD) && (fabs(rPos - distanceToDegrees(targetPosR)) < AT_POS_THRESHOLD)){
        rotateDegrees(180);
        rotatingComplete = true;
        targetPosL = degreesToDistance(leftMotor.read_feedback()) + 1; //meters
        targetPosR = degreesToDistance(rightMotor.read_feedback()) - 1; //meters
    }
        

    if (lPos - rPos > OFF_ANGLE_THRESHOLD){ //we have too much left motor position
        correctHeading(lPos, lPos, rotatingComplete ? -1 : 1);
        setDesiredRobotPos(targetPosL, targetPosR);
    }

    else if (rPos - lPos > OFF_ANGLE_THRESHOLD){ //we have too much right motor position
        correctHeading(lPos, lPos, rotatingComplete ? -1 : 1);
        setDesiredRobotPos(targetPosL, targetPosR);
    }
    

    

    


    //delaying printing only
    if (millis() - lastPrintTime > printDelay){
        printOuts();
    }

} 