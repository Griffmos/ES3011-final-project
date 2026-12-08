#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>

SimpleSmartMotor leftMotor(Wire,0x0A); // Declare leftMotor object
SimpleSmartMotor rightMotor(Wire,0x0B); // Declare rightMotor object

//library requests
// reset integral windup
//make changing PID gains not re-home

const float WHEEL_DIAMETER = 0.070;
const float TRACK_WIDTH = 0.123; //mm, measured 0.116


const float AT_POS_THRESHOLD = 25;
const float OFF_ANGLE_THRESHOLD = 100; //encoder units
const float OFF_ANGLE_MOVEMENT_FACTOR = 200; //encoder units

float targetDist = 1; //meters

float targetPosL = 0;
float targetPosR = 0;

float POST_ROTATION_DELTA_OFFSET = 0;

float LK_P = 0.05;
float LK_I = 0.0055;
float LK_D = 0.011;

float RK_P = 0.05;
float RK_I = 0.0055;
float RK_D = 0.008;




bool rotatingComplete = false;
bool routineDone = false;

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
void correctHeading(float lPos, float rPos){

    
    float desiredLAngle = lPos +  OFF_ANGLE_MOVEMENT_FACTOR;
    float desiredRAngle = - (rPos +  OFF_ANGLE_MOVEMENT_FACTOR);

    leftMotor.write_angle(desiredLAngle);
    rightMotor.write_angle(desiredRAngle);
   


    //undo integral windup and custom tune


    while (abs(leftMotor.read_feedback()- desiredLAngle) > AT_POS_THRESHOLD
         || abs(rightMotor.read_feedback() - desiredRAngle) > AT_POS_THRESHOLD){
            //keep stuck in loop
        Serial.println("HERE");
    }
}

void rotateDegrees(float degrees){
    
    float wheelDist = TRACK_WIDTH/2 * (degrees * M_PI/180);

    float desiredLPos = distanceToDegrees(wheelDist);
    float desiredRPos = distanceToDegrees(wheelDist);

    //undo integral windup and custom tune
    leftMotor.tune_pos_pid(0.3, 0.07, 0.0); //  Set position controller gains
    rightMotor.tune_pos_pid(0.3,0.07, 0.0); //  Set position controller gains


    leftMotor.write_angle(desiredLPos);
    rightMotor.write_angle(desiredRPos);


    while (fabs(leftMotor.read_feedback() - desiredLPos) > AT_POS_THRESHOLD
         || fabs(rightMotor.read_feedback() - desiredRPos) > AT_POS_THRESHOLD){
         
    }

    leftMotor.home();
    rightMotor.home();

    leftMotor.tune_pos_pid(0.3, 0.07, 0.0); //  Set position controller gains
    rightMotor.tune_pos_pid(0.3,0.07, 0.0); //  Set position controller gains

    leftMotor.write_angle(100);
    rightMotor.write_angle(-100);

    delay(2000);
}

void resetTune(){
    leftMotor.tune_pos_pid(LK_P,LK_I,LK_D); //  Set position controller gains
    rightMotor.tune_pos_pid(RK_P,RK_I,RK_D); //  Set position controller gains
    
}

void setup() {
    Serial.begin(9600);
    while(!Serial);

    Wire.begin(); // Init master i2c device
    leftMotor.begin(); // Init smartmotor
    rightMotor.begin();
    
    resetTune();
    
    delay(2500); // Wait for 5 seconds

    targetPosL = targetDist;
    targetPosR = targetDist;

    setDesiredRobotPos(targetPosL, targetPosR);


}

float lastPrintTime = millis(); 


void printOuts() {
    Serial.print("L: ");
    Serial.print(distanceToDegrees(targetPosL)); // Print target angle
    Serial.print(" <- ");
    Serial.print(leftMotor.read_feedback());
    Serial.print(" R: ");
    Serial.print(distanceToDegrees(targetPosR));
    Serial.print(" <- ");
    Serial.print(rightMotor.read_feedback());
    Serial.print(" Misc: ");
    Serial.println(POST_ROTATION_DELTA_OFFSET);

    // Serial.print( (abs(lPos - distanceToDegrees(targetPosL)) < AT_POS_THRESHOLD));
    // Serial.print((abs(rPos + distanceToDegrees(targetPosR)) < AT_POS_THRESHOLD));

    // Serial.println(rotatingComplete)

}

void serialPlot(){
    Serial.print("LTarget:");
    Serial.print(distanceToDegrees(targetPosL));
    Serial.print(",");
    Serial.print("RTarget:");
    Serial.print(distanceToDegrees(targetPosR));
    Serial.print(",");
    Serial.print("LPos:");
    Serial.print(leftMotor.read_feedback());
    Serial.print(",");
    Serial.print("RPos:");
    Serial.println(-rightMotor.read_feedback());


}

void loop() {

    float lPos = leftMotor.read_feedback();
    float rPos = -rightMotor.read_feedback();

    if (!routineDone){
        if ( (fabs(lPos - distanceToDegrees(targetPosL)) < AT_POS_THRESHOLD) && (fabs(rPos - distanceToDegrees(targetPosR)) < AT_POS_THRESHOLD) ){
            if (!rotatingComplete){
                rotateDegrees(180);
                rotatingComplete = true;
                delay(250);
                leftMotor.home();
                rightMotor.home();
                
                
                leftMotor.tune_pos_pid(0.05, 0.035, 0.011); //  Set position controller gains
                rightMotor.tune_pos_pid(0.05,0.04, 0.008); //  Set position controller gains

                targetPosL = targetDist - degreesToDistance(100);
                targetPosR = targetDist - degreesToDistance(100);;

                setDesiredRobotPos(targetPosL, targetPosR);
            }
            else{
                resetTune();
                setDesiredRobotPos(0,0);
                routineDone = true;
            }
        }

        
        if ( (lPos - rPos) > OFF_ANGLE_THRESHOLD){ //we have too much left motor position


            correctHeading(lPos, lPos);

            resetTune();


            lPos = leftMotor.read_feedback();
            rPos = -rightMotor.read_feedback();

            targetPosL = targetPosL - degreesToDistance(lPos);
            targetPosR = targetPosR - degreesToDistance(rPos);


            setDesiredRobotPos(targetPosL, targetPosR);
        }

        else if ( (rPos - lPos) > OFF_ANGLE_THRESHOLD){ //we have too much right motor position



            correctHeading(rPos, rPos);

            resetTune();


            lPos = leftMotor.read_feedback();
            rPos = -rightMotor.read_feedback();

            targetPosL = targetPosL - degreesToDistance(lPos);
            targetPosR = targetPosR - degreesToDistance(rPos);

            setDesiredRobotPos(targetPosL, targetPosR);
        }
    }

    
    

    

    


    //delaying printing only
    if (millis() - lastPrintTime > printDelay){
        serialPlot();
        lastPrintTime = millis();

    }

} 