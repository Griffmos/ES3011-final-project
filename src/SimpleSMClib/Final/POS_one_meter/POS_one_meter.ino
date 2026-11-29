#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>

SimpleSmartMotor leftMotor(Wire,0x0A); // Declare leftMotor object
SimpleSmartMotor rightMotor(Wire,0x0A); // Declare rightMotor object

const float WHEEL_DIAMETER = 0.060;

float targetPos = 1; //meter

//meters to degrees of wheel rotation
float distanceToDegrees(float meters){
    return meters/(WHEEL_DIAMETER * M_PI) * 360;
}

void setup() {
    Serial.begin(9600);
    while(!Serial);

    Wire.begin(); // Init master i2c device
    leftMotor.begin(); // Init smartmotor
    rightMotor.begin();
    
    leftMotor.tune_pos_pid(1.0f,0.0f,0.0f); //  Set position controller gains
    rightMotor.tune_pos_pid(1.0f,0.0f,0.0f); //  Set position controller gains

    
    delay(5000); // Wait for 5 seconds

    leftMotor.write_angle(distanceToDegrees(targetPos)); // Set target angle
    rightMotor.write_angle(distanceToDegrees(targetPos)); // Set target angle

}

void loop() {
    Serial.print(distanceToDegrees(targetPos)); // Print target angle
    Serial.print(" <- L: ");
    Serial.print(leftMotor.read_feedback());
    Serial.print(" R: ");
    Serial.println(rightMotor.read_feedback());

    delay(20); // Wait 20 ms before next loop
} 