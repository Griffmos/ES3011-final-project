#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>
#include <numbers>

SimpleSmartMotor leftMotor(Wire,0x0A); // Declare leftMotor object
SimpleSmartMotor rightMotor(Wire,0x0A); // Declare rightMotor object

const float WHEEL_DIAMETER = 0;

float targetPos = 1; //meter

//meters to degrees of wheel rotation
float distanceToDegrees(float meters){
    return meters/(WHEEL_DIAMETER * std::numbers::pi);
}

void setup() {
    Serial.begin(9600);
    while(!Serial);

    Wire.begin(); // Init master i2c device
    leftMotor.begin(); // Init smartmotor
    
    leftMotor.tune_pos_pid(1.0f,0.0f,0.0f); //  Set position controller gains
    
    delay(5000); // Wait for 5 seconds

    leftMotor.write_angle(target_angle); // Set target angle
}

void loop() {
    Serial.print(target_angle); // Print target angle
    Serial.print(",");
    Serial.print(0.98*target_angle);
    Serial.print(",");
    Serial.print(1.02*target_angle);
    Serial.print(",");
    Serial.println(leftMotor.read_feedback()); // Print current angle 

    delay(20); // Wait 20 ms before next loop
} 