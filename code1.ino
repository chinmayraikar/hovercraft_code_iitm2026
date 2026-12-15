
#include <ESP32Servo.h>
#include <Arduino.h>


// Receiver pins
#define STEER 34
#define THROTTLE 35
#define MODE 32
#define ARM 33
#define GRIP 25

// Output pins
#define LEFT 18
#define RIGHT 19
#define LIFT 21
#define ARM_SERVO 22
#define GRIP_SERVO 23

// Create output objects
Servo leftESC, rightESC, liftESC;
Servo armServo, gripServo;

void setup() {

    // Attach ESCs
    leftESC.attach(LEFT, 1000, 2000);
    rightESC.attach(RIGHT, 1000, 2000);
    liftESC.attach(LIFT, 1000, 2000);

    // Attach servos
    armServo.attach(ARM_SERVO);
    gripServo.attach(GRIP_SERVO);

    // Minimum ESC command
    leftESC.writeMicroseconds(1000);
    rightESC.writeMicroseconds(1000);
    liftESC.writeMicroseconds(1000);

    Serial.begin(115200);
    delay(3000);
}

void loop() {

    // 1. Read receiver channels
    int steer = pulseIn(STEER, HIGH, 25000);
    int throttle = pulseIn(THROTTLE, HIGH, 25000);
    int mode = pulseIn(MODE, HIGH, 25000);
    int arm = pulseIn(ARM, HIGH, 25000);
    int grip = pulseIn(GRIP, HIGH, 25000);

    // 2. Check receiver signals
    if (!steer || !throttle || !mode || !arm || !grip) {
        leftESC.writeMicroseconds(1000);
        rightESC.writeMicroseconds(1000);
        liftESC.writeMicroseconds(1000);
        return;
    }

    // 3. Normalize throttle and steering
    float t = map(throttle, 1000, 2000, 0, 1000) / 1000.0;
    float s = map(steer, 1000, 2000, -1000, 1000) / 1000.0;

    // 4. Differential thrust
    float left = t + 0.6 * s * t;
    float right = t - 0.6 * s * t;

    left = constrain(left, 0, 1);
    right = constrain(right, 0, 1);

    // 5. Land / water mode
    int lift = (mode > 1500) ? 1600 : 1000;

    // 6. Control ESCs
    leftESC.writeMicroseconds(1000 + left * 1000);
    rightESC.writeMicroseconds(1000 + right * 1000);
    liftESC.writeMicroseconds(lift);

    // 7. Control servos
    armServo.write(map(arm, 1000, 2000, 0, 180));
    gripServo.write(map(grip, 1000, 2000, 0, 180));
}
