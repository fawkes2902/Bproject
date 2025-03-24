#include <ESP32Servo.h>

Servo myservo;  // create Servo object to control a servo
// twelve Servo objects can be created on most boards

int pos = 0;    // variable to store the servo position

void setup() {
  myservo.attach(18);  // attaches the servo on pin 9 to the Servo object
}

void loop() {
  for (pos = 90; pos <= 115; pos += 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    myservo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(3000);                       // waits 15 ms for the servo to reach the position
  }
  for (pos = 90; pos >= 75; pos -= 1) { // goes from 180 degrees to 0 degrees
    myservo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(3000);                       // waits 15 ms for the servo to reach the position
  }
}
