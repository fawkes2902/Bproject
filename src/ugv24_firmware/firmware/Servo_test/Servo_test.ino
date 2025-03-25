#include <ESP32Servo.h>

Servo myservo;  // create Servo object to control a servo
// twelve Servo objects can be created on most boards

int pos = 0;    // variable to store the servo position

void setup() {
  myservo.attach(18);  // attaches the servo on pin 9 to the Servo object
}

void loop() {
  myservo.write(90);
  delay(10000);
  myservo.write(50);
  delay(3000);  
  myservo.write(45);
  delay(10000);  
  // for (pos = 90; pos <= 130; pos += 5) { // goes from 0 degrees to 180 degrees
  //   // in steps of 1 degree
  //   myservo.write(pos);              // tell servo to go to position in variable 'pos'
  //   delay(10000);                       // waits 15 ms for the servo to reach the position
  // }
  // delay(5000);
  // for (pos = 90; pos >= 45; pos -= 5) { // goes from 180 degrees to 0 degrees
  //   myservo.write(pos);              // tell servo to go to position in variable 'pos'
  //   delay(10000);                       // waits 15 ms for the servo to reach the position
  // }
}
