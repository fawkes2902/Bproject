#include <PID_v1.h>
#include <ESP32Servo.h>
#include <math.h>   


// Servo connection
Servo steering_servo;
#define servo_pin 18  //Servo pin control right wheel steering- ESP32

// L298N Motor Driver Connections
//Right motor
#define L298N_enA 12  // PWM (GPIO12 - ESP32)
#define L298N_in1 16  // Dir Traction Motor (GPIO16)
#define L298N_in2 17  // Dir Traction Motor (GPIO17)

//Left motor
#define L298N_enB 13  // PWM (GPIO13 - ESP32)
#define L298N_in3 27  // Dir Traction Motor (GPIO27)
#define L298N_in4 26  // Dir Traction Motor (GPIO26)

// Encoder Connections
#define Re_RIGHT_encoder_phaseA 4  // Interrupt 
#define Re_RIGHT_encoder_phaseB 5  // GPIO5

#define Re_LEFT_encoder_phaseA 14 // Interrupt 
#define Re_LEFT_encoder_phaseB 25 

// Encoders
volatile unsigned long Re_RIGHT_encoder_counter = 0;
volatile unsigned long Re_LEFT_encoder_counter = 0;
String Re_RIGHT_motor_sign = "+";  // '+' = positive, '' = negative 
String Re_LEFT_motor_sign = "+";  // '+' = positive, '' = negative 
unsigned long last_millis = 0;
const unsigned long interval = 100;

// Interpret Serial Messages
bool is_Re_RIGHT_motor_cmd = false;
bool is_Re_LEFT_motor_cmd = false;
bool is_steering_servo_cmd = false;

bool is_Re_RIGHT_motor_forward = true;
bool is_Re_LEFT_motor_forward = true;
char value[] = "+00.000";
uint8_t value_idx = 0;
bool is_cmd_complete = false;

// PID
// Setpoint - Desired
double Re_RIGHT_motor_cmd_vel = 0.0;  // rad/s
double Re_LEFT_motor_cmd_vel = 0.0;  // rad/s
double Re_RIGHT_motor_target = 0.0; // rad/s
double Re_LEFT_motor_target = 0.0; // rad/s
double steering_servo_cmd_pos = 0.0;   // rad
// Input - Measurement
double Re_RIGHT_motor_meas_vel = 0.0;  // rad/s
double Re_LEFT_motor_meas_vel = 0.0;  // rad/s
// Output - Command
double Re_RIGHT_motor_cmd = 0.0;  // 0-255
double Re_LEFT_motor_cmd = 0.0;  // 0-255
double steering_servo_cmd = 0.0;  // 0-180 degree
// Tuning
double Kp_RR = 1.0;
double Ki_RR = 1.6;
double Kd_RR = 0.01;

double Kp_RL = 1.0;
double Ki_RL = 1.6;
double Kd_RL = 0.01;

// Controller
PID ReRightMotor(&Re_RIGHT_motor_meas_vel, &Re_RIGHT_motor_cmd, &Re_RIGHT_motor_target, Kp_RR, Ki_RR, Kd_RR, DIRECT);
PID ReLeftMotor(&Re_LEFT_motor_meas_vel, &Re_LEFT_motor_cmd, &Re_LEFT_motor_target, Kp_RL, Ki_RL, Kd_RL, DIRECT);


void setup() {
  // Servo setup pin and position
  steering_servo.attach(servo_pin);

  // Init L298N H-Bridge Connection PINs
  pinMode(L298N_enA, OUTPUT);
  pinMode(L298N_enB, OUTPUT);
  pinMode(L298N_in1, OUTPUT);
  pinMode(L298N_in2, OUTPUT);
  pinMode(L298N_in3, OUTPUT);
  pinMode(L298N_in4, OUTPUT);

  // Set Motor Rotation Direction
  digitalWrite(L298N_in1, HIGH);
  digitalWrite(L298N_in2, LOW);
  digitalWrite(L298N_in3, HIGH);
  digitalWrite(L298N_in4, LOW);

  ReRightMotor.SetMode(AUTOMATIC);
  ReLeftMotor.SetMode(AUTOMATIC);
  Serial.begin(115200);

  // Init encoders
  pinMode(Re_RIGHT_encoder_phaseB, INPUT);
  pinMode(Re_LEFT_encoder_phaseB, INPUT);
  // Set Callback for Wheel Encoders Pulse
  attachInterrupt(digitalPinToInterrupt(Re_RIGHT_encoder_phaseA), ReRightMotorEncoderCallback, RISING);
  attachInterrupt(digitalPinToInterrupt(Re_LEFT_encoder_phaseA), ReLeftMotorEncoderCallback, RISING);
}


void loop() {
  // Read and Interpret Wheel Velocity Commands
  if (Serial.available()) {
    char chr = Serial.read(); 

    // Rear Right motor
    if (chr == 'r') {
      is_Re_RIGHT_motor_cmd = true;
      is_Re_LEFT_motor_cmd = false;
      is_steering_servo_cmd = false;  
      is_cmd_complete = false;
    }
    // Rear Left motor
    else if (chr == 'l') {
      is_Re_RIGHT_motor_cmd = false;
      is_Re_LEFT_motor_cmd = true;
      is_steering_servo_cmd = false;  
    }
    // Left Steer Servo
    else if (chr == 's') {
      is_Re_RIGHT_motor_cmd = false;
      is_Re_LEFT_motor_cmd = false;
      is_steering_servo_cmd = true;
    }
    // Separator
    else if (chr == ',') {
      if (is_Re_RIGHT_motor_cmd) {
        Re_RIGHT_motor_cmd_vel = atof(value);
        Re_RIGHT_motor_target = abs(Re_RIGHT_motor_cmd_vel);
      } 
      else if (is_Re_LEFT_motor_cmd) {
        Re_LEFT_motor_cmd_vel = atof(value);
        Re_LEFT_motor_target = abs(Re_LEFT_motor_cmd_vel);
      }
      else if (is_steering_servo_cmd) {
        steering_servo_cmd_pos = atof(value);
        is_cmd_complete = true;
      }
      // Reset for next command
      value_idx = 0;
      value[0] = '+';
      value[1] = '0';
      value[2] = '0';
      value[3] = '.';
      value[4] = '0';
      value[5] = '0';
      value[6] = '0';
      value[7] = '\0';
    }
    // Command Value
    else {
      if (value_idx < 7) {
        value[value_idx] = chr;
        if (value_idx == 0){
          // Direction of motors
          if (chr == '+' && is_Re_RIGHT_motor_cmd && !is_Re_RIGHT_motor_forward) {
            digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
            digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
            is_Re_RIGHT_motor_forward = true;
          } else if (chr == '-' && is_Re_RIGHT_motor_cmd && is_Re_RIGHT_motor_forward) {
            digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
            digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
            is_Re_RIGHT_motor_forward = false;
          } 
          else if (chr == '+' && is_Re_LEFT_motor_cmd && !is_Re_LEFT_motor_forward) {
            digitalWrite(L298N_in3, HIGH - digitalRead(L298N_in3));
            digitalWrite(L298N_in4, HIGH - digitalRead(L298N_in4));
            is_Re_LEFT_motor_forward = true;
          } else if (chr == '-' && is_Re_LEFT_motor_cmd && is_Re_LEFT_motor_forward) {
            digitalWrite(L298N_in3, HIGH - digitalRead(L298N_in3));
            digitalWrite(L298N_in4, HIGH - digitalRead(L298N_in4));
            is_Re_LEFT_motor_forward = false;
          }
        }
        value_idx++;
      }
    }
  } 
  
  // Encoder
  unsigned long current_millis = millis();
  if (current_millis - last_millis >= interval) {
    Re_RIGHT_motor_meas_vel = (10 * Re_RIGHT_encoder_counter * (60.0 / 350.0)) * 0.10472; 
    ReRightMotor.Compute();
    Re_LEFT_motor_meas_vel = (10 * Re_LEFT_encoder_counter * (60.0 / 350.0)) * 0.10472;
    ReLeftMotor.Compute();

    // Ignore commands smaller than inertia 
    if (Re_RIGHT_motor_cmd_vel == 0.0) {
      Re_RIGHT_motor_cmd = 0.0;
      Re_RIGHT_motor_target = 0.0;
    }
    if (Re_LEFT_motor_cmd_vel == 0.0) {
      Re_LEFT_motor_cmd = 0.0;
      Re_LEFT_motor_target = 0.0;
    }

    String encoder_read = "r" + String(Re_RIGHT_motor_sign) + String(Re_RIGHT_motor_meas_vel) + 
      ",l" + String(Re_LEFT_motor_sign) + String(Re_LEFT_motor_meas_vel) +        
        ",s" + String(steering_servo_cmd_pos) + ",";
    Serial.println(encoder_read);
    last_millis = current_millis;
    Re_RIGHT_encoder_counter = 0;
    Re_LEFT_encoder_counter = 0;

    // Converting 
    steering_servo_cmd = 180 - steering_servo_cmd_pos / M_PI * 180;

    // Write commands
    analogWrite(L298N_enA, abs(Re_RIGHT_motor_cmd));
    analogWrite(L298N_enB, abs(Re_LEFT_motor_cmd));
    steering_servo.write(steering_servo_cmd);  
  }
}

// New pulse from Rear Motor Encoder
void ReRightMotorEncoderCallback() {
  if (digitalRead(Re_RIGHT_encoder_phaseB) == HIGH) {
    Re_RIGHT_motor_sign = "-";
  } else {
    Re_RIGHT_motor_sign = "+";
  }
  Re_RIGHT_encoder_counter++;

}

void ReLeftMotorEncoderCallback() {
  if (digitalRead(Re_LEFT_encoder_phaseB) == LOW) {
    Re_LEFT_motor_sign = "-";
  } else {
    Re_LEFT_motor_sign = "+";
  }
  Re_LEFT_encoder_counter++;
}


