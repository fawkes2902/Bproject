#include <PID_v1.h>
#include <ESP32Servo.h>
#include <math.h>   


// Servo connection
Servo steering_servo;
#define servo_pin 18  //Servo pin control right wheel steering- ESP32

// L298N Motor Driver Connections
#define L298N_enT 12  // PWM (GPIO12 - ESP32)
#define L298N_in1 16  // Dir Traction Motor (GPIO16)
#define L298N_in2 17  // Dir Traction Motor (GPIO17)

// Encoder Connections
#define traction_motor_encoder_phaseA 4  // Interrupt (GPIO4)
#define traction_motor_encoder_phaseB 5  // GPIO5

// Encoders
unsigned int traction_motor_encoder_counter = 0;
String traction_motor_sign = "+";  // '+' = positive, '' = negative 
unsigned long last_millis = 0;
const unsigned long interval = 100;

// Interpret Serial Messages
bool is_traction_motor_cmd = false;
bool is_steering_servo_cmd = false;
bool is_traction_motor_forward = true;
char value[] = "+00.000";
uint8_t value_idx = 0;
bool is_cmd_complete = false;

// PID
// Setpoint - Desired
double traction_motor_cmd_vel = 0.0;  // rad/s
double traction_motor_target = 0.0; // rad/s
double steering_servo_cmd_pos = 0.0;   // rad
// Input - Measurement
double traction_motor_meas_vel = 0.0;  // rad/s
// Output - Command
double traction_motor_cmd = 0.0;  // 0-255
double steering_servo_cmd = 0.0;  // 0-180 degree
// Tuning
double Kp_tr = 11.5;
double Ki_tr = 7.5;
double Kd_tr = 0.1;
// Controller
PID TractionMotor(&traction_motor_meas_vel, &traction_motor_cmd, &traction_motor_target, Kp_tr, Ki_tr, Kd_tr, DIRECT);


void setup() {
  // Servo setup pin and position
  steering_servo.attach(servo_pin);

  // Init L298N H-Bridge Connection PINs
  pinMode(L298N_enT, OUTPUT);
  pinMode(L298N_in1, OUTPUT);
  pinMode(L298N_in2, OUTPUT);

  // Set Motor Rotation Direction
  digitalWrite(L298N_in1, HIGH);
  digitalWrite(L298N_in2, LOW);

  TractionMotor.SetMode(AUTOMATIC);
  Serial.begin(115200);

  // Init encoders
  pinMode(traction_motor_encoder_phaseB, INPUT);
  // Set Callback for Wheel Encoders Pulse
  attachInterrupt(digitalPinToInterrupt(traction_motor_encoder_phaseA), TractionMotorEncoderCallback, RISING);
}


void loop() {
  // Read and Interpret Wheel Velocity Commands
  if (Serial.available()) {
    char chr = Serial.read(); 

    // Traction Motoró
    if (chr == 't') {
      is_traction_motor_cmd = true;
      is_steering_servo_cmd = false;  
      is_cmd_complete = false;
    }
    // Left Steer Servo
    else if (chr == 's') {
      is_traction_motor_cmd = false;
      is_steering_servo_cmd = true;
    }
    // Separator
    else if (chr == ',') {
      if (is_traction_motor_cmd) {
        traction_motor_cmd_vel = atof(value);
        traction_motor_target = abs(traction_motor_cmd_vel);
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
          // Direction of traction motor
          if (chr == '+' && is_traction_motor_cmd && !is_traction_motor_forward) {
            digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
            digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
            is_traction_motor_forward = true;
          } else if (chr == '-' && is_traction_motor_cmd && is_traction_motor_forward) {
            digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
            digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
            is_traction_motor_forward = false;
          }
        }
        value_idx++;
      }
    }
  }

  // Encoder
  unsigned long current_millis = millis();
  if (current_millis - last_millis >= interval) {
    traction_motor_meas_vel = (10 * traction_motor_encoder_counter * (60.0 / 374.0)) * 0.10472; // xem lai cong thuc quy doi
    TractionMotor.Compute();

    // Ignore commands smaller than inertia 
    if (traction_motor_cmd_vel == 0.0) {
      traction_motor_cmd = 0.0;
      traction_motor_target = 0.0;
    }

    String encoder_read = "t" + String(traction_motor_sign) + String(traction_motor_meas_vel) + 
      ",s" + String(steering_servo_cmd_pos) + ",";
    Serial.println(encoder_read);
    last_millis = current_millis;
    traction_motor_encoder_counter = 0;

    // Converting 
    steering_servo_cmd = 180 - steering_servo_cmd_pos / M_PI * 180;

    // Write commands
    analogWrite(L298N_enT, abs(traction_motor_cmd));
    steering_servo.write(steering_servo_cmd);  
  }
}

// New pulse from Traction Motor Encoder
void TractionMotorEncoderCallback() {
  if (digitalRead(traction_motor_encoder_phaseB) == HIGH) {
    traction_motor_sign = "-";
  } else {
    traction_motor_sign = "+";
  }
  traction_motor_encoder_counter++;
}


