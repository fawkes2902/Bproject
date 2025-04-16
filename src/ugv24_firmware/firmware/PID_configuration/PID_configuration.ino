#include <PID_v1.h>

// Mạch L298N
#define MOTOR1_PWM_PIN   12    // Chân ENA (PWM) của động cơ 1
#define MOTOR1_IN1_PIN   16    // Chân IN1
#define MOTOR1_IN2_PIN   17    // Chân IN2

#define MOTOR2_PWM_PIN   13    // Chân ENB (PWM) của động cơ 2
#define MOTOR2_IN1_PIN   27    // Chân IN3 
#define MOTOR2_IN2_PIN   26    // Chân IN4 

// Encoder
#define ENCODER1_PIN_A   4     
#define ENCODER1_PIN_B   5     
#define ENCODER2_PIN_A   14    // interrupt
#define ENCODER2_PIN_B   25    // Chân encoder động cơ 2 (thay đổi)

#define PULSES_PER_REV  350   // Số xung trên 1 vòng quay 

// --- Biến toàn cục --- 
volatile unsigned long encoder1PulseCount = 0;  // Bộ đếm xung từ encoder 1
volatile unsigned long encoder2PulseCount = 0;  // Bộ đếm xung từ encoder 2

// ISR cho encoder
void IRAM_ATTR encoder1ISR() {
  encoder1PulseCount++;
}

void IRAM_ATTR encoder2ISR() {
  encoder2PulseCount++;
}

// Cấu hình PWM cho ESP32 (LEDC)
const int pwmChannel1 = 0;
const int pwmChannel2 = 1;       
const int pwmFreq = 5000;        
const int pwmResolution = 8;     

// PID variables
// Động cơ 1
double targetRPM1 = 160.0;
double measuredRPM1 = 0.0;
double motorOutput1 = 0.0;
double Kp1 = 1.0, Ki1 = 1.6, Kd1 = 0.01; 
PID motorPID1(&measuredRPM1, &motorOutput1, &targetRPM1, Kp1, Ki1, Kd1, DIRECT);

// Động cơ 2
double targetRPM2 = 160.0;
double measuredRPM2 = 0.0;
double motorOutput2 = 0.0;
double Kp2 = 1.0, Ki2 = 1.6, Kd2 = 0.01;  //Kp2 = 1.2, Ki2 = 1.5, Kd2 = 0.01;
PID motorPID2(&measuredRPM2, &motorOutput2, &targetRPM2, Kp2, Ki2, Kd2, DIRECT);

unsigned long startTime;

void setup() {
  Serial.begin(115200);

  // Cấu hình chân điều khiển động cơ
  pinMode(MOTOR1_IN1_PIN, OUTPUT);
  pinMode(MOTOR1_IN2_PIN, OUTPUT);
  pinMode(MOTOR2_IN1_PIN, OUTPUT);
  pinMode(MOTOR2_IN2_PIN, OUTPUT);

  digitalWrite(MOTOR1_IN1_PIN, HIGH);
  digitalWrite(MOTOR1_IN2_PIN, LOW);
  digitalWrite(MOTOR2_IN1_PIN, HIGH);
  digitalWrite(MOTOR2_IN2_PIN, LOW);

  ledcSetup(pwmChannel1, pwmFreq, pwmResolution);
  ledcAttachPin(MOTOR1_PWM_PIN, pwmChannel1);
  
  ledcSetup(pwmChannel2, pwmFreq, pwmResolution);
  ledcAttachPin(MOTOR2_PWM_PIN, pwmChannel2);

  pinMode(ENCODER1_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER1_PIN_B, INPUT_PULLUP);
  pinMode(ENCODER2_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER2_PIN_B, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(ENCODER1_PIN_A), encoder1ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER2_PIN_A), encoder2ISR, RISING);

  motorPID1.SetOutputLimits(0, 255);
  motorPID1.SetMode(AUTOMATIC);
  motorPID1.SetSampleTime(100);

  motorPID2.SetOutputLimits(0, 255);
  motorPID2.SetMode(AUTOMATIC);
  motorPID2.SetSampleTime(100);

  startTime = millis();

  Serial.println("Time (s), MeasuredRPM1, TargetRPM1, PWM1, MeasuredRPM2, TargetRPM2, PWM2");
}

void loop() {
  unsigned long currentMillis = millis();

  static unsigned long lastMeasureTime = currentMillis;
  if (currentMillis - lastMeasureTime >= 100) {
    measuredRPM1 = (encoder1PulseCount / (float)PULSES_PER_REV) * 600.0;
    measuredRPM2 = (encoder2PulseCount / (float)PULSES_PER_REV) * 600.0;
    
    encoder1PulseCount = 0;  
    encoder2PulseCount = 0;
    
    motorPID1.Compute();
    motorPID2.Compute();
    
    if (currentMillis - startTime < 10000) {
      ledcWrite(pwmChannel1, (int) motorOutput1);
      ledcWrite(pwmChannel2, (int) motorOutput2);
    } else {
      ledcWrite(pwmChannel1, 0);
      ledcWrite(pwmChannel2, 0);
    }
    
    Serial.print((currentMillis - startTime) / 1000.0, 2);
    Serial.print(", ");
    Serial.print(measuredRPM1, 2);
    Serial.print(", ");
    Serial.print(targetRPM1, 2);
    Serial.print(", ");
    Serial.print(motorOutput1, 2);
    Serial.print(", ");
    Serial.print(measuredRPM2, 2);
    Serial.print(", ");
    Serial.print(targetRPM2, 2);
    Serial.print(", ");
    Serial.println(motorOutput2, 2);
    
    lastMeasureTime = currentMillis;
  }

  static unsigned long lastDebugTime = currentMillis;
  if (currentMillis - lastDebugTime >= 500) {
    Serial.print("DEBUG: encoder1PulseCount = ");
    Serial.print(encoder1PulseCount);
    Serial.print(" | encoder2PulseCount = ");
    Serial.println(encoder2PulseCount);
    lastDebugTime = currentMillis;
  }
}
