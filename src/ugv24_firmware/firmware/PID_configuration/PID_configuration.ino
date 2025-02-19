#include <PID_v1.h>

// Mạch L298N
#define MOTOR_PWM_PIN   12    // Chân ENA (PWM) của L298N
#define MOTOR_IN1_PIN   16    // Chân IN1
#define MOTOR_IN2_PIN   17    // Chân IN2

// Encoder
#define ENCODER_PIN_A   4     
#define ENCODER_PIN_B   5     

#define PULSES_PER_REV  374   // Số xung trên 1 vòng quay 

// --- Biến toàn cục --- 
volatile unsigned long encoderPulseCount = 0;  // Bộ đếm xung từ encoder

// ISR cho encoder
void IRAM_ATTR encoderISR() {
  encoderPulseCount++;
}

// Cấu hình PWM cho ESP32 (LEDC)
const int pwmChannel = 0;        
const int pwmFreq = 5000;        
const int pwmResolution = 8;     

// PID variables
double targetRPM = 60.0;   
double measuredRPM = 0.0;  
double motorOutput = 0.0;  

double Kp = 3.4, Ki = 6.5 , Kd = 0.1;
PID motorPID(&measuredRPM, &motorOutput, &targetRPM, Kp, Ki, Kd, DIRECT);

unsigned long startTime;

void setup() {
  Serial.begin(115200);

  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, LOW);

  ledcSetup(pwmChannel, pwmFreq, pwmResolution);
  ledcAttachPin(MOTOR_PWM_PIN, pwmChannel);

  pinMode(ENCODER_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER_PIN_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A), encoderISR, RISING);

  motorPID.SetOutputLimits(0, 255);   
  motorPID.SetMode(AUTOMATIC);
  motorPID.SetSampleTime(100);        

  startTime = millis();

  Serial.println("Time (s), MeasuredRPM, TargetRPM, PWM_Output");
}

void loop() {
  unsigned long currentMillis = millis();

  static unsigned long lastMeasureTime = currentMillis;
  if (currentMillis - lastMeasureTime >= 100) {
    measuredRPM = (encoderPulseCount / (float)PULSES_PER_REV) * 600.0;

    encoderPulseCount = 0;  
       
    motorPID.Compute();
    
    if (currentMillis - startTime < 10000) {
      ledcWrite(pwmChannel, (int) motorOutput);
    } else {
      ledcWrite(pwmChannel, 0);
    }
    
    Serial.print((currentMillis - startTime) / 1000.0, 2);
    Serial.print(", ");
    Serial.print(measuredRPM, 2);
    Serial.print(", ");
    Serial.print(targetRPM, 2);
    Serial.print(", ");
    Serial.println(motorOutput, 2);
    
    lastMeasureTime = currentMillis;
  }

  // Cập nhật số xung mỗi 500ms để dễ theo dõi
  static unsigned long lastDebugTime = currentMillis;
  if (currentMillis - lastDebugTime >= 500) {
    Serial.print("DEBUG: encoderPulseCount = ");
    Serial.println(encoderPulseCount);
    lastDebugTime = currentMillis;
  }
}
