
#include <Arduino.h>

// ESP32 PID Motor Control and Electrical Monitoring
// Simulation-based development prototype.
// Requires physical hardware validation and calibration.
// Target: Arduino-ESP32 Core 3.x

// Motor driver pins
constexpr int RPWM = 25;
constexpr int LPWM = 26;
constexpr int REN = 27;
constexpr int LEN = 14;

// Encoder input
constexpr int ENCODER = 34;

// Analogue inputs
constexpr int VOLTAGE = 32;
constexpr int CURRENT = 33;
constexpr int SETPOINT = 39;

// PWM configuration
constexpr int PWM_FREQ = 20000;
constexpr int PWM_BITS = 10;
constexpr int PWM_MAX = 1023;

// Control configuration
constexpr unsigned long CONTROL_INTERVAL = 50;

// Example calibration parameters
constexpr float COUNTS_PER_REV = 600.0f;
constexpr float DIVIDER_RATIO = 11.0f;

// Encoder variables
volatile long ticks = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// Initial PID gains
float kp = 0.8f;
float ki = 0.25f;
float kd = 0.01f;

float integral = 0;
float lastError = 0;

long oldTicks = 0;
unsigned long lastMs = 0;

bool pwmReady = false;

// Encoder interrupt service routine
void IRAM_ATTR countPulse() {
  portENTER_CRITICAL_ISR(&mux);
  ticks++;
  portEXIT_CRITICAL_ISR(&mux);
}

void setup() {
  Serial.begin(115200);

  pinMode(REN, OUTPUT);
  pinMode(LEN, OUTPUT);

  // Keep motor driver disabled during initialisation
  digitalWrite(REN, LOW);
  digitalWrite(LEN, LOW);

  // GPIO34 does not support an internal pull-up.
  // Use an appropriate external pull-up if required.
  pinMode(ENCODER, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(ENCODER),
    countPulse,
    RISING
  );

  // Configure PWM outputs
  bool rightReady = ledcAttach(
    RPWM, PWM_FREQ, PWM_BITS
  );

  bool leftReady = ledcAttach(
    LPWM, PWM_FREQ, PWM_BITS
  );

  pwmReady = rightReady && leftReady;

  if (!pwmReady) {
    Serial.println("PWM initialisation failed");
    return;
  }

  ledcWrite(RPWM, 0);
  ledcWrite(LPWM, 0);

  analogReadResolution(12);

  // Enable motor driver
  digitalWrite(REN, HIGH);
  digitalWrite(LEN, HIGH);

  lastMs = millis();
}

void loop() {
  if (!pwmReady) {
    return;
  }

  unsigned long now = millis();

  if (now - lastMs >= CONTROL_INTERVAL) {

    // Calculate elapsed control time
    float dt = (now - lastMs) / 1000.0f;
    lastMs = now;

    // Read encoder pulse count
    long n;

    portENTER_CRITICAL(&mux);
    n = ticks;
    portEXIT_CRITICAL(&mux);

    long d = n - oldTicks;
    oldTicks = n;

    // Calculate motor speed in RPM
    float rpm =
      (d / COUNTS_PER_REV) * 60.0f / dt;

    // Convert potentiometer input to speed setpoint
    float set = map(
      analogRead(SETPOINT),
      0, 4095, 0, 1500
    );

    // PID error calculation
    float e = set - rpm;

    // Integral term with clamping
    integral = constrain(
      integral + e * dt,
      -3000.0f,
      3000.0f
    );

    // Derivative term
    float deriv = (e - lastError) / dt;
    lastError = e;

    // Calculate PWM control output
    int pwm = constrain(
      (int)(kp * e + ki * integral + kd * deriv),
      0,
      PWM_MAX
    );

    // Forward-direction motor control
    ledcWrite(RPWM, pwm);
    ledcWrite(LPWM, 0);

    // Estimate monitored voltage
    float v =
      analogRead(VOLTAGE) *
      3.3f / 4095.0f *
      DIVIDER_RATIO;

    // Example current sensor conversion
    // Offset and sensitivity require calibration
    float i =
      (analogRead(CURRENT) *
      3.3f / 4095.0f - 1.65f) / 0.100f;

    // CSV telemetry:
    // Time, Setpoint, RPM, Voltage, Current, PWM
    Serial.printf(
      "%lu,%.1f,%.1f,%.2f,%.2f,%d\n",
      now,
      set,
      rpm,
      v,
      i,
      pwm
    );
  }
}
