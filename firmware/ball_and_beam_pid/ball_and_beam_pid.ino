#include "secrets.h"

/* Comment this out to disable prints and save space */
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>
#include <ESP32Servo.h>
#include <HardwareSerial.h>

#define Umax 66         // Maximum angle of the servomotor in degrees
#define Umin -66        // Minimum angle in degrees
#define Umax_rad 1.151  // Maximum angle of the servomotor in radians
#define Umin_rad -1.151 // Minimum angle in radians
#define T 0.09          // Sampling time (seconds)

double Kp = 0;
double Kd = 0;
double Ki = 0;
double setpoint_online = 0;

const int echoPin2 = 33;
const int trigPin2 = 32;
const int echoPin1 = 33; // Main ultrasonic sensor ECHO pin
const int trigPin1 = 32; // Main ultrasonic sensor TRIG pin

Servo servo;

double setpoint, setpoint_prec; // In meters (e.g., 30 cm -> 0.30 m)
double y, y_prec;
double error;
double P, I, D, U;
double I_prec = 0, U_prec = 0, D_prec = 0;
boolean Saturation = false;

double measure_1(void);
double measure_2(void);
void move_servo(int);

BlynkTimer timer;

// Proportional gain Kp from Blynk Virtual Pin V4
BLYNK_WRITE(V4) {
  Kp = param.asInt();
}

// Target setpoint (cm) from Blynk Virtual Pin V5
BLYNK_WRITE(V5) {
  setpoint_online = param.asInt();
}

// Derivative gain Kd from Blynk Virtual Pin V6
BLYNK_WRITE(V6) {
  Kd = param.asInt();
}

// Integral gain Ki from Blynk Virtual Pin V7
BLYNK_WRITE(V7) {
  Ki = param.asInt();
}

// Runs whenever the device connects to Blynk.Cloud
BLYNK_CONNECTED() {
  Blynk.setProperty(V3, "offImageUrl", "https://static-image.nyc3.cdn.digitaloceanspaces.com/general/fte/congratulations.png");
  Blynk.setProperty(V3, "onImageUrl",  "https://static-image.nyc3.cdn.digitaloceanspaces.com/general/fte/congratulations_pressed.png");
  Blynk.setProperty(V3, "url", "https://docs.blynk.io/en/getting-started/what-do-i-need-to-blynk/how-quickstart-device-was-made");
}

// Sends device uptime in seconds to Virtual Pin V2 every second
void myTimerEvent() {
  Blynk.virtualWrite(V2, millis() / 1000);
}

void setup() {
  Serial.begin(115200);

  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  timer.setInterval(1000L, myTimerEvent);

  pinMode(trigPin2, OUTPUT);
  pinMode(echoPin2, INPUT);
  pinMode(trigPin1, OUTPUT);
  pinMode(echoPin1, INPUT);
  servo.attach(12);

  delay(1000);
  move_servo(90);
  delay(2000);
  setpoint_prec = measure_2();
  delay(1000);
  y_prec = measure_1();
  delay(1000);
}

void loop() {
  Blynk.run();
  timer.run();

  setpoint = measure_2(); // Target distance from sensor (meters)
  setpoint = 0.53 * setpoint + 0.47 * setpoint_prec;

  delay(3);

  y = measure_1(); // Measured ball distance from sensor (meters)
  y = 0.53 * y + 0.47 * y_prec; // Low-pass EMA filter

  delay(3);

  error = round(100 * (y - setpoint)) * 0.01; // Quantized error in meters

  P = Kp * error;

  if (!Saturation) {
    I = I_prec + T * Ki * error;
  }

  D = (Kd / T) * (y - y_prec);
  D = 0.56 * D + 0.44 * D_prec; // Filtered derivative term

  U = P + I + round(100 * D) * 0.01; // Control effort in radians

  if (U < Umin_rad) {
    U = Umin_rad;
    Saturation = true;
  } else if (U > Umax_rad) {
    U = Umax_rad;
    Saturation = true;
  } else {
    Saturation = false;
  }

  U = round(U * 180 / M_PI);         // Convert radians to degrees [-66°, +66°]
  U = map(U, Umin, Umax, 24, 156);   // Map control angle to servo range

  // Apply deadband around equilibrium to prevent micro-oscillations
  if (U < 83 || U > 95 || abs(error) > 0.02) {
    move_servo(round(U));
  }

  delay(24);

  I_prec = I;
  y_prec = y;
  D_prec = D;
  setpoint_prec = setpoint;

  Serial.print("kp: ");
  Serial.println(Kp);
  Serial.print("kd: ");
  Serial.println(Kd);
  Serial.print("ki: ");
  Serial.println(Ki);
  Serial.println("Setpoint: ");
  Serial.println(setpoint);
  Serial.println("Distance: ");
  Serial.println(y);
}

double measure_1(void) {
  long durata = 0;
  float distanza = 0;

  digitalWrite(trigPin1, LOW);
  delayMicroseconds(10);

  digitalWrite(trigPin1, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin1, LOW);

  durata = pulseIn(echoPin1, HIGH);
  distanza = (double)durata / 58.2;

  delay(30);

  if (distanza > 42) {
    distanza = 43;
  } else if (distanza < 0) {
    distanza = 0;
  }

  return 0.01 * (distanza - 1.5 + 0.5); // Convert cm to meters with offset calibration
}

double measure_2(void) {
  double con;
  con = setpoint_online * 0.01;
  return con;
}

void move_servo(int u) {
  servo.write(u - map(u, 30, 150, 14, 3));
}
