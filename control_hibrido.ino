#include <MPU6050_light.h>
#include <Wire.h>
#include <Servo.h>
#include <LiquidCrystal_I2C.h>

// ======================================================
// OBJETOS
// ======================================================
MPU6050 mpu(Wire);
Servo motor13T;
Servo motor10T;
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ======================================================
// PINES
// ======================================================
#define PIN_13T 3
#define PIN_10T 5
#define POT1_PIN A1
#define POT2_PIN A0

// ======================================================
// RANGOS ESC
// ======================================================
const int min13T = 920;
const int max13T = 1440;

const int min10T = 1130;
const int max10T = 1350;

// Base throttle
int base13T = min13T + 120;
int base10T = min10T + 42;

// Compensación ligera
float gain13 = 1.0;
float gain10 = 0.60;

// ======================================================
// PID
// ======================================================
float setpoint = 0.0;
const float maxSetpoint = 35.0;

float Kp = 0.9;
float Ki = 0.5;
float Kd = 0.5;

float error = 0;
float integral = 0;

float prevAngle = 0;
float derivativeFilt = 0;

float P = 0, I = 0, D = 0;
float output = 0;
float outputPrev = 0;

float maxPID = 45;

// ======================================================
// MODO DE OPERACIÓN
// ======================================================
// 0 = Potenciómetro, 1 = PID
int modoOperacion = 0;

// ======================================================
// SERIAL PID CONFIG
// ======================================================
String inputString = "";
bool stringComplete = false;

// ======================================================
// SEGURIDAD
// ======================================================
float maxAngle = 45;
bool estabaEnError = false;

// ======================================================
// TIEMPO
// ======================================================
const float loopFreq = 100.0;
const float dt = 1.0 / loopFreq;
unsigned long loopTimer = 0;

// TELEMETRÍA
unsigned long serialTimer = 0;

// ======================================================
// VARIABLES POTENCIOMETRO
// ======================================================
int valorPot1 = 0;
int valorPot2 = 0;

int pwm1 = min13T;
int pwm2 = min10T;

// ======================================================
// ARMADO ESC
// ======================================================
void armarESC() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Calibrando ESC");

  motor13T.writeMicroseconds(min13T);
  motor10T.writeMicroseconds(min10T);
  delay(6000);

  lcd.setCursor(0, 1);
  lcd.print("OK");
  delay(1200);
}

// ======================================================
// ARMADO MPU
// ======================================================
void armarMPU() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Calibrando MPU");

  mpu.begin();
  delay(1500);
  mpu.calcOffsets(true, true);
  delay(500);

  mpu.update();
  prevAngle = mpu.getAngleX();

  lcd.setCursor(0, 1);
  lcd.print("OK");
  delay(1200);
}

// ======================================================
// MOSTRAR MENU
// ======================================================
void mostrarMenu() {
  Serial.println("=================================");
  Serial.println("Sistema Hibrido - Control");
  Serial.println("=================================");
  Serial.println("MODOS:");
  Serial.println("MOD=0 (Potenciometro)");
  Serial.println("MOD=1 (PID)");
  Serial.println("");
  Serial.println("CONTROL PID:");
  Serial.println("KP=valor");
  Serial.println("KI=valor");
  Serial.println("KD=valor");
  Serial.println("SP=valor (max +/-35)");
  Serial.println("");
  Serial.println("VER (mostrar valores)");
  Serial.println("=================================");
}

// ======================================================
// SETUP
// ======================================================
void setup() {

  Serial.begin(115200);
  delay(500);

  Wire.begin();
  Wire.setClock(400000);

  pinMode(POT1_PIN, INPUT);
  pinMode(POT2_PIN, INPUT);

  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("Iniciando...");
  delay(1500);

  motor13T.attach(PIN_13T);
  motor10T.attach(PIN_10T);

  armarESC();
  armarMPU();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("MOD: POT");
  lcd.setCursor(0, 1);
  lcd.print("M13: 0   M10: 0");

  mostrarMenu();

  loopTimer = micros();
}

// ======================================================
// MODO POTENCIOMETRO
// ======================================================
void modoPotenciometro() {
  // Leer potenciometros
  valorPot1 = analogRead(POT1_PIN);
  valorPot2 = analogRead(POT2_PIN);

  // Convertir valores con rango individual
  pwm1 = map(valorPot1, 0, 1023, min13T, max13T);
  pwm2 = map(valorPot2, 0, 1023, min10T, max10T);

  // Limitar rango
  pwm1 = constrain(pwm1, min13T, max13T);
  pwm2 = constrain(pwm2, min10T, max10T);

  // Enviar PWM
  motor13T.writeMicroseconds(pwm1);
  motor10T.writeMicroseconds(pwm2);

  // Monitor serial
  if (millis() - serialTimer >= 100) {
    serialTimer = millis();

    Serial.print("MOD: POT | M13: ");
    Serial.print(pwm1);
    Serial.print(" us | M10: ");
    Serial.print(pwm2);
    Serial.println(" us");
  }

  // LCD
  static int lcdCnt = 0;
  if (++lcdCnt >= 10) {
    lcdCnt = 0;

    lcd.setCursor(0, 0);
    lcd.print("MOD: POT       ");

    lcd.setCursor(0, 1);
    lcd.print("M13:");
    lcd.print(pwm1);
    lcd.print(" M10:");
    lcd.print(pwm2);
  }
}

// ======================================================
// MODO PID
// ======================================================
void modoPID() {
  mpu.update();
  float angle = mpu.getAngleX();

  // ================= PROTECCION =================
  if (abs(angle) > maxAngle) {

    motor13T.writeMicroseconds(min13T);
    motor10T.writeMicroseconds(min10T);

    integral = 0;
    derivativeFilt = 0;
    outputPrev = 0;
    prevAngle = angle;

    lcd.setCursor(0, 0);
    lcd.print("ERROR ANGULO   ");
    lcd.setCursor(0, 1);
    lcd.print("CONTROL OFF    ");

    estabaEnError = true;
    return;
  }

  if (estabaEnError) {
    lcd.clear();
    estabaEnError = false;
  }

  // ================= PID =================
  error = setpoint - angle;
  if (abs(error) < 0.3) error = 0;

  float rawD = (angle - prevAngle) / dt;
  prevAngle = angle;
  derivativeFilt = 0.7 * derivativeFilt + 0.3 * rawD;

  if (abs(output) < maxPID - 2) {
    integral += error * dt;
  }
  integral = constrain(integral, -20, 20);

  P = Kp * error;
  I = Ki * integral;
  D = -Kd * derivativeFilt;

  output = P + I + D;
  output = constrain(output, -maxPID, maxPID);

  float maxStep = 10.0;
  output = constrain(output,
                     outputPrev - maxStep,
                     outputPrev + maxStep);

  outputPrev = output;

  int m13T = base13T + output * gain13;
  int m10T = base10T - output * gain10;

  m13T = constrain(m13T, min13T, max13T);
  m10T = constrain(m10T, min10T, max10T);

  motor13T.writeMicroseconds(m13T);
  motor10T.writeMicroseconds(m10T);

  // ================= TELEMETRIA =================
  if (millis() - serialTimer >= 50) {
    serialTimer = millis();

    Serial.print("SP:");
    Serial.print(setpoint, 1);
    Serial.print(" | Ang:");
    Serial.print(angle, 1);
    Serial.print(" | Err:");
    Serial.print(error, 1);

    Serial.print(" | P:");
    Serial.print(P, 2);
    Serial.print(" | I:");
    Serial.print(I, 2);
    Serial.print(" | D:");
    Serial.print(D, 2);

    Serial.print(" | OUT:");
    Serial.print(output, 2);

    Serial.print(" | M13:");
    Serial.print(m13T);

    Serial.print(" | M10:");
    Serial.println(m10T);

    // ===== LINEA EXTRA PARA PYTHON =====
    Serial.print("D,");
    Serial.print(P); Serial.print(",");
    Serial.print(I); Serial.print(",");
    Serial.print(D); Serial.print(",");
    Serial.print(P + I); Serial.print(",");
    Serial.print(P - D); Serial.print(",");
    Serial.print(output); Serial.print(",");
    Serial.print(angle); Serial.print(",");
    Serial.print(setpoint); Serial.print(",");
    Serial.print(m13T); Serial.print(",");
    Serial.println(m10T);
  }

  // ================= LCD =================
  static int lcdCnt = 0;
  if (++lcdCnt >= 10) {
    lcdCnt = 0;

    lcd.setCursor(0, 0);
    lcd.print("SP:");
    lcd.print(setpoint, 1);
    lcd.print("      ");

    lcd.setCursor(0, 1);
    lcd.print("Ang:");
    lcd.print(angle, 1);
    lcd.print("     ");
  }
}

// ======================================================
// LOOP PRINCIPAL
// ======================================================
void loop() {

  // ================= SERIAL =================
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n') {
      stringComplete = true;
    } else {
      inputString += inChar;
    }
  }

  if (stringComplete) {

    inputString.trim();

    if (inputString.startsWith("MOD=")) {
      int nuevoModo = inputString.substring(4).toInt();
      if (nuevoModo == 0 || nuevoModo == 1) {
        modoOperacion = nuevoModo;
        Serial.print("Modo cambiado a: ");
        if (modoOperacion == 0) {
          Serial.println("POTENCIOMETRO");
          // Reiniciar PID
          integral = 0;
          derivativeFilt = 0;
          outputPrev = 0;
        } else {
          Serial.println("PID");
          mpu.update();
          prevAngle = mpu.getAngleX();
        }
        lcd.clear();
      } else {
        Serial.println("Modo invalido (0 o 1)");
      }
    }
    else if (inputString.startsWith("KP=")) {
      Kp = inputString.substring(3).toFloat();
      Serial.print("Nuevo Kp: ");
      Serial.println(Kp, 4);
    }
    else if (inputString.startsWith("KI=")) {
      Ki = inputString.substring(3).toFloat();
      Serial.print("Nuevo Ki: ");
      Serial.println(Ki, 4);
    }
    else if (inputString.startsWith("KD=")) {
      Kd = inputString.substring(3).toFloat();
      Serial.print("Nuevo Kd: ");
      Serial.println(Kd, 4);
    }
    else if (inputString.startsWith("SP=")) {
      float nuevoSP = inputString.substring(3).toFloat();
      nuevoSP = constrain(nuevoSP, -maxSetpoint, maxSetpoint);
      setpoint = nuevoSP;

      Serial.print("Nuevo Setpoint: ");
      Serial.println(setpoint, 2);
    }
    else if (inputString.equalsIgnoreCase("VER")) {
      Serial.println("----- ESTADO ACTUAL -----");
      Serial.print("Modo: ");
      if (modoOperacion == 0) Serial.println("POTENCIOMETRO");
      else Serial.println("PID");
      Serial.println("");
      Serial.println("----- PID -----");
      Serial.print("Kp: "); Serial.println(Kp, 4);
      Serial.print("Ki: "); Serial.println(Ki, 4);
      Serial.print("Kd: "); Serial.println(Kd, 4);
      Serial.print("SP: "); Serial.println(setpoint, 2);
      Serial.println("------------------------");
    }
    else {
      Serial.println("Comando invalido.");
      mostrarMenu();
    }

    inputString = "";
    stringComplete = false;
  }

  // ======================================================
  // CONTROL A 100 Hz
  // ======================================================
  if (micros() - loopTimer >= 10000) {
    loopTimer += 10000;

    if (modoOperacion == 0) {
      modoPotenciometro();
    } else {
      modoPID();
    }
  }
}
