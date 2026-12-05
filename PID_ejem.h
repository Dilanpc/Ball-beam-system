#include <ESP32Servo.h>
#include "Adafruit_VL53L0X.h"
#include "BluetoothSerial.h"

/* ─────────── Parámetros generales ─────────── */
const int pinServo = 18;     // Servo


int  setPoint   = 12;        // cm (desde BT o potenciómetro)

/* Ganancias PID */
double Kp = 5.0, Ki = 0.8, Kd = 0.6;

/* ─────────── Objetos globales ─────────── */
Servo myservo;
Adafruit_VL53L0X lox;
BluetoothSerial SerialBT;

unsigned long previousTime;
double cumError = 0, lastError = 0;

/* ─────────── Filtro de media móvil ─────────── */
const int N_FILTRO = 5;
float buf[N_FILTRO];
int   idxBuf = 0;
bool  bufLleno = false;

float filtrar(float v) {
  buf[idxBuf] = v;
  idxBuf = (idxBuf + 1) % N_FILTRO;
  if (idxBuf == 0) bufLleno = true;

  float suma = 0;
  int   muestras = bufLleno ? N_FILTRO : idxBuf;
  for (int i = 0; i < muestras; i++) suma += buf[i];
  return suma / muestras;
}

/* ─────────── Dead-band y rampa ─────────── */
const float DEAD_BAND_CM = 0.3;
const int   PASO_MAX_DEG = 3;
int posAnterior = 90;

/* ─────────── Setup ─────────── */
void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32-Balancin");
  Serial.println("Bluetooth listo => 'ESP32-Balancin'");

  if (!lox.begin()) while (true) Serial.println("VL53L0X no detectado");

  myservo.attach(pinServo, 500, 2500);
  previousTime = millis();

}

/* ─────────── Loop ─────────── */
void loop() {
  leerBluetooth();

  float disRaw, dis;
  if (obtenerDistancia(disRaw)) {
    dis = filtrar(disRaw);

    float error = setPoint - dis;
    if (fabs(error) < DEAD_BAND_CM) error = 0;

    int pos = calcularPID(error);
    pos = constrain(pos, 30, 180);

    int delta = constrain(pos - posAnterior, -PASO_MAX_DEG, PASO_MAX_DEG);
    posAnterior += delta;
    myservo.write(posAnterior);

    // Telemetría
    Serial.print(modoBluetooth ? "BT" : "AN"); Serial.print(" | ");
    Serial.print("SP: "); Serial.print(setPoint);
    Serial.print(" | Dis: "); Serial.print(dis);
    Serial.print(" | Servo: "); Serial.println(posAnterior);
  }

  delay(10);
}

/* ─────────── Lectura por Bluetooth ─────────── */
void leerBluetooth() {
  if (SerialBT.available()) {
    String cmd = SerialBT.readStringUntil('\n');
    cmd.trim();

    if (cmd.length() && cmd.toInt() != 0) {
      int nuevoSP = cmd.toInt();
      if (nuevoSP >= 1 && nuevoSP <= 30) {
        setPoint = nuevoSP;
        SerialBT.printf("Nuevo setPoint: %d cm\r\n", setPoint);
      } else {
        SerialBT.println("Valor fuera de rango (1-30 cm).");
      }
    } else if (cmd.startsWith("info")) {
      SerialBT.printf("SP=%d, Kp=%.2f, Ki=%.2f, Kd=%.2f\r\n",
                      setPoint, Kp, Ki, Kd);
    } else if (cmd.startsWith("kp=")) {
      Kp = cmd.substring(3).toFloat();
      SerialBT.printf("Kp cambiado a %.2f\r\n", Kp);
    } else if (cmd.startsWith("ki=")) {
      Ki = cmd.substring(3).toFloat();
      SerialBT.printf("Ki cambiado a %.2f\r\n", Ki);
    } else if (cmd.startsWith("kd=")) {
      Kd = cmd.substring(3).toFloat();
      SerialBT.printf("Kd cambiado a %.2f\r\n", Kd);
    }
  }
}

/* ─────────── Sensor ─────────── */
bool obtenerDistancia(float &cm) {
  VL53L0X_RangingMeasurementData_t m;
  lox.rangingTest(&m, false);
  if (m.RangeStatus != 4) {
    cm = m.RangeMilliMeter / 10.0;
    return true;
  }
  Serial.println("Fuera de rango");
  return false;
}

/* ─────────── PID ─────────── */
int calcularPID(float error) {
  unsigned long currentTime = millis();
  double dt = (currentTime - previousTime) / 1000.0;
  if (dt <= 0) dt = 0.001;

  cumError += error * dt;
  cumError = constrain(cumError, -100, 100);
  double rateError = (error - lastError) / dt;

  double out = Kp * error + Ki * cumError + Kd * rateError;

  lastError = error;
  previousTime = currentTime;

  double servoSet = 95.0 - out;  // ya invertido
  return (int)servoSet;
}