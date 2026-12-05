
#include <Wire.h>
#include "Adafruit_VL53L0X.h"
#include <ESP32Servo.h>

#include "controller.h"

int getData();
void checkCmd();
void pid(bool print);

// Crear Servo
Servo miServo;
const int pinServo = 18;

// Crear objeto del sensor
Adafruit_VL53L0X sensor = Adafruit_VL53L0X();

void setup() {
  Serial.begin(115200);

  // Inicializar comunicación I2C
  Wire.begin(21, 22);

  // Inicializar sensor
  if (!sensor.begin()) {
    while (true) {
      Serial.println("Error: No se detecta el VL53L0X");
      delay(1000);
    }
  }
  Serial.println("Sensor VL53L0X iniciado correctamente");


  // Configurar servo
  miServo.setPeriodHertz(50);
  miServo.attach(pinServo, 500, 2400);
  Serial.println("Servo iniciado");
}



bool stop = false;
int T = 20;

int ref = 200;
int y = 200;
float e = 0;
float e_i = 0;
float e_d = 0;

int angle = 90;

int kp = 200;
int ki = 3;
int kd = 400;

void loop() {
  if (stop){
    delay(1000);
    checkCmd();
    return;
  }

  pid(true);

  miServo.write(angle);

  checkCmd();
  delay(T);
}




int getData() {
  static const int BUFFER_SIZE = 6;
  static int buffer[BUFFER_SIZE];
  static int index = 0;
  VL53L0X_RangingMeasurementData_t m;
  // Obtener medición
  sensor.rangingTest(&m, false);

  if (m.RangeStatus != 4) {
    buffer[index] = m.RangeMilliMeter;
    index = (index + 1) % BUFFER_SIZE;

    int sum = 0;
    for (int x : buffer){
      sum += x;
    }
    return sum / BUFFER_SIZE;
  } 
  else {
    Serial.println("Fuera de rango");
  }

  return -1;
}

void checkCmd() {
  static String entry;
  static char command;
  static int arg;

  if (Serial.available() > 0) {
    // Leer hasta encontrar Enter
    entry = Serial.readStringUntil('\n');

    // Buscar la posicion del espacio
    int separador = entry.indexOf(' ');

    if (separador != -1 || entry[0] == 'S') {

      // Obtener la letra
      command = entry.substring(0, separador).charAt(0);

      // Obtener el numero
      arg = entry.substring(separador + 1).toInt();

      // Ejecutar comando
      switch (command) {
        case 'p':
          kp = arg;
          break;

        case 'i':
          ki = arg;
          break;

        case 'd':
          kd = arg;
          break;

        case 'r':
          ref = arg;
          break;
        
        case 't':
          T = arg;
          break;

        case 'S':
          stop = !stop;
          break;

        default:
          Serial.println("Comando desconocido");
          break;
      }

    } else {
      Serial.println("Formato incorrecto. Use: A 90");
    }
  }
}

void pid(bool print) {
  static const float MIN_ERROR = 5;
  static int last_e;
  
  y = getData();
  e = ref - y;
  if (e <= MIN_ERROR && e >= -MIN_ERROR) e = 0;
  e_i += ki * e * T / 10'000.f ;
  e_d = kd * (e - last_e) / (T * 10);

  angle = 90 - kp * e / 1000.f - e_i - e_d;
  angle = constrain(angle, 0, 180);
  

  last_e = e;

  if (print) {// Prints
    Serial.print(e); // 1
    Serial.print('\t');
    Serial.print(kp * e / 1000.f); // 2
    Serial.print('\t');
    Serial.print(e_i); // 3
    Serial.print('\t');
    Serial.print(e_d); // 4
    Serial.print('\t');
    Serial.print(y); // 5
    Serial.print('\t');
    Serial.print(ref); // 6
    Serial.print('\t');
    Serial.println(angle); // 7
  }

}
