
#include <Wire.h>
#include "Adafruit_VL53L0X.h"
#include <ESP32Servo.h>

#include "controller.h"
#include "pid.h"

int getData();
void checkCmd();

// Crear Servo
Servo miServo;
const int pinServo = 18;

// Crear objeto del sensor
Adafruit_VL53L0X sensor = Adafruit_VL53L0X();


// Controladores
PID pid;
Controller ctr;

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

bool print = true;



bool stop = false;
int T_extra = 1;

long int current = 10;
long int prev = 10;
int deltatime = 10;

int ref = 200;
int y = 200;
float e = 0;


int angle = 90;


void loop() {
  if (stop){
    delay(1000);
    checkCmd();
    return;
  }

  y = getData();
  e = ref - y;

  //angle = pid.calc(e, T);
  angle = ctr.calc(e, deltatime);


  miServo.write(angle);

  if (false) {// Prints
    Serial.print(e); // 1
    Serial.print('\t');
    Serial.print(pid.e_p); // 2
    Serial.print('\t');
    Serial.print(pid.e_i); // 3
    Serial.print('\t');
    Serial.print(pid.e_d); // 4
    Serial.print('\t');
    Serial.print(y); // 5
    Serial.print('\t');
    Serial.print(ref); // 6
    Serial.print('\t');
    Serial.println(angle); // 7
  }

  if (print) {
    Serial.print(e); // 1
    Serial.print('\t');
    Serial.print(ctr.e_p); // 2
    Serial.print('\t');
    Serial.print(ctr.e_i); // 3
    Serial.print('\t');
    Serial.print(ctr.e_d); // 4
    Serial.print('\t');
    Serial.print(ctr.h); // 5
    Serial.print('\t');
    Serial.print(y); // 6
    Serial.print('\t');
    Serial.print(ref); // 7
    Serial.print('\t');
    Serial.println(angle); // 8
  }

  checkCmd();


  current = millis();
  deltatime = current - prev;
  prev = current;
  delay(T_extra);
}




int getData() {
  static const int RADIO = 0;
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
    return RADIO + sum / BUFFER_SIZE;
  } 
  else {
    Serial.println("Fuera de rango");
  }

  return -1;
}


void checkCmd() {
  static String entry;
  static String command;
  static int arg;

  if (Serial.available() > 0) {

    entry = Serial.readStringUntil('\n');
    entry.trim(); // Eliminar espacios y \r

    // Comando sin argumento
    if (entry == "S") {
      stop = !stop;
      return;
    }
    else if (entry == "show") {
      Serial.print("Kp = ");
      Serial.println(ctr.kp);
      Serial.print("Ki = ");
      Serial.println(ctr.ki);
      Serial.print("Kd = ");
      Serial.println(ctr.kd);
      return;
    }
    else if (entry == "print") {
      print = !print;
      return;
    }
    else if (entry == "deltatime") {
      Serial.print("Deltatime: ");
      Serial.println(deltatime);
      return;
    }

    // Buscar espacio
    int separador = entry.indexOf(' ');

    if (separador == -1) {
      Serial.println("Formato incorrecto. Use: p 90");
      return;
    }

    // Separar comando y argumento
    command = entry.substring(0, separador);
    arg = entry.substring(separador + 1).toInt();

    // Ejecutar comando
    if (command == "cp") {
      ctr.kp = arg;
    }
    else if (command == "ci") {
      ctr.ki = arg;
    }
    else if (command == "cd") {
      ctr.kd = arg;
    }
    else if (command == "p") {
      pid.kp = arg;
    }
    else if (command == "i") {
      pid.ki = arg;
    }
    else if (command == "d") {
      pid.kd = arg;
    }
    else if (command == "r") {
      ref = arg;
      ctr.rst();
    }
    else if (command == "t") {
      T_extra = arg;
    }
    else {
      Serial.println("Comando desconocido: ");
      Serial.println(entry);
    }
  }
}



