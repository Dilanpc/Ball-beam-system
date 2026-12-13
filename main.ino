
#include <Wire.h>
#include "Adafruit_VL53L0X.h"
#include <ESP32Servo.h>

#include "controller.h"
#include "pid.h"

int getData();
void checkCmd();
void checkIn();

// Crear Servo
Servo miServo;
const int pinServo = 18;

// Crear objeto del sensor
Adafruit_VL53L0X sensor = Adafruit_VL53L0X();



// Input con ky-040
const int pinSW = 5;
const int pinDT = 17;
const int pinCLK = 16;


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

  // Configurar ky-040
  pinMode(pinSW, INPUT);
  pinMode(pinDT, INPUT);
  pinMode(pinCLK, INPUT);
  pinMode(2, OUTPUT);
}

bool print = true;



bool stop = false;
int T_extra = 1;

long int currentTime = 10;
long int prevTime = 10;
int deltatime = 10;

int ref = 200;
int y = 200;
float e = 0;


int angle = 90;
int offset = 0;


void loop() {
  if (stop){
    delay(1000);
    checkCmd();
    return;
  }

  y = getData();
  e = ref - y;

  //angle = pid.calc(e, T);
  angle = ctr.calc(e, deltatime) + offset;


  miServo.write(angle);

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
  checkIn();


  currentTime = millis();
  deltatime = currentTime - prevTime;
  prevTime = currentTime;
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
      Serial.print("y = ");
      Serial.println(y);
      Serial.print("r = ");
      Serial.println(ref);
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
    else if (entry == "rst") {
      ctr.rst();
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
    if (command == "p") {
      ctr.kp = arg;
    }
    else if (command == "i") {
      ctr.ki = arg;
    }
    else if (command == "d") {
      ctr.kd = arg;
    }
    else if (command == "r") {
      ref = arg;
      ctr.rst();
    }
    else if (command == "t") {
      T_extra = arg;
    }
    else if (command == "lineal") {
      ctr.set_linearize = arg;
    }
    else if (command == "angle") {
      angle = arg;
      miServo.write(angle);
    }
    else if (command == "offset") {
      offset = arg;
    }
    else {
      Serial.println("Comando desconocido: ");
      Serial.println(entry);
    }
  }
}


void checkIn() {
  bool sw = digitalRead(pinSW);
  static bool prevSW = 1;

  if (!sw && prevSW) {
    prevSW = 0;
    digitalWrite(2, HIGH); // LED indicador
    bool available = true; // Evita sumar varias veces con 1 solo input
    bool clk = digitalRead(pinCLK);
    bool dt = digitalRead(pinDT);
    bool prev = clk;

    while (!prevSW || sw) {
      
      if (available && (clk != dt)) {
        if ((!clk && dt && prev) || (clk && !dt && !prev)) {
          ref += 1;
        } else {
          ref -= 1;
        }
    
        available = false;
        Serial.println(ref);
      }
      else if (clk == dt) {
        available = true;
      }
        
      prev = clk;
      clk = digitalRead(pinCLK);
      dt = digitalRead(pinDT);


      prevSW = sw;
      sw = digitalRead(pinSW);
      delay (1);
    }
    digitalWrite(2, LOW); // Apagar LED

    // Ignorar todo el tiempo transcurrido
    // -10 para evitar deltatime = 0
    prevTime = millis()-10; 
  }

  prevSW = sw;


}



