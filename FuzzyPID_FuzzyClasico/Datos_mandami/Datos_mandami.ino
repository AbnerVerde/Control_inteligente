#include <Wire.h>
#include <VL53L0X.h>
#include <Keypad.h>

VL53L0X sensor;
float alpha = 0.25;
int dt_us = 5000;
float dt = dt_us * 0.000001;
unsigned long t1 = 0, t2 = 0;

float distancia = 0;
float th = 0;
float th_des = 200;
float valorPWM = 0;
int PWM = 0;
const int sen1 = 6;

const byte FILAS = 4;
const byte COLUMNAS = 4;
char teclas[FILAS][COLUMNAS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
byte pinesFilas[FILAS] = {2, 3, 4, 5};
byte pinesColumnas[COLUMNAS] = {7, 8, 9, 10};
Keypad teclado = Keypad(makeKeymap(teclas), pinesFilas, pinesColumnas, FILAS, COLUMNAS);

char entrada[5];
int indice = 0;

void setup() {
  Wire.begin();
  sensor.init();
  sensor.setTimeout(500);
  sensor.startContinuous();
  Serial.begin(9600);
  pinMode(sen1, OUTPUT);
}

void loop() {
  t1 = micros();

  leerTeclado();
  medirYEnviar();
  recibirPWM();

  t2 = micros();
  while ((t2 - t1) < dt_us) {
    t2 = micros();
  }
}

void leerTeclado() {
  char tecla = teclado.getKey();
  
  if (tecla) {
    if (tecla >= '0' && tecla <= '9') {
      if (indice < 4) {
        entrada[indice] = tecla;
        indice++;
      }
    } 
    else if (tecla == 'A') {
      th_des = atof(entrada);
      indice = 0;
      memset(entrada, 0, sizeof(entrada));
    } 
    else if (tecla == 'B') {
      indice = 0;
      memset(entrada, 0, sizeof(entrada));
    }
  }
}

void medirYEnviar() {
  distancia = sensor.readRangeContinuousMillimeters();
  th = alpha * distancia + (1 - alpha) * th;
  Serial.println(th_des-th);
}

void recibirPWM() {
  if (Serial.available() > 0) {
    String consigna = Serial.readStringUntil('\n');
    valorPWM = consigna.toFloat();

    if (valorPWM < 0) valorPWM = 0;
    if (valorPWM > 255) valorPWM = 255;

    PWM = (int)valorPWM;
    analogWrite(sen1, PWM);
  }
}
