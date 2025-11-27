#include <Wire.h>
#include <VL53L0X.h>

VL53L0X sensor;


int basePWM;
// TIEMPOS 
int dt_us = 5000;
float dt = dt_us * 0.000001;
unsigned long t1 = 0, t2 = 0;

// VARIABLES 
float th = 0, thp = 0;
float dth_d = 0, dth_f = 0;
float alpha = 0.05;

// Control PID 
float kp = 0, ki = 0, kd = 0;    // <- ahora vienen de MATLAB
float e = 0, de = 0, inte = 0;
float e_pasado = 0;             // <- NUEVO: error pasado
float u = 0, usat = 0;
int PWM = 0;
float th_des = 400;

// Pines de salida
const int sen1 = 6;
const int sen2 = 5;

String RXdata;

void setup() {
  Wire.begin();
  sensor.init();
  sensor.setTimeout(500);
  sensor.startContinuous();
  Serial.begin(9600);

  pinMode(sen1, OUTPUT);
  pinMode(sen2, OUTPUT);

  th = sensor.readRangeContinuousMillimeters();
  thp = th;
}

void loop() {

  t1 = micros();

  // -----------------------------
  // (1) Leer KP, KI, KD desde MATLAB
  // -----------------------------
  if (Serial.available() > 0) {
    RXdata = Serial.readStringUntil('\n');

    int p1 = RXdata.indexOf(',');
    int p2 = RXdata.indexOf(',', p1 + 1);

    kp = RXdata.substring(0, p1).toFloat();
    ki = RXdata.substring(p1 + 1, p2).toFloat();
    kd = RXdata.substring(p2 + 1).toFloat();
  }

  // -----------------------------
  // (2) Medición del sensor
  // -----------------------------
  th = sensor.readRangeContinuousMillimeters();

  dth_d = (th - thp) / dt;
  dth_f = alpha * dth_d + (1 - alpha) * dth_f;

  e = th - th_des;     // error actual
  de = -dth_f;         // derivada estimada

  // integrar solo si la señal no está saturada
  if (u > -5 && u < 5) {
    inte += e * dt;
  }

  // -----------------------------
  // (3) Calcular PID con KP,KI,KD enviados por MATLAB
  // -----------------------------
  u = kp * e + ki * inte + kd * de;

  usat = u;

  // -----------------------------
  // (4) Salida PWM
  // -----------------------------
  if (e > 0) {
    basePWM = 225;   // Región de error positivo
} else {
    basePWM = 235;   // Región de error negativo
}

// Mezclar PID con la base
PWM = basePWM + (int)u;

// Limitar PWM al rango permitido del ventilador
PWM = constrain(PWM, 225, 235);

  analogWrite(sen1, PWM);
  analogWrite(sen2, 0);

  thp = th;

  // -----------------------------
  // (5) ENVIAR ERROR ACTUAL Y ERROR PASADO A MATLAB
  // Formato:  error_actual , error_pasado
  // -----------------------------
  Serial.print(-e, 6);
  Serial.print(",");
  Serial.println(-e_pasado, 6);

  // -----------------------------
  // (6) ACTUALIZAR ERROR PASADO
  // -----------------------------
  e_pasado = e;

  // mantener periodo fijo
  t2 = micros();
  while ((t2 - t1) < dt_us) {
    t2 = micros();
  }
}
