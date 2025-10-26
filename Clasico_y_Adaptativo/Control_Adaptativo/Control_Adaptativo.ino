#include <Wire.h>
#include <VL53L0X.h>

VL53L0X sensor;

// TIEMPOS 
int dt_us = 5000;             
float dt = dt_us * 0.000001;  
unsigned long t1 = 0, t2 = 0;

//  VARIABLES 
float th = 0, thp = 0;        
float dth_d = 0, dth_f = 0;   
float alpha = 0.05;           

// Control PID 
float kp = 0.4, kd = 0.01, ki = 0.02;
float e = 0, de = 0, inte = 0;
float u = 0, usat = 0;        
int PWM = 0;                  
float th_des = 400;           

// Pines de salida
const int sen1 = 6;
const int sen2 = 5;

String consigna;

void setup() {
  Wire.begin();
  sensor.init();
  sensor.setTimeout(500);
  sensor.startContinuous();
  Serial.begin(115200);

  pinMode(sen1, OUTPUT);
  pinMode(sen2, OUTPUT);
  
  th = sensor.readRangeContinuousMillimeters();
  thp = th;
}

void loop() {
  t1 = micros();

  if (Serial.available() > 0) {
    consigna = Serial.readStringUntil('\n');
    th_des = consigna.toFloat();   
  }

  th = sensor.readRangeContinuousMillimeters();

  dth_d = (th - thp) / dt;
  dth_f = alpha * dth_d + (1 - alpha) * dth_f;

  e = th - th_des;  // Medida - Consigna
  de = -dth_f;

  // Etapas del sistema y controladores 
  //para error positivo 
  if (e > 1000) {
    PWM = 255;
  }
  else if (e > 300 && e <= 1000) {  
    PWM = 245;
  }
  else if (e > 150 && e <= 300) {   
    PWM = 240;
  }
  else if (e > 50 && e <= 150) {
    kp = 0.6;
    ki = 0;
    kd = 0;
    u = kp * e + kd * de + ki * inte;
    PWM = (int)constrain(u, 240, 255);  
  }
  else if (e > 20 && e <= 50) {
    kp = 0.6;
    ki = 0.02;
    kd = 0.001;
    u = kp * e + kd * de + ki * inte;
    PWM = (int)constrain(u, 237, 255);
  }
  //pequeño error
  else if (e >= -20 && e <= 20) {  
    kp = 0.5;
    ki = 0.045;
    kd = 0.01;
    u = kp * e + kd * de + ki * inte;
    PWM = (int)constrain(u, 237, 255);
  }
  // Sección para valores negativos
  else if (e < -1000) {
    PWM = 200;
  }
  else if (e < -300 && e >= -1000) {  
    PWM = 222;
  }
  else if (e < -150 && e >= -300) {   
    kp = 0.6;
    ki = 0;
    kd = 0;
    u = kp * e + kd * de + ki * inte;
    PWM = (int)constrain(u, 230, 255);
  }
  else if (e < -50 && e >= -150) {    
    kp = 0.6;
    ki = 0.02;
    kd = 0;
    u = kp * e + kd * de + ki * inte;
    PWM = (int)constrain(u, 227, 255);
  }
  else if (e < -20 && e >= -50) {     
    kp = 0.75;
    ki = 0.045;
    kd = 0;
    u = kp * e + kd * de + ki * inte;
    PWM = (int)constrain(u, 230, 255);
  }

  // Actualizar integral solo cuando el error es pequeño
  if (u > -5 && u < 5) {
    inte += e * dt;
  }

  // Asegurar que el PWM esté en el rango correcto
  PWM = constrain(PWM, 200, 255);

  analogWrite(sen1, PWM);
  analogWrite(sen2, 0);

  thp = th;
  Serial.print(th, 6);
  //Serial.print(",");
 // Serial.print(PWM);
  Serial.print(",");
  Serial.println(e, 6);

  t2 = micros();
  while ((t2 - t1) < dt_us) {
    t2 = micros();
  }
}