#include <Wire.h>
#include <VL53L0X.h>

VL53L0X sensor;
//tiempos
int dt_us = 5000;             
float dt = dt_us * 0.000001;  
unsigned long t1 = 0, t2 = 0;

//Variables
float th = 0, thp = 0;        
float dth_d = 0, dth_f = 0;   
float alpha = 0.05;           

// Control PID 
float kp = 0.6, kd = 0.014, ki = 0.03;  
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

  if (u > -5 && u < 5) {
    inte += e * dt;
  }

  u = kp * e + kd * de + ki * inte;

  usat = u;
  
  if (usat < 0) {
    PWM = 235;
  } else {
    PWM = (int)(usat * 51);
    PWM = constrain(PWM, 234, 247);  
  }

  analogWrite(sen1, PWM);
  analogWrite(sen2, 0);

  thp = th;
  Serial.print(th, 6);
  Serial.print(",");
  //Serial.print("error e :");
  Serial.println(e, 6);
  //Serial.print(",");
  //Serial.println(PWM);


  t2 = micros();
  while ((t2 - t1) < dt_us) {
    t2 = micros();
  }
}