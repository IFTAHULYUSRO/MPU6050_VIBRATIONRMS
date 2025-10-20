/*
  Project: MPU6050_VibrationRMS
  Description: Sensor getaran dengan MPU6050, Kalman Filter, FFT, dan tampilan OLED
  Author: Iftahul Yusro
  Date: 2025-10-20
  License: MIT License
  Copyright (c) 2025 Iftahul Yusro
*/

#include <MPU6050_VibrationRMS.h>

MPU6050_VibrationRMS sensor;

void setup() {
  Serial.begin(115200);
  sensor.begin();
  Serial.println("MPU6050 Vibration RMS started");
}

void loop() {
  float vrms = sensor.readVRMS();
  Serial.print("Vibration RMS: ");
  Serial.print(vrms, 2);
  Serial.println(" mm/s");
  delay(1000);
}
