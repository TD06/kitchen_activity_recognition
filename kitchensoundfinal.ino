#include <SD.h>
#include "Arduino.h"
#include <TH02_dev.h>
#include <Wire.h>
#include "MutichannelGasSensor.h"
#include "DFRobot_AirQualitySensor.h"

#define GAS_EN      1
#define TH02_EN     1

DFRobot_AirQualitySensor particle(&Wire ,0x19);
//MutichannelGasSensor gas;

byte command[]  = {0xFF,0x01,0x86,0x00,0x00,0x00,0x00,0x00,0x79};
byte response[9];

const int scl = 2;
const int sda = 3;

// ---- Sound detector envelope output on A0 ----
const int SOUND_PIN = A0;

float temper = 0, humidity = 0;
bool headerPrinted = false;

// --- Sound dB calculation (RMS method) ---
float getSoundDB(uint16_t sample_ms) {
  unsigned long start = millis();
  int minVal = 1023, maxVal = 0;

  while (millis() - start < sample_ms) {
    int raw = analogRead(SOUND_PIN);
    if (raw < minVal) minVal = raw;
    if (raw > maxVal) maxVal = raw;
  }

  int peakToPeak = maxVal - minVal;
  if (peakToPeak < 1) peakToPeak = 1;

  // Convert ADC peak-to-peak to voltage
  float Vpp = (peakToPeak * 5.0) / 1023.0;

  // RMS from Vpp
  float Vrms = Vpp / (2.0 * sqrt(2));

  // Reference voltage (calibration needed!)
  float Vref = 0.006;   // ~6 mV corresponds to 20 µPa

  // SPL formula
  float dB =  20.0 * log10(Vrms / Vref);

  // Clamp to sensible range
  if (dB < 30) dB = 30;
  if (dB > 110) dB = 110;

  return dB;
}

void setup() {
  Serial.begin(9600);
  Serial1.begin(9600);

  TH02.begin(scl, sda);

  gas.begin(0x04);
  gas.powerOn();

  particle.begin();

  pinMode(SOUND_PIN, INPUT);

  //Serial.println("Arduino Initialized...");
}

void loop() {
  String csvLine = "";

  // Print header once
  if (!headerPrinted) {
    String header = "Temp(C),Humi(%),NH3(ppm),CO(ppm),NO2(ppm),C3H8(ppm),C4H10(ppm),CH4(ppm),H2(ppm),C2H5OH(ppm),CO2(ppm),PM1.0(ug/m3),PM2.5(ug/m3),PM10(ug/m3),Sound(dB)";
    Serial.println(header);
    headerPrinted = true;
  }

  // --- Temp & Humidity ---
  #if TH02_EN
    temper = TH02.ReadTemperature();
    humidity = TH02.ReadHumidity();
    csvLine += String(temper, 1) + ",";
    csvLine += String(humidity, 1) + ",";
  #endif

  // --- Gas ---
  #if GAS_EN
    float gases[8];
    gases[0] = gas.measure_NH3();
    gases[1] = gas.measure_CO();
    gases[2] = gas.measure_NO2();
    gases[3] = gas.measure_C3H8();
    gases[4] = gas.measure_C4H10();
    gases[5] = gas.measure_CH4();
    gases[6] = gas.measure_H2();
    gases[7] = gas.measure_C2H5OH();
    for (int i=0;i<8;i++){
      if (gases[i] >= 0) csvLine += String(gases[i], 2);
      else csvLine += "N/A";
      csvLine += ",";
    }
  #endif

  // --- CO2 ---
  Serial1.write(command, sizeof(command));
  if (Serial1.available() >= 9) {
    for (int i=0;i<9;i++) response[i] = Serial1.read();
    if (response[0]==0xFF && response[1]==0x86) {
      int co2 = response[2]*256 + response[3];
      csvLine += String(co2);
    } else {
      csvLine += "N/A";
    }
    csvLine += ",";
  } else {
    csvLine += "N/A,";
  }

  // --- PM ---
  uint16_t PM1_0 = particle.gainParticleConcentration_ugm3(PARTICLE_PM1_0_ATMOSPHERE);
  uint16_t PM2_5 = particle.gainParticleConcentration_ugm3(PARTICLE_PM2_5_ATMOSPHERE);
  uint16_t PM10  = particle.gainParticleConcentration_ugm3(PARTICLE_PM10_ATMOSPHERE);
  csvLine += String(PM1_0) + ",";
  csvLine += String(PM2_5) + ",";
  csvLine += String(PM10) + ",";

  // --- Sound ---
  float soundDB = getSoundDB(200);  // sample for 200ms
  csvLine += String(soundDB, 1);

  Serial.println(csvLine);

  delay(2000);
}
