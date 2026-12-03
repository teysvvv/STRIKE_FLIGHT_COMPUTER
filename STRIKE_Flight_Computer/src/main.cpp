#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "sensors.h"
#include "config.h"
#include "DataLogger.h"

DataLogger logger;
bool loggerOk = false;    // did the SD card initialize and open a file?
unsigned long lastFlush = 0;  // timestamp of the last log

bool highOk = false;      // did the ADXL375 start?
bool lowOk = false;       // did the BNO055 start?
bool baroOk = false;      // did the BME280 start and calibrate?

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_PIN_SDA, I2C_PIN_SCL);
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  delay(1000);                                  // give the serial monitor time to connect
  //highg initialize
  if (highG.init() == HighGError::NO_ERROR) {
    highOk = true;
    Serial.println("ADXL375 ready");
  } else {
    Serial.println("ADXL375 not connected");
  }
  //lowg initialize
  if (lowG.init() == LowGError::NO_ERROR) {
    lowOk = true;
    Serial.println("BNO055 ready");
  } else {
    Serial.println("BNO055 not connected");
  }
  //baro initialize
  if (barometer.init() == BaroError::NO_ERROR &&
      barometer.calibrateGround() == BaroError::NO_ERROR) {
    baroOk = true;
    Serial.println("BME280 ready");
  } else {
    Serial.println("BME280 not connected");
  }
  //datalog initialize
  DataLoggerError sdErr = logger.init();
  if (sdErr == DataLoggerError::NO_ERROR) {
    loggerOk = true;
    Serial.println("Data logger ready");
  } else if (sdErr == DataLoggerError::SD_INIT_FAILED) {
    Serial.println("Data logger not ready: SD card not found");
  } else {
    Serial.println("Data logger not ready: could not open file");
  }
}

void loop() {
  //highG
  if (highOk) {
    highG.update();                             // read the chip, store the sample
    HighGData h = highG.getData();              // get the stored sample
    Serial.printf("high-g acc  x=%.2f y=%.2f z=%.2f g  |a|=%.2f g\n",
                  h.ax, h.ay, h.az, highG.getMagnitude());
  }
  //lowG
  if (lowOk) {
    lowG.update();
    LowGVec a = lowG.getAcceleration();
    LowGVec g = lowG.getGyroscope();
    LowGVec m = lowG.getMagnetic();
    Serial.printf("low-g acc   x=%.2f y=%.2f z=%.2f g\n", a.x, a.y, a.z);
    Serial.printf("gyro    x=%.1f y=%.1f z=%.1f deg/s\n", g.x, g.y, g.z);
    Serial.printf("mag     x=%.1f y=%.1f z=%.1f uT\n", m.x, m.y, m.z);
  }
  //baro
  if (baroOk) {
    if (barometer.update() == BaroError::NO_ERROR) {
      Serial.printf("baro    p=%.2f hPa  T=%.1f C  alt=%.2f m\n",
                    barometer.getPressure(), barometer.getTemperature(),
                    barometer.getAltitude());
    } else {
      Serial.println("baro read failed");
    }
  delay(100);
  }
  //data logger
  if (loggerOk) {
    LogRecord rec;
    rec.timestamp = millis();
    if (highOk) {
      HighGData h = highG.getData();
      rec.highG_ax = h.ax;
      rec.highG_ay = h.ay;
      rec.highG_az = h.az;
    } else {
      rec.highG_ax = rec.highG_ay = rec.highG_az = NAN;
    }
    if (lowOk) {
      LowGVec a = lowG.getAcceleration();
      LowGVec g = lowG.getGyroscope();
      LowGVec m = lowG.getMagnetic();
      rec.lowG_ax = a.x;  rec.lowG_ay = a.y;  rec.lowG_az = a.z;
      rec.lowG_gx = g.x;  rec.lowG_gy = g.y;  rec.lowG_gz = g.z;
      rec.lowG_mx = m.x;  rec.lowG_my = m.y;  rec.lowG_mz = m.z;
    } else {
      rec.lowG_ax = rec.lowG_ay = rec.lowG_az = NAN;
      rec.lowG_gx = rec.lowG_gy = rec.lowG_gz = NAN;
      rec.lowG_mx = rec.lowG_my = rec.lowG_mz = NAN;
    }
    if (baroOk) {
      rec.pressure    = barometer.getPressure();
      rec.temperature = barometer.getTemperature();
      rec.altitude    = barometer.getAltitude();
    } else {
      rec.pressure = rec.temperature = rec.altitude = NAN;
    }
    if (logger.logData(rec) != DataLoggerError::NO_ERROR) {
      Serial.println("SD write failed");
    }
    if (millis() - lastFlush >= 1000) {
      logger.flush();
      lastFlush = millis();
    }
  }
}