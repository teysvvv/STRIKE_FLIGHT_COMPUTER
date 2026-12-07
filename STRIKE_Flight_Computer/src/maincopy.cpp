#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "sensors.h"
#include "config.h"
#include "DataLogger.h"
#include "GPS.h"

DataLogger logger;
bool loggerOk = false;        // did the SD card initialize and open a file?
unsigned long lastFlush = 0;  // timestamp of the last SD flush
unsigned long lastTick  = 0;  // non-blocking 10Hz loop timer

bool highOk = false;          // did the ADXL375 start?
bool lowOk  = false;          // did the BNO055 start?
bool baroOk = false;          // did the BME280 start and calibrate?

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_PIN_SDA, I2C_PIN_SCL);
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  delay(1000); // give the serial monitor time to connect

  // 1. GPS initialize
  #ifdef USE_GPS
    gps.begin(GPS_SERIAL, GPS_BAUD);
    Serial.println("# NEO-8M GPS initialized, waiting for launch pad fix...");
  #endif

  // 2. High-G initialize
  if (highG.init() == HighGError::NO_ERROR) {
    highOk = true;
    Serial.println("# ADXL375 ready");
  } else {
    Serial.println("# ADXL375 not connected");
  }

  // 3. Low-G initialize
  if (lowG.init() == LowGError::NO_ERROR) {
    lowOk = true;
    Serial.println("# BNO055 ready");
  } else {
    Serial.println("# BNO055 not connected");
  }

  // 4. Barometer initialize
  if (barometer.init() == BaroError::NO_ERROR &&
      barometer.calibrateGround() == BaroError::NO_ERROR) {
    baroOk = true;
    Serial.println("# BME280 ready");
  } else {
    Serial.println("# BME280 not connected");
  }

  // 5. DataLogger initialize
  DataLoggerError sdErr = logger.init();
  if (sdErr == DataLoggerError::NO_ERROR) {
    loggerOk = true;
    Serial.println("# Data logger ready");
  } else if (sdErr == DataLoggerError::SD_INIT_FAILED) {
    Serial.println("# Data logger not ready: SD card not found");
  } else {
    Serial.println("# Data logger not ready: could not open file");
  }

  // ============================================================
  // 1. Wide-Spaced CSV Header Line
  // ============================================================
  Serial.println("time_ms  , cambodia_time           , high_ax , high_ay , high_az , high_mag , low_ax  , low_ay  , low_az  , gyro_x  , gyro_y  , gyro_z  , mag_x   , mag_y   , mag_z   , press_hPa , temp_C  , baro_alt , pos_x   , pos_y   , pos_z   , dist_m  , bearing , max_z   , lat        , lon        , sats , hdop");
}

void loop() {
  // ============================================================
  // Continuous GPS Parsing (Must run every loop without delay!)
  // ============================================================
  #ifdef USE_GPS
    gps.update();

    // Lock launch pad (0, 0, 0) once valid fix is achieved
    if (!gps.hasHome() && gps.hasValidFix()) {
      gps.saveHome();
      Serial.printf("# [GPS] Launch Pad Locked at (0,0,0) | Sats=%d HDOP=%.1f\n",
                    gps.getNumSats(), gps.getHDOP());
    }
  #endif

  // ============================================================
  // 10Hz Sensor Read, CSV Serial Print & SD Logging (Every 100ms)
  // ============================================================
  if (millis() - lastTick >= 100) {
    lastTick = millis();
    unsigned long nowMs = lastTick;

    // Default values to NAN so disconnected sensors still align cleanly in CSV columns
    float h_ax = NAN, h_ay = NAN, h_az = NAN, h_mag = NAN;
    float l_ax = NAN, l_ay = NAN, l_az = NAN;
    float g_x  = NAN, g_y  = NAN, g_z  = NAN;
    float m_x  = NAN, m_y  = NAN, m_z  = NAN;
    float press = NAN, temp = NAN, b_alt = NAN;

    // --- High-G (ADXL375) ---
    if (highOk) {
      highG.update();
      HighGData h = highG.getData();
      h_ax = h.ax; h_ay = h.ay; h_az = h.az;
      h_mag = highG.getMagnitude();
    }

    // --- Low-G (BNO055) ---
    if (lowOk) {
      lowG.update();
      LowGVec a = lowG.getAcceleration();
      LowGVec g = lowG.getGyroscope();
      LowGVec m = lowG.getMagnetic();
      l_ax = a.x; l_ay = a.y; l_az = a.z;
      g_x  = g.x; g_y  = g.y; g_z  = g.z;
      m_x  = m.x; m_y  = m.y; m_z  = m.z;
    }

    // --- Barometer (BME280) ---
    if (baroOk && barometer.update() == BaroError::NO_ERROR) {
      press = barometer.getPressure();
      temp  = barometer.getTemperature();
      b_alt = barometer.getAltitude();
    }

    // ============================================================
    // 2. Wide-Spaced CSV Data Row
    // ============================================================
    #ifdef USE_GPS
      Serial.printf("%-8lu , %-23s , %7.2f , %7.2f , %7.2f , %8.2f , %7.2f , %7.2f , %7.2f , %7.1f , %7.1f , %7.1f , %7.1f , %7.1f , %7.1f , %9.2f , %7.1f , %8.2f , %7.1f , %7.1f , %7.1f , %7.1f , %7.0f , %7.1f , %10.6f , %10.6f , %4d , %4.1f\n",
                    nowMs,
                    gps.getCambodiaTimestamp().c_str(),
                    h_ax, h_ay, h_az, h_mag,
                    l_ax, l_ay, l_az,
                    g_x, g_y, g_z,
                    m_x, m_y, m_z,
                    press, temp, b_alt,
                    gps.getPosX(), gps.getPosY(), gps.getPosZ(),
                    gps.getGroundDistance(), gps.getBearing(),
                    gps.getMaxZ(),
                    gps.getLat(), gps.getLon(),
                    gps.getNumSats(), gps.getHDOP());
    #else
      Serial.printf("%-8lu , %-23s , %7.2f , %7.2f , %7.2f , %8.2f , %7.2f , %7.2f , %7.2f , %7.1f , %7.1f , %7.1f , %7.1f , %7.1f , %7.1f , %9.2f , %7.1f , %8.2f , %7.1f , %7.1f , %7.1f , %7.1f , %7.0f , %7.1f , %10.6f , %10.6f , %4d , %4.1f\n",
                    nowMs,
                    "NO_GPS",
                    h_ax, h_ay, h_az, h_mag,
                    l_ax, l_ay, l_az,
                    g_x, g_y, g_z,
                    m_x, m_y, m_z,
                    press, temp, b_alt,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0.0);
    #endif

    // --- SD Card Data Logger ---
    if (loggerOk) {
      LogRecord rec;
      rec.timestamp   = nowMs;
      rec.highG_ax    = h_ax; rec.highG_ay = h_ay; rec.highG_az = h_az;
      rec.lowG_ax     = l_ax; rec.lowG_ay  = l_ay; rec.lowG_az  = l_az;
      rec.lowG_gx     = g_x;  rec.lowG_gy  = g_y;  rec.lowG_gz  = g_z;
      rec.lowG_mx     = m_x;  rec.lowG_my  = m_y;  rec.lowG_mz  = m_z;
      rec.pressure    = press;
      rec.temperature = temp;
      rec.altitude    = b_alt;

      if (logger.logData(rec) != DataLoggerError::NO_ERROR) {
        Serial.println("# SD write failed");
      }

      if (millis() - lastFlush >= 1000) {
        logger.flush();
        lastFlush = millis();
      }
    }
  }
}
