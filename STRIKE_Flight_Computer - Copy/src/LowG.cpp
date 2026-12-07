#include "LowG.h"
#include "config.h"                      // match the file name exactly, with quotes

LowG lowG;

#ifdef SIM_MODE
static float noise(float amp) {
    return amp * (random(-1000, 1001) / 1000.0f);
}
static float clampG(float v) {
    return fmaxf(-20.0f, fminf(20.0f, v));
}
#endif

LowGError LowG::init() {
#ifdef SIM_MODE                                                    
    return LowGError::NO_ERROR;                                    
#else                                                              
    if (!bno_.begin()) {
        return LowGError::CANNOT_CONNECT_BNO055;
    }
    return LowGError::NO_ERROR;
#endif                                                             
}

void LowG::update() {
#ifdef SIM_MODE                                                    
    // sitting still: gravity on z, small gyro bias, Earth's field
    ax = clampG( 0.01f + noise(0.02f));                            
    ay = clampG(-0.02f + noise(0.02f));                           
    az = clampG( 1.00f + noise(0.02f));                            
    gx =  0.20f + noise(0.10f);                                    
    gy = -0.10f + noise(0.10f);                                    
    gz =  0.05f + noise(0.10f);                                    
    mx = 22.0f + noise(0.5f);                                      
    my = -5.0f + noise(0.5f);                                      
    mz = 40.0f + noise(0.5f);                                      
#else                                                             
    sensors_event_t accEvent, gyroEvent, magEvent;
    bno_.getEvent(&accEvent,  Adafruit_BNO055::VECTOR_ACCELEROMETER);
    bno_.getEvent(&gyroEvent, Adafruit_BNO055::VECTOR_GYROSCOPE);
    bno_.getEvent(&magEvent,  Adafruit_BNO055::VECTOR_MAGNETOMETER);

    ax = accEvent.acceleration.x / SENSORS_GRAVITY_STANDARD;   // m/s² to g
    ay = accEvent.acceleration.y / SENSORS_GRAVITY_STANDARD;
    az = accEvent.acceleration.z / SENSORS_GRAVITY_STANDARD;

    gx = gyroEvent.gyro.x * RAD_TO_DEG;                        // rad/s to deg/s
    gy = gyroEvent.gyro.y * RAD_TO_DEG;
    gz = gyroEvent.gyro.z * RAD_TO_DEG;

    mx = magEvent.magnetic.x;                                  // already uT
    my = magEvent.magnetic.y;
    mz = magEvent.magnetic.z;
#endif                                                             // ADDED

    timestamp = micros();
}