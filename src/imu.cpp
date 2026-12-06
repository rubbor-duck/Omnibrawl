#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <cmath>

#include "imu.hpp"
#include "pins.hpp"

// IMU object
static BNO08x imu;
static bool imuInitialized = false;

static constexpr unsigned long IMU_INIT_TIMEOUT_MS = 5000;
static constexpr unsigned long IMU_RETRY_DELAY_MS = 250;

// Latest heading (0-360 degrees)
static float imuHeading = 0.0f;
static float imuHeadingPrev = 0.0f;
static uint8_t imuMagAccuracy = 0;
static uint8_t imuMagAccuracyPrev = 0;
static bool imuMagAccuracyAvailable = false;
static bool imuMagAccuracyLogged = false;
static bool imuReadingLogged = false;

// Initialize the IMU
bool initializeIMU() {

    // Initialize I2C
    Wire.begin(Pins::IMU_SDA, Pins::IMU_SCL);
    imuInitialized = false;

    const unsigned long startTime = millis();
    while (millis() - startTime < IMU_INIT_TIMEOUT_MS) {
        if (imu.begin(0x4A, Wire) && imu.enableRotationVector(10) &&
            imu.enableMagnetometer(10)) {
            imuInitialized = true;
            Serial.println("IMU initialized successfully!");
            return true;
        }

        delay(IMU_RETRY_DELAY_MS);
    }

    Serial.println("IMU initialization timed out; continuing without IMU.");
    return false;
}


// Update the heading from the IMU
void updateIMU() {
    if (!imuInitialized) {
        return;
    }

    // Re-enable reports after an unexpected reset
    if (imu.wasReset()) {
        imu.enableRotationVector(10);
        imu.enableMagnetometer(10);
        imuMagAccuracyAvailable = false;
        imuMagAccuracyLogged = false;
        imuReadingLogged = false;
    }

    // Read new sensor data
    while (imu.getSensorEvent()) {
        const uint8_t eventId = imu.getSensorEventID();

        if (eventId == SH2_MAGNETIC_FIELD_CALIBRATED) {
            imuMagAccuracy = imu.getMagAccuracy();
            imuMagAccuracyAvailable = true;
            continue;
        }

        if (eventId != SH2_ROTATION_VECTOR) {
            continue;
        }

        // Get yaw in radians and convert to degrees
        float heading = imu.getYaw() * (180.0f / PI);

        // Convert to clockwise compass-style heading
        heading = 360.0f - heading;

        // Normalize to [0, 360)
        heading = fmodf(heading, 360.0f);   

        if (heading < 0.0f) {
            heading += 360.0f;
        }

        // Store heading
        imuHeading = heading;
        
        const bool headingChanged =
            !imuReadingLogged ||
            static_cast<int>(roundf(imuHeading)) !=
                static_cast<int>(roundf(imuHeadingPrev));
        const bool accuracyChanged =
            imuMagAccuracyAvailable &&
            (!imuMagAccuracyLogged || imuMagAccuracy != imuMagAccuracyPrev);

        if (headingChanged || accuracyChanged) {
            imuHeadingPrev = imuHeading;
            imuReadingLogged = true;

            if (imuMagAccuracyAvailable) {
                imuMagAccuracyPrev = imuMagAccuracy;
                imuMagAccuracyLogged = true;
                Serial.printf("IMU Heading: %f, Mag accuracy: %u\n",
                              imuHeading,
                              static_cast<unsigned int>(imuMagAccuracy));
            } else {
                Serial.printf("IMU Heading: %f, Mag accuracy: unavailable\n",
                              imuHeading);
            }
        }
        
    }
}


// Return the latest heading
float getIMUHeading() {
    return imuHeading;
}
