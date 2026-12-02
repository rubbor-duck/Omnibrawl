
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <cmath>

#include "imu.hpp"
#include "pins.hpp"

// IMU object
static BNO08x imu;

// Latest heading (0-360 degrees)
static float imuHeading = 0.0f;


// Initialize the IMU
bool initializeIMU() {

    // Initialize I2C
    Wire.begin(Pins::IMU_SDA, Pins::IMU_SCL);

    // Connect to the IMU
    if (!imu.begin(0x4A, Wire)) {
        Serial.println("IMU initialization failed!");
        return false;
    }

    // Enable magnetic-north-referenced orientation at 100 Hz
    if (!imu.enableRotationVector(10)) {
        Serial.println("Failed to enable IMU rotation vector!");
        return false;
    }

    Serial.println("IMU initialized successfully!");
    return true;
}


// Update the heading from the IMU
void updateIMU() {

    // Re-enable reports after an unexpected reset
    if (imu.wasReset()) {
        imu.enableRotationVector(10);
    }

    // Read new sensor data
    while (imu.getSensorEvent()) {

        // Only process rotation vector reports
        if (imu.getSensorEventID() != SH2_ROTATION_VECTOR) {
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
    }
}


// Return the latest heading
float getIMUHeading() {
    return imuHeading;
}
