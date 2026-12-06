#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <freertos/FreeRTOS.h>
#include <cmath>

#include "imu.hpp"
#include "pins.hpp"

static BNO08x imu;
static bool imuInitialized = false;
static bool imuReportsConfigured = false;
static bool imuCalibrationMode = false;
static bool calibrationSavedThisSession = false;

static constexpr unsigned long IMU_INIT_TIMEOUT_MS = 5000;
static constexpr unsigned long IMU_RETRY_DELAY_MS = 250;
static constexpr unsigned long IMU_DIAGNOSTIC_INTERVAL_MS = 500;
static constexpr uint16_t ROTATION_VECTOR_INTERVAL_MS = 10;
static constexpr uint16_t MAGNETOMETER_INTERVAL_MS = 20;
static constexpr uint16_t GAME_ROTATION_VECTOR_INTERVAL_MS = 20;
static constexpr uint8_t CALIBRATION_SENSOR_FLAGS =
    SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG;

static float imuHeading = 0.0f;
static portMUX_TYPE imuHeadingMux = portMUX_INITIALIZER_UNLOCKED;
static float imuYawDegrees = 0.0f;
static float rotationVectorErrorDegrees = 0.0f;
static uint8_t rotationVectorAccuracy = 0;

static float magneticFieldX = 0.0f;
static float magneticFieldY = 0.0f;
static float magneticFieldZ = 0.0f;
static float magneticFieldStrength = 0.0f;
static uint8_t magnetometerAccuracy = 0;
static bool magnetometerAvailable = false;

static unsigned long lastDiagnosticMs = 0;
static unsigned long lastConfigurationAttemptMs = 0;

static bool configureIMUReports(bool calibrationMode) {
    const uint8_t calibrationSensors =
        calibrationMode ? CALIBRATION_SENSOR_FLAGS : SH2_CAL_ACCEL;
    const bool calibrationConfigured =
        imu.setCalibrationConfig(calibrationSensors);
    const bool rotationVectorEnabled =
        imu.enableRotationVector(ROTATION_VECTOR_INTERVAL_MS);
    const bool magnetometerEnabled =
        imu.enableMagnetometer(MAGNETOMETER_INTERVAL_MS);
    const bool gameRotationVectorConfigured =
        imu.enableGameRotationVector(
            calibrationMode ? GAME_ROTATION_VECTOR_INTERVAL_MS : 0);

    if (!calibrationConfigured || !rotationVectorEnabled ||
        !magnetometerEnabled || !gameRotationVectorConfigured) {
        Serial.printf(
            "IMU configuration failed: calibration=%s, rotation vector=%s, "
            "magnetometer=%s, game rotation vector=%s\n",
            calibrationConfigured ? "ok" : "failed",
            rotationVectorEnabled ? "ok" : "failed",
            magnetometerEnabled ? "ok" : "failed",
            gameRotationVectorConfigured ? "ok" : "failed");
        return false;
    }

    return true;
}

static void handleIMUSerialCommands() {
    while (Serial.available() > 0) {
        const char command = static_cast<char>(Serial.read());

        if (command == 'c') {
            if (!imuCalibrationMode) {
                calibrationSavedThisSession = false;
            }
            imuCalibrationMode = true;
            imuReportsConfigured = configureIMUReports(true);
            if (imuReportsConfigured) {
                Serial.println(
                    "Calibration mode enabled; keep the robot away from "
                    "magnetic interference and follow the calibration steps.");
            } else {
                lastConfigurationAttemptMs = millis();
            }
        } else if (command == 'n') {
            imuCalibrationMode = false;
            imuReportsConfigured = configureIMUReports(false);
            if (imuReportsConfigured) {
                Serial.println(
                    "Normal mode enabled; absolute Rotation Vector remains active.");
            } else {
                lastConfigurationAttemptMs = millis();
            }
        } else if (command == 's') {
            if (!imuCalibrationMode) {
                Serial.println(
                    "Enter calibration mode with 'c' before saving calibration.");
            } else if (calibrationSavedThisSession) {
                Serial.println(
                    "Calibration already saved this session; no flash write performed.");
            } else if (imu.saveCalibration()) {
                calibrationSavedThisSession = true;
                Serial.println("Calibration data saved successfully.");
            } else {
                Serial.println("Calibration save failed.");
            }
        }
    }
}

bool initializeIMU() {
    Wire.begin(Pins::IMU_SDA, Pins::IMU_SCL);
    imuInitialized = false;

    const unsigned long startTime = millis();
    while (millis() - startTime < IMU_INIT_TIMEOUT_MS) {
        if (imu.begin(0x4A, Wire)) {
            // The SparkFun library's sensor callback needs its event buffer
            // initialized before configuration can service incoming packets.
            // This call is safe even when no event is available.
            imu.getSensorEvent();
            imuReportsConfigured = configureIMUReports(false);
            if (imuReportsConfigured) {
                imuInitialized = true;
                Serial.println("IMU initialized successfully!");
                Serial.println(
                    "Serial commands: c=calibration mode, s=save once, "
                    "n=normal mode.");
                return true;
            }
        }

        delay(IMU_RETRY_DELAY_MS);
    }

    Serial.println("IMU initialization timed out; continuing without IMU.");
    return false;
}

void updateIMU() {
    if (!imuInitialized) {
        return;
    }

    if (imu.wasReset()) {
        Serial.println("IMU reset detected; restoring calibration and reports.");
        // A reset can leave a packet waiting while the reports are restored.
        // Prime the library's event buffer before configuration services it.
        imu.getSensorEvent();
        imuReportsConfigured = false;
        lastConfigurationAttemptMs = 0;
        magnetometerAvailable = false;
        lastDiagnosticMs = 0;
    }

    handleIMUSerialCommands();

    if (!imuReportsConfigured &&
        (lastConfigurationAttemptMs == 0 ||
         millis() - lastConfigurationAttemptMs >= IMU_RETRY_DELAY_MS)) {
        lastConfigurationAttemptMs = millis();
        imuReportsConfigured = configureIMUReports(imuCalibrationMode);
    }

    if (!imuReportsConfigured) {
        return;
    }

    while (imu.getSensorEvent()) {
        const uint8_t eventId = imu.getSensorEventID();

        if (eventId == SH2_MAGNETIC_FIELD_CALIBRATED) {
            magneticFieldX = imu.getMagX();
            magneticFieldY = imu.getMagY();
            magneticFieldZ = imu.getMagZ();
            magnetometerAccuracy = imu.getMagAccuracy();
            magneticFieldStrength =
                sqrtf(magneticFieldX * magneticFieldX +
                      magneticFieldY * magneticFieldY +
                      magneticFieldZ * magneticFieldZ);
            magnetometerAvailable = true;
            continue;
        }

        if (eventId != SH2_ROTATION_VECTOR) {
            continue;
        }

        imuYawDegrees = imu.getYaw() * (180.0f / PI);
        float heading = 360.0f - imuYawDegrees;
        heading = fmodf(heading, 360.0f);
        if (heading < 0.0f) {
            heading += 360.0f;
        }

        portENTER_CRITICAL(&imuHeadingMux);
        imuHeading = heading;
        portEXIT_CRITICAL(&imuHeadingMux);
        rotationVectorAccuracy = imu.getQuatAccuracy();
        rotationVectorErrorDegrees =
            imu.getQuatRadianAccuracy() * (180.0f / PI);

        const unsigned long now = millis();
        if (now - lastDiagnosticMs >= IMU_DIAGNOSTIC_INTERVAL_MS) {
            if (magnetometerAvailable) {
                Serial.printf(
                    "IMU yaw: %.2f deg, heading: %.2f deg, RV accuracy: %u/3, "
                    "heading error: %.2f deg, mag accuracy: %u/3, "
                    "field strength: %.2f uT\n",
                    imuYawDegrees, imuHeading,
                    static_cast<unsigned int>(rotationVectorAccuracy),
                    rotationVectorErrorDegrees,
                    static_cast<unsigned int>(magnetometerAccuracy),
                    magneticFieldStrength);
            } else {
                Serial.printf(
                    "IMU yaw: %.2f deg, heading: %.2f deg, RV accuracy: %u/3, "
                    "heading error: %.2f deg, magnetometer data: unavailable\n",
                    imuYawDegrees, imuHeading,
                    static_cast<unsigned int>(rotationVectorAccuracy),
                    rotationVectorErrorDegrees);
            }
            lastDiagnosticMs = now;
        }
    }
}

float getIMUHeading() {
    portENTER_CRITICAL(&imuHeadingMux);
    const float heading = imuHeading;
    portEXIT_CRITICAL(&imuHeadingMux);
    return heading;
}
