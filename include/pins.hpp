#pragma once

namespace Pins {

    void initializePins();

    // Motor 0
    constexpr int MOTOR0_EN = 23;
    constexpr int MOTOR0_STEP = 19;
    constexpr int MOTOR0_DIR = 18;
    
    // Motor 1
    constexpr int MOTOR1_EN = 25;
    constexpr int MOTOR1_STEP = 33;
    constexpr int MOTOR1_DIR = 32;

    // Motor 2
    constexpr int MOTOR2_EN = 14;
    constexpr int MOTOR2_STEP = 27;
    constexpr int MOTOR2_DIR = 26;

    

    // IMU
    constexpr int IMU_SCL = 22;
    constexpr int IMU_SDA = 21;
}