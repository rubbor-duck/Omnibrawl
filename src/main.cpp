#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <algorithm>
#include <Arduino.h>
#include <BasicLinearAlgebra.h>
#include "main.hpp"
#include "web_server.hpp"
#include "robot.hpp"
#include "movement.hpp"
#include "pins.hpp"
#include "motor_controller.hpp"
#include "imu.hpp"

TaskHandle_t WebServerHandle = NULL;
TaskHandle_t imuSensorHandle = NULL;
TaskHandle_t motorCalcHandle = NULL;

Robot robot1;

MotorController motorController;


std::array<float, 3> motorPercentages = {0.0, 0.0, 0.0};
int joystickX = 0;
int joystickY = 0;
int imuHeading = 0;
int phoneHeading = 0;

void webServerTask(void *parameter){
    for(;;){
        WebServer::update();
        // 1a. Get joystick XY value (USING WEBS_SERVER.CPP)
        const ControlCommand commandToRobot = WebServer::getCommand();

        joystickX = commandToRobot.x;
        joystickY = commandToRobot.y;
        phoneHeading = commandToRobot.heading;

        // When the robot is at 0 health, then set the joystick values to zero, so that the robot stops moving
        if (WebServer::getHealth() == 0){
            joystickX = 0;
            joystickY = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(10)); // Needs the 10msec delay so that the idle task can run
    }
}


void imuSensor(void *parameter){
    for(;;){
        updateIMU();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void motorCalc(void *parameter){
    for(;;){

        // 2. Calculate motor percentages (USING MOVEMENT.CPP)
        motorPercentages = calcMotorPercentages(joystickX, joystickY, phoneHeading, getIMUHeading());
        
        //3. Store motor percentages in robot instance (USING ROBOT.CPP)
        robot1.setRobotMotorPercentages(motorPercentages[0], motorPercentages[1], motorPercentages[2]);

        // 3. Apply robot's motor percentages to drivers (USING MOTOR_CONTROLLER.CPP)
        motorController.setMotorPercentages(
            robot1.getRobotMotorPercentage(0), 
            robot1.getRobotMotorPercentage(1), 
            robot1.getRobotMotorPercentage(2)
            );

        vTaskDelay(pdMS_TO_TICKS(10)); // Needs the 10msec delay so that the idle task can run
    }
}

// Made the allocaed stack size 2048 bytes for now
// Will need to change the size once we figure out each tasks stack usage
// Made all priorities the same so it will do a round robin
void createRTOSTasks(bool imuAvailable){
    xTaskCreate(
        webServerTask,
        "Webserver",
        10000,
        NULL,
        3,
        &WebServerHandle
    );

    if (imuAvailable) {
        xTaskCreate(
            imuSensor,
            "imuSensor",
            2048,
            NULL,
            3,
            &imuSensorHandle
        );
    }

    xTaskCreate(
        motorCalc,
        "motorCalc",
        2048,
        NULL,
        3,
        &motorCalcHandle
    );
}



void setup(){
    Serial.begin(115200);
    Pins::initializePins();
    //const bool imuAvailable = initializeIMU();
    //WebServer::setIMUAvailable(imuAvailable);
    motorController.begin();
    WebServer::begin();
    initializeTransformations();

    //createRTOSTasks(imuAvailable);
}

void loop(){

}