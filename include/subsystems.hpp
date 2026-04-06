#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"


#define DRIVE_DIAMETER      3.25
#define TRACK_WIDTH         11
#define DRIVE_RPM           450


#define DRIVE_SPEED         110
#define TURN_SPEED          90
#define SWING_SPEED         110
#define DRIVE_CURVE         4.0


// Port definitions
const int MOTOR_INTAKE1_PORT = -1;
const int MOTOR_INTAKE2_PORT = 2;
const int MOTOR_INTAKE3_PORT = -6;
const int IMU_PORT = 14;
const int LOADER_COLOR_PORT = 9;
const int PARK_COLOR_PORT = 7;
const int FRONT_DISTANCE_PORT = 3;
const int REAR_DISTANCE_PORT = 15;
const int LEFT_DISTANCE_PORT = 16;
const int RIGHT_DISTANCE_PORT = 17;
const char SCORER_P_PORT = 'C';
const char LOADER_P_PORT = 'A';
const char LEFT_WING_PORT = 'D';
const char RIGHT_WING_PORT = 'E';
const char PARK_P_PORT = 'B';


//stuff for old functions
// Distance sensor offsets
inline float FRONT_DISTANCE_OFFSET = 7.75;
inline float LEFT_DISTANCE_OFFSET = 4.75;
inline float RIGHT_DISTANCE_OFFEST = 4.75;
inline float BACK_DISTANCE_OFFSET = 5.25;

inline float WEAKWINGSPEED = 70;

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

inline pros::Controller controller (pros::E_CONTROLLER_MASTER);  // Master controller


// Subsystem motor constructors
inline pros::Motor motor_intake1   (MOTOR_INTAKE1_PORT, pros::v5::MotorGears::blue);
inline pros::Motor motor_intake2  (MOTOR_INTAKE2_PORT, pros::v5::MotorGears::blue);
inline pros::Motor motor_intake3  (MOTOR_INTAKE3_PORT, pros::v5::MotorGears::blue);

// smartwire device constructors
inline pros::Imu      imu               (IMU_PORT);
inline pros::Optical  loadercolor       (LOADER_COLOR_PORT);
inline pros::Optical  parkcolor         (PARK_COLOR_PORT);
// inline pros::Optical  optical_2         (PORT_OPTICAL_2);
inline pros::Distance front_distance    (FRONT_DISTANCE_PORT);
inline pros::Distance rear_distance     (REAR_DISTANCE_PORT);
inline pros::Distance left_distance     (LEFT_DISTANCE_PORT);
inline pros::Distance right_distance    (RIGHT_DISTANCE_PORT);

//three wire port constructors

inline ez::Piston scorer_p(SCORER_P_PORT);
inline ez::Piston loader_p(LOADER_P_PORT);
inline ez::Piston left_wing(LEFT_WING_PORT);
inline ez::Piston right_wing(RIGHT_WING_PORT);
inline ez::Piston park_p(PARK_P_PORT);

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

// inline pros::v5::AIVision ai_vision(AI_VISION_PORT);
