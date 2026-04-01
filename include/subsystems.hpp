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
inline pros::Motor motor_intake1   (-1, pros::v5::MotorGears::blue);
inline pros::Motor motor_intake2  (2, pros::v5::MotorGears::blue);
inline pros::Motor motor_intake3  (-6, pros::v5::MotorGears::blue);

// smartwire device constructors
inline pros::Imu      imu               (14);
inline pros::Optical  loadercolor       (9);
inline pros::Optical  parkcolor         (7);
// inline pros::Optical  optical_2         (PORT_OPTICAL_2);
inline pros::Distance front_distance    (3);
inline pros::Distance rear_distance     (15);
inline pros::Distance left_distance     (16);
inline pros::Distance right_distance    (17);

//three wire port constructors

inline ez::Piston scorer_p('C');
inline ez::Piston loader_p('A');
inline ez::Piston left_wing('D');
inline ez::Piston right_wing('E');
inline ez::Piston park_p('B');

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');

// inline pros::v5::AIVision ai_vision(AI_VISION_PORT);
