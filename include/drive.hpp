#pragma once

#include "EZ-Template/api.hpp"
#include "EZ-Template/drive/drive.hpp"
#include "EZ-Template/util.hpp"
#include "drive.hpp"
#include "pros/colors.h"
#include "subsystems.hpp"

const int KEY = 267267;

class Coordinate {
  public:
    double x = 0;
    double y = 0;
    double t = 0;
    double right = 127;
    double left = 0;
    ez::e_angle_behavior behavior = ez::cw;
};

extern Coordinate currentPoint;
extern std::vector<Coordinate> autonPath;

// ---------- Internal math ----------
double get_distance(Coordinate point1, Coordinate point2);
double get_theta(Coordinate point1, Coordinate point2, ez::drive_directions direction);
double get_velocity(double voltage);
double get_time_point(double distance, double velocity);
Coordinate get_point(Coordinate startPoint, double distance);
Coordinate get_point(Coordinate startPoint, double v_left, double v_right, double time);
std::vector<Coordinate> injectPoint(
    Coordinate startPoint,
    Coordinate endPoint,
    e_angle_behavior behavior,
    double left,
    double right,
    double theta,
    double lookAhead
);
std::vector<Coordinate> injectPath(std::vector<Coordinate> coordList, double lookAhead);

// ---------- Set position wrappers ----------
void set_position(double x, double y);
void set_position(double x, double y, double t = 0);

// ---------- Enums ----------
enum Wait {
  WAIT = 0,
  QUICK = 1,
  CHAIN = 2
};

<<<<<<< HEAD:23382A-Ruigoon/include/drive.hpp
enum DriveDir {
  DRIVE_FWD,
  DRIVE_REV
};

=======
>>>>>>> 63affee2577a415e2a6579772f37df6b486fac46:include/drive.hpp
enum DistSensor {
  SENSOR_FRONT,
  SENSOR_BACK
};

<<<<<<< HEAD:23382A-Ruigoon/include/drive.hpp
=======

>>>>>>> 63affee2577a415e2a6579772f37df6b486fac46:include/drive.hpp
// ---------- Ball filter helpers (PROS Optical) ----------
enum class BallMode : uint8_t {
  ALL,        // keep loading for loadtime no matter what
  RED_ONLY,   // stop if a BLUE ball is detected
  BLUE_ONLY,  // stop if a RED ball is detected
  EMPTY       // keep loading until nothing is detected for a bit
};

<<<<<<< HEAD:23382A-Ruigoon/include/drive.hpp
// ---------- Wait wrappers ----------
=======

// Wait wrappers
>>>>>>> 63affee2577a415e2a6579772f37df6b486fac46:include/drive.hpp
void wait(Wait type = WAIT);
void wait(int millis, bool ignore = false);
void wait_until(double target);
void wait_until(Coordinate coordinate);

// ---------- Move-to-point wrappers ----------
void set_mtp(Coordinate newpoint, int speed, ez::drive_directions direction = fwd, bool slew = false);
void set_boom(Coordinate newpoint, int speed, ez::drive_directions direction = fwd, bool slew = false);

// ---------- Drive wrappers ----------
void set_drive(double distance, int speed = DRIVE_SPEED, bool slew = false, bool correction = true);
void set_drive(int speed);

// ---------- Turn wrappers ----------
void set_turn(double theta, int speed = TURN_SPEED, e_angle_behavior behavior = shortest, bool slew = false);
void set_turn(
    Coordinate point,
    drive_directions direction,
    int speed,
    e_angle_behavior behavior = shortest,
    bool use_slew = false
);
void set_turn_relative(double theta, int speed, e_angle_behavior behavior);
void set_turn_relative(double theta, int speed);

// ---------- Swing wrappers ----------
void set_swing(ez::e_swing side, double theta, double main, double opp, ez::e_angle_behavior behavior);
void set_swing(ez::e_swing side, double theta, double main, ez::e_angle_behavior behavior);
void set_swing(ez::e_swing side, double theta, double main, double opp);
void set_swing(ez::e_swing side, double theta, double main);

// ---------- Path debugging ----------
void get_path();
void get_path_injected();

<<<<<<< HEAD:23382A-Ruigoon/include/drive.hpp
// ---------- Distance sensor drive ----------
void drive_until_distance(
    int target_mm,
    DriveDir direction,
    DistSensor sensorChoice,
    int speed = 110,
    bool slowDown = false,
    int slowWindow_mm = 100,
    int minSpeed = 40,
    int gentlePushSpeed = 15,
    int gentlePushMs = 150
);

// ---------- Loader drive ----------
void loaderdrive(int loadSpeed, int loadtime, BallMode mode);
=======
// Distance sensor drive function
void drive_until_distance(
    int target_mm,
    drive_directions direction,
    DistSensor sensorChoice,
    int speed = 110,
    bool slowDown = false,          // <-- NEW: turn slowdown on/off
    int slowWindow_mm = 250,       // start slowing when within this many mm of target
    int minSpeed = 40,             // lowest drive speed near target
    int gentlePushSpeed = 0,
    int gentlePushMs = 0
);

void loaderdrive(int loadSpeed, int loadtime, BallMode mode);
>>>>>>> 63affee2577a415e2a6579772f37df6b486fac46:include/drive.hpp
