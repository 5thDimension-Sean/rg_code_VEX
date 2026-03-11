#pragma once

#include "EZ-Template/api.hpp"  // IWYU pragma: keep
#include "api.h"    // IWYU pragma: keep
#include "EZ-Template/piston.hpp" // for ez::Piston

// declaring global variables
enum MatchStates {DISABLED = 0, AUTO = 1, DRIVER = 2};
inline MatchStates matchState = DISABLED;
enum Alliances {BLUE = 0, NONE = 1, RED = 2};
inline Alliances allianceColor = Alliances::NONE; // for now
extern bool weakwing;
enum RollerStates {INTAKE = 0, OUTTAKE = 1, SCORE = 2, SCORE_MID = 3, STOP = 4, UNJAM = 5,SCORE_MID_SLOW=6,OP_SCORE=7,LOW_GOAL=8};




void intake_t();

void set_motor(pros::Motor& motor, int vltg);

void set_rollers(int speed1, int speed2, int speed3);
void set_rollers(int speed1, int speed2);
void set_rollers(int speed);
void set_rollers(RollerStates state);

void control_rollers();

void set_piston(ez::Piston& piston, bool state);
void control_piston_toggle(ez::Piston& piston, pros::controller_digital_e_t button);
void control_piston_hold(ez::Piston& piston, pros::controller_digital_e_t button);
