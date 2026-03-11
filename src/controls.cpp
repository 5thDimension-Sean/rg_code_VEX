#include "controls.hpp"  // IWYU pragma: keep
#include <functional>  // IWYU pragma: keep
#include <string>  // IWYU pragma: keep
#include <vector>  // IWYU pragma: keep
#include "EZ-Template/piston.hpp"
#include "EZ-Template/util.hpp"  // IWYU pragma: keep
#include "main.h"   // IWYU pragma: keep
#include "pros/abstract_motor.hpp"  // IWYU pragma: keep
#include "pros/adi.hpp"  // IWYU pragma: keep
#include "pros/device.hpp"  // IWYU pragma: keep
#include "pros/misc.h"  // IWYU pragma: keep
#include "pros/motors.h"  // IWYU pragma: keep
#include "pros/motors.hpp"  // IWYU pragma: keep
#include "pros/optical.hpp"  // IWYU pragma: keep
#include "pros/rtos.hpp"  // IWYU pragma: keep
#include "subsystems.hpp"  // IWYU pragma: keep
#include "drive.hpp"  // IWYU pragma: keep

int vltg_intake = 0;
bool jam_toggle = true;
bool jammed = false;
bool weakwing = false;

#pragma region motors

void set_rollers(int speed1, int speed2, int speed3) {
    motor_intake1.move_velocity(speed1);
    motor_intake2.move_velocity(speed2);
    motor_intake3.move_velocity(speed3);
}

void set_rollers(int speed1, int speed2) {
    motor_intake1.move_velocity(speed1);
    motor_intake2.move_velocity(speed1);
    motor_intake3.move_velocity(speed2);
} 

void set_rollers(int speed) {
    motor_intake1.move_velocity(speed);
    motor_intake2.move_velocity(speed);
    motor_intake3.move_velocity(speed);
}



void set_rollers(RollerStates state) {
    switch (state) {
        case INTAKE:
            set_rollers(600, 600, -213);
            set_piston(scorer_p, false);
            break;
        case OUTTAKE:
            set_rollers(-354, -283);
            break;
        case SCORE:
            set_rollers(600);
            set_piston(scorer_p, false);
            break;
        case OP_SCORE:
            set_piston(left_wing, true);
            set_piston(right_wing, true);
            set_rollers(600);
            set_piston(scorer_p, false);
            break;
        case SCORE_MID:
            set_piston(scorer_p, true);
            wait(150);
            set_rollers(425, -450);
            break;
        case STOP:
            set_rollers(0);
            break;
        case UNJAM:
            set_rollers(20,-600,-600);
            break;
        case SCORE_MID_SLOW:
            set_piston(scorer_p, true);
            wait(50);
            set_rollers(200, -225);
            break;
        case LOW_GOAL:
            set_rollers(-350, -100,-100);
            break;
    }
}

#pragma endregion

#pragma region pistons 

void set_piston(ez::Piston& piston, bool state) {
    piston.set(state);
}

#pragma endregion

//distance sensor op function
// Add this helper at top of file (or near your drive_until_distance)
static inline int clampi(int v, int lo, int hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}
