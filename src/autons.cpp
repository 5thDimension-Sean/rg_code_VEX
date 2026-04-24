#include <cstdint>
#include <cmath>
#include "EZ-Template/drive/drive.hpp"
#include "EZ-Template/util.hpp"
#include "controls.hpp"
#include "main.h"
#include <type_traits>
#include <vector>
#include <cstdlib>
#include <string>
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "pros/screen.h"
#include "subsystems.hpp"
#include "drive.hpp"
#include "odom_reset.hpp"

#include "particle_filter_mcl.hpp"

// External reference to autonomous stopwatch from main.cpp
extern uint32_t auto_start_time;

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

///
// Constants
///

void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(14, 0.0, 20);
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(80_ms, 2_in, 200_ms, 4_in, 400_ms, 400_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(4_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

void doNothing() {

}




#pragma region Examples

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

#pragma endregion








#pragma region 15 sec 


void threeplus3left(bool usedistance) {
  set_rollers(INTAKE);
  chassis.drive_angle_set(-90_deg); 

  // chassis.pid_drive_set(20_in, 127, true);
  // chassis.pid_wait_quick_chain();
  
  driveTowardsLoader2(407);

  chassis.pid_turn_set(-180_deg, 100,true);
  set_rollers(INTAKE);
  set_piston(loader_p, true);
  chassis.pid_wait_quick_chain();

  loaderdrive(70,700,BallMode::ALL,false);


  chassis.pid_turn_set(-180_deg, 127,true);
  chassis.pid_wait_quick();

  chassis.pid_drive_set(-16_in, 127, true);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(STOP);

  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-180_deg, 127,true);
  chassis.pid_wait();
  chassis.drive_set(-30, -30); 
  // Wait until the drive stalls (hit the goal)
  int timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 15 && timeout < 1000) {
      pros::delay(10);
      timeout += 10;
  }
  set_rollers(SCORE);
  pros::delay(300);

  chassis.pid_turn_set(-180_deg, 127,true);
  chassis.pid_wait_quick_chain();

  if (usedistance){
    chassis.pid_drive_set(14_in, 100, true);
    set_piston(loader_p,false);
    chassis.pid_wait_quick_chain();

    set_rollers(INTAKE);

    driveTowardsLoader(280);

    chassis.pid_turn_set(-180_deg, TURN_SPEED,true);
    chassis.pid_wait();

    float front_raw = front_distance.get_distance();
    float right_raw  = right_distance.get_distance();

    float x = -70.0 + ((front_raw / 25.4) + 7.25);
    float y = 70.0 - ((right_raw / 25.4) + 4);

    int targetx = -23;
    int targety = 23;

    /*
(-20,20)      
           dy
    _________________
    |              ／
    |           ／
dx  |        ／
    |     ／
    |  ／
    ／     
              ~(-46,46)

    */

    float dx = abs(x)-abs(targetx);
    float dy = abs(y)-abs(targety);

    float thetaturn = atan2(dy, dx) * 180.0 / M_PI;
    //* 180/pi do convert back to degrees
  
    float distForward = sqrt((dx * dx) + (dy * dy));

    chassis.pid_turn_set(thetaturn, 70,true);
    wait(CHAIN);

    chassis.pid_drive_set(distForward, 70,true);
    wait(CHAIN);

    set_piston(loader_p,true);

    std::string line1 = "x:" + std::to_string((int)x) + " y:" + std::to_string((int)y);
    std::string line2 = "turn:" + std::to_string((int)thetaturn) + " dist:" + std::to_string((int)distForward);
    pros::screen::print(pros::E_TEXT_LARGE, 0, line1.c_str());
    pros::screen::print(pros::E_TEXT_LARGE, 1, line2.c_str());
      
    chassis.pid_turn_set(-135_deg, TURN_SPEED,true);
    chassis.pid_wait_quick_chain();

    chassis.pid_drive_set(-9_in, 70, false);
    chassis.pid_wait_quick_chain();
    

  } else{
    chassis.pid_drive_set(11_in, 127, true);
    set_piston(loader_p,false);
    chassis.pid_wait();
    set_rollers(INTAKE);

    chassis.pid_turn_set(45_deg, 100,true);
    chassis.pid_wait_quick_chain();

    // chassis.pid_drive_constants_set(10, 0.0, 20);
    // chassis.pid_drive_exit_condition_set(80_ms, 3_in, 200_ms, 5_in, 300_ms, 300_ms);
    chassis.pid_drive_chain_constant_set(4_in);
    chassis.pid_drive_set(26_in, 100, true);
    chassis.pid_wait_quick_chain();
    set_piston(loader_p,true);
  
    chassis.pid_turn_set(-135_deg, 100,true);
    chassis.pid_wait_quick_chain();

    chassis.pid_drive_set(-8_in, 80, true);
    set_rollers(OUTTAKE);
    wait(250);
    set_rollers(STOP);

    // Wait until the drive stalls (hit the goal) 
    timeout = 0;
    while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1000) {
        pros::delay(10);
        timeout += 10;
    }
    chassis.drive_set(0, 0);
    set_piston(scorer_p, true);

  }

  chassis.drive_set(10,10);
  wait(50);
  chassis.drive_set(-25,-25);

  set_piston(scorer_p, true);
  set_rollers(SCORE_MID);
  pros::delay(900);

  chassis.drive_set(0,0);

  set_piston(loader_p,false);

  chassis.pid_drive_exit_condition_set(80_ms, 2_in, 200_ms, 4_in, 400_ms, 400_ms);
  chassis.pid_drive_chain_constant_set(3_in);


  chassis.pid_drive_set(25_in, 100, true);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain();
  set_piston(right_wing,true);
  chassis.pid_turn_set(180_deg, 127,true);
  chassis.pid_wait_quick_chain();
  set_piston(right_wing,false);

  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);

  default_constants();

  if(weakwing) {
    // chassis.pid_drive_set(-17_in, WEAKWINGSPEED, false);
    // chassis.pid_wait_quick_chain();
  } else {
    chassis.pid_drive_set(-17_in, 127, false);
    chassis.pid_wait_quick_chain();
    
    chassis.drive_set(127,-30);
    wait(1000);
  }


  
  set_piston(loader_p,false);
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);


}

void threeplus3right(bool usedistance) {
  set_rollers(INTAKE);
  chassis.drive_angle_set(90_deg); 

  // chassis.pid_drive_set(19_in, 110, true);
  // chassis.pid_wait_quick_chain();
  
  driveTowardsLoader(410);

  chassis.pid_turn_set(180_deg, 60);
  set_rollers(INTAKE);
  set_piston(loader_p, true);
  chassis.pid_wait();


  chassis.drive_set(40, 40); 
  pros::delay(800);
  chassis.drive_set(0, 0);

  // set_rollers(STOP);


  chassis.pid_turn_set(180_deg, 127);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-22_in, 80, true);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(180_deg, 127,false);
  chassis.pid_wait_quick_chain();

  chassis.drive_set(-50, -50); 
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(1000);

  set_piston(loader_p,false);


  chassis.pid_turn_set(180_deg, 127,false);
  chassis.pid_wait_quick_chain();

  if(usedistance) {
    chassis.pid_drive_set(10_in, 127, true);
    chassis.pid_wait_quick_chain();

    set_rollers(INTAKE);

    driveTowardsLoader(360);
    
    chassis.pid_turn_set(180_deg, 127,false);
    chassis.pid_wait();



    float front_raw = front_distance.get_distance();
    float left_raw  = left_distance.get_distance();

    float x = -70.0 + ((front_raw / 25.4) + 7.25);
    float y = -70.0 + ((left_raw / 25.4) + 4);

    int targetx = -20;
    int targety = -20;

    /*
(-20,-20)      
           dy
    _________________
   ＼               |
     ＼             |
       ＼           |  dx
         ＼         |
           ＼       |
             ＼     |
               ＼   |
                 ＼ |
                   ＼
              ~(-46,-46)

    */

    float dx = abs(x)-abs(targetx);
    float dy = abs(y)-abs(targety);

    float thetaturn = atan2(dy, dx) * 180.0 / M_PI;
    //* 180/pi do convert back to degrees
  
    float distForward = sqrt((dx * dx) + (dy * dy));

    chassis.pid_turn_set(thetaturn-90, 70,true);
    wait();

    chassis.pid_drive_set(distForward, 70,true);
    wait(CHAIN);

    std::string line1 = "x:" + std::to_string((int)x) + " y:" + std::to_string((int)y);
    std::string line2 = "turn:" + std::to_string((int)thetaturn) + " dist:" + std::to_string((int)distForward);
    pros::screen::print(pros::E_TEXT_LARGE, 0, line1.c_str());
    pros::screen::print(pros::E_TEXT_LARGE, 1, line2.c_str());
      
    chassis.pid_turn_set(-45_deg, TURN_SPEED,true);
    chassis.pid_wait_quick_chain();

    chassis.pid_drive_set(7_in, 70, false);
    chassis.pid_wait_quick_chain();
    
        
  } else {
    chassis.pid_drive_set(12_in, 100, true);
    chassis.pid_wait_quick_chain();


    chassis.pid_turn_set(-45_deg, TURN_SPEED,true);
    chassis.pid_wait_quick_chain();
    set_rollers(INTAKE);


    chassis.pid_drive_set(39_in, 80, true);
    chassis.pid_wait_until(30_in);


    chassis.pid_drive_set(9_in, 70, false);
    chassis.pid_wait_quick_chain();

  }

  set_rollers(LOW_GOAL);
  pros::delay(1600);


  chassis.pid_drive_set(-24_in, 100, true);
  chassis.pid_wait_quick_chain();
  set_piston(left_wing,true);
  chassis.pid_turn_set(180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  set_piston(left_wing,false);

  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);

  default_constants();

  if(weakwing) {
    chassis.pid_drive_set(-17_in, WEAKWINGSPEED, false);
    chassis.pid_wait_quick_chain();
  } else {
    chassis.pid_drive_set(-17_in, 127, false);
    chassis.pid_wait_quick_chain();

    chassis.drive_set(-30,127);
    wait(1000);
  }

  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  
}


void right6() {
  set_rollers(INTAKE);
  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, 70, 40);
  chassis.pid_wait_quick_chain(); 
  set_piston(loader_p,true);
  // chassis.pid_drive_set(3_in, 127, true);
  // chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(135_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain(); 
  chassis.pid_drive_constants_set(12, 0.0, 20);
  // chassis.pid_drive_exit_condition_set(80_ms, 3_in, 200_ms, 5_in, 300_ms, 300_ms);
  chassis.pid_drive_set(24.5_in, 127, true);
  chassis.pid_wait_quick_chain();
  
  chassis.pid_turn_set(180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(6_in, 80, true);
  chassis.pid_wait_quick_chain();

  chassis.drive_set(50, 50); 
  pros::delay(425);
  chassis.drive_set(0, 0);
  
  chassis.pid_turn_set(180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-20_in, 80, true);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(STOP);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  
  //score
  chassis.drive_set(-50, -50);
  set_rollers(SCORE);
  pros::delay(1050);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(SCORE);
  chassis.pid_turn_exit_condition_set(80_ms, 3_deg, 200_ms, 7_deg, 300_ms, 300_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_turn_constants_set(5.0, 0.0, 20.0, 15.0);  // higher P, no I
  pros::delay(1050);

  set_piston(left_wing,true);
  chassis.pid_turn_set(180_deg, TURN_SPEED,false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(8_in, 80, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(135_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  set_piston(left_wing,false);
  set_piston(loader_p,false);
  chassis.pid_drive_set(-9_in, 80, true);
  chassis.pid_wait_quick_chain();

  default_constants();

  chassis.pid_turn_set(178_deg, 80,true);
  chassis.pid_wait_quick_chain();


  if(weakwing) {
    chassis.pid_drive_set(-10_in, WEAKWINGSPEED, false);
    chassis.pid_wait_quick_chain();
  } else {
    chassis.pid_drive_set(-13_in, 127, false);
    chassis.pid_wait_quick_chain();

    chassis.drive_set(-30,127);
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
    wait(1000);
  }

  // chassis.pid_turn_set(115_deg, 127,false);
  // chassis.pid_wait_quick_chain();

  set_piston(loader_p,false);
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);

}

void left6() {
  set_rollers(INTAKE);
  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, 70, 40);
  chassis.pid_wait_quick_chain();
  set_piston(loader_p,true);
  // chassis.pid_drive_set(2_in, 127, true);
  // chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-135_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(18.5_in, 127, true);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(10_in, 80, true);
  chassis.pid_wait_quick_chain();

  chassis.drive_set(50, 50); 
  pros::delay(500);
  chassis.drive_set(0, 0);

  chassis.pid_turn_set(-180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  
  chassis.pid_drive_set(-20_in, 80, true);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(STOP);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  
  //score
  chassis.drive_set(-50, -50); 
  set_rollers(SCORE);
  pros::delay(1050);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(1050);


  // chassis.pid_drive_set(8_in, 100, true);
  // chassis.pid_wait_quick_chain();
  // chassis.pid_drive_set(-8_in, 127, true);
  // chassis.pid_wait_quick_chain();

  set_piston(right_wing,true);
  chassis.pid_drive_set(9_in, 80, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-135_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  set_piston(right_wing,false);
  set_piston(loader_p,false);
  chassis.pid_drive_set(-11_in, 80, true);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(180_deg, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();

  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);

  if(weakwing) {
    chassis.pid_drive_set(-10_in, WEAKWINGSPEED, false);
    chassis.pid_wait_quick_chain();
  } else {
    chassis.pid_drive_set(-13_in, 127, false);
    chassis.pid_wait_quick_chain();

    chassis.drive_set(127,-30);
    wait(1000);
  }
  // chassis.pid_turn_set(115_deg, 127,false);
  // chassis.pid_wait_quick_chain();

  set_piston(loader_p,false);
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);

}

void sawp2() {

  int LOADSPEED = 60;

  chassis.drive_angle_set(180); //set to 180 at start
  imu.set_heading(180);

  set_rollers(INTAKE);
  
  if(matchState==AUTO) {
    set_piston(loader_p,false);
    set_piston(scorer_p,false);
    set_piston(park_p,false);
  }

  //drive to loader
  chassis.pid_drive_set(20_in, 110, true);
  chassis.pid_wait_quick_chain();
  
  // driveTowardsLoader(405);



  //turn towards match loader
  chassis.pid_turn_constants_set(5.0, 0.0, 20.0, 15.0);  // higher P, no I
  chassis.pid_turn_set(270,90,true);
  set_piston(loader_p,true);
  chassis.pid_wait();

  //drive into matchloader
  set_rollers(INTAKE);

  
  chassis.drive_set(40, 40); 
  pros::delay(800);
  chassis.drive_set(0, 0);

  set_piston(loader_p,false);


  //go to goal
  chassis.pid_turn_set(270_deg, 127,false);
  chassis.pid_wait_quick();
  chassis.pid_drive_set(-25_in, 127, true);

  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(STOP);
  
  // Wait until the drive stalls (hit the goal)
  int timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1000) {
      pros::delay(10);
      timeout += 10;
  }

  chassis.pid_turn_set(270_deg, 127,false);
  chassis.pid_wait_quick();
  chassis.drive_set(-50, -50);
  set_rollers(SCORE);
  wait(500);
  chassis.drive_set(0, 0); 
  set_piston(loader_p, false);

  chassis.pid_turn_set(270,127,true);
  chassis.pid_wait_quick();



  //get right 3 stack ===========
  default_constants();
  chassis.pid_drive_exit_condition_set(80_ms, 3_in, 200_ms, 5_in, 300_ms, 300_ms);
  chassis.pid_drive_chain_constant_set(5_in);
  chassis.pid_turn_exit_condition_set(80_ms, 3_deg, 200_ms, 7_deg, 300_ms, 300_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_turn_constants_set(5.0, 0.0, 20.0, 15.0);  // higher P, no I

  //go out of goal
  chassis.pid_drive_set(4,127,true);
  chassis.pid_wait_quick_chain();

  //turn towards stack
  chassis.pid_turn_set(30,90,true);
  chassis.pid_wait_quick_chain();

  //go to stack
  chassis.pid_drive_set(19,127,true);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain();
  set_piston(loader_p, true);

  //turn to left stack
  chassis.pid_turn_set(0,100,true);
  chassis.pid_wait_quick_chain();

  //go to left 3 stack
  chassis.pid_drive_set(34,127,true);
  set_piston(loader_p, false);
  chassis.pid_wait_quick_chain();


  set_piston(loader_p,true);


  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 200_ms, 300_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 200_ms, 300_ms);

  //swing infront of goal
  chassis.pid_turn_set(-60,90,true);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(10,127,true);
  chassis.pid_wait_quick_chain();
  set_piston(loader_p, false);

  chassis.pid_turn_set(0,90,true);
  chassis.pid_wait();

  driveTowardsLoader(403,front_distance,true,true,70);

  //turn into goal
  chassis.pid_turn_set(270,90,true);
  chassis.pid_wait_quick_chain();

  set_piston(loader_p,true);

  set_rollers(INTAKE);

  //score
  chassis.pid_drive_set(-11_in, 127, true);
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(STOP);

  // Wait until the drive stalls (hit the goal)
  timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1000) {
      pros::delay(10);
      timeout += 10;
  }
  chassis.drive_set(0, 0);

  chassis.pid_turn_set(270_deg, 127,false);
  chassis.pid_wait_quick();
  chassis.drive_set(-50, -50);
  set_rollers(SCORE);
  pros::delay(400);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(SCORE);
  pros::delay(400);
  chassis.drive_set(0, 0); 
  set_piston(loader_p, true);


  chassis.pid_turn_set(270_deg, 127,false);
  chassis.pid_wait_quick();
  chassis.pid_drive_set(14,127,true);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(270,100,false);
  set_piston(loader_p,true);
  chassis.pid_wait();

  //drive into matchloader
  set_rollers(INTAKE);

  
  chassis.drive_set(40, 40); 
  pros::delay(650);
  chassis.drive_set(0, 0);
  
  set_piston(loader_p,false);


  chassis.pid_turn_set(270_deg, 127,false);
  chassis.pid_wait_quick();

  driveTowardsLoader(430,front_distance,true,false);

  chassis.pid_turn_set(-45,100,true);
  chassis.pid_wait_quick_chain();
  set_piston(loader_p,true);
  chassis.pid_drive_set(-55,127,true);
  set_rollers(OUTTAKE);
  pros::delay(250);
  set_rollers(STOP);
  
  // Wait until the drive stalls (hit the goal)
  timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1000) {
      pros::delay(10);
      timeout += 10;
  }
  chassis.drive_set(0, 0);

  set_piston(scorer_p,true);
  wait(150);
  set_rollers(SCORE_MID);

  std::string timeleft = std::to_string(pros::millis() - auto_start_time);
  if((pros::millis() - auto_start_time) > 14000) {
    pros::screen::print(pros::E_TEXT_LARGE, 2, "no time");
    pros::screen::print(pros::E_TEXT_LARGE, 4, timeleft.c_str());
  }

  while((pros::millis() - auto_start_time) < 14000) {
    pros::delay(10);
  }

  chassis.pid_drive_set(2,127,false);
  chassis.pid_wait_quick_chain();
  set_piston(scorer_p,false);
  chassis.pid_drive_set(-3,127,false);
  chassis.pid_wait_quick();
  set_piston(loader_p,false);
  set_rollers(STOP);


}

void sawp() {

  int LOADSPEED = 60;

  chassis.drive_angle_set(180); //set to 180 at start
  imu.set_heading(180);

  set_rollers(INTAKE);
  
  if(matchState==AUTO) {
    set_piston(loader_p,false);
    set_piston(scorer_p,false);
    set_piston(park_p,false);
  }

  //drive to loader
  chassis.pid_drive_set(20_in, 100, true);
  chassis.pid_wait_quick_chain();

  //turn towards match loader
  chassis.pid_turn_set(270,90,true);
  set_piston(loader_p,true);
  chassis.pid_wait_quick_chain();

  //drive into matchloader
  set_rollers(INTAKE);

  loaderdrive(70,400,BallMode::ALL,false);

  //go to goal
  chassis.pid_turn_set(270, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-18_in, 80, true);
  chassis.pid_wait_quick_chain();

  set_rollers(SCORE);
  //score
  chassis.drive_set(-50, -50);
  set_rollers(SCORE);
  wait(700);
  chassis.drive_set(0, 0); 
  set_piston(loader_p, false);


  //get right 3 stack ===========
  default_constants();
  chassis.pid_drive_exit_condition_set(90_ms, 3_in, 200_ms, 5_in, 300_ms, 300_ms);
  chassis.pid_drive_chain_constant_set(6_in);        // UP from 5_in
  chassis.pid_drive_constants_set(13, 0.0, 20);      // UP from 10
  chassis.pid_heading_constants_set(9.0, 0.0, 20.0); // UP from 6.0
  chassis.pid_turn_exit_condition_set(80_ms, 3_deg, 200_ms, 7_deg, 300_ms, 300_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_turn_constants_set(4.0, 0.05, 20.0, 15.0); // match default_constants

  //go out of goal
  chassis.pid_drive_set(4_in,127,false);
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(SCORE);
  chassis.pid_wait_quick_chain();

  //turn towards stack
  chassis.pid_turn_set(32,127,true);
  chassis.pid_wait_quick_chain();

  //go to stack
  chassis.pid_drive_set(19_in,127,false);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain();
  set_piston(loader_p, true);

  //turn to left stack
  chassis.pid_turn_set(-3,127,true);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 200_ms, 300_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 200_ms, 300_ms);
  chassis.pid_drive_chain_constant_set(6_in);        // UP from 4_in


  //go to left 3 stack
  chassis.pid_drive_set(27_in,110,true);
  set_piston(loader_p, false);
  chassis.pid_wait_quick_chain();

  set_piston(loader_p,true);

  chassis.pid_turn_set(-40,110,true);
  chassis.pid_wait_quick_chain();
  set_piston(loader_p,true);

  chassis.pid_drive_set(-9_in,127,true);
  set_rollers(OUTTAKE);
  wait(200);
  set_rollers(STOP);
  wait(CHAIN);

  chassis.drive_set(-25, -25);
  
  // Wait until the drive stalls (hit the goal)
  int timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 20 && timeout < 600) { // DOWN from 1000
      pros::delay(10);
      timeout += 10;
  }

  set_piston(scorer_p,true);

  //score mid goal
  chassis.drive_set(127, 127);
  wait(90);
  set_rollers(250, -450);
  chassis.drive_set(-30, -30);
  set_piston(scorer_p, true);

  wait(200);
  chassis.drive_set(0, 0);
  set_piston(loader_p, false);

  //go to left long goal
  chassis.pid_turn_set(-45,127,true);
  chassis.pid_wait_quick_chain();
  
  chassis.pid_drive_constants_set(13, 0.0, 20);                // UP from 17 (was inconsistently high)
  chassis.pid_drive_exit_condition_set(80_ms, 2_in, 180_ms, 3.5_in, 300_ms, 300_ms); // loosened
  chassis.pid_heading_constants_set(9.0, 0.0, 20.0);

  chassis.pid_drive_set(33_in, 100, true);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain(); // CHANGmED from pid_wait()

  //turn into goal
  chassis.pid_turn_set(270,100,true);
  chassis.pid_wait_quick_chain();

  set_piston(loader_p,true);

  set_rollers(INTAKE);

  chassis.pid_drive_set(6,127,false);
  chassis.pid_wait_quick_chain();

  loaderdrive(60,500,BallMode::ALL,false);

  set_piston(loader_p,false);

  //go to goal
  chassis.pid_turn_set(270, TURN_SPEED,true);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-18_in, 80, true);
  chassis.pid_wait_quick_chain();

  set_rollers(SCORE);

  set_piston(loader_p, true);

  //score
  chassis.drive_set(-50, -50);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(SCORE);

  while((pros::millis() - auto_start_time) < 15000) {
    pros::delay(10);
    if((pros::millis() - auto_start_time)>14000){
      set_piston(loader_p, false);
    }
  }
  set_rollers(STOP);
  std::string timeleft = std::to_string(pros::millis() - auto_start_time);
  pros::screen::print(pros::E_TEXT_SMALL, 6, "final time");
  pros::screen::print(pros::E_TEXT_LARGE, 7, timeleft.c_str());
  
  // std::string timeleft = std::to_string(pros::millis() - auto_start_time);
  // if((pros::millis() - auto_start_time) > 14800) {
  //   pros::screen::print(pros::E_TEXT_LARGE, 2, "no time to move forward");
  //   pros::screen::print(pros::E_TEXT_LARGE, 4, timeleft.c_str());
  // }
  // else{
  //  
  // }

  // chassis.drive_set(127, 127); 
  

  // wait(200);
  // chassis.drive_set(0, 0);

  loadercolor.set_led_pwm(0); 

}

void nudge(int distance) {
  chassis.pid_drive_set(distance,110,false);
  chassis.pid_wait();
}

#pragma endregion


#pragma region Skills 

void skills2() {
  chassis.drive_angle_set(270); //set to 270 at start
  chassis.odom_xy_set(-56,-2);
  imu.set_heading(270);

  mcl_start(-56, -2,&front_distance, &rear_distance, &left_distance, &right_distance);

  set_rollers(INTAKE);
  set_piston(left_wing, false);
  set_piston(right_wing, false);
  set_piston(loader_p,false);
  set_piston(scorer_p,false);
  
  // //get park zone balls
  // set_drive(-30,-30);
  // wait(250);
  // set_drive(127,127);
  // wait(800);
  // set_drive(-80,-80);
  // wait(320);
  // set_drive(0,0);
  // chassis.pid_turn_set(270,127);
  // wait();
  // set_drive(127,127);
  // wait(800);
  // set_drive(-80,-80);
  // wait(320);
  // set_drive(0,0);
  // chassis.pid_turn_set(270,127);
  // wait();
  // set_drive(127,127);
  // wait(800);
  // set_drive(0,0);
  // chassis.pid_turn_set(270,127);
  // wait();
  // set_drive(-80,-80);
  // wait(320);
  // set_drive(0,0);
  // chassis.pid_turn_set(270,127);
  // wait();
  // set_drive(127,127);
  // wait(500);
  
  // drive_until_distance(450,rev,SENSOR_FRONT,127,false);
  // chassis.pid_wait();
  // chassis.pid_turn_set(270,127);
  // wait();

  // mcl_commit();

  // // Debug — print BEFORE reset
  // printf("BEFORE: odom=(%.1f, %.1f) heading=%.1f\n",
  //      chassis.odom_x_get(), chassis.odom_y_get(), chassis.odom_theta_get());
  // printf("FRONT raw=%d mm  RIGHT raw=%d mm\n",
  //      front_distance.get(), right_distance.get());

  // reset_x_front(front_distance);
  // reset_y(left_distance,right_distance);

  // // Debug — print AFTER reset
  // printf("AFTER:  odom=(%.1f, %.1f) heading=%.1f\n",
  //      chassis.odom_x_get(), chassis.odom_y_get(), chassis.odom_theta_get());

  // chassis.pid_odom_boomerang_set({{-29,0,225},rev,127},false);
  // wait();
  
  // chassis.pid_turn_set(225,TURN_SPEED);
  // chassis.pid_wait_quick_chain();
  // chassis.drive_brake_set(pros::E_MOTOR_BRAKE_COAST);

  // chassis.pid_odom_boomerang_set({{-14,12,225},rev,127},false);
  // chassis.pid_wait();
  // chassis.pid_swing_set(RIGHT_SWING, 260, 127, 20);
  // chassis.pid_wait_quick();
  // chassis.pid_swing_set(RIGHT_SWING,280,127,25);
  // chassis.pid_wait_quick();
  // chassis.pid_swing_set(RIGHT_SWING,-45,127,0);
  // chassis.pid_wait_quick_chain();
  

  // chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);

  // mcl_commit();

  
  set_drive(5, DRIVE_SPEED, true);
  set_rollers(INTAKE);
  wait(200);
  wait(CHAIN);
  set_drive(-3, DRIVE_SPEED, true);
  wait(CHAIN);
  set_rollers(STOP);
  set_rollers(INTAKE);
  set_drive(10, 127, true);
  wait(300);
  wait(CHAIN);
  set_drive(-4, DRIVE_SPEED, true);
  set_rollers(STOP);
  wait(CHAIN);
  set_rollers(INTAKE);
  chassis.drive_set(127, 30);
  wait(500);
  set_turn(270);
  wait();
  chassis.drive_set(0, 0);
  wait();
  //Gets blocks from the parking zone(6)
  set_drive(-15, DRIVE_SPEED, true);
  wait();
  set_turn(270);
  wait();
  //resets heading/position
  // Get the distance from the appropriate sensor
  set_position(0, 0, 270);

  float sensorDistance;
  if (matchState == AUTO) {
    if (left_distance.get_distance() < 2000) {
      // If left is out of range, use the right sensor distance
      sensorDistance = right_distance.get_distance();
      // Formula for right sensor: y = TopWall - distance - 5 (front sensor offset)
      float y = 70.0 - ((sensorDistance / 25.4) + 4);
      float x = -70.25 + (front_distance.get_distance() / 25.4) + 7.25;
      float t = imu.get_heading();
      set_position(x, y, 270);
      chassis.odom_xy_set(x,y);

      std::string xyt_text = "XYT(l): " + std::to_string(static_cast<int>(x * 100) / 100.0) + ", " + std::to_string(static_cast<int>(y * 100) / 100.0);
      pros::screen::print(pros::E_TEXT_LARGE, 0, xyt_text.c_str());
    } else {
      // Use the left sensor distance
      sensorDistance = left_distance.get_distance();
      // Formula for left sensor: y = BottomWall + distance
      float y = -70.0 + ((sensorDistance / 25.4)+4);
      float x = -70.25 + (front_distance.get_distance() / 25.4) + 7.25;
      float t = imu.get_heading();
      set_position(x, y, 270);
      chassis.odom_xy_set(x,y);
      std::string xyt_text = "XYT(r): " + std::to_string(static_cast<int>(x * 100) / 100.0) + ", " + std::to_string(static_cast<int>(y * 100) / 100.0);
      pros::screen::print(pros::E_TEXT_LARGE, 0, xyt_text.c_str());
    }
  }
    

  //2nd part to score 7 on middle
  
  //mtp so that it becomes accurate
  set_mtp({-23, 0}, DRIVE_SPEED, ez::rev);
  wait();
  chassis.pid_turn_set(10,100,true);
  wait(CHAIN);
  set_rollers(INTAKE);
  set_drive(26, 70,true);
  wait(CHAIN);
  set_drive(-0.5, 50,true);
  wait(CHAIN);
  set_turn(315);
  wait(CHAIN);
  set_drive(-19, 60,true);
  
  if(matchState == AUTO){
    set_piston(loader_p, true);
  }
  wait();
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_BRAKE);
  set_drive(0.05, 30,true);
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  wait(CHAIN);
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(SCORE_MID);
  wait(500);
  set_rollers(SCORE_MID_SLOW);
  
  //Scores middle goal
  wait(1250);
  set_rollers(OUTTAKE);
  wait(150);
  if(matchState == AUTO){
    set_rollers(SCORE_MID);
  }
  wait(1500);
  if(matchState == AUTO){
    set_rollers(80, -67);
  }
  chassis.pid_turn_set(315,100,true);
  wait(CHAIN);
  set_piston(scorer_p, false);
  wait(200);
  set_drive(0.05, 30,true);
  wait();
  set_drive(-1, 60);
  wait(CHAIN);
  
  


  mcl_stop();
}

void skills() {
  imu.set_heading(270);
  chassis.drive_angle_set(-90_deg); //set to -90 at start
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);

  //start pointing: left of park zone

  //skills start:
  set_piston(right_wing, true);
  set_rollers(INTAKE);

  loadercolor.set_led_pwm(75);

  chassis.pid_drive_set(20_in, 110, true);
  chassis.pid_wait_quick_chain();
  set_piston(left_wing, true);
  
  driveTowardsLoader(410);
  wait(60);

  chassis.pid_turn_set(-180_deg, 60);
  set_rollers(INTAKE);
  set_piston(loader_p, true);
  chassis.pid_wait_quick_chain();
  
  chassis.pid_drive_set(6_in, 60, true);
  chassis.pid_wait_quick_chain();

  // chassis.drive_set(40, 40); 
  // pros::delay(2000);
  // chassis.drive_set(0, 0);
  loaderdrive(70, 2500, BallMode::EMPTY,400);


  chassis.pid_drive_set(-2_in, 127, false);
  chassis.pid_wait_quick_chain();

  /////////////////////////////////////////////////go to top half of the field/second loader
  chassis.pid_turn_set(150_deg, 127);
  chassis.pid_wait_quick_chain();
  set_rollers(STOP);
  chassis.pid_drive_set(-13_in, 127, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(180_deg, 100,true);
  chassis.pid_wait_quick_chain();

  //go across field forward, to other end of left long goal
  chassis.pid_drive_set(-65_in, 127, true);
  wait(550);
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(INTAKE);
  chassis.pid_wait_until(-62_in);
  

  set_piston(loader_p, false);
  set_rollers(INTAKE);
  
  //wall reset
  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  
  chassis.drive_set(-100,-100);
  // Wait until the drive stalls (hit the wall)
  wait(100); //begin moivng
  int timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1000) {
      pros::delay(10);
      timeout += 10;
  }
  chassis.drive_set(0,0);
  chassis.drive_angle_set(90_deg); //set to 90, it wall reseted
  imu.set_heading(90);



  driveTowardsLoader(460,rear_distance,false);
  wait(60);

  chassis.pid_turn_set(0_deg, 50,true);
  chassis.pid_wait();

  /*
  float x = 70.0 - ((rear_distance.get_distance() / 25.4)+4.25);
  float y = 70.0 - ((right_distance.get_distance() / 25.4)+4);
  float t = imu.get_heading();
  if(matchState == AUTO){
    // Conversion from mm to inches: dist / 25.4
    int targetx = 47;
    int targety = 47;
    //trig to solve for angle
    float dx = targetx - x;
    float dy = targety - y;
    float thetaturn = atan2(dx, dy) * (180.0 / M_PI);
    if (thetaturn < 0) thetaturn += 360;
      std::string xyt_text = "XYT: " + std::to_string(static_cast<int>(x * 100) / 100.0) + ", " + std::to_string(static_cast<int>(y * 100) / 100.0);
      std::string angle_text = "Angle: " + std::to_string(static_cast<int>(thetaturn * 100) / 100.0);
      pros::screen::print(pros::E_TEXT_LARGE, 0, xyt_text.c_str());
      pros::screen::print(pros::E_TEXT_LARGE, 1, angle_text.c_str());

    //turn towards target
    set_turn(thetaturn+90, 70);
    wait();
    //pythagorean theorem to get distance
    float distBack = -sqrt(dx * dx + dy * dy);
    //offsets to account for robot dimensions
    set_drive(distBack+4.5, DRIVE_SPEED);
    wait();
  }
  */

  //////////////////////////////////////////////////////first score
  chassis.pid_drive_set(-17_in, 70, true);
  
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(STOP);

  // Wait until the drive stalls (hit the goal)
  timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1000) {
      pros::delay(10);
      timeout += 10;
  }

  chassis.drive_set(0, 0);

  set_piston(loader_p, true);
  alignToGoal(true,0);

  chassis.drive_set(-40, -40);
  set_rollers(SCORE);
  pros::delay(750);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(SCORE);
  pros::delay(750);

  chassis.drive_set(0, 0);
  
  chassis.pid_turn_set(0_deg, 127);
  chassis.pid_wait();

  //////////////////////////////////////other side matchloader/ second matchloader
  set_piston(loader_p, true);
  chassis.pid_drive_set(17_in, 60, true);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, 127,false);
  chassis.pid_wait();

  // chassis.drive_set(40,40); 
  // pros::delay(1500);
  loaderdrive(70, 2500, BallMode::EMPTY);

  //////////////////////////////////score the second match loader's balls
  chassis.pid_turn_set(3_deg, 127,true);
  chassis.pid_wait();
  chassis.pid_drive_set(-22_in, 70, true);
  
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(STOP);

  // Wait until the drive stalls (hit the goal)
  timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1500) {
      pros::delay(10);
      timeout += 10;
  }

  alignToGoal(true,0);

  chassis.drive_set(-30, -30);
  set_rollers(SCORE);
  pros::delay(950);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(SCORE);
  pros::delay(1000);
  chassis.drive_set(0, 0);
  set_piston(loader_p, false);


  
  ///////////////////////////////////////////go across field for third loader

  //leave goal
  chassis.pid_turn_set(0_deg, 127);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(6_in, 127, true);
  chassis.pid_wait_quick_chain();


  chassis.pid_turn_set(87_deg, 90,true);
  chassis.pid_wait_quick_chain();

  //drive across
  chassis.pid_drive_set(75_in, 127, true);
  chassis.pid_wait_until(65);

  chassis.pid_turn_set(90_deg, 100,false);
  chassis.pid_wait();
  
  driveTowardsLoader(435);
  wait(100);

  ///////////////////////////////////////////third loader
  chassis.pid_turn_set(0_deg, 60);
  set_rollers(INTAKE);
  chassis.pid_wait();
  set_piston(loader_p, true);
  chassis.pid_drive_set(6_in, 60, true);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0,127,true);
  chassis.pid_wait();

  loaderdrive(70, 2500, BallMode::EMPTY);

  // chassis.drive_set(30, 30); 
  // pros::delay(1600);
  // chassis.drive_set(0, 0);

  chassis.pid_drive_set(-2_in, 127, false);
  chassis.pid_wait_quick_chain();

  // chassis.pid_turn_set(90_deg, TURN_SPEED);
  // chassis.pid_wait();

  // chassis.pid_drive_set(10_in, 70, true);
  // chassis.pid_wait(); 

  

  ///////////////////////////////go across field back to starting side, right long goal

  chassis.pid_turn_set(-30_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  
  set_rollers(STOP);

  chassis.pid_drive_set(-22_in, 127, true);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  
  chassis.pid_drive_set(-56_in, 127, true);
  chassis.pid_wait_until(-51);

  set_rollers(INTAKE);
  set_piston(loader_p, false);


  /*
  // float x3 = -70.0 + ((rear_distance.get_distance() / 25.4) + 4.25);
  // float y3 = -70.0 + ((right_distance.get_distance() / 25.4) + 4);
  // float t3 = imu.get_heading();

  // //fix this third quadrant.
  // if(matchState == AUTO){
  //   // Set current position in the 3rd quadrant
    
  //   // Target points are now negative
  //   int targetx = -47;
  //   int targety = -47;

  //   // Trig to solve for angle (using atan)
  //   float dx = targetx - x3;
  //   float dy = targety - y3;
    
  //   // In Q3, to face "out" toward the target while reversing, 
  //   float thetaturn = atan2(dx, dy) * (180.0 / M_PI) ;
  //   if (thetaturn < 0) thetaturn += 360;

  //   // Display angle on screen
  //   std::string angle_text = "Angle: " + std::to_string(static_cast<int>(thetaturn * 100) / 100.0);
  //   pros::screen::print(pros::E_TEXT_LARGE, 1, angle_text.c_str());
  //   wait(200);

  //   // Turn towards target angle
  //   set_turn(thetaturn+90, 60);
  //   wait();

  //   // Pythagorean theorem to get distance
  //   float distBack = -sqrt(dx * dx + dy * dy);
    
  //   // Drive backwards to the goal
  //   set_drive(distBack, DRIVE_SPEED);
  //   wait();
  // }
  */

  //wall reset
  chassis.pid_turn_set(-90_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.drive_set(-100,-100);
  // Wait until the drive stalls (hit the wall)
  wait(100); //begin moivng
  timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1500) {
      pros::delay(10);
      timeout += 10;
  }  
  chassis.drive_set(0,0);

  imu.set_heading(270);
  chassis.drive_angle_set(-90_deg); //set to -90, it wall reseted

  driveTowardsLoader(460,rear_distance,false);
  wait(60);

  chassis.pid_turn_set(180_deg, 50,true);
  chassis.pid_wait();

  ////////////////////////////////////////score third match loader's balls
  set_piston(loader_p, true);

  chassis.pid_drive_set(-17_in, 70, true);
  
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(STOP);

  // Wait until the drive stalls (hit the goal)
  timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1500) {
      pros::delay(10);
      timeout += 10;
  }

  chassis.drive_set(0, 0);

  alignToGoal(true,180);
  
  chassis.drive_set(-30, -30); 
  set_rollers(SCORE);
  pros::delay(650);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(SCORE);
  pros::delay(900);

  chassis.drive_set(0, 0);

  //////////////////////////////////////last match loader/fourth match loader
  set_piston(loader_p, true);
  chassis.pid_turn_set(180_deg, 127,true);
  wait();
  chassis.pid_drive_set(16_in, 60, true);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(180_deg, 127,true);
  chassis.pid_wait();

  // chassis.drive_set(50, 50); 
  // pros::delay(2000);
  loaderdrive(70, 2500, BallMode::EMPTY);


  //////////////////////////////////last score
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-23_in, 70, true);
  
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(STOP);

  // Wait until the drive stalls (hit the goal)
  timeout = 0;
  while (abs(chassis.drive_velocity_left()) + abs(chassis.drive_velocity_right()) > 10 && timeout < 1500) {
      pros::delay(10);
      timeout += 10;
  }


  alignToGoal(true,180);
  
  chassis.drive_set(-30, -30);
  set_rollers(SCORE);
  pros::delay(950);
  set_rollers(OUTTAKE);
  pros::delay(150);
  set_rollers(SCORE);
  pros::delay(1500);
  chassis.drive_set(0, 0); 

  set_piston(right_wing, false);

  set_piston(loader_p, false);

  ///////////////////////////go park
  chassis.pid_drive_set(8_in, 127, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-130_deg, 127);
  chassis.pid_wait_quick_chain();
  set_rollers(INTAKE);
  chassis.pid_drive_set(20_in, 127, true);
  chassis.pid_wait_quick_chain();

  chassis.drive_set(127,127);
  while(left_distance.get_distance()>100) {
    pros::delay(10);
  }
  
  chassis.drive_set(0,0);
  
  parkcolor.set_led_pwm(50);


  chassis.drive_set(80,90);

  while(parkcolor.get_hue() < 5 || parkcolor.get_hue() > 20) {
    pros::delay(10);
  }
  
  wait(100);
  
  chassis.drive_set(0,0);

  wait(60);


  chassis.pid_turn_set(-87_deg, 127,false);
  chassis.pid_wait_quick_chain();


  chassis.drive_set(-50,-50);
  pros::delay(250);
  chassis.drive_set(0,0);
  
  chassis.pid_turn_set(-90_deg, 90,true);
  chassis.pid_wait();

  wait(1000);


  parkcolor.set_led_pwm(0);
  loadercolor.set_led_pwm(0);
  set_piston(loader_p, false);



}

#pragma endregion





#pragma region Test 

void mcltest() {
  chassis.drive_angle_set(270); //set to 270 at start
  chassis.odom_xy_set(-24, 24);
  imu.set_heading(270);

  mcl_start(-24, 24,&front_distance, &rear_distance, &left_distance, &right_distance);


  chassis.pid_odom_boomerang_set({24,24,270,rev,127},false);
  wait();
  mcl_commit();
  mcl_print_status();
  chassis.pid_turn_set(0,127);
  wait();
  chassis.pid_odom_boomerang_set({24,-24,0,rev,127},false);
  wait();
  mcl_commit();
  mcl_print_status();
  chassis.pid_turn_set(90,127);
  wait();
  chassis.pid_odom_boomerang_set({-24,-24,90,rev,127},false);
  wait();
  mcl_commit();
  mcl_print_status();
  chassis.pid_turn_set(180,127);
  wait();
  chassis.pid_odom_boomerang_set({-24,24,180,rev,127},false);
  wait();
  mcl_commit();
  mcl_print_status();

}

void loader() { //loader color sensor test
  set_piston(loader_p,true);
  set_rollers(INTAKE);
  
  //default to red alliance
  
  loaderdrive(50, 2500, BallMode::EMPTY);

  set_rollers(STOP);
  set_piston(loader_p,false);

}

void alignment() { //alignment test
  imu.set_heading(180);
  chassis.drive_angle_set(180); //set to 180 at start

  double before = imu.get_heading();
  chassis.drive_set(127, -127);
  pros::delay(500);
  chassis.drive_set(0, 0);
  double after = imu.get_heading();
  pros::screen::print(pros::E_TEXT_SMALL, 3, "before:%.1f after:%.1f", before, after);

  while (true) {
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
      alignToGoal(true,180);

      break;
    }
  }

}

void colorsort() {
  while (true) {
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      set_rollers(600,-600,-213);
    } else {
      set_rollers(STOP);
    }
  }
}

#pragma endregion


// void Redright() { //Redright1qiqiuzhanling
//   set_piston(left_wing,true);      // wings up
//   set_piston(right_wing,true);
//   set_rollers(INTAKE);     // intake
//   chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, 70, 40, true);     // 第一个弧线吃球
//   chassis.pid_wait_quick_chain();     // 快速响应
//   pros::delay(200);     // 等待200毫秒
//   set_piston(loader_p,true);     // match loader down
//   chassis.pid_drive_set(0.5_in, 127, true);  // 吸前三个球
//   chassis.pid_wait_quick_chain();     
//   chassis.pid_turn_set(140_deg, TURN_SPEED, true);     // 转到140度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(21_in, 127, true);     // 直行121英寸  127的速度
//   chassis.pid_wait_quick_chain();     
//   chassis.pid_turn_set(180_deg, TURN_SPEED, true);     // 转到180度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(12_in, 70, true);  // 进导入
//   chassis.pid_wait_quick_chain();
//   chassis.drive_set(60, 60);     // 底盘速度60.60
//   pros::delay(800);  // 等待吸球800毫秒
//   chassis.drive_set(0, 0);
//   chassis.pid_drive_set(-10.5_in, 80, true);  // 后退贴长桥第一段
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(183_deg, TURN_SPEED, true);     // 转到183度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(-10_in, 80, true);     // 后退贴长桥第二段
//   chassis.pid_wait_quick_chain();
//   chassis.drive_set(-50, -50);
//   pros::delay(200);     // 等待200毫秒
//   set_rollers(SCORE);
//   pros::delay(2300);     // 等待2.3秒
//   chassis.pid_drive_set(8_in, 80, true);  // 钩子进占领  离开长桥
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(132_deg, TURN_SPEED, true);     // 底盘跑到132度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(-5.5_in, 80, true);     // 底盘后退
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(180_deg, TURN_SPEED, true);     // 底盘跑到180度
//   chassis.pid_wait_quick_chain();
//   set_piston(left_wing, false);
//   chassis.pid_drive_set(-20_in, 60, true);     // 后退钩
//   chassis.pid_wait_quick_chain();
// }

// void Redleft1qiqiuzhanling() {
//   qiang2.set(true);// 抬钩子
//   intake1.move(127);// intake转
//   defen.move(0);     // 得分电机不转
//   chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, 70, 40, true);    // 第一个弧线吃球
//   chassis.pid_wait_quick_chain();
//   pros::delay(200);    // 等待200毫秒
//   qiang1.set(true);    // 放导入
//   chassis.pid_drive_set(0.5_in, 127, true);  // 吸前三个球
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(-140_deg, TURN_SPEED, true);    // 转到-140度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(21_in, 127, true);    // 直行121英寸  127的速度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(-180_deg, TURN_SPEED, true);
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(12_in, 70, true);  // 进导入
//   chassis.pid_wait_quick_chain();
//   chassis.drive_set(60, 60);    // 底盘速度60.60
//   pros::delay(800);  // 等待吸球800毫秒
//   chassis.drive_set(0, 0);
//   chassis.pid_drive_set(-10.5_in, 80, true);  // 后退贴长桥第一段
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(-183_deg, TURN_SPEED, true);    // 转到-183度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(-10_in, 80, true);    // 后退贴长桥第二段
//   chassis.pid_wait_quick_chain();
//   chassis.drive_set(-50, -50);
//   pros::delay(200);    // 等待200毫秒
//   set_rollers(OUTTAKE);
//   pros::delay(200);
//   set_rollers(SCORE);
//   intake1.move(127);  // 开始长桥得分
//   defen.move(127); // 得分滚筒长桥得分
//   pros::delay(2300);    // 等待2.3秒
//   chassis.pid_drive_set(8_in, 80, true);  // 钩子进占领  离开长桥
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(-132_deg, TURN_SPEED, true);    // 底盘跑到-132度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(-5.5_in, 80, true);    // 底盘后退
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(180_deg, TURN_SPEED, true);     // 底盘跑到180度
//   chassis.pid_wait_quick_chain();
//   qiang2.set(false);
//   chassis.pid_drive_set(-20_in, 60, true);   // 后退钩
//   chassis.pid_wait_quick_chain();
// }

// void Redleft4jia3AWP() {
//   intake1.move(127);   // intake转
//   defen.move(0);   // 得分不转
//   chassis.drive_angle_set(-90_deg);   // 初始-90度
//   chassis.pid_drive_set(30_in, 80, true);   // 直行
//   chassis.pid_wait();
//   qiang1.set(true);   // 放导入
//   chassis.pid_turn_set(-180_deg, 100);   // 一百的速度转到-180度
//   chassis.pid_wait();
//   chassis.drive_set(50, 50);   // 底盘速度50.50
//   pros::delay(800);   // 等待800毫秒（进导入的直行时间）
//   chassis.drive_set(0, 0);   // 底盘速度0.0
//   chassis.pid_drive_set(-13_in, 120, true);   // 后退靠长桥第一段
//   chassis.drive_angle_set(173_deg);   // 转到173度
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(-6_in, 100, true);   // 后退靠长桥第二段
//   chassis.pid_wait_quick_chain();
//   chassis.drive_set(-50, -50);
//   chassis.pid_wait_quick_chain();
//   defen.move(127);   // 得分电机转
//   pros::delay(900);   // 等待900毫秒
//   qiang1.set(false);   // 导入收
//   chassis.pid_turn_set(-180_deg, TURN_SPEED, true);   // 转到-180
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(12.5_in, 120, true);   // 直行12.5
//   chassis.pid_wait_quick_chain();
//   chassis.pid_turn_set(45_deg, TURN_SPEED, true);   // 转到45度
//   chassis.pid_wait_quick_chain();
//   intake1.move(127);   // intake转
//   defen.move(0);   // 得分不转
//   chassis.pid_drive_set(25_in, 120, true);   // 直行25英寸
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(10_in, 60, true);   // 60的速度直行10英寸吃球
//   chassis.pid_wait_quick_chain();
//   qiang1.set(true);   // 导入打开
//   pros::delay(1000);   // 等待1秒
//   qiang1.set(false);  // 导入收
//   chassis.pid_turn_set(-145_deg, TURN_SPEED, true);  // 转到-145
//   chassis.pid_wait();
//   chassis.pid_drive_set(-14_in, 100, true);  // 后退靠中桥
//   chassis.pid_wait_quick_chain();
//   intake1.move(127);  // intake转
//   defen.move(90);  // 得分慢速转
//   pros::delay(1400);  // 等待1.4秒
//   chassis.pid_drive_set(28_in, 100, true);  // 直行去长桥
//   chassis.pid_wait_quick_chain();  
//   chassis.pid_turn_set(0_deg, TURN_SPEED, true);  // 转到0
//   chassis.pid_wait_quick_chain();
//   chassis.pid_drive_set(27_in, 100, true);  // 直行钩
//   chassis.pid_wait_quick_chain();
// }