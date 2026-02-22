#include "autons.hpp"
#include <cmath>
#include <string>
#include "EZ-Template/util.hpp"
#include "controls.hpp"
#include "drive.hpp"
#include "main.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "pros/screen.h"
#include "screen.hpp"
#include "subsystems.hpp"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

//

// Signature Event Solo Autonomous Win Point
void SAWP() {

  int loadSpeed = 75; // change this to less if it goes into the loader too quickly
  int unjamTime = 100;

  set_position(-48.5, -16.5, 180);  // sets position on the field, dont worry about it.

  set_drive(19.5, 120, true); // goes forward 20
  wait(CHAIN);
   // waits for the drive movement to finish with motion chaining
  if(matchState == AUTO) {
    set_piston(piston_loader, true);   // puts down the loader piston
  }
  set_turn(270);  // turns to 270 degrees
  wait(QUICK); // turns and exits the turn quicker than usual
  set_drive(8.5, loadSpeed); // drives 14.0" at loadspeed which was set at the start of the auto
  wait(QUICK); //waits for the robot to finish the movement where it goes in the loader.
  if(matchState == AUTO) {
    while(f_dist.get_distance() > 155.5){
    chassis.drive_set(loadSpeed, loadSpeed);
    wait(10);
  }
  }
  set_rollers(INTAKE); // makes the robot start intaking (w/ storage)
  chassis.drive_set(50, 50);
  wait(300); //waits an extra 100 ms to actually get the balls
  chassis.drive_set(0, 0);
  set_drive(-24.5, 100);
  wait(CHAIN);
  if(matchState ==AUTO){
    set_piston(piston_loader, false); // puts the loader back up
  }
  
   // boom back to starting position
  if(matchState == AUTO) {
    set_rollers(SCORE); // set back to score to make sure the balls go in, can change to outtake if it throws the balls out too much
  }
  wait(470);
  set_rollers(OUTTAKE); // outtake to make sure the balls come out, can change to score if it doesnt throw the balls out enough
  wait(200);
  if(matchState == AUTO) {
      set_rollers(SCORE); // set back to score to make sure the balls go in, can change to outtake if it throws the balls out too much
  }
  if(matchState == AUTO) {
    set_piston(piston_loader, false); // puts the loader piston back up
  }
  chassis.pid_turn_constants_set(14.0, 0.05, 0, 20.0); 
  chassis.pid_turn_exit_condition_set(90_ms, 15_deg, 250_ms, 15_deg, 500_ms, 500_ms);
  set_turn(10, 127); //...and set the rollers to intake instead of scoring. 
  wait(QUICK); // waits for the turn to end with regular exit conditions
  set_rollers(INTAKE);
  chassis.pid_turn_constants_set(4.0, 0.05, 20.0, 15.0); 
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  set_drive(10.0, 127); //drives 15" at max speed to 3 stack
  if(matchState == AUTO) {
     wait_until(8.5); // waits until the robot has driven 10.5" (which is when it reaches the 3 stack)...
  }
  if(matchState == AUTO) {
    set_piston(piston_loader, true); //...put down the match loader...
  }
  wait(CHAIN); // now finally wait for the drive to complete with motion chaining...

  set_turn(0, 120); //.. into this turn...
  wait(CHAIN); //...motion chaining...
  if(matchState == AUTO){
    set_piston(piston_loader, false); //...put the match loader back up...
  }
  set_drive(37.5, 127); //...into this drive, which goes for the other 3 stack
  if(matchState ==AUTO){
    wait_until(34.0);
  }
  if(matchState == AUTO) {
    set_piston(piston_loader, true); //put matchloader back down to secure the second 3 stack.
  }
  wait(CHAIN);

  //scoring on middle
  set_turn(315.0);
  wait();
  set_drive(-15.5, 127);
  set_rollers(-30, -30, -50);
  wait(CHAIN);
  if(matchState == AUTO) {
    set_piston(piston_scorer, true);
  }
  wait(250);
  set_rollers(120, -120); //wait(CHAIN);
  wait(600);
  set_turn(315, 100);
  wait();
  // going back to other matchloader
  set_drive(39.5, 110);
  set_rollers(INTAKE);
  wait(CHAIN);
  if(matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  set_turn(270);
  wait(CHAIN);
  set_drive(12.85, loadSpeed);
  wait(QUICK);
  if(matchState == AUTO) {
    while(f_dist.get_distance() > 152.5){
      chassis.drive_set(loadSpeed, loadSpeed);
      wait(10);
    }
  }
  chassis.drive_set(50, 50);
  wait(100);

  // driving back and scoring on goal
   set_drive(-14.0, DRIVE_SPEED);
  wait(CHAIN);
  set_turn(269.5, 100);
  wait(QUICK);
  set_drive(-10.5, 80);
  wait(CHAIN);
  set_rollers(OUTTAKE);
  wait(200);
  if(matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(2000);
  set_piston(piston_loader, false);
  set_piston(piston_wing, false);
  set_rollers(INTAKE);
}

void sixThreeLeft() {
  set_position(-47, 16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, 24.5}, 70, fwd, true);
  set_rollers(INTAKE);
  wait(250);
  // use to fix chicken issue when go up wo input, doesnt work LMAO
  // if (matchState == AUTO) {
  //   set_piston(piston_loader, true);
  // }
  wait(300, false);
  if (matchState == AUTO) {
    set_piston(piston_loader, false);
  }
  
  wait();

  set_mtp({-9, 43}, DRIVE_SPEED);
  wait(125);
  wait();

  set_drive(-15.0, DRIVE_SPEED);
  wait(QUICK);
  //set_piston(piston_loader, false);

  set_mtp({-44, 49.5}, DRIVE_SPEED, fwd, true);
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }  
  wait();
  
  set_turn({-25, 49.5}, rev, TURN_SPEED);
  wait();
  set_boom({-25, 49.5, 90}, 80, rev);
  wait();
  // set_rollers(OUTTAKE);
  // //wait(100);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(900);
  
  //INTAKE FROM MATCHLOADER
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  //drive to matchloader
  set_boom({-57, 49.5, 270}, 125);
  set_rollers(INTAKE);
  wait(CHAIN);
  chassis.drive_set(30, 30);
  wait(50);
  // wait(CHAIN);
  // slowly goes into the loader, gentle push, does not over go in otherwise will push blocks out
  // only use if u want to wait longer -- wait(250);
  // stop gentle push with this
  
  chassis.drive_set(0, 0);
  // set_drive(-0.25);
  // wait(CHAIN);

  if (matchState == AUTO) {
    set_piston(piston_loader, false);
  }

  set_drive(-4.0); // back up from matchloader
  wait(CHAIN);
  
  // // spit some out since it takes too many (may not need for this side)
  // set_rollers(OUTTAKE);
  // wait(350);
  // set_rollers(INTAKE);
  // wait();
  
  set_turn(315, TURN_SPEED);
  wait(QUICK);
  // intake, outtake, intake to unjam and line block path
  set_rollers(INTAKE);
  wait(200);
  set_rollers(OUTTAKE);
  wait(50);
  set_rollers(INTAKE);
  wait(150);
  
  set_drive(-50.0, 127); // backing up into mid goal
  wait(QUICK);
  set_piston(piston_scorer, true);
  set_rollers(12000, -12000, -12000); // outtake ig
  wait(150);
  set_rollers(127, -127);
  wait(5000);
  // set_drive(34.0);
  // wait(CHAIN);

  // set_piston(piston_wing2, false); 
  // wait(CHAIN);
  // set_turn(270); // turns toward long goal
  // wait(CHAIN);
  // set_drive(-24.0); // drives wing in goal
  // wait();

  // set_piston(piston_wing, false);
}

void sixThreeRight() {
  set_position(-47, -16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, -24.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(250);
  // use to fix chicken issue when go up wo input
  /*
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  wait(300, false);
  if (matchState == AUTO) {
    set_piston(piston_loader, false);
  }
    */
  wait();

  set_mtp({-9, -43}, DRIVE_SPEED);
  wait(125);
  wait();

  set_drive(-15.0, DRIVE_SPEED);
  wait(QUICK);
  //set_piston(piston_loader, false);

   set_mtp({-44, -49.5}, DRIVE_SPEED, fwd, true);
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }  
  wait();
  
  set_turn({-25, -49.5}, rev, TURN_SPEED);
  wait();
  set_boom({-25, -49.5, 90}, 80, rev);
  wait();
  // set_rollers(OUTTAKE);
  // //wait(100);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(900);

  //INTAKE FROM MATCHLOADER
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  //drive to matchloader
  set_turn(270);
  wait(CHAIN);
  set_boom({-57, -49.5, 270}, 125);
  set_rollers(INTAKE);
  wait(CHAIN);

  chassis.drive_set(0, 0);
  // set_drive(-0.25);
  // wait(CHAIN);

  if (matchState == AUTO) {
    set_piston(piston_loader, false);
  }

  set_drive(-4.0); //may need to tune this value
  wait(CHAIN);
  
  // //spit some out since it takes too many
  // set_rollers(OUTTAKE);
  // wait(350);
  // set_rollers(INTAKE);
  // wait();
  
  // This turns to the goal, should change it to an angle instead
  //set_turn({0,14}, fwd, TURN_SPEED);
  //I think replace line and tune the angle
  // FUTURE: outtake slower, if tg
  set_turn(42, TURN_SPEED);
  wait(QUICK);
  set_rollers(INTAKE);
  wait(200);
  set_rollers(OUTTAKE);
  wait(200);
  set_rollers(INTAKE);
  set_drive(52.0, 127); //might be going too far or not far enough who knows, can tune
  wait();

  //spin bottom roller faster than the top ones
  set_rollers(-12000, -120000, -12000);
  //wiggle a bit
  
  //set_turn(45, TURN_SPEED);
  // wait(QUICK);
  // set_turn(38, TURN_SPEED);
  // wait(QUICK);
  // set_turn(45, TURN_SPEED);
  // wait(QUICK);
  // set_turn(38, TURN_SPEED);
  // wait(QUICK);
  
  wait(1500);

  if (matchState == AUTO) {
    set_piston(piston_loader, false);
  }  
  if (matchState == AUTO) {
    set_piston(piston_wing2, false);
  }  
  set_drive(-26.0);
  wait(CHAIN);
  if (matchState == AUTO) {
    set_piston(piston_wing2, false);
  }  
  set_turn(90);
  wait(CHAIN);
  set_drive(26.0); //this last value might be too big or too small.
  wait();
  // set_turn(45);
  wait();


  //if you want to try going down the alley you can replace the last chuck with this and tune the drive values
  /*
  set_drive(-40.0);
  wait(CHAIN);
  set_turn(270);
  wait(CHAIN);
  set_drive(-30.0); //this last value might be too big or too small.
  wait();
  */
}






void left7() {
   set_position(-49, 16,  76.5);

  set_rollers(INTAKE);
  set_drive(33.5, 75);
  wait(CHAIN);
  wait(300);
  //3 balls
  if(matchState == AUTO) {
    set_piston(piston_wing, true);
  }
  chassis.pid_swing_behavior_set(ez::shortest);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 15_deg, 500_ms, 500_ms);
  chassis.pid_swing_set(RIGHT_SWING, 250, 127, 23);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  //swing to goal
  wait(CHAIN);
  chassis.drive_set(-70, -70);
  set_rollers(OUTTAKE);
  wait(200);
  if(matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(700);
  if(matchState == AUTO) {
    set_rollers(OUTTAKE);
    wait(100);
    set_rollers(SCORE);
    wait(500);
  }
  chassis.drive_set(0, 0);
  //drive to match loader
  if(matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  set_rollers(INTAKE);
  wait();
  set_drive(10, 100);
  wait();
  set_boom({-58, 42, 270}, 65);
  wait(QUICK);
  //go to goal
  //reset turn
  //drive to goal
  set_drive(-14.0, 80);
  if(matchState == AUTO) {
    set_piston(piston_loader, false);
  }
  set_rollers(OUTTAKE);
  wait(300);
  set_rollers(INTAKE);
  wait(QUICK);
  //adjust
  set_turn(265,90);
  wait();
  chassis.drive_set(-60, -60);
  wait(800);
  //score
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(600);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(CHAIN);
  wait(600);
  //========WING=========
  chassis.drive_set(0, 0);
  set_drive(7, 127);
  wait(CHAIN);
  set_turn(315,127);
  wait(CHAIN);
  set_drive(-6.5, 127);
  wait(CHAIN);
  //wing
  set_turn(265, 127);
  wait(CHAIN);
  if(matchState == AUTO) {
    set_piston(piston_wing2, false);
  }
  set_drive(-15.5,127);
  wait(500);

  wait();
  set_turn(270, 127);
  wait();
  set_drive(-15.5,127);
  wait(500);


  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void right7() {
  set_position(-49, -16,  103.5);

  set_rollers(INTAKE);
  set_drive(33.5, 75);
  wait(CHAIN);
  wait(300);
  //3 balls
  if(matchState == AUTO) {
    set_piston(piston_loader,true);
    set_piston(piston_wing, true);
  }
  chassis.pid_swing_behavior_set(ez::shortest);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 15_deg, 500_ms, 500_ms);
  chassis.pid_swing_set(LEFT_SWING, 290, 127, 25);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  //swing to goal
  wait(CHAIN);
  chassis.drive_set(-70, -70);
  set_rollers(OUTTAKE);
  wait(200);
  if(matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(700);
  if(matchState == AUTO) {
    set_rollers(OUTTAKE);
    wait(100);
    set_rollers(SCORE);
    wait(500);
  }
  chassis.drive_set(0, 0);
  //drive to match loader
  if(matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  set_rollers(INTAKE);
  wait();
  set_drive(10, 100);
  wait();
  set_boom({-58, -43, 270}, 65);
  wait(QUICK);
  //go to goal
  
  //default to red alliance
  // if(allianceColor==BLUE) {
  //   loaderdrive(50, 1000, BallMode::BLUE_ONLY);
  // } else {
  //   loaderdrive(50, 1000, BallMode::RED_ONLY);
  // }
  // set_rollers(STOP);
  if(matchState == AUTO) {
    set_piston(piston_loader, false);
  }
  //reset turn
  //drive to goal
  set_turn(270,90);
  wait();
  set_drive(-14.0, 80);

  set_rollers(OUTTAKE);
  wait(200);
  set_rollers(INTAKE);
  wait(QUICK);
  set_turn(270,90);
  wait();
  chassis.drive_set(-60, -60);
  wait(800);
  //score
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(600);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(CHAIN);
  wait(600);
  //========WING=========
  chassis.drive_set(0, 0);

  set_drive(7, 127);
  wait(CHAIN);
  set_turn(225,127);
  wait(CHAIN);
  set_drive(-9, 127);
  wait(CHAIN);
  //wing
  set_turn(285, 127);
  wait(CHAIN);
  if(matchState == AUTO) {
    set_piston(piston_wing, false);
  }
  set_drive(-15.5,127);
  wait(500);

  wait();
  set_turn(270, 127);
  wait();
  set_drive(-15.5,127);
  wait(500);

  // chassis.drive_set(-100, -100);
  // wait(400);
  // chassis.drive_set(-10, 100);
  // wait(1000);
  chassis.drive_set(0, 0);

 
  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void leftRushCode() {
  set_position(-47, 16,  76.5);

  set_rollers(INTAKE);
  set_drive(33.5, 75);
  wait(CHAIN);
  wait(300);
  //3 balls
  if(matchState == AUTO) {
    set_piston(piston_wing2, true);
  }
  chassis.pid_swing_behavior_set(ez::shortest);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 15_deg, 500_ms, 500_ms);
  chassis.pid_swing_set(RIGHT_SWING, 250, 127, 23);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  //swing to goal
  wait(CHAIN);
  chassis.drive_set(-70, -70);
  set_rollers(OUTTAKE);
  wait(200);
  if(matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(700);
  if(matchState == AUTO) {
    set_rollers(OUTTAKE);
    wait(100);
    set_rollers(SCORE);
    wait(500);
  }
  chassis.drive_set(0, 0);
  set_drive(7, 127);
  wait(CHAIN);
  set_turn(315,127);
  wait(CHAIN);
  set_drive(-9, 127);
  wait(CHAIN);
  //wing
  set_turn(265, 127);
  wait(CHAIN);
  if(matchState == AUTO) {
    set_piston(piston_wing2, false);
  }
  set_drive(-15.5,127);
  wait(500);

  wait();
  set_turn(270, 127);
  wait();
  set_drive(-15.5,127);
  wait(500);



  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void rightRushCode() {
  set_position(-47, -16,  103.5);

  set_rollers(INTAKE);
  set_drive(33.5, 75);
  wait(CHAIN);
  wait(300);
  //3 balls
  if(matchState == AUTO) {
    set_piston(piston_wing, true);
  }
  chassis.pid_swing_behavior_set(ez::shortest);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 15_deg, 500_ms, 500_ms);
  chassis.pid_swing_set(LEFT_SWING, 290, 127, 23);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  //swing to goal
  wait(CHAIN);
  chassis.drive_set(-70, -70);
  set_rollers(OUTTAKE);
  wait(200);
  if(matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(700);
  if(matchState == AUTO) {
    set_rollers(OUTTAKE);
    wait(100);
    set_rollers(SCORE);
    wait(500);
  }
  chassis.drive_set(0, 0);
  set_drive(7, 127);
  wait(CHAIN);
  set_turn(225,127);
  wait(CHAIN);
  set_drive(-9, 127);
  wait(CHAIN);
  //wing
  set_turn(285, 127);
  wait(CHAIN);
  if(matchState == AUTO) {
    set_piston(piston_wing, false);
  }
  set_drive(-15.5,127);
  wait(500);

  wait();
  set_turn(270, 127);
  wait();
  set_drive(-15.5,127);
  wait(500);



  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void skills(){}

void five_inch() {
  set_position(-47, 0, 90);
  set_drive(5.0, 125);
  wait(CHAIN);
}
 
void doNothing() {}

void testing() {
  set_position(0,0,0);
  set_mtp({-12, 36}, DRIVE_SPEED);
  wait();
  set_mtp({24, 24}, DRIVE_SPEED);
  wait();
  set_boom({0,0, 0}, DRIVE_SPEED);
  wait();
}

void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);

  print("vert: " + std::to_string(f_offset) + " , hori: " + std::to_string(r_offset));
}
