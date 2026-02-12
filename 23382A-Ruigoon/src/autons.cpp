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


// Signature Event Solo Autonomous Win Point
void SAWP() {

  int loadSpeed = 45; // change this to less if it goes into the loader too quickly
  int unjamTime = 100;

  set_position(-45, -12.5, 180);  // sets position on the field, dont worry about it.
  set_rollers(INTAKE);

  set_drive(20, 127);
  wait(CHAIN);
  // set_drive(-60);
  // wait(CHAIN);
  // set_turn(270);
  // wait(CHAIN);
  set_boom({-56, 48, 270}, 125);


  // set_drive(-22, 127); // goes forward 26" at max speed
  // wait(CHAIN);  // waits for the drive movement to finish with motion chaining
  // set_piston(piston_loader, true);   // puts down the loader piston
  // set_turn(270);  // turns to 270 degrees
  // wait(QUICK); // turns and exits the turn quicker than usual
  // set_drive(14.0, loadSpeed); // drives 14.0" at loadspeed which was set at the start of the auto
  // set_rollers(INTAKE); // makes the robot start intaking (w/ storage)
  // wait(); //waits for the robot to finish the movement where it goes in the loader.
  // wait(150); //waits an extra 150 ms to actually get the balls

  // set_drive(-31.0, 127); // drives back 31" at max speed
  // wait(750); // waits 750 ms *WHILE* driving, the drive hasn't finished yet
  // set_rollers(SCORE); // sets the robot to a scoring position while driving
  // wait(); // now waits for the robot to finish driving
  // set_piston(piston_loader, false); // sets the loader back up
  // wait(900); // waits 900 ms to score, lowk can lower this for time

  // set_turn(10, 127); // turns to 10 degreees at max speed
  // wait(); // waits for the turn to end with regular exit conditions
  // set_drive(15.0, 127); //drives 15" at max speed to 3 stack
  // wait(400); //400ms after starting the drive...
  // set_piston(piston_loader, true); //... put down the match loader...
  // set_rollers(INTAKE); //...and set the rollers to intake instead of scoring. 
  // wait(CHAIN); // now finally wait for the drive to complete with motion chaining...

  // set_turn(357, DRIVE_SPEED); //.. into this turn...
  // wait(CHAIN); //...motion chaining...
  // set_drive(45.0, 127); //...into this drive, which goes for the other 3 stack
  // set_piston(piston_loader, false); //put matchloader up
  // wait(750); // wait for time
  // set_piston(piston_loader, true); //put matchloader back down to secure the second 3 stack.
  // wait();

  // //scoring on middle
  // set_turn(315);
  // set_rollers(STOP);
  // wait();
  // set_drive(-14.25, DRIVE_SPEED, false, false);
  // wait();

  // set_rollers(-OUTTAKE);
  // wait(200);
  // set_rollers(SCORE_MID);
  // wait(CHAIN);
  // wait(400);

  // // going back to other matchloader
  // set_drive(46.0, 127);
  // set_rollers(INTAKE);
  // set_piston(piston_loader, false);
  // wait(CHAIN);
  // set_piston(piston_loader, true);
  // set_turn(270);
  // wait(CHAIN);
  // set_drive(24.0, loadSpeed);
  // wait();
  // wait(200);

  // // driving back and scoring on goal
  // set_drive(-36.0, 127);
  // wait(750);
  // set_rollers(SCORE);
  // wait(CHAIN);
  // set_piston(piston_loader, false);

  // wait(10000); //waiting 10 seconds for auto to finish so the wing can be put down, won't happen in game but only so the screenvieer thing doesn't put the wing up when the auto is selected.
  // set_piston(piston_wing, false);
  // set_piston(piston_scorer, false);
}


void doNothing() {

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

void five_inch() {
  set_position(-47, 0, 90);

  set_drive(5.0, 125);
  wait(CHAIN);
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

   set_mtp({-44, -50.5}, DRIVE_SPEED, fwd, true);
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }  
  wait();
  
  set_turn({-25, -50.5}, rev, TURN_SPEED);
  wait();
  //goal
  set_boom({-25, -50.5, 90}, 80, rev);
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
  set_boom({-59, -50.5, 270}, 125);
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

void fourFive() {
  set_position(-47, -16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, -23.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(650);
  set_piston(piston_loader, false);
  wait();

  set_mtp({-6, -43}, DRIVE_SPEED);
  wait(125);
  set_piston(piston_loader, false);
  wait();


  set_drive(-24.0, DRIVE_SPEED);
  wait(QUICK);
  set_turn(45);
  wait(QUICK);
  set_drive(6.0);
  set_rollers(OUTTAKE);
  wait();
  wait(500);

  set_drive(-47.0);
  set_piston(piston_loader, false);
  set_rollers(INTAKE);
  wait();
  set_turn(270);
  wait();
  set_drive(12.0);
  wait();
  wait(250);
  set_drive(-6.0);
  wait();

  set_turn(22);
  wait();

  set_drive(76.0);
  set_piston(piston_loader, false);
  wait();

  set_turn(315);
  wait();
  set_drive(-15.25);
  wait();
  set_rollers(12000, 12000, -9000);
}

/*
void fourFive() {
  set_position(-47, -16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, -23.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(650);
  set_piston(piston_loader, true);
  wait();

  set_mtp({-6, -43}, DRIVE_SPEED);
  wait(125);
  set_piston(piston_loader, false);
  wait();


  set_drive(-24.0, DRIVE_SPEED);
  wait(QUICK);
  set_turn(45);
  wait(QUICK);
  set_drive(6.0);
  set_rollers(OUTTAKE);
  wait();
  wait(500);

  set_drive(-47.0);
  set_piston(piston_loader, true);
  set_rollers(INTAKE);
  wait();
  set_turn(270);
  wait();
  set_drive(12.0);
  wait();
  wait(250);
  set_drive(-6.0);
  wait();

  set_turn(22);
  wait();

  set_drive(76.0);
  set_piston(piston_loader, false);
  wait();

  set_turn(315);
  wait();
  set_drive(-15.25);
  wait();
  set_rollers(12000, 12000, -9000);
}
*/

void fourFiveLeft() {
  // sets on brain sreen. Lowk needed
  //(x, y, angle)
  set_position(-47, 16, 90);

  //(distance in inches *MAKE SURE ITS A DECIMAL*, speed)
  set_drive(4.0, 125); //add decimal for distance
  wait(CHAIN); //wait (QUICK or CHAIN) (chain is starting next movement before current movement is finished)

  set_mtp({-13, 23.5}, 75, fwd, true); //Set move to point (Moves to cordinate, speed , fwd or rev, only true when the movement is bigger (long distance))
  //slew makes it slow down at the end of movement
  set_rollers(INTAKE); //whenever i want intake to move put this in
  //Ex - set_rollers(Outtake); - makes rollers outtake
  //Ex - set_rollers(Stop); - makes rollers stop
  //Ex - set_rollers(Intake); - makes rollers intake
  //Ex - set_rollers(SCORE); - makes rollers score at mid speed
  //Ex - set_rollers(SCORE); - makes rollers score at top speed
  wait(650);
  set_piston(piston_loader, true); //sets piston to true (out) (lilwill)
  wait(); //waits until movement is done

  set_mtp({-5, 41}, DRIVE_SPEED); //moves to point at drive speed
  set_piston(piston_loader, false);
  wait(); //waits until movement is done
  set_piston(piston_loader, true);
  set_mtp({-20, 20}, DRIVE_SPEED, rev);
  wait(200);
  wait();

  set_boom({-9.5, 10, 315}, DRIVE_SPEED, rev);
  set_rollers(STOP);
  set_piston(piston_scorer, true);
  wait(CHAIN);
  set_drive(-1.0);
  wait(CHAIN);
  set_rollers(OUTTAKE);
  wait(100);
  if (matchState == AUTO) {
    set_rollers(SCORE); 
  }
  wait(700);
  set_boom({-50, 40, 269}, DRIVE_SPEED);
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(INTAKE);
  wait();
  set_drive(16.0, 60);
  wait(CHAIN);
  set_rollers(6000, -12000);
  set_turn(270);
  set_drive(-30.0);
  wait(CHAIN);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(75);
  set_rollers(OUTTAKE);
  wait(100);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(75);
  set_rollers(OUTTAKE);
  wait(100);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  } 
  wait(1250);
  set_piston(piston_loader, false);
  set_turn(180, 127);
  wait();
  set_drive(5.0, 127);
  wait();
  set_turn(257, 90);
  wait();
  set_drive(-14.0, 70, false, false);
  wait(CHAIN);
  set_turn(270);
  wait(CHAIN);
}

void fourFiveRight() {
  // sets on brain sreen. Lowk needed
  //(x, y, angle)
  set_position(-47, -16, 90);

  //(distance in inches *MAKE SURE ITS A DECIMAL*, speed)
  set_drive(4.0, 125); //add decimal for distance
  wait(CHAIN); //wait (QUICK or CHAIN) (chain is starting next movement before current movement is finished)

  set_mtp({-13, -23.5}, 125, fwd, true); //Set move to point (Moves to cordinate, speed , fwd or rev, only true when the movement is bigger (long distance))
  //slew makes it slow down at the end of movement
  set_rollers(INTAKE); //whenever i want intake to move put this in
  //Ex - set_rollers(Outtake); - makes rollers outtake
  //Ex - set_rollers(Stop); - makes rollers stop
  //Ex - set_rollers(Intake); - makes rollers intake
  //Ex - set_rollers(SCORE); - makes rollers score at mid speed
  //Ex - set_rollers(SCORE); - makes rollers score at top speed
  wait(500);
  set_piston(piston_loader, true); //sets piston to true (out) (lilwill)
  wait(); //waits until movement is done

  set_mtp({-5, -41}, DRIVE_SPEED); //moves to point at drive speed
  set_piston(piston_loader, false);
  wait(QUICK); //waits until movement is done
  set_piston(piston_loader, true);
  set_mtp({-20, -20}, DRIVE_SPEED, rev);
  wait(200);
  wait();

  set_boom({-11.75, -12, 46}, DRIVE_SPEED, fwd);
  set_piston(piston_loader, false);
  set_rollers(STOP);
  wait(CHAIN);
  set_drive(1.0);
  set_rollers(INTAKE);
  wait(CHAIN);
  set_rollers(OUTTAKE); 
  wait(1250);
  set_drive(-12.0);
  wait(CHAIN);
  set_piston(piston_loader, true);
  set_boom({-50, -42, 270}, DRIVE_SPEED);
  set_rollers(INTAKE);
  wait();
  set_drive(10.15);
  wait(QUICK);
  
  set_drive(-30.0);
  wait(CHAIN);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(1750);
  set_piston(piston_loader, false);
  set_turn(180, 127);
  wait();
  set_drive(5.0, 127);
  wait();
  set_turn(260, 127);
  wait();
  set_drive(-18.0, 75);
  wait();
}

void left7() {
  set_position(-47, 16, 90);

  //drive off park zone
  set_drive(4.0, 127);
  wait(CHAIN);
  //pneumatics
  set_piston(piston_wing2, false);
  set_piston(piston_loader, false);
  set_piston(piston_scorer, false);
  set_piston(piston_wing2,true);
  set_piston(piston_wing, true);

  //get balls in 3 stack
  set_mtp({-13, 23.5}, 75, fwd, true);
  set_rollers(INTAKE);

  wait();
  //drive back from 3 stack
  set_drive(-5.0, 127);
  wait(CHAIN);
  //set_piston(piston_loader, false);

  //drive to match loader
  set_mtp({-44, 50}, DRIVE_SPEED, fwd, true);
  set_piston(piston_loader, true);
  wait();
  
  // set_turn({-25, -47}, rev, TURN_SPEED);
  // wait(CHAIN);

  // //set_drive(-16, DRIVE_SPEED, false, false);
  // set_boom({-26, -47, 90}, 125, rev);
  // wait();
  // set_rollers(SCORE);
  // wait(2000);

  //turn toward match loader
  set_turn(270);
  wait(CHAIN);

  // set_boom({-60.5, -47, 270}, 125);

  //drive into loader
  set_drive(13.0, 80);
  wait(QUICK);

  chassis.drive_set(40,40);
  wait(320); //time in match loader
  chassis.drive_set(0,0);

  // set_drive(1.0, 127);
  // wait(QUICK);
  // set_mtp({-26, -47}, 127, rev);

  //go to goal
  //reset turn
  set_turn(270,90);
  wait();

  //drive to goal
  set_drive(-24.0, 100);
  wait(QUICK);
  set_turn(270,90);
  chassis.drive_set(-30, -30);
  wait(QUICK);
  wait(200);
  //score
  set_turn(270,90);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(250);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(CHAIN);
  wait(900);
  set_piston(piston_loader, false);
  chassis.drive_set(0,0);


  //========WING=========

  //drive out of goal
  set_drive(7.0, 127,true);
  wait(CHAIN);

  //go to wing position
  set_turn(-45,90,shortest,true);
  wait(CHAIN);
  set_piston(piston_wing, false);
  set_drive(-8.5);
  wait(CHAIN);
  set_turn(270,90,shortest,true);
  wait(CHAIN);

  //push balls in goal
  set_piston(piston_wing2, false);
  set_drive(-20,127,false);
  wait();

  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void right7() {
  set_position(-47, -16, 90);

  //drive off park zone
  set_drive(4.0, 127);
  wait(CHAIN);
  //pneumatics
  set_piston(piston_wing2, false);
  set_piston(piston_loader, false);
  set_piston(piston_scorer, false);
  set_piston(piston_wing2,true);
  set_piston(piston_wing, true);

  //get balls in 3 stack
  set_mtp({-13, -23.5}, 75, fwd, true);
  set_rollers(INTAKE);

  wait();
  //drive back from 3 stack
  set_drive(-5.0, 127);
  wait(CHAIN);
  //set_piston(piston_loader, false);

  //drive to match loader
  set_mtp({-44, -48}, DRIVE_SPEED, fwd, true);
  set_piston(piston_loader, true);
  wait();
  
  // set_turn({-25, -47}, rev, TURN_SPEED);
  // wait(CHAIN);

  // //set_drive(-16, DRIVE_SPEED, false, false);
  // set_boom({-26, -47, 90}, 125, rev);
  // wait();
  // set_rollers(SCORE);
  // wait(2000);

  //turn toward match loader
  set_turn(270);
  wait(CHAIN);

  // set_boom({-60.5, -47, 270}, 125);

  //drive into loader
  set_drive(13.0, 80);
  wait(QUICK);

  chassis.drive_set(40,40);
  wait(320); //time in match loader
  chassis.drive_set(0,0);

  // set_drive(1.0, 127);
  // wait(QUICK);
  // set_mtp({-26, -47}, 127, rev);

  //go to goal
  //reset turn
  set_turn(270,90);
  wait();

  //drive to goal
  set_drive(-24.0, 100);
  wait(QUICK);
  set_turn(270,90);
  chassis.drive_set(-30, -30);
  wait(QUICK);
  wait(200);
  //score
  set_turn(270,90);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(250);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(CHAIN);
  wait(900);
  set_piston(piston_loader, false);
  chassis.drive_set(0,0);


  //========WING=========

  //drive out of goal
  set_drive(7.0, 127,true);
  wait(CHAIN);

  //go to wing position
  set_turn(225,90,shortest,true);
  wait(CHAIN);
  set_piston(piston_wing, false);
  set_drive(-8.5);
  wait(CHAIN);
  set_turn(270,90,shortest,true);
  wait(CHAIN);

  //push balls in goal
  set_piston(piston_wing2, false);
  set_drive(-20,127,false);
  wait();

  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void leftRushCode() {
  set_position(-47, 16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, 24.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(250);
  // use to fix chicken issue when go up wo input, doesnt work LMAO
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  wait(300, false);
  if (matchState == AUTO) {
    set_piston(piston_loader, false);
  }
    wait();

  set_mtp({-7, 43}, DRIVE_SPEED);
  wait(125);
  wait();

  set_drive(-15.0, DRIVE_SPEED);
  wait(QUICK);
  //set_piston(piston_loader, false);

  set_mtp({-44, 47.25}, DRIVE_SPEED, fwd, true);
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }  
  wait(CHAIN);
  
  set_turn({-25, 48}, rev, TURN_SPEED);
  wait(CHAIN);
  set_boom({-25, 48, 90}, 80, rev);
  wait();
  // set_rollers(OUTTAKE);
  // //wait(100);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(900);

  //========WING=========

  //drive out of goal
  set_drive(7.0, 127,true);
  wait(CHAIN);

  //go to wing position
  set_turn(-45,90,shortest,true);
  wait(CHAIN);
  set_piston(piston_wing, false);
  set_drive(-8.5);
  wait(CHAIN);
  set_turn(270,90,shortest,true);
  wait(CHAIN);

  //push balls in goal
  set_piston(piston_wing2, false);
  set_drive(-20,127,false);
  wait();

  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void rightRushCode() {
    set_position(-47, -16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, -24.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(250);
  // use to fix chicken issue when go up wo input
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }
  wait(300, false);
  if (matchState == AUTO) {
    set_piston(piston_loader, false);
  }
    wait();

  set_mtp({-8.5, -43}, DRIVE_SPEED);
  wait(125);
  wait();

  set_drive(-15.0, DRIVE_SPEED);
  wait(QUICK);
  //set_piston(piston_loader, false);

  set_mtp({-44, -47.25}, DRIVE_SPEED, fwd, true);
  if (matchState == AUTO) {
    set_piston(piston_loader, true);
  }  
  wait(CHAIN);
  
  set_turn({-25, -48}, rev, TURN_SPEED);
  wait(CHAIN);
  set_boom({-25, -48, 90}, 80, rev);
  wait();
  // set_rollers(OUTTAKE);
  // //wait(100);
  set_rollers(OUTTAKE);
  wait(200);
  if (matchState == AUTO) {
    set_rollers(SCORE);
  }
  wait(900);
  
  //========WING=========

  //drive out of goal
  set_drive(7.0, 127,true);
  wait(CHAIN);

  //go to wing position
  set_turn(225,90,shortest,true);
  wait(CHAIN);
  set_piston(piston_wing, false);
  set_drive(-8.5);
  wait(CHAIN);
  set_turn(270,90,shortest,true);
  wait(QUICK);

  //push balls in goal
  set_piston(piston_wing2, false);
  set_drive(-20,127,false);
  wait();

  //stuff
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing2, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);
}

void skills() {

  int loadSpeed = 45; // change this to less if it goes into the loader too quickly
  int unjamTime = 125;
  
  set_position(-45.75, 0, 270);
  /*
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
    if (l_dist.get_distance() < 2000) {
      // If left is out of range, use the right sensor distance
      sensorDistance = r_dist.get_distance();
      // Formula for right sensor: y = TopWall - distance - 5 (front sensor offset)
      float y = 70.0 - ((sensorDistance / 25.4) + 3.5);
      float x = -70.25 + (f_dist.get_distance() / 25.4) + 8.25;
      float t = imu.get_heading();
      set_position(x, y, 270);
      std::string xyt_text = "XYT(l): " + std::to_string(static_cast<int>(x * 100) / 100.0) + ", " + std::to_string(static_cast<int>(y * 100) / 100.0);
      pros::screen::print(pros::E_TEXT_LARGE, 0, xyt_text.c_str());
    } else {
      // Use the left sensor distance
      sensorDistance = l_dist.get_distance();
      // Formula for left sensor: y = BottomWall + distance
      float y = -70.0 + ((sensorDistance / 25.4)+1);
      float x = -70.25 + (f_dist.get_distance() / 25.4) + 8.25;
      float t = imu.get_heading();
      set_position(x, y, 270);
      std::string xyt_text = "XYT(r): " + std::to_string(static_cast<int>(x * 100) / 100.0) + ", " + std::to_string(static_cast<int>(y * 100) / 100.0);
      pros::screen::print(pros::E_TEXT_LARGE, 0, xyt_text.c_str());
    }
  }
  */

   //2nd part to score 7 on middle
  
  //mtp so that it becomes accurate

  set_mtp({-23, 0}, DRIVE_SPEED, ez::rev);
  wait();
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(STOP);
  set_turn(10);
  wait(CHAIN);
  set_rollers(INTAKE);
  set_drive(26, DRIVE_SPEED);
  wait(CHAIN);
  set_drive(-2, 50);
  wait();
  set_turn(315);
  wait();
  set_drive(-17, 60);
  if(matchState == AUTO){
    set_piston(piston_loader, true);
  }
  wait();
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_BRAKE);
  set_drive(0.05, 30);
   chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  wait(CHAIN);
  set_rollers(OUTTAKE);
  wait(200);
  set_rollers(-50, -127);
  wait(500);
  if(matchState == AUTO){
    set_rollers(SCORE_MID);
  }
  //Scores middle goal
  wait(1250);
  set_rollers(OUTTAKE);
  wait(200);
  if(matchState == AUTO){
    set_rollers(SCORE_MID);
  }
  wait(1500);
  if(matchState == AUTO){
    set_rollers(80, -67);
  }
  set_turn(315);
  wait(CHAIN);
  set_piston(piston_scorer, false);
  wait(200);
  set_drive(-1, 60);
  wait(CHAIN);
  set_drive(38.5, DRIVE_SPEED);
  wait(CHAIN);
  set_rollers(INTAKE);
  set_turn(270);
  wait();
  set_drive(8, DRIVE_SPEED);
  wait(CHAIN);
  set_drive(7, loadSpeed, true);
  wait();
  wait(1000);
  //got balls now moving to other side of field
  set_drive(-5, DRIVE_SPEED, true);
  wait(CHAIN);
  set_turn(230);
  wait(CHAIN);
  if(matchState == AUTO){
    set_piston(piston_wing, true);
  }
  set_drive(-30, 127);
  wait(CHAIN);
  set_turn(270);
  set_rollers(STOP);
  wait(CHAIN);
  set_drive(-35, 127);
  wait(CHAIN);
  if(matchState == AUTO){
    set_piston(piston_loader, false);
  }
  set_turn(270, 40);
  wait();
  float x = 70.0 - ((b_dist.get_distance() / 25.4)+4.25);
  float y = 70.0 - ((r_dist.get_distance() / 25.4)+4);
  float t = imu.get_heading();
  if(matchState == AUTO){
    // Conversion from mm to inches: dist / 25.4
    set_position(x, y, t);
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
    wait(200); 
    //turn towards target
    set_turn(thetaturn-90, 70);
    wait();
    //pythagorean theorem to get distance
    float distBack = -sqrt(dx * dx + dy * dy);
    //offsets to account for robot dimensions
    set_drive(distBack+3.5, DRIVE_SPEED);
    wait();
  }
  set_turn(175, 90);
  wait();
  chassis.drive_set(-80, -80);
  wait(500);
  if(matchState == AUTO){
    set_piston(piston_loader, true);
  }
  wait();
  set_rollers(OUTTAKE);
  wait(100);
  //scores first 6 from bottom left loader
  if(matchState == AUTO){
    set_rollers(SCORE);
  }
  set_turn(180);
  wait(1000);
  wait(CHAIN);
  //get's more balls from the loader
  set_rollers(INTAKE);
  set_drive(21, DRIVE_SPEED);
  wait();
  set_drive(8, loadSpeed, true);
  wait();
  wait(1500);
  //got balls now scoring the next 6 on the top left scoring position
  set_drive(-5, DRIVE_SPEED, true);
  wait(CHAIN);
  set_turn(180);
  set_drive(-27, 90);
  wait();
  set_rollers(OUTTAKE);
  wait(200);
  if(matchState == AUTO){
    set_rollers(SCORE);
  }
  wait(2000);
  //finished scoring 12 now going to the other side of the field to get more balls
  set_drive(7.5, DRIVE_SPEED);
  wait(CHAIN);
  set_turn(270);
  wait(CHAIN);

  set_drive(85, 127);
  set_rollers(OUTTAKE);
  wait(200);
  set_rollers(SCORE);
  wait(300);
  set_rollers(OUTTAKE);
  wait(200);
  set_rollers(SCORE);
  wait();
  const int target_mm = 415;
  // Phase 1: approach fast
  chassis.drive_set(40, 40);
  while (f_dist.get_distance() > 560) {  // "gate" distance
    pros::delay(20);
  }
  chassis.drive_set(0, 0);
  pros::delay(60); // let inertia die

  // Phase 2: compute remaining and finish slowly with encoders
  int d = f_dist.get_distance();              // current mm from wall
  double remaining_in = (d - target_mm) / 25.4;       // inches to move forward

  // subtract a small lead to cancel sensor lag + roll
  remaining_in -= 1.5;  // tune 1.0–2.5 depending on your robot

  // clamp so you don't do something crazy if sensor glitches
  if (remaining_in < 0) remaining_in = 0;
  if (remaining_in > 12) remaining_in = 12;

  chassis.pid_drive_set(remaining_in, 55, false, false);
  chassis.pid_wait();
  set_turn(179, TURN_SPEED);
  wait(CHAIN);
  set_rollers(INTAKE);
  set_drive(15, DRIVE_SPEED);
  wait();
  set_drive(8, loadSpeed, true);
  wait();
  wait(1500);
  //get's balls from third loader
  set_drive(-5, 127, true);
  wait(CHAIN);
  set_turn(140);
  wait(CHAIN);
  set_drive(-30, 127);
  wait(CHAIN);
  set_turn(180, TURN_SPEED);
  set_rollers(STOP);
  wait(CHAIN);
  set_drive(-50, 127);
  if (matchState == AUTO){
    set_piston(piston_loader, false);
  }
  wait();
  wait(200);
  //3rd quad is negative

  float x3 = -70.0 + ((b_dist.get_distance() / 25.4) + 4.25);
  float y3 = -70.0 + ((r_dist.get_distance() / 25.4) + 4);
  float t3 = imu.get_heading();
  //fix this third quadrant.
  if(matchState == AUTO){
    // Set current position in the 3rd quadrant
    set_position(x3, y3, t3);
    
    // Target points are now negative
    int targetx = -47;
    int targety = -47;

    // Trig to solve for angle (using atan)
    float dx = targetx - x3;
    float dy = targety - y3;
    
    // In Q3, to face "out" toward the target while reversing, 
    float thetaturn = atan2(dx, dy) * (180.0 / M_PI) ;
    if (thetaturn < 0) thetaturn += 360;

    // Display angle on screen
    std::string angle_text = "Angle: " + std::to_string(static_cast<int>(thetaturn * 100) / 100.0);
    pros::screen::print(pros::E_TEXT_LARGE, 1, angle_text.c_str());
    wait(200);

    // Turn towards target angle
    set_turn(thetaturn-90, 60);
    wait();

    // Pythagorean theorem to get distance
    float distBack = -sqrt(dx * dx + dy * dy);
    
    // Drive backwards to the goal
    set_drive(distBack-3.5, DRIVE_SPEED);
    wait();
  }
    set_turn(0, 90);
    wait();
    chassis.drive_set(-80, -80);
    wait(750);
    chassis.drive_set(0, 0);
    chassis.drive_set(-110, 45);
    wait(200);
    chassis.drive_set(0, 0);
    if(matchState == AUTO){
      set_piston(piston_loader, true);
    }
    set_rollers(OUTTAKE);
    wait(100);
    //scores first 6 from 3rd loader
    if(matchState == AUTO){
      set_rollers(SCORE);
    }
    wait(300);
    chassis.drive_set(0, 0);
    wait(1500);
    //get's more balls from the loader
    set_rollers(INTAKE);
    set_drive(24, DRIVE_SPEED);
    wait();
    set_drive(8, loadSpeed, true);
    wait();
    wait(1500);
    //got balls now scoring the next 6 on the top left scoring position
    set_drive(-5, DRIVE_SPEED, true);
    wait(CHAIN);
    set_drive(-27, 70);
    wait();
    set_rollers(OUTTAKE);
    wait(200);
    if(matchState == AUTO){
      set_rollers(SCORE);
    }
    wait(2000);
    //finished scoring 12 now going to the other side of the field to get more balls
    set_drive(5, DRIVE_SPEED);
    wait(CHAIN);
    set_turn(90);
    wait(CHAIN);
    set_drive(44.5, DRIVE_SPEED);
    wait();
    set_turn(180);
    wait(CHAIN);
    if(matchState == AUTO){
      set_piston(piston_loader, false);
    }
    set_drive(-15, DRIVE_SPEED);
    wait(CHAIN);
    chassis.drive_set(-90, -90);
    wait(2000);
    chassis.drive_set(0, 0);
  }

void skillsEnd(){
  set_position(0,0, 270);
  set_drive(18.0, 80);
  set_piston(piston_loader, false);
  wait();
  set_turn(210);
  wait();
  set_drive(32.0, 90);
  wait();
  set_turn(190, 90);
  wait();
  set_drive(8.0,127);
  wait();

  set_piston(piston_loader, true);
  wait(200);
  set_piston(piston_loader, false);
  set_rollers(OUTTAKE);
  set_drive(28.0, 127);
  wait();
}