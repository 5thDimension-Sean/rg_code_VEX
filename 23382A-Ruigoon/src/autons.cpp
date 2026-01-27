#include "autons.hpp"
#include <cmath>
#include <string>
#include "EZ-Template/util.hpp"
#include "controls.hpp"
#include "drive.hpp"
#include "main.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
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

  set_drive(-22, 127); // goes forward 26" at max speed
  wait(CHAIN);  // waits for the drive movement to finish with motion chaining
  set_piston(piston_loader, true);   // puts down the loader piston
  set_turn(270);  // turns to 270 degrees
  wait(QUICK); // turns and exits the turn quicker than usual
  set_drive(14.0, loadSpeed); // drives 14.0" at loadspeed which was set at the start of the auto
  set_rollers(INTAKE); // makes the robot start intaking (w/ storage)
  wait(); //waits for the robot to finish the movement where it goes in the loader.
  wait(150); //waits an extra 150 ms to actually get the balls

  set_drive(-31.0, 127); // drives back 31" at max speed
  wait(750); // waits 750 ms *WHILE* driving, the drive hasn't finished yet
  set_rollers(SCORE); // sets the robot to a scoring position while driving
  wait(); // now waits for the robot to finish driving
  set_piston(piston_loader, false); // sets the loader back up
  wait(900); // waits 900 ms to score, lowk can lower this for time

  set_turn(10, 127); // turns to 10 degreees at max speed
  wait(); // waits for the turn to end with regular exit conditions
  set_drive(15.0, 127); //drives 15" at max speed to 3 stack
  wait(400); //400ms after starting the drive...
  set_piston(piston_loader, true); //... put down the match loader...
  set_rollers(INTAKE); //...and set the rollers to intake instead of scoring. 
  wait(CHAIN); // now finally wait for the drive to complete with motion chaining...

  set_turn(357, DRIVE_SPEED); //.. into this turn...
  wait(CHAIN); //...motion chaining...
  set_drive(45.0, 127); //...into this drive, which goes for the other 3 stack
  set_piston(piston_loader, false); //put matchloader up
  wait(750); // wait for time
  set_piston(piston_loader, true); //put matchloader back down to secure the second 3 stack.
  wait();

  //scoring on middle
  set_turn(315);
  set_rollers(STOP);
  wait();
  set_drive(-14.25, DRIVE_SPEED, false, false);
  wait();

  set_rollers(-OUTTAKE);
  wait(200);
  set_rollers(SCORE_MID);
  wait(CHAIN);
  wait(400);

  // going back to other matchloader
  set_drive(46.0, 127);
  set_rollers(INTAKE);
  set_piston(piston_loader, false);
  wait(CHAIN);
  set_piston(piston_loader, true);
  set_turn(270);
  wait(CHAIN);
  set_drive(24.0, loadSpeed);
  wait();
  wait(200);

  // driving back and scoring on goal
  set_drive(-36.0, 127);
  wait(750);
  set_rollers(SCORE);
  wait(CHAIN);
  set_piston(piston_loader, false);

  wait(10000); //waiting 10 seconds for auto to finish so the wing can be put down, won't happen in game but only so the screenvieer thing doesn't put the wing up when the auto is selected.
  set_piston(piston_wing, false);
  set_piston(piston_scorer, false);
}


void doNothing() {

}

void sixThreeLeft() {
  set_position(-47, 16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, 23.5}, 75, fwd, true); // goes forward to 3 stack and then some at 75/127 speed. dw about slew its lowk not changing much imo.
  set_rollers(INTAKE);
  wait(250);
  set_piston(piston_loader, true);
  wait(300, false);
  set_piston(piston_loader, false);
  wait();

  set_mtp({-6, 43}, DRIVE_SPEED); // goes to go score under goal
  wait(125);
  wait();
  // you could makethe loader go down again by uncommenting ts, but I wouldn't risk crossing or interference
  //set_piston(piston_loader, false);

  set_drive(-15.0, DRIVE_SPEED); //drives back up
  wait(QUICK);
  //set_piston(piston_loader, false); 

  set_mtp({-44, 47.25}, DRIVE_SPEED, fwd, true); // goes to line up with goal
  set_piston(piston_loader, true);
  wait(CHAIN);
  
  set_turn({-25, 48}, rev, TURN_SPEED); // turns to goal, the reverse is facing the point
  wait(CHAIN);

  set_boom({-25, 48, 90}, DRIVE_SPEED, rev); //drives into goal at 90 degrees, the back of the bot is facing it.
  wait();
  //scoring
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(SCORE);
  wait(1750);
  set_rollers(INTAKE);

  //btw for set_boom and set_mtp, is automatically goes forward
  set_boom({-60, 48, 270}, 125); // goes into matchloader with the front at 270 degrees and almost max speed
  set_piston(piston_loader, true);
  wait(CHAIN);
  
  // **THE REST NEEDS TUNING**
  set_drive(-6.0); // backs up from loader, might need to tune this
  wait(CHAIN);
  set_piston(piston_loader, false);

  //set_turn({0,-8}, rev, TURN_SPEED); // this needs tuning
  // I think replacing above with...
  set_turn(315, TURN_SPEED);
  //... would be much better, and then just tune the angle value from 315 degrees
  wait(QUICK);
  set_drive(-50.0, 127); // backing up into the goal, might be too big or too small
  wait(QUICK);
  set_piston(piston_scorer, true);
  set_rollers(600, -600, -600);
  wait(150);
  set_rollers(SCORE_MID);
  wait(1750);
  set_drive(22.0); // if u change the -50.0 degrees, change this in the opposite direction accordingly
  wait(CHAIN);
  set_turn(270); //turns so snacky is in goal
  // *You MIGHT have to put the snacky down again, uncomment this line*
  set_piston(piston_wing, true);
  wait(CHAIN);
  set_drive(-16.0);
  wait();

  set_piston(piston_wing, true);
  set_piston(piston_scorer, false);
}

// this is literally the same as the top but mirrored, except for the end.
void sixThreeRight() {
  set_position(-47, -16, 90);

  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, -24.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(250);
  set_piston(piston_loader, true);
  wait(300, false);
  set_piston(piston_loader, false);
  wait();

  set_mtp({-6, -43}, DRIVE_SPEED);
  wait(125);
  wait();


  set_drive(-15.0, DRIVE_SPEED);
  wait(QUICK);
  //set_piston(piston_loader, false);

  set_mtp({-44, -47.25}, DRIVE_SPEED, fwd, true);
  set_piston(piston_loader, true);
  wait(CHAIN);
  
  set_turn({-25, -48}, rev, TURN_SPEED);
  wait(CHAIN);

  set_boom({-25, -48, 90}, DRIVE_SPEED, rev);
  wait();
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(SCORE);
  wait(1700);
  set_rollers(INTAKE);

  set_boom({-60, -48, 270}, 125);
  set_rollers(INTAKE);
  set_piston(piston_loader, true);
  wait(CHAIN);
  // set_drive(-0.25);
  // wait(CHAIN);
  set_drive(-4.0); //may need to tune this valud
  wait(CHAIN);
  set_piston(piston_loader, false);

  // This turns to the goal, should change it to an angle instead
  //set_turn({0,14}, fwd, TURN_SPEED);
  //I think replace it with this line and tune the angle
  set_turn(42.5, TURN_SPEED);
  wait();
  set_drive(48.0, 127); //might be going too far or not far enough who knows, can tune
  wait(QUICK);
  set_rollers(-600);
  wait(100);
  set_rollers(INTAKE);
  wait(100);
  set_rollers(OUTTAKE);
  wait(1750);
  set_drive(1.0);
  wait();
 
  set_piston(piston_wing, true);
  set_drive(-22.0);
  wait(CHAIN);
  set_turn(90);
  wait(CHAIN);
  set_drive(17.0); //this last value might be too big or too small.
  wait();
  set_turn(45);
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
  set_piston(piston_wing, false);
  set_piston(piston_scorer, false);
}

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
  set_rollers(600, 600, -450);
}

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
  set_rollers(SCORE); 
  wait(700);
  set_boom({-50, 40, 269}, DRIVE_SPEED);
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(INTAKE);
  wait();
  set_drive(16.0, 60);
  wait(CHAIN);
  set_rollers(300, -600);
  set_turn(270);
  set_drive(-30.0);
  wait(CHAIN);
  set_rollers(SCORE);
  wait(75);
  set_rollers(OUTTAKE);
  wait(100);
  set_rollers(SCORE);
  wait(75);
  set_rollers(OUTTAKE);
  wait(100);
  set_rollers(SCORE);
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
  set_rollers(SCORE);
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
  set_piston(piston_loader, false);
  set_drive(4.0, 125);
  wait(CHAIN);

  set_mtp({-13, 23.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(650);
  set_piston(piston_loader, true);
  wait();

  set_drive(-15.0, DRIVE_SPEED);
  wait(QUICK);
  //set_piston(piston_loader, false);

  set_mtp({-44, 47}, 75, fwd, true);
  wait(CHAIN);
  
  set_turn(270);
  wait(CHAIN);

  //set_drive(-16, DRIVE_SPEED, false, false);
  // set_boom({-26, 47, 270}, 125, rev);
  // wait(CHAIN);
  // set_rollers(SCORE);
  // wait(2000);
  // set_rollers(INTAKE);

  // set_boom({-60.5, 47, 270}, 127);
  set_piston(piston_loader, true);
  set_drive(5.0);
  wait();
  // set_drive(-1.0);
  // wait();
  // set_drive(1.5, 127);
  // wait();
  set_drive(-30.0, 127);
  wait(CHAIN);
  set_rollers(SCORE);
  wait(250);
  set_rollers(OUTTAKE);
  wait(100);
  wait(1000);

  set_turn(180);
  wait();
  set_drive(3.0);
  wait();
  set_turn(260);
  wait();
  set_drive(-20.0);
  wait();
  
  if (matchState != AUTO) set_piston(piston_loader, false);
}

void right7() {
  set_position(-47, -16, 90);

  set_drive(4.0, 127);
  wait(CHAIN);

  set_mtp({-13, -23.5}, 75, fwd, true);
  set_rollers(INTAKE);
  wait(500);
  set_piston(piston_loader, true);
  wait(QUICK);

  set_drive(-15.0, 127);
  wait(CHAIN);
  //set_piston(piston_loader, false);

  set_mtp({-44, -47}, DRIVE_SPEED, fwd, true);
  wait();
  
  // set_turn({-25, -47}, rev, TURN_SPEED);
  // wait(CHAIN);

  // //set_drive(-16, DRIVE_SPEED, false, false);
  // set_boom({-26, -47, 90}, 125, rev);
  // wait();
  // set_rollers(SCORE);
  // wait(2000);
  set_rollers(INTAKE);
  set_turn(270);
  wait(CHAIN);

  // set_boom({-60.5, -47, 270}, 125);
  set_drive(12.0, 80);
  set_piston(piston_loader, true);
  wait();
  // set_drive(1.0, 127);
  // wait(QUICK);
  // set_mtp({-26, -47}, 127, rev);
  set_drive(-2.0, 127);
  wait(750);
  set_turn(268);
  wait();
  set_rollers(OUTTAKE, 90);
  set_drive(-27.0, 127);
  wait(800);
  /*set_rollers(INTAKE);
  set_rollers(OUTTAKE);*/
  wait(100);
  set_rollers(SCORE);
  wait(CHAIN);
  wait(1700);
  set_piston(piston_loader, false);

  set_turn(180);
  wait();
  set_drive(5.0, 127);
  wait();
  set_turn(260);
  wait();
  set_drive(-18.0, 127);
  wait();
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  set_piston(piston_wing, false);
  set_piston(piston_scorer, false);
  set_piston(piston_loader, false);

}

void skills() {
  int loadSpeed = 50;
  int unjamTime = 125;

  set_position( -62.5, 14.5,180);

  wait();

  if (matchState == AUTO) {
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_COAST);
    set_piston(piston_wing, true);
    set_piston(piston_wing2, true);
    set_piston(piston_scorer, false);
    set_piston(piston_loader, false);
  }
  
  set_rollers(INTAKE);
  
  set_drive(-7, 110, false);
  wait(CHAIN);
  set_turn(185, 110,shortest,false);
  wait(CHAIN);

  //clear park zone
  set_drive(7, 100, false);
  wait();

  drive_until_distance(938, DRIVE_FWD, SENSOR_FRONT, 70);

  set_turn(180, DRIVE_SPEED,shortest,true);
  wait();
  wait(500);
  
  pros::lcd::print(3, "Distance: %d", front_distance.get_distance());

  int walldistance = 843;
  drive_until_distance(walldistance, DRIVE_REV, SENSOR_FRONT, DRIVE_SPEED);

  wait();

  //wall reset
  set_turn(270, DRIVE_SPEED,shortest,true);
  wait();
  set_drive(127);
  wait(500);
  set_drive(0);

  //drive away from wall a bit
  set_drive(-15, DRIVE_SPEED, false);
  wait();

  //go to mid goal from the side
  set_turn(230, DRIVE_SPEED,shortest,true);
  wait();
  set_rollers(STOP);
  set_drive(-40, DRIVE_SPEED, true);
  wait();


  //curve to help align to mid goal
  const double target = 138.0;
  const double tole = 4.0;
  int stable = 0;

  while (true) {
    double h = imu.get_heading();
    double error = fmod((h - target + 540.0), 360.0) - 180.0;

    if (fabs(error) <= tole) stable++;
    else stable = 0;

    if (stable >= 3) break;

    pros::delay(10);

    chassis.drive_set(30,-90);
    wait(300);
    chassis.drive_set(10,10);
    wait(300);
  }

  chassis.drive_set(0,0);

  set_turn(315, DRIVE_SPEED,shortest,true);
  wait();
  
  //unjam rollers
  set_rollers(-600);
  wait(100);
  set_rollers(INTAKE);
  wait(100);
  set_rollers(-600);
  wait(100);
  set_rollers(INTAKE);

  //go forward a bit to intake one ball
  set_drive(5, DRIVE_SPEED, true);
  wait();

  //go back to goal
  set_drive(-4, DRIVE_SPEED, true);
  wait();

  //score the mid goal
  sevenmid();



  //intake the rest of the blocks and go towards the match loader
  set_rollers(INTAKE);
  set_drive(50, DRIVE_SPEED, true);
  wait();
  drive_until_distance(300, DRIVE_FWD, SENSOR_FRONT, DRIVE_SPEED);
  wait();

  //turn towards match loader
  set_turn(270, DRIVE_SPEED,shortest,true);
  wait();

  //SCORE
  drive_until_distance(740, DRIVE_REV, SENSOR_FRONT, loadSpeed);

  set_drive(-8); //gentle back push while scoring
  set_rollers(OUTTAKE); //unjam
  wait(150);
  set_rollers(SCORE); //score
  wait(2000);
  set_drive(0);
  wait();

  
  //MATCH LOAD
  set_rollers(INTAKE);
  set_drive(10, DRIVE_SPEED, true);
  wait();
  if(matchState == AUTO) {
    set_piston(piston_loader , true); 
  }  
  loaderdrive(loadSpeed, 1500);
  wait();

  //back away from match loader
  set_drive(-20, DRIVE_SPEED, true);
  wait();


  // //score again

  // //drive into goal
  // drive_until_distance(780, DRIVE_REV, SENSOR_FRONT, loadSpeed);

  // set_drive(-8); //gentle back push while scoring
  // set_rollers(OUTTAKE); //unjam
  // wait(150);
  // set_rollers(SCORE); //score
  // wait(2000);
  // set_drive(0);
  // wait();

  // set_drive(10, DRIVE_SPEED, true); //drive away from goal
  // wait();



  //DRIVE TO OTHER SIDE OF FIELD
  set_turn(250, DRIVE_SPEED,shortest,true); //turn towards wall
  wait();
  set_drive(-60, DRIVE_SPEED, true); //long drive to other side of field
  wait();
  drive_until_distance(620, DRIVE_REV, SENSOR_BACK,DRIVE_SPEED); //drive until back distance is correct distance too wall

  //wall reset, back against wall
  set_turn(180, DRIVE_SPEED,shortest,true);
  set_drive(-127);
  wait(700);
  set_drive(0);

  //drive in front of match loader
  drive_until_distance(460, DRIVE_FWD, SENSOR_BACK, DRIVE_SPEED);
  wait();

  //SCORE GOAL
  //turn to goal
  set_turn(90, DRIVE_SPEED,shortest,true);
  //drive to goal
  drive_until_distance(740, DRIVE_REV, SENSOR_FRONT, DRIVE_SPEED);
  wait();

  // set_drive(-3);

  //score
  set_drive(-8); //gentle back push while scoring
  set_rollers(OUTTAKE); //unjam
  wait(150);
  set_rollers(SCORE); //score
  wait(2000);
  set_drive(0);
  wait();

  
  //MATCH LOAD
  set_rollers(INTAKE);
  set_drive(10, DRIVE_SPEED, true);
  loaderdrive(loadSpeed, 1500);
  wait();

  //SCORE AGAIN
  //back away from match loader
  set_drive(-20, DRIVE_SPEED, true);
  wait();
  //drive into goal
  drive_until_distance(740, DRIVE_REV, SENSOR_FRONT, DRIVE_SPEED);
  wait();

  // set_drive(-3);

  //score
  set_drive(-8); //gentle back push while scoring
  set_rollers(OUTTAKE); //unjam
  wait(150);
  set_rollers(SCORE); //score
  wait(2000);
  set_drive(0);
  wait();
  
  set_position(25,46, 90);

  //CLEAR PARK ZONE

  //go to park zone
  set_boom({63,16,170}, DRIVE_SPEED,fwd,false);

  //drive through it


  
}


void evanright() {
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  
  int loadSpeed = 50;
  int unjamTime = 125;

  set_position( -48, -12.5,180);


  set_drive(28.0, DRIVE_SPEED, true);

  if (matchState == AUTO) {
    set_piston(piston_wing, true);
    set_piston(piston_wing2, true);
  }

  wait();

  const int target_mm = 410;

  // Phase 1: approach fast
  chassis.drive_set(40, 40);
  while (front_distance.get_distance() > 560) {  // "gate" distance
    pros::delay(20);
  }
  chassis.drive_set(0, 0);
  pros::delay(60); // let inertia die

  // Phase 2: compute remaining and finish slowly with encoders
  int d = front_distance.get_distance();              // current mm from wall
  double remaining_in = (d - target_mm) / 25.4;       // inches to move forward

  // subtract a small lead to cancel sensor lag + roll
  remaining_in -= 1.5;  // tune 1.0–2.5 depending on your robot

  // clamp so you don't do something crazy if sensor glitches
  if (remaining_in < 0) remaining_in = 0;
  if (remaining_in > 12) remaining_in = 12;

  set_drive(remaining_in, 55, true, true);  // correction=true => your pid_odom_set
  wait();


  
  set_turn(270, DRIVE_SPEED,shortest,true);
  wait();

  set_rollers(INTAKE);

  set_piston(piston_loader, true);


  // --- Drive into match loader (sensor gate + encoder finish) ---
  const int loader_target_mm = 160;   // adjust to the distance you want when "in" the loader
  const int loader_gate_mm   = 320;   // when to start the slow finish
  const double loader_lead_in = 0.6;  // small lead for roll-in (tune 0.3–1.2)

  // Phase 1: push in using loadSpeed until we're near the loader
  chassis.drive_set(loadSpeed, loadSpeed);
  uint32_t t0 = pros::millis();
  while (front_distance.get_distance() > loader_gate_mm && (pros::millis() - t0) < 1500) {
    pros::delay(20);
  }
  chassis.drive_set(0, 0);
  pros::delay(60);

  // Phase 2: finish slowly using encoders (more accurate than sensor timing)
  int d2 = front_distance.get_distance();
  double remaining2_in = (d2 - loader_target_mm) / 25.4;
  remaining2_in -= loader_lead_in;

  // clamp for safety
  if (remaining2_in < 0) remaining2_in = 0;
  if (remaining2_in > 10) remaining2_in = 10;

  set_drive(remaining2_in, loadSpeed, false, false);
  wait();

  // optional: keep a gentle push to stay seated in the loader
  chassis.drive_set(8, 8);
  wait(2000);
  chassis.drive_set(0, 0);
  



  // --- Back up until front distance is greater than 780mm ---
  chassis.drive_set(-loadSpeed, -loadSpeed);

  int stable = 0;
  uint32_t t1 = pros::millis();

  while (true) {
    int d = front_distance.get_distance(); // mm

    // require multiple consecutive reads over the goal
    if (d >= 780) stable++;
    else stable = 0;

    // exit when stable OR safety timeout
    if (stable >= 3) break;
    if (pros::millis() - t1 > 2000) break;

    pros::delay(20); // distance sensor-friendly
  }

  // stop + settle
  chassis.drive_set(0, 0);
  pros::delay(60);

  // --- Gentle push (forward) ---
  chassis.drive_set(-13, -13);
  set_rollers(OUTTAKE);
  wait(150);
  set_rollers(SCORE);
  wait(2000);
  set_rollers(INTAKE);
  chassis.drive_set(0, 0);
}

void sevenmid(){ //score seven in the middle goal, includes opening and closing the trapdoor
  //open door
  if(matchState == AUTO) {
    set_piston(piston_scorer, true);
    set_piston(piston_loader, true);
  }

  set_drive(1, 50, false, false);
  
  //get first ball down
  motor_intake1.move_velocity(-600);
  motor_intake2.move_velocity(-600);
  motor_intake3.move_velocity(-600);
  wait(100);

  //fast scoring for the first few balls
  motor_intake1.move_velocity(600);
  motor_intake2.move_velocity(250);
  motor_intake3.move_velocity(-400);
  wait(500);

  set_drive(3, 50, false, false); //small nudge forward to help balls fall
  wait();
  set_drive(-3, 50, true, false); //push back
  wait();

  //slow down for last few balls
  motor_intake1.move_velocity(600);
  motor_intake2.move_velocity(200);
  motor_intake3.move_velocity(-100);
  wait(3000);

  set_drive(4, 50, false, false); //small nudge forward to help balls fall
  wait(CHAIN);
  set_drive(-3, 50, true, false); //push back
  wait();
  set_drive(4, 30, false, false);
  wait();

  //close door
  if(matchState == AUTO) {
    set_piston(piston_scorer, false);
    set_piston(piston_loader, false);
  }
}