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
void doNothing() {
  set_drive(0, 0);
  set_turn(0);
}
/*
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
  set_drive(26, 70);
  wait(CHAIN);
  set_drive(-0.5, 50);
  wait();
  set_turn(315);
  wait();
  set_drive(-19, 60);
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
  set_drive(40.5, DRIVE_SPEED);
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
    set_turn(thetaturn+180, 70);
    wait();
    //pythagorean theorem to get distance
    float distBack = -sqrt(dx * dx + dy * dy);
    //offsets to account for robot dimensions
    set_drive(distBack+3.5, DRIVE_SPEED);
    wait();
  }
  set_turn(85, 90);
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
  set_turn(90);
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
  set_turn(90);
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
  set_turn(180);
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
  set_turn(89, TURN_SPEED);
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
  set_turn(50);
  wait(CHAIN);
  set_drive(-30, 127);
  wait(CHAIN);
  set_turn(90, TURN_SPEED);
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
    set_turn(thetaturn+180, 60);
    wait();

    // Pythagorean theorem to get distance
    float distBack = -sqrt(dx * dx + dy * dy);
    
    // Drive backwards to the goal
    set_drive(distBack-3.5, DRIVE_SPEED);
    wait();
  }
    set_turn(270, 90);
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
   if(matchState == AUTO){
      set_piston(piston_loader, false);
    }
    set_drive(10, DRIVE_SPEED);
    wait(CHAIN);
    set_turn(315);
    wait(CHAIN);
    set_drive(21, DRIVE_SPEED);
    wait();
    set_turn(340);
    wait(CHAIN);
    set_drive(24.5, DRIVE_SPEED);
    wait();
    if(matchState == AUTO){
      set_piston(piston_loader, true);
    }
    set_drive(15, DRIVE_SPEED);
    wait(CHAIN);
  }
  */


void skills(){
  //start point at -49.25 13.25 90
  chassis.odom_xyt_set(-49.25, 13.25, 90);
  set_drive(17, DRIVE_SPEED, true);
  set_rollers(INTAKE);
  wait(CHAIN);
  set_turn(45, TURN_SPEED);
  wait();
  set_drive(13.62, 60);
  wait();
  wait(100);
  set_turn(315, TURN_SPEED);
  wait();
  set_drive(-15.22, 90);
  wait();
  set_piston(piston_loader, true);
  wait(100);
  set_rollers(OUTTAKE);
  wait(200);
  set_rollers(SCORE_MID_SLOW);
  wait(1500);
  set_drive(42, DRIVE_SPEED);
  wait();
  set_swing(ez::LEFT_SWING, 0, 127, 0);
  wait(); 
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
