#include <cstdint>
#include <cmath>
#include "EZ-Template/util.hpp"
#include "controls.hpp"
#include "main.h"
#include "pros/rtos.hpp"
#include "subsystems.hpp"
#include "drive.hpp"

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
  chassis.pid_drive_constants_set(20.0, 0.0, 100.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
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


// . . .
// Make your own autonomous functions here!
// . . .


void Redright() { //Redright1qiqiuzhanling
  set_piston(piston_wing,true);      // wings up
  set_piston(piston_wing2,true);
  set_rollers(INTAKE);     // intake
  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, 70, 40, true);     // 第一个弧线吃球
  chassis.pid_wait_quick_chain();     // 快速响应
  pros::delay(200);     // 等待200毫秒
  set_piston(piston_loader,true);     // match loader down
  chassis.pid_drive_set(0.5_in, 127, true);  // 吸前三个球
  chassis.pid_wait_quick_chain();     
  chassis.pid_turn_set(140_deg, TURN_SPEED, true);     // 转到140度
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(21_in, 127, true);     // 直行121英寸  127的速度
  chassis.pid_wait_quick_chain();     
  chassis.pid_turn_set(180_deg, TURN_SPEED, true);     // 转到180度
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(12_in, 70, true);  // 进导入
  chassis.pid_wait_quick_chain();
  chassis.drive_set(60, 60);     // 底盘速度60.60
  pros::delay(800);  // 等待吸球800毫秒
  chassis.drive_set(0, 0);
  chassis.pid_drive_set(-10.5_in, 80, true);  // 后退贴长桥第一段
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(183_deg, TURN_SPEED, true);     // 转到183度
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-10_in, 80, true);     // 后退贴长桥第二段
  chassis.pid_wait_quick_chain();
  chassis.drive_set(-50, -50);
  pros::delay(200);     // 等待200毫秒
  set_rollers(SCORE);
  pros::delay(2300);     // 等待2.3秒
  chassis.pid_drive_set(8_in, 80, true);  // 钩子进占领  离开长桥
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(132_deg, TURN_SPEED, true);     // 底盘跑到132度
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-5.5_in, 80, true);     // 底盘后退
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(180_deg, TURN_SPEED, true);     // 底盘跑到180度
  chassis.pid_wait_quick_chain();
  set_piston(piston_wing, false);
  chassis.pid_drive_set(-20_in, 60, true);     // 后退钩
  chassis.pid_wait_quick_chain();
}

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

void sawp() {
  chassis.drive_angle_set(180); //set to 180 at start
  imu.set_heading(180);

  int threeballtime = 350;

  set_rollers(INTAKE);
  
  if(matchState==AUTO) {
    set_piston(piston_loader,false);
    set_piston(piston_scorer,false);
    set_piston(piston_park,false);
  }

  chassis.pid_drive_set(16,127,false); //take alliance ball
  chassis.pid_wait_quick_chain();
    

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

  chassis.pid_drive_set(remaining_in, 55, false, false);
  chassis.pid_wait();


  //turn towards match loader
  chassis.pid_turn_set(270,TURN_SPEED);
  set_piston(piston_loader,true);
  chassis.pid_wait();

  //drive into matchloader
  set_rollers(INTAKE);
  if(allianceColor==BLUE) {
    loaderdrive(80, 1500, BallMode::BLUE_ONLY);
  } else {
    loaderdrive(80, 1500, BallMode::RED_ONLY);
  }

  set_rollers(STOP);
  set_piston(piston_loader,false);

  chassis.drive_set(-127,-127);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(STOP);
  chassis.drive_set(0,0);

  chassis.pid_turn_set(270,TURN_SPEED);
  chassis.pid_wait();


  //go to goal
  
  chassis.pid_drive_set(-8,127,false);
  chassis.pid_wait_quick_chain();
  
  //score
  chassis.drive_set(-50,-50);
  set_rollers(SCORE);
  pros::delay(200);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(500);
  chassis.drive_set(0,0);

  //get right 3 stack ===========

  //swing to right 3 stack =======

  //reset coordinate — take 3 quick samples of front+left (interleaved) and average to reduce noise
  int sumF = 0;
  int sumL = 0;
  for (int i = 0; i < 3; ++i) {
    sumF += front_distance.get_distance();
    sumL += left_distance.get_distance();
    // no delays to keep sampling fast; add a small pros::delay(ms) here if your sensors need settling
  }
  int favg = sumF / 3;
  int lavg = sumL / 3;

  float x = -70.0f + ((favg / 25.4f) + FRONT_DISTANCE_OFFSET);
  float y = -70.0f + ((lavg / 25.4f) + LEFT_DISTANCE_OFFSET);
  float t = imu.get_heading();

  chassis.odom_xyt_set(x,y,t);  
  wait();

  //swing out of goal
  chassis.pid_swing_set(RIGHT_SWING,0,127,0);
  set_rollers(INTAKE);
  chassis.pid_wait();

  //go to stack
  chassis.pid_odom_set({{-20,-20},fwd,90},false);
  chassis.pid_wait();

  //go to left 3 stack
  chassis.pid_odom_set({{-23,20},fwd,127},false);
  chassis.pid_wait();
  set_piston(piston_loader,true);
  
  //mid goal =======
  //turn to middle goal
  // compute bearing to field point (-8, 8) and turn there instead of a hardcoded angle

  // const float tx = -8.0f;
  // const float ty =  8.0f;
  // float cx = chassis.odom_x_get();
  // float cy = chassis.odom_y_get();
  // float ang = atan2f(ty - cy, tx - cx) * 180.0f / (float)M_PI;
  // if (ang < 0.0f) ang += 360.0f;

  chassis.pid_turn_set(-45, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  

  //back up into mid goal
  chassis.pid_drive_set(-3,127,false);
  chassis.pid_wait_quick_chain();

  //score mid goal
  chassis.drive_set(-40,-40);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(SCORE_MID_SLOW);
  pros::delay(800);
  chassis.drive_set(0,0);

  //last loader and goal ===========
  //drive to loader
  chassis.pid_turn_set(-45, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  
  chassis.pid_drive_set(43,127,false);
  set_rollers(INTAKE);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-45,TURN_SPEED);
  chassis.pid_wait();


  // ---- 3-sample average (mm) ----
  int sumF2 = 0, sumR = 0;
  for (int i = 0; i < 3; ++i) {
    sumF2 += front_distance.get_distance();
    sumR += right_distance.get_distance();
    // pros::delay(10);
  }
  int favg2 = sumF2 / 3;
  int ravg = sumR / 3;

  // ---- convert to inches + offsets (center -> sensor face) ----
  float df = (favg2 / 25.4f) + FRONT_DISTANCE_OFFSET;
  float dr = (ravg / 25.4f) + RIGHT_DISTANCE_OFFEST;

  // ---- field walls ----
  const float XMIN = -70.0f, XMAX = 70.0f;
  const float YMIN = -70.0f, YMAX = 70.0f;

  // ---- IMU -> field angle ----
  // You confirmed: IMU=90° means facing x = -70
  float imuDeg = imu.get_heading();
  float fieldDeg = 180.0f - imuDeg;
  while (fieldDeg < 0) fieldDeg += 360.0f;
  while (fieldDeg >= 360.0f) fieldDeg -= 360.0f;

  float theta = fieldDeg * (float)M_PI / 180.0f;

  // ---- sensor rays in field coords ----
  float fx = cos(theta), fy = sin(theta);        // FRONT
  float rx = sin(theta), ry = -cos(theta);       // RIGHT

  // ---- start from current pose (fallback-safe) ----
  float x2 = currentPoint.x;
  float y2 = currentPoint.y;

  // ================= FRONT sensor constraint =================
  if (fabs(fx) > fabs(fy)) {
    // hits an X wall
    float XW = (fx < 0) ? XMIN : XMAX;
    // x + df*fx = XW  ->  x = XW - df*fx
    x2 = XW - df * fx;
  } else {
    // hits a Y wall
    float YW = (fy < 0) ? YMIN : YMAX;
    // y + df*fy = YW  ->  y = YW - df*fy
    y2 = YW - df * fy;
  }

  // ================= RIGHT sensor constraint =================
  if (fabs(rx) > fabs(ry)) {
    // hits an X wall
    float XW = (rx < 0) ? XMIN : XMAX;
    x2 = XW - dr * rx;
  } else {
    // hits a Y wall
    float YW = (ry < 0) ? YMIN : YMAX;
    y2 = YW - dr * ry;
  }

  // ---- Final safety: only overwrite axes that stayed reasonable ----
  bool xOK = (x2 >= XMIN - 3 && x2 <= XMAX + 3);
  bool yOK = (y2 >= YMIN - 3 && y2 <= YMAX + 3);

  float xSet = xOK ? x2 : currentPoint.x;
  float ySet = yOK ? y2 : currentPoint.y;

  // ---- Reset odom (always happens) ----
  chassis.odom_xyt_set(xSet, ySet, imuDeg);
  wait();





  
  //drive into matchloader
  chassis.pid_odom_boomerang_set({{-45,47,270},fwd,127},false);
  chassis.pid_wait();

  chassis.pid_turn_set(270,90);
  chassis.pid_wait();
  
  set_piston(piston_loader,true);
  set_rollers(INTAKE);

  if(allianceColor==BLUE) {
    loaderdrive(80, 1500, BallMode::BLUE_ONLY);
  } else {
    loaderdrive(80, 1500, BallMode::RED_ONLY);
  }

  set_rollers(STOP);
  set_piston(piston_loader,false);

  chassis.drive_set(-127,-127);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(STOP);
  chassis.drive_set(0,0);

  chassis.pid_turn_set(270,TURN_SPEED);
  chassis.pid_wait();

  
  //go to goal
  
  chassis.pid_drive_set(-8,127,false);
  chassis.pid_wait_quick_chain();
  
  //score
  chassis.drive_set(-50,-50);
  set_rollers(SCORE);
  pros::delay(200);
  set_rollers(OUTTAKE);
  pros::delay(300);
  set_rollers(SCORE);
  wait(1000);
  // while((pros::millis() - auto_start_time) < 14500) {
  //   pros::delay(10);
  // }
  // chassis.drive_set(0,0);

  //drive away from goal at last second

  chassis.pid_drive_set(4,127,false);
  chassis.pid_wait_quick_chain();

 
}

void skills() {
  chassis.drive_angle_set(-90_deg); //set to -90 at start
  //start pointing left on park zone

  //skills start:
  chassis.pid_drive_set(31_in, 80, true);
  chassis.pid_wait();
  chassis.pid_turn_set(-177_deg, 60);
  set_rollers(INTAKE);
  set_piston(piston_loader, true);
  chassis.pid_wait_quick_chain();
  chassis.drive_set(50, 50); //left loader
  pros::delay(750);
  chassis.drive_set(30, 30);
  pros::delay(800);
  chassis.drive_set(0, 0);
  chassis.pid_turn_set(-177_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(-8_in, 70, true);
  chassis.pid_wait();
  set_piston(piston_loader, false);
  set_rollers(STOP);
  /////////////////////////////////////////////////wall reset
  // chassis.pid_turn_set(-90_deg, TURN_SPEED);
  // chassis.pid_wait();
  // chassis.pid_drive_set(12_in, 70, true);
  // chassis.pid_wait();

  chassis.pid_turn_set(-40_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(15_in, 127, false);
  chassis.pid_wait_quick_chain();
  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, 70,60);
  chassis.pid_wait_quick_chain();
  //go across field forward, to other end of left long goal
  chassis.pid_drive_set(65_in, 127, true);
  chassis.pid_wait_until(40_in);
  set_rollers(INTAKE);
  chassis.pid_wait_until(50_in);
  chassis.pid_speed_max_set(40);
  chassis.pid_wait();

  chassis.pid_turn_set(-45, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-17, 70, true);
  chassis.pid_wait();
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
  //////////////////////////////////////////////////////first score
  chassis.drive_set(-50, -50); 
  pros::delay(700);
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick();
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(750);
  set_rollers(UNJAM);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(1500);
  chassis.drive_set(0, 0);
  
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  //////////////////////////////////////other side matchloader
  set_piston(piston_loader, true);
  set_rollers(INTAKE);
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_drive_set(24_in, 50, true);
  chassis.pid_wait_quick_chain();
  chassis.drive_set(25, 25); 
  pros::delay(2500);

  //////////////////////////////////score the second match loader's balls
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-24_in, 60, true);
  chassis.pid_wait_quick_chain();
  chassis.drive_set(-30, -30);
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  pros::delay(200);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(200);
  set_rollers(UNJAM);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(2300);
  chassis.drive_set(0, 0); 
  set_rollers(STOP);
  set_piston(piston_loader, false);
  chassis.pid_wait_quick_chain();


  
  ///////////////////////////////////////////go across field for third loader

  //leave goal
  set_rollers(SCORE);
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(8_in, 60, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(87_deg, TURN_SPEED);
  chassis.pid_wait();

  //drive across
  chassis.pid_drive_set(87_in, 127, true); //tune based on field
  chassis.pid_wait_until(70_in);
  chassis.pid_speed_max_set(60);
  set_rollers(STOP);
  chassis.pid_wait_until(80_in);
  set_rollers(INTAKE);
  chassis.pid_speed_max_set(40);
  chassis.pid_wait_quick_chain();

  ///////////////////////////////////////////third loader
  chassis.pid_turn_set(0_deg, TURN_SPEED);
  set_rollers(INTAKE);
  set_piston(piston_loader, true);
  chassis.pid_wait();
  chassis.pid_drive_set(16_in, 60, true);
  chassis.pid_wait_quick_chain();
  chassis.drive_set(30, 30); 
  pros::delay(1600);
  chassis.drive_set(0, 0);

  ///////////////////////////////////wall reset
  chassis.pid_drive_set(-6_in, 70, true);
  chassis.pid_wait_quick_chain();
  set_piston(piston_loader, false);
  // chassis.pid_turn_set(90_deg, TURN_SPEED);
  // chassis.pid_wait();

  // chassis.pid_drive_set(10_in, 70, true);
  // chassis.pid_wait(); 

  

  ///////////////////////////////go across field back to starting side, right long goal
  set_rollers(STOP);

  chassis.pid_turn_set(140_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(15_in, 127, true);
  chassis.pid_wait_quick_chain();

  chassis.pid_swing_set(ez::LEFT_SWING, 180, 70,60);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(60_in, 110, true);
  chassis.pid_wait_until(40_in);
  set_rollers(INTAKE);
  chassis.pid_wait_until(50_in);
  chassis.pid_speed_max_set(40);
  chassis.pid_wait();

  //wall reset
  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_drive_set(4_in, 70, false);
  chassis.pid_wait_quick_chain();

  chassis.pid_drive_set(-16_in, 60, true);
  chassis.pid_wait();
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_wait();

  ////////////////////////////////////////score third match loader's balls
  set_piston(piston_loader, true);

  chassis.drive_set(-50, -50); 
  pros::delay(1000);
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_wait_quick();
  set_rollers(UNJAM);
  pros::delay(200);
  set_rollers(SCORE);
  pros::delay(2500);
  chassis.drive_set(0, 0);
  set_rollers(INTAKE);
  //////////////////////////////////////last match loader
  set_piston(piston_loader, true);
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_drive_set(24_in, 60, true);
  chassis.pid_wait_quick_chain();
  chassis.drive_set(50, 50); 
  pros::delay(2500);

  //////////////////////////////////last score
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_wait();
  chassis.pid_drive_set(-24_in, 70, true);
  chassis.pid_wait_quick_chain();
  chassis.drive_set(-30, -30);
  chassis.pid_turn_set(180_deg, TURN_SPEED);
  chassis.pid_wait_quick();
  set_rollers(UNJAM);
  pros::delay(200); 
  set_rollers(SCORE);
  pros::delay(1000);
  set_rollers(UNJAM);
  pros::delay(200); 
  set_rollers(SCORE);
  pros::delay(2000);
  chassis.drive_set(0, 0); 
  set_rollers(STOP);
  set_piston(piston_loader, false);

  ///////////////////////////go park
  chassis.pid_drive_set(17_in, 127, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-130_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  set_rollers(INTAKE);
  chassis.drive_set(127,127);
  pros::delay(900);
  chassis.drive_set(0,0);
  chassis.pid_turn_set(-91_deg, TURN_SPEED);
  set_piston(piston_loader, true);
  chassis.pid_wait_quick_chain();
  drive_until_distance(1620, DRIVE_FWD, SENSOR_FRONT,100,false);
  set_piston(piston_loader, false);
}

void loader() { //loader color sensor test
  set_piston(piston_loader,true);
  set_rollers(INTAKE);
  
  //default to red alliance
  if(allianceColor==BLUE) {
    loaderdrive(50, 1500, BallMode::BLUE_ONLY);
  } else {
    loaderdrive(50, 1500, BallMode::RED_ONLY);
  }
  set_rollers(STOP);
  set_piston(piston_loader,false);


  chassis.drive_set(-127,-127);
  set_rollers(OUTTAKE);
  pros::delay(200);
  set_rollers(STOP);
  chassis.drive_set(0,0);
}