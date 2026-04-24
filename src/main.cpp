#include "main.h"
#include <string>
#include "EZ-Template/sdcard.hpp"
#include "EZ-Template/util.hpp"
#include "autons.hpp"
#include "controls.hpp"
#include "liblvgl/llemu.hpp"
#include "particle_filter_mcl.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/optical.h"
#include "pros/rtos.hpp"
#include "screen.hpp"
#include "subsystems.hpp"
#include <vector>
#include <cstdlib>
#include <string>

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// Autonomous stopwatch
uint32_t auto_start_time = 0;
uint32_t op_start_time = 0;

// Chassis constructor
ez::Drive chassis(
    // These are your drive motors, the first motor is used for sensing!
    {-11, -12, -13},     // Left Chassis Ports (negative port will reverse it!)
    {20, 19, 18},  // Right Chassis Ports (negative port will reverse it!)

    14,      // IMU Port
    3.25,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    450);   // Wheel RPM = cartridge * (motor gear / wheel gear)


void self_check() {
    std::string missing = "";

    // Intake motors
    if (!motor_intake1.is_installed()) missing += "In1 ";
    if (!motor_intake2.is_installed()) missing += "In2 ";
    if (!motor_intake3.is_installed()) missing += "In3 ";

    // Chassis motors (create temp Motor objects to check each port)
    int left_ports[] = {11, 12, 13};
    int right_ports[] = {20, 19, 18};
    for (int i = 0; i < 3; i++) {
        pros::Motor temp(left_ports[i]);
        if (!temp.is_installed()) missing += "L" + std::to_string(i + 1) + " ";
    }
    for (int i = 0; i < 3; i++) {
        pros::Motor temp(right_ports[i]);
        if (!temp.is_installed()) missing += "R" + std::to_string(i + 1) + " ";
    }

    // Sensors
    if (!imu.is_installed())            missing += "IMU ";
    if (!loadercolor.is_installed())     missing += "LdC ";
    if (!parkcolor.is_installed())       missing += "PkC ";
    if (!front_distance.is_installed())  missing += "FDs ";
    if (!rear_distance.is_installed())   missing += "BDs ";
    if (!left_distance.is_installed())   missing += "LDs ";
    if (!right_distance.is_installed())  missing += "RDs ";


    controller.clear_line(2);
    pros::delay(50); 

    // Print result on controller line 3
    if (missing.empty()) {
        controller.print(3, 0, "Self Check Pass");
    } else {
        controller.print(3, 0, "%s", missing.substr(0, 19).c_str());
    }
}

void initialize() {

  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(false);   // Enables modifying the controller curve with buttons on the joysticks
  chassis.opcontrol_drive_activebrake_set(0.0);   // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(DRIVE_CURVE, 0.0);  // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an SD card!)

  default_constants();
  
  //ez::as::auton_selector.autons_add({});

  auton_sel.selector_populate(std::vector<AutonObj>{
      {doNothing, "23382A", blue},
      {[] { threeplus3left(false); }, "3+3 left", yellow},
      {[] { threeplus3right(false); }, "3+3 right", red},
      {[] { right6(); }, "right 6", green},
      {[] { left6(); }, "left 6", green},


      {doNothing, "Use Distance", blue},
      {[] { threeplus3right(true); }, "3+3 right distance", red},
      {[] { threeplus3left(true); }, "3+3 left distance", red},


      {doNothing, "MISC", blue},
      {sawp, "SAWP", yellow},
      {skills, "Skills", yellow},
      {skills2, "Skills 2", red},
      {[] { nudge(6); }, "Nudge 6", green},
      {[] { nudge(3); }, "Nudge 3", green},

      {doNothing, "Test", blue},
      {loader, "Loader test", gray},
      {mcltest, "MCL test", gray},
      {alignment, "Alignment test", gray},
      {colorsort, "Color sort", gray},
      {drive_example, "Drive example", gray},


      // {SAWP, "13 SAWP", black},
      // {sixThreeLeft, "6 + 3 Left", black},
      // {sixThreeRight, "6 + 3 Right", black},  
      // {fourFive, "4 + 5 middle", black},
      // {left7, "Left 7", black},
      // {right7, "Right 7", black},
      // {measure_offsets, "measure offsets", black},
  }
  );

  // Initialize chassis and auton selector
  chassis.opcontrol_curve_sd_initialize();
  chassis.drive_imu_calibrate(true);
  chassis.drive_sensor_reset();
  //ez::as::initialize();
  uiInit();
  
  auton_sel.selector_callback = sawp; //default code
  //ez::as::auton_selector_initialize();

  pros::Task pathViewer(pathViewerTask);
  pros::Task angleChecker(angleCheckTask);

  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");



  //self check
  self_check();


  motor_intake1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  motor_intake2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  motor_intake3.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
  set_rollers(SCORE);
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
  // . . .
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
  default_constants();
  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);    // Set the current position, you can start at a specific position with this
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency

  // Start the autonomous stopwatch
  auto_start_time = pros::millis();

  /*
  Odometry and Pure Pursuit are not magic

  It is possible to get perfectly consistent results without tracking wheels,
  but it is also possible to have extremely inconsistent results without tracking wheels.
  When you don't use tracking wheels, you need to:
   - avoid wheel slip
   - avoid wheelies
   - avoid throwing momentum around (super harsh turns, like in the example below)
  You can do cool curved motions, but you have to give your robot the best chance
  to be consistent
  */
  matchState = AUTO;
  auton_sel.selector_callback();
  //ez::as::auton_selector.selected_auton_call();  
}

/**
 * Simplifies printing tracker values to the brain screen
 */
void screen_print_tracker(ez::tracking_wheel *tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  // Check if the tracker exists
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());             // Make text for the tracker value
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());  // Make text for the distance to center
  }
  ez::screen_print(tracker_value + tracker_width, line);  // Print final tracker text
}

/**
 * Ez screen task
 * Adding new pages here will let you view them during user control or autonomous
 * and will help you debug problems you're having
 */
void ez_screen_task() {
  while (true) {
    // Only run this when not connected to a competition switch
    if (!pros::competition::is_connected()) {
      // Blank page for odom debugging
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        // If we're on the first blank page...
        if (ez::as::page_blank_is_on(0)) {
          // Display X, Y, and Theta
          ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                               "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                               "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
                           1);  // Don't override the top Page line

          // Display all trackers that are being used
          screen_print_tracker(chassis.odom_tracker_left, "l", 4);
          screen_print_tracker(chassis.odom_tracker_right, "r", 5);
          screen_print_tracker(chassis.odom_tracker_back, "b", 6);
          screen_print_tracker(chassis.odom_tracker_front, "f", 7);
        }
      }
    }

    // Remove all blank pages when connected to a comp switch
    else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
pros::Task ezScreenTask(ez_screen_task);

/**
 * Gives you some extras to run in your opcontrol:
 * - run your autonomous routine in opcontrol by pressing DOWN and B
 *   - to prevent this from accidentally happening at a competition, this
 *     is only enabled when you're not connected to competition control.
 * - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // PID Tuner
    // - after you find values that you're happy with, you'll have to set them in auton.cpp

    // Enable / Disable PID Tuner
    //  When enabled:
    //  * use A and Y to increment / decrement the constants
    //  * use the arrow keys to navigate the constants
    // if (master.get_digital_new_press(DIGITAL_X))
    //   chassis.pid_tuner_toggle();

    // Trigger the selected autonomous routine
    if (master.get_digital(DIGITAL_UP) && master.get_digital(DIGITAL_X)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  // This is preference to what you like to drive on
  chassis.drive_brake_set(MOTOR_BRAKE_COAST);
  op_start_time = pros::millis();
  // mcl_start(-42, 0,&front_distance, &rear_distance, &left_distance, &right_distance);

  while (true) {

    // Gives you some extras to make EZ-Template ezier
    ez_template_extras();

    //DRIVE CONTROL
    //chassis.drive_set(controlla.get_analog(ANALOG_LEFT_Y), controlla.get_analog(ANALOG_RIGHT_X)*0.75);
    int forward = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int turn    = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // deadband (important)
    if (abs(forward) < 10) forward = 0;
    if (abs(turn) < 10) turn = 0;

    // scale turning
    turn = turn * 0.95;

    chassis.drive_set(forward + turn, forward - turn);

    //chassis.drive_set(controlla.get_analog(ANALOG_LEFT_Y) * 0.12, controlla.get_analog(ANALOG_RIGHT_Y) * 0.12);
    //print(2, "Left: " + std::to_string(controlla.get_analog(ANALOG_LEFT_Y)));
    //print(3, "Right: " + std::to_string(controlla.get_analog(ANALOG_RIGHT_Y)));

    //INTAKE CONTROL
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      set_rollers(INTAKE);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      set_rollers(OUTTAKE);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
      set_rollers(OP_SCORE);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      set_rollers(SCORE_MID);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
      set_rollers(LOW_GOAL);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
      set_rollers(SCORE_MID_SLOW);
    } else {
      set_rollers(STOP);
    }

    //PISTON CONTROL
    if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
      set_piston(park_p,!park_p.get());
    }
    if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      set_piston(loader_p,!loader_p.get());
    }
    if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      set_piston(left_wing,!left_wing.get());
    }
    if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      set_piston(right_wing,!right_wing.get());
    }

    // if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
    //   set_piston(scorer_p,!scorer_p.get());
    // }

    //AUTO WING ALIGN
    if (master.get_digital(DIGITAL_LEFT)) {
      chassis.drive_angle_set(180_deg); 
      chassis.pid_drive_set(4_in, 127, true);
      chassis.pid_wait_quick_chain();
      chassis.pid_turn_set(135_deg, 127,true);
      chassis.pid_wait_quick_chain();
      chassis.pid_drive_set(-9_in, 127, true);
      chassis.pid_wait_quick_chain();
      chassis.pid_turn_set(177_deg, 127,true);
      chassis.pid_wait_quick_chain();
      set_piston(left_wing,false);
    }  else if (master.get_digital(DIGITAL_A)) {
      chassis.drive_angle_set(180_deg); 
      chassis.pid_drive_set(4_in, 127, true);
      chassis.pid_wait_quick_chain();
      chassis.pid_turn_set(-135_deg, 127,true);
      chassis.pid_wait_quick_chain();
      chassis.pid_drive_set(-10_in, 127, true);
      chassis.pid_wait_quick_chain();
      chassis.pid_turn_set(177_deg, 127,true);
      chassis.pid_wait_quick_chain();
      set_piston(right_wing,false);

    }

    //AUTO PARK
    if(pros::c::competition_is_connected()){
      if(pros::millis()-op_start_time > 104800.0002){ //after 1:44.8
        if(auton_sel.selector_name!="skills" || auton_sel.selector_name!="skills2") {
          park_p.set(true);
          left_wing.set(false);
        }
      }
    }
    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations!  Keep this ez::util::DELAY_TIME
  }
}
