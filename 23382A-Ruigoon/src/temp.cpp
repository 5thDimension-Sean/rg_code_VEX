
// void skills() {
//   chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  
//   int loadSpeed = 50;
//   int unjamTime = 125;

//   set_position( -48, -12.5,180);

//   set_piston(piston_wing, true);
//   set_piston(piston_wing2, true);
//   wait();

//   set_drive(28.0, DRIVE_SPEED, true);
//   wait();


  
//   const int target_mm = 410;

//   // Phase 1: approach fast
//   chassis.drive_set(40, 40);
//   while (front_distance.get_distance() > 560) {  // "gate" distance
//     pros::delay(20);
//   }
//   chassis.drive_set(0, 0);
//   pros::delay(60); // let inertia die

//   // Phase 2: compute remaining and finish slowly with encoders
//   int d = front_distance.get_distance();              // current mm from wall
//   double remaining_in = (d - target_mm) / 25.4;       // inches to move forward

//   // subtract a small lead to cancel sensor lag + roll
//   remaining_in -= 1.5;  // tune 1.0–2.5 depending on your robot

//   // clamp so you don't do something crazy if sensor glitches
//   if (remaining_in < 0) remaining_in = 0;
//   if (remaining_in > 12) remaining_in = 12;

//   set_drive(remaining_in, 55, true, true);  // correction=true => your pid_odom_set
//   wait();


  
//   set_turn(270, DRIVE_SPEED,shortest,true);
//   wait();

//   set_rollers(INTAKE);

//   set_piston(piston_loader, true);


//   // --- Drive into match loader (sensor gate + encoder finish) ---
//   const int loader_target_mm = 160;   // adjust to the distance you want when "in" the loader
//   const int loader_gate_mm   = 320;   // when to start the slow finish
//   const double loader_lead_in = 0.6;  // small lead for roll-in (tune 0.3–1.2)

//   // Phase 1: push in using loadSpeed until we're near the loader
//   chassis.drive_set(loadSpeed, loadSpeed);
//   uint32_t t0 = pros::millis();
//   while (front_distance.get_distance() > loader_gate_mm && (pros::millis() - t0) < 1500) {
//     pros::delay(20);
//   }
//   chassis.drive_set(0, 0);
//   pros::delay(60);

//   // Phase 2: finish slowly using encoders (more accurate than sensor timing)
//   int d2 = front_distance.get_distance();
//   double remaining2_in = (d2 - loader_target_mm) / 25.4;
//   remaining2_in -= loader_lead_in;

//   // clamp for safety
//   if (remaining2_in < 0) remaining2_in = 0;
//   if (remaining2_in > 10) remaining2_in = 10;

//   // use your odom correction
//   set_drive(remaining2_in, loadSpeed, true, false);
//   wait();

//   // optional: keep a gentle push to stay seated in the loader
//   chassis.drive_set(8, 8);
//   wait(2000);
//   chassis.drive_set(0, 0);
  
  

  
// }