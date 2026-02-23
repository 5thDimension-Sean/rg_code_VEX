// #include "main.h"
// #include <cmath>
// #include <vector>
// #include "drive.hpp"
// #include <cstdlib>
// #include <type_traits>
// #include "EZ-Template/util.hpp"
// #include "odom_reset.hpp"
// #include "main.h"  // IWYU pragma: keep
// #include "okapi/api/units/QAngle.hpp"
// #include "subsystems.hpp"

// // ============================================================================
// //                               CONFIGURATION
// // ============================================================================

// // Field Dimensions (inches)
// const double FIELD_BOUND_X = 70.0; 
// const double FIELD_BOUND_Y = 70.0;

// // -- SENSOR OFFSETS (Distance from Robot Center to Sensor Face) --
// // 1. FRONT SENSOR (Mounted on Front-Left corner, facing forward)
// const double FRONT_OFFSET_X = -3.75; // Left of center
// const double FRONT_OFFSET_Y = 7.75;  // Forward of center
// const double FRONT_ANGLE    = 0.0;  // Facing Forward

// // 2. RIGHT SENSOR (Mounted on Back-Right corner, facing right)
// const double RIGHT_OFFSET_X = 3.0;  // Right of center
// const double RIGHT_OFFSET_Y = -4.75; // Backward from center
// const double RIGHT_ANGLE    = -90.0; // Facing Right

// // 3. BACK SENSOR (Mounted on Back-Left corner, facing backward)
// const double BACK_OFFSET_X  = -5.25; // Left of center
// const double BACK_OFFSET_Y  = -5.25; // Backward from center
// const double BACK_ANGLE     = 180.0; // Facing Backward

// // 4. LEFT SENSOR (Mounted on Back-Left corner, facing left)
// const double LEFT_OFFSET_X  = -3.0; // Left of center
// const double LEFT_OFFSET_Y  = -4.75; // Backward from center
// const double LEFT_ANGLE     = 90.0;  // Facing Left

// // ============================================================================
// //                               HELPER FUNCTIONS
// // ============================================================================

// double toRad(double deg) { return deg * M_PI / 180.0; }

// // Robust averaging function
// double getAvgDistanceInches(pros::Distance& sensor) {
//   double sum = 0;
//   int validReadings = 0;
//   for (int i = 0; i < 3; i++) {
//     int reading_mm = sensor.get(); 
//     if (reading_mm > 10 && reading_mm < 2500) { 
//       sum += reading_mm;
//       validReadings++;
//     }
//     pros::delay(5); 
//   }
//   if (validReadings == 0) return -1.0; 
//   return (sum / validReadings) / 25.4; 
// }

// struct ResetResult {
//   bool validX; double newX;
//   bool validY; double newY;
// };

// // Internal structure to hold sensor config
// struct SensorConfig {
//   double reading;
//   double offsetX;
//   double offsetY;
//   double mountAngle;
// };

// // ============================================================================
// //                               CORE LOGIC
// // ============================================================================

// ResetResult calculateWallReset(double imuHeadingDeg, std::vector<SensorConfig> activeSensors) {
//   ResetResult result = {false, 0.0, false, 0.0};

//   // Convert IMU to Math Angle (Math = -IMU + 90)
//   double robotThetaMath = toRad(imuHeadingDeg + 90.0);

//   for (const auto& s : activeSensors) {
//     if (s.reading < 0) continue; // Skip invalid readings

//     // A. Global Direction
//     double sensorGlobalRad = robotThetaMath + toRad(s.mountAngle);
//     double dirX = cos(sensorGlobalRad);
//     double dirY = sin(sensorGlobalRad);

//     // B. Global Position of Sensor
//     double sensorGlobalX_Offset = s.offsetX * cos(robotThetaMath) - s.offsetY * sin(robotThetaMath);
//     double sensorGlobalY_Offset = s.offsetX * sin(robotThetaMath) + s.offsetY * cos(robotThetaMath);
    
//     // C. Vertical Walls (X = +/- 70)
//     if (std::abs(dirX) > 0.5) { 
//       double targetWallX = (dirX > 0) ? FIELD_BOUND_X : -FIELD_BOUND_X;
//       double calcRobotX = targetWallX - sensorGlobalX_Offset - (s.reading * dirX);
      
//       if (calcRobotX >= -FIELD_BOUND_X - 5 && calcRobotX <= FIELD_BOUND_X + 5) {
//          result.newX = calcRobotX;
//          result.validX = true;
//       }
//     }

//     // D. Horizontal Walls (Y = +/- 70)
//     if (std::abs(dirY) > 0.5) { 
//       double targetWallY = (dirY > 0) ? FIELD_BOUND_Y : -FIELD_BOUND_Y;
//       double calcRobotY = targetWallY - sensorGlobalY_Offset - (s.reading * dirY);
      
//       if (calcRobotY >= -FIELD_BOUND_Y - 5 && calcRobotY <= FIELD_BOUND_Y + 5) {
//          result.newY = calcRobotY;
//          result.validY = true;
//       }
//     }
//   }
//   return result;
// }

// // ============================================================================
// //                               MAIN FUNCTION
// // ============================================================================

// // Usage: updateOdometryWithSensors(FRONT, RIGHT);
// // Usage: updateOdometryWithSensors(BACK, LEFT);
// void updateOdometryWithSensors(SensorID s1, SensorID s2) {
//     double heading = imu.get_heading(); 
    
//     // Create a list of the 2 requested sensors
//     std::vector<SensorConfig> sensorsToUse;

//     // Lambda to helper add sensor to list
//     auto addSensor = [&](SensorID id) {
//         double dist = -1;
//         if (id == FRONT) {
//              dist = getAvgDistanceInches(front_distance);
//              sensorsToUse.push_back({dist, FRONT_OFFSET_X, FRONT_OFFSET_Y, FRONT_ANGLE});
//         } else if (id == RIGHT) {
//              dist = getAvgDistanceInches(right_distance);
//              sensorsToUse.push_back({dist, RIGHT_OFFSET_X, RIGHT_OFFSET_Y, RIGHT_ANGLE});
//         } else if (id == BACK) {
//              dist = getAvgDistanceInches(rear_distance); // Ensure this exists in main.h!
//              sensorsToUse.push_back({dist, BACK_OFFSET_X, BACK_OFFSET_Y, BACK_ANGLE});
//         } else if (id == LEFT) {
//              dist = getAvgDistanceInches(left_distance); // Ensure this exists in main.h!
//              sensorsToUse.push_back({dist, LEFT_OFFSET_X, LEFT_OFFSET_Y, LEFT_ANGLE});
//         }
//     }

//     addSensor(s1);
//     addSensor(s2);

//     // 2. Calculate Position
//     ResetResult res = calculateWallReset(heading, sensorsToUse);

//     // 3. Get Current Position
//     double currentX = chassis.odom_x_get();
//     double currentY = chassis.odom_y_get();

//     // 4. Update coordinates if valid
//     if (res.validX) currentX = res.newX;
//     if (res.validY) currentY = res.newY;

//     // 5. Apply the update
//     if (res.validX || res.validY) {
//         // Clamp
//         if(currentX > 70) currentX = 70; if(currentX < -70) currentX = -70;
//         if(currentY > 70) currentY = 70; if(currentY < -70) currentY = -70;

//         chassis.odom_xy_set(currentX, currentY); 
//     }
// }