#pragma once

#include "main.h"



enum SensorID { FRONT, REAR, LEFT, RIGHT };

/**
 * Initialize MCL around a known starting position.
 * Call this at the beginning of autonomous/match.
 * 
 * @param x_start Starting X position (inches)
 * @param y_start Starting Y position (inches)
 * @param spread  Uncertainty radius (3-5 inches for known start, 10+ for uncertain)
 */
void mcl_init(float x_start, float y_start, float spread = 5.0f);

/**
 * Initialize MCL uniformly across field.
 * Use if starting position is completely unknown.
 */
void mcl_init_uniform();

/**
 * Configure the location and orientation of a distance sensor on the robot.
 *
 * @param sensor     Which sensor (FRONT, REAR, LEFT, RIGHT)
 * @param offset_x   X offset from robot center (inches)
 * @param offset_y   Y offset from robot center (inches)
 * @param angle_rad  Sensor facing direction in radians (0 = forward)
 */
void mcl_set_sensor_position(SensorID sensor, float offset_x, float offset_y, float angle_rad);

/**
 * Single-shot MCL convergence for position reset.
 * 
 * Runs MCL for multiple iterations at a fixed position (stationary)
 * until particles converge. Updates EZ-Template chassis odometry.
 * 
 * Usage: Call at auton start when robot is in known position
 * 
 * @param x_guess   Known/guessed X position (inches)
 * @param y_guess   Known/guessed Y position (inches)
 * @param iterations How many MCL iterations to run (20-50 typical)
 * @return true if converged successfully, false otherwise
 *
 * **Important:** this routine assumes the robot is **stationary** while
 * measurements are collected. Moving the robot will invalidate the sensor
 * model and lead to incorrect estimates. If you must reset while in motion,
 * call `mcl_start_continuous()` instead and apply the estimate to chassis
 * odometry once convergence is observed.
 *
 * Example:
 *   chassis.odom_xyt_set(0, 0, 0);  // Reset EZ odometry to start
 *   if (mcl_converge_and_reset(0, 0, 30)) {
 *     // Position successfully reset with MCL
 *   }
 */
bool mcl_converge_and_reset(float x_guess, float y_guess, int iterations = 30);

/**
 * Start continuous MCL background task.
 * 
 * Spawns a task that continuously:
 * 1. Reads all 4 distance sensors
 * 2. Updates particles with sensor data
 * 3. Periodically updates EZ-Template chassis odometry
 * 
 * Call once at startup (auton/skills init).
 * Let it run in background throughout match.
 * 
 * @param x_start Initial X guess (inches)
 * @param y_start Initial Y guess (inches)
 * @param update_freq_ms How often to update EZ odometry (100-200ms typical)
 * 
 * Example:
 *   mcl_start_continuous(0, 0, 100);  // Start background MCL
 *   // ... rest of auton code ...
 *   mcl_stop_continuous();  // Stop when done (optional)
 */
void mcl_start_continuous(float x_start, float y_start, int update_freq_ms = 100);

/**
 * Stop the continuous MCL background task.
 * Safe to call even if task isn't running.
 */
void mcl_stop_continuous();

/**
 * Check if MCL has converged.
 * 
 * @param max_spread_inches Max allowed standard deviation in X and Y
 * @return true if particles are tightly clustered
 */
bool mcl_is_converged(float max_spread_inches = 3.0f);

/**
 * Get current MCL position estimate (and uncertainty).
 * 
 * @param[out] x, y Position estimates (inches)
 * @param[out] spread_x, spread_y Uncertainty (standard deviation)
 */
void mcl_get_position(float& x, float& y, float& spread_x, float& spread_y);

/**
 * Get number of effective particles.
 * Lower value = more weight concentration = less diversity.
 * If drops below ~50, consider diversifying with noise injection.
 */
float mcl_effective_particles();

/**
 * Print MCL status to console.
 * For debugging only.
 */
void mcl_print_status();

// ============================================================================
// MOVEMENT / NAVIGATION
// ============================================================================

/**
 * Move to a world coordinate using MCL localization.
 * 
 * The robot will continuously run MCL while driving.
 * Movement stops when within `tolerance` inches or an obstacle is detected.
 * 
 * @param tx        target X (inches)
 * @param ty        target Y (inches)
 * @param max_speed maximum forward voltage (-127..127)
 * @param tolerance arrival tolerance in inches
 * @return true if reached; false if aborted due to obstacle
 */
bool mcl_move_to_point(float tx, float ty, float max_speed, float tolerance = 1.0f);

/**
 * Configure how aggressively the filter rejects readings that look like
 * obstacles.
 *
 * The margin (in inches) is compared against the median predicted reading
 * for each sensor; measurements that deviate by more than this margin are
 * ignored during weighting. Set to 0 to disable obstacle filtering.
 */
void mcl_set_obstacle_margin(float inches);
float mcl_get_obstacle_margin();
