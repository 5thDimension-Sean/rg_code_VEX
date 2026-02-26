/**
 * ============================================================================
 * particle_filter_mcl.hpp
 * ============================================================================
 * 
 * This implementation uses ONLY distance sensors (4x) to localize the robot
 * on the field. No odometry is used, so particles are updated purely through:
 * 
 * 1. WEIGHTING: Each particle is weighted based on how well its predicted
 *    distance sensor readings match the actual sensor readings.
 * 2. RESAMPLING: Particles are resampled using systematic sampling, keeping
 *    high-weight particles and discarding low-weight ones.
 * 
 * NO PREDICTION STEP: Unlike traditional MCL with odometry, particles don't
 * move each iteration. They only get resampled based on sensor agreement.
 * 
 * Particles converge to the true robot position when sensor readings agree
 * across multiple particles. This works because distance is an ABSOLUTE sensor.
 */

#pragma once

#ifndef PARTICLE_FILTER_MCL_HPP
#define PARTICLE_FILTER_MCL_HPP

#include "main.h"
#include <cmath>
#include <cstdlib>
#include <vector>
#include <algorithm>

// ============================================================================
// FIELD GEOMETRY CONSTANTS
// ============================================================================
// VEX Competition field bounds (inches, from wall center)
constexpr float FIELD_SIZE_HALF = 70.21f;  // Half of 140.42 inch field
constexpr float FIELD_MIN_X = -FIELD_SIZE_HALF;
constexpr float FIELD_MAX_X = FIELD_SIZE_HALF;
constexpr float FIELD_MIN_Y = -FIELD_SIZE_HALF;
constexpr float FIELD_MAX_Y = FIELD_SIZE_HALF;

// ============================================================================
// MCL TUNING PARAMETERS
// ============================================================================
// Number of particles - more = better accuracy but slower
constexpr int NUM_PARTICLES = 200;

// Distance sensor standard deviation (inches) - tune based on sensor accuracy
// VEX Distance: ±15mm below 200mm, ±5% above 200mm
constexpr float SENSOR_STD_DEV = 1.5f;

// Gaussian weight scaling - controls how much sensor error affects weight
constexpr float GAUSSIAN_SCALE = 1.0f;

// When to resample - only resample if effective particle count drops below this
constexpr float RESAMPLE_THRESHOLD = 0.5f;

// Invalid reading thresholds
constexpr float MIN_READING_IN = 1.0f;      // Minimum valid distance (inches)
constexpr float MAX_READING_IN = 70.0f;     // Maximum valid distance (inches)

struct XorShift32 {
    uint32_t state;

    inline XorShift32(uint32_t seed = 0) 
        : state(seed != 0 ? seed : (uint32_t)pros::millis()) {}

    // Generate next random 32-bit integer
    inline uint32_t next() {
        uint32_t x = state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        state = x;
        return x;
    }

    // Generate random float in [0.0, 1.0)
    inline float uniform() {
        return (next() >> 8) * (1.0f / 16777216.0f);
    }

    // Generate random float in [min, max)
    inline float uniform(float min, float max) {
        return min + (max - min) * uniform();
    }

    // Generate Gaussian (normal distribution) random variable using Box-Muller
    inline float gaussian(float stddev) {
        float u1 = std::max(uniform(), 1e-12f);
        float u2 = uniform();
        float r = std::sqrt(-2.0f * std::log(u1));
        float theta = 2.0f * M_PI * u2;
        return r * std::cos(theta) * stddev;
    }
};

/**
 * Represents one possible robot position in MCL.
 * 
 * x, y: Position on field (inch)
 * weight: Probability this particle is correct (based on sensor agreement)
 */
struct Particle {
    float x, y;
    float weight;

    Particle() : x(0), y(0), weight(0) {}
    Particle(float x, float y, float weight = 0) 
        : x(x), y(y), weight(weight) {}
};

struct SensorReading {
    float distance_in;           // Actual distance reading (inches)
    float std_dev;               // Standard deviation of this sensor
    float inv_var_2;             // Precomputed: -2.0 / (2 * std_dev^2) for fast Gaussian calc
    float sensor_angle_offset;   // Robot-local angle of sensor (radians)
    float sensor_x_offset;       // Robot-local X position of sensor (inches)
    float sensor_y_offset;       // Robot-local Y position of sensor (inches)
    bool valid;                  // Is this reading valid?

    SensorReading() 
        : distance_in(0), std_dev(1.5f), inv_var_2(0), 
          sensor_angle_offset(0), sensor_x_offset(0), sensor_y_offset(0), 
          valid(false) {}
};


/**
 * Main MCL class - manages particles and localization without odometry.
 * 
 * Usage:
 * 1. Create instance: ParticleFilterMCL mcl;
 * 2. Init particles: mcl.init(starting_x, starting_y, spread);
 * 3. Loop:
 *    a. Read all 4 distance sensors
 *    b. Call: mcl.update_and_resample(heading_deg, front_mm, rear_mm, left_mm, right_mm)
 *    c. Get pose: pos_x = mcl.est_x(), pos_y = mcl.est_y()
 */
class ParticleFilterMCL {
public:

    ParticleFilterMCL();

    /**
     * Initialize particles around a known starting position.
     * 
     * @param x0      Starting X position (inches)
     * @param y0      Starting Y position (inches)
     * @param spread  Radius around start position to distribute particles (inches)
     *                Typical: 3-5 inches if you know position well
     */
    void init(float x0, float y0, float spread = 5.0f);

    /**
     * Initialize particles uniformly across entire field.
     * Use if robot position is completely unknown.
     */
    void init_uniform();
    /**
     * Update MCL with new distance sensor readings.
     * This is the main function you call in your control loop.
     * 
     * NO ODOMETRY is passed - particles don't move from odometry.
     * They only get reweighted and resampled based on sensor readings.
     * 
     * @param heading_deg Robot heading (degrees, from IMU)
     * @param front_mm    Front sensor reading (millimeters, 0 = invalid)
     * @param rear_mm     Rear sensor reading (millimeters, 0 = invalid)
     * @param left_mm     Left sensor reading (millimeters, 0 = invalid)
     * @param right_mm    Right sensor reading (millimeters, 0 = invalid)
     */
    void update_and_resample(float heading_deg,
                             float front_mm = 0,
                             float rear_mm = 0,
                             float left_mm = 0,
                             float right_mm = 0);

    /// Get estimated X position (weighted average of particles)
    float est_x() const { return est_x_; }

    /// Get estimated Y position (weighted average of particles)
    float est_y() const { return est_y_; }

    /// Get position uncertainty in X direction (standard deviation)
    float spread_x() const { return spread_x_; }

    /// Get position uncertainty in Y direction (standard deviation)
    float spread_y() const { return spread_y_; }

    /// Check if particles have converged (all close together)
    bool is_converged(float max_spread = 3.0f) const;

    /// Get raw particle list (for debugging/logging)
    const std::vector<Particle>& particles() const { return particles_; }

    /// Get number of effective particles (accounts for weight distribution)
    float effective_particle_count() const;

    /**
     * Set how far a reading may deviate from the expected wall distance
     * before being treated as an obstacle and ignored.
     *
     * The filter computes a median predicted distance across all particles
     * for each sensor. If the actual reading differs from that median by more
     * than this margin, the measurement is dropped. This helps when a small
     * object or wall protrusion momentarily blocks a sensor.
     *
     * Default is 10 inches. Set to 0 to disable obstacle filtering.
     */
    void set_obstacle_margin(float margin_in) { obstacle_margin_ = margin_in; }
    float obstacle_margin() const { return obstacle_margin_; }

    // Set these to match your robot's sensor positions BEFORE calling init().
    // All positions in inches, relative to robot's center.
    // 
    //   front_sensor_x_offset_  = -3.75;   // Left of center
    //   front_sensor_y_offset_  =  7.25;   // Forward of center
    //   front_sensor_angle_     =  0.0;    // Facing forward (radians)

    float front_sensor_x_offset_  = 0.0f;   // Default: center
    float front_sensor_y_offset_  = 0.0f;
    float front_sensor_angle_     = 0.0f;   // 0 rad = facing forward (+X from robot)

    float rear_sensor_x_offset_   = 0.0f;
    float rear_sensor_y_offset_   = 0.0f;
    float rear_sensor_angle_      = M_PI;   // π rad = facing backward

    float left_sensor_x_offset_   = 0.0f;
    float left_sensor_y_offset_   = 0.0f;
    float left_sensor_angle_      = M_PI / 2.0f;  // π/2 = facing left

    float right_sensor_x_offset_  = 0.0f;
    float right_sensor_y_offset_  = 0.0f;
    float right_sensor_angle_     = -M_PI / 2.0f; // -π/2 = facing right

private:

    // margin used in update_and_resample when deciding if a reading is an
    // "obstacle". Readings more than this far from the median prediction
    // are dropped. Configurable via set_obstacle_margin().
    float obstacle_margin_ = 10.0f;

    std::vector<Particle> particles_;
    XorShift32 rng_;

    float est_x_, est_y_;
    float spread_x_, spread_y_;

    /**
     * Ray-cast from a point on the field in a direction until hitting a wall.
     * Returns distance to wall (or negative if no intersection).
     * 
     * This is the CORE of MCL weighting - it predicts what a distance sensor
     * would read if the robot were at a given position.
     * 
     * @param particle_x   X position to raycast from
     * @param particle_y   Y position to raycast from
     * @param angle_rad    Direction to raycast (radians from +X axis)
     * @param max_dist     Maximum distance to check (optional)
     * @return Distance to wall in inches, or -1 if none
     */
    float raycast_to_wall(float particle_x, float particle_y, 
                         float angle_rad, float max_dist = MAX_READING_IN) const;

    /**
     * Predict what a sensor would read at a given particle position.
     * 
     * @param particle_x   Robot X position
     * @param particle_y   Robot Y position
     * @param sensor_angle_world  Sensor angle in world frame (robot heading + offset)
     * @param sensor_x_world      Sensor X position in world frame
     * @param sensor_y_world      Sensor Y position in world frame
     * @return Predicted distance in inches, or -1 if invalid
     */
    float predict_sensor_reading(float particle_x, float particle_y,
                                float sensor_angle_world,
                                float sensor_x_world, float sensor_y_world) const;

    /**
     * Calculate Gaussian weight for sensor error.
     * Weight = exp(-0.5 * (error/std_dev)^2)
     * 
     * This follows the normal distribution - small errors get high weight,
     * large errors get exponentially lower weight.
     * 
     * @param measured Actual sensor reading
     * @param expected Predicted sensor reading  
     * @param std_dev  Sensor standard deviation
     * @return Weight in [0, 1]
     */
    static float gaussian_weight(float measured, float expected, float std_dev);

    /**
     * Update particle weights based on sensor readings.
     * Also normalizes weights to sum to 1.0.
     * 
     * This is the WEIGHTING step - particles whose predictions match
     * actual readings get higher weight.
     */
    void weight_particles(const std::vector<SensorReading>& readings, float heading_rad);

    /**
     * Resample particles using systematic sampling.
     * 
     * This is the RESAMPLING step - creates a new set of particles where
     * high-weight particles are duplicated and low-weight ones removed.
     * This concentrates particles where the robot is most likely to be.
     * 
     * Algorithm: Divide a "pie" where each particle gets a slice proportional
     * to its weight. Sample evenly-spaced points from this pie.
     */
    void resample_particles();

    /**
     * Calculate estimated position as weighted average of particles.
     * Also computes spread (uncertainty).
     */
    void estimate_position();

    /// Simple clamping function
    static float clamp(float v, float min_v, float max_v);
};

#endif