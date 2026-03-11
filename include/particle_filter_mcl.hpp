// ============================================================================
//  particle_filter_mcl.hpp
//  Monte Carlo Localization for VEX V5  (PROS / EZ-Template)
//
//  Supports up to 4 distance sensors with full 2D mount positions.
//  Sensors can be mounted anywhere on the robot, not just on center axes.
// ============================================================================
#pragma once

#include "main.h"
#include <cmath>
#include <cstdlib>
#include <vector>

// ── Field geometry ──────────────────────────────────────────────────────────
constexpr double WALL_NEG_X = -70.0;
constexpr double WALL_POS_X =  70.0;
constexpr double WALL_NEG_Y = -70.0;
constexpr double WALL_POS_Y =  70.0;

constexpr double MM_TO_IN = 1.0 / 25.4;

// ── Tuning knobs ────────────────────────────────────────────────────────────
constexpr int    NUM_PARTICLES        = 300;
constexpr double SENSOR_SIGMA         = 2.5;
constexpr double PREDICT_NOISE_XY     = 0.4;
constexpr double RESAMPLE_JITTER      = 0.25;
constexpr double N_EFF_THRESHOLD      = 0.50;
constexpr double MIN_READING_IN       = 1.0;
constexpr double MAX_READING_IN       = 60.0;
constexpr double WEIGHT_FLOOR         = 1e-6;
constexpr double BLOCKED_MIN_MM       = 40.0;
constexpr int    MIN_CONFIDENCE       = 40;

// ── Sensor selection flags ─────────────────────────────────────────────────
constexpr uint8_t MCL_FRONT = 0x01;
constexpr uint8_t MCL_BACK  = 0x02;
constexpr uint8_t MCL_LEFT  = 0x04;
constexpr uint8_t MCL_RIGHT = 0x08;
constexpr uint8_t MCL_ALL   = MCL_FRONT | MCL_BACK | MCL_LEFT | MCL_RIGHT;

// ── Sensor mount position ──────────────────────────────────────────────────
//  Where the sensor face is in the robot's local coordinate frame:
//    local_x : + = right of robot center,  - = left of robot center
//    local_y : + = forward of robot center, - = backward of robot center
//
//  The DIRECTION each sensor faces is implicit:
//    FRONT → forward (+Y),  BACK → backward (-Y)
//    RIGHT → right   (+X),  LEFT → left     (-X)
struct SensorMount {
    double local_x;
    double local_y;
};

// ── PRNG ────────────────────────────────────────────────────────────────────
struct Xorshift64 {
    uint64_t s;
    explicit Xorshift64(uint64_t seed = 123456789ULL);
    uint64_t next();
    double uniform();
    double uniform(double lo, double hi);
    double gaussian(double mean, double stddev);
};

// ── Particle ────────────────────────────────────────────────────────────────
struct Particle {
    double x, y;
    double weight;
};

// ============================================================================
//  ParticleFilterMCL
// ============================================================================
class ParticleFilterMCL {
public:
    // ── Sensor mount positions (robot-local frame) ──────────────────────────
    //  Set local_x and local_y for each installed sensor.
    //  Example: front sensor at 3.75" left, 7.75" forward of center:
    //    mount_front = { -3.75, 7.75 };
    SensorMount mount_front;
    SensorMount mount_back;
    SensorMount mount_left;
    SensorMount mount_right;

    // Which sensors are enabled (bitfield). Change any time.
    uint8_t enabled_sensors;

    // Current best estimate
    double est_x;
    double est_y;

    // Convergence spread (smaller = more certain)
    double spread_x;
    double spread_y;

    ParticleFilterMCL(SensorMount front = {0, 0}, SensorMount back  = {0, 0},
                      SensorMount left  = {0, 0}, SensorMount right = {0, 0},
                      uint8_t enabled = MCL_ALL, uint64_t seed = 42);

    void init(double x0, double y0, double spread = 8.0);
    void init_uniform();

    void predict(double dx_field = 0.0, double dy_field = 0.0,
                 double noise = PREDICT_NOISE_XY);

    void update(double heading_deg,
                double front_mm = 0, double back_mm = 0,
                double left_mm  = 0, double right_mm = 0);

    void localise(double heading_deg,
                  double front_mm = 0, double back_mm = 0,
                  double left_mm  = 0, double right_mm = 0,
                  double dx_field = 0.0, double dy_field = 0.0);

    void converge_stationary(double heading_deg,
                             double front_mm = 0, double back_mm = 0,
                             double left_mm  = 0, double right_mm = 0,
                             int iterations = 20);

    bool is_converged(double threshold = 3.0) const;
    const std::vector<Particle>& particles() const;

private:
    std::vector<Particle> particles_;
    Xorshift64 rng_;

    static double clamp(double v, double lo, double hi);
    static double gaussian_likelihood(double measured, double expected, double sigma);
    static double ray_to_wall(double ox, double oy, double dx, double dy);
    void estimate();
    void resample_if_needed();
};

// ============================================================================
//  High-level helpers
//  Pass sensor pointers for installed sensors, nullptr for missing ones.
// ============================================================================

double mcl_safe_read(pros::Distance& sensor);

bool mcl_one_shot_reset(double start_x_guess, double start_y_guess,
                        pros::Distance* front = nullptr,
                        pros::Distance* back  = nullptr,
                        pros::Distance* left  = nullptr,
                        pros::Distance* right = nullptr);

void mcl_start(double start_x, double start_y,
               pros::Distance* front = nullptr,
               pros::Distance* back  = nullptr,
               pros::Distance* left  = nullptr,
               pros::Distance* right = nullptr);

void mcl_stop();
bool mcl_commit();
void mcl_print_status();
void reset_x_front(pros::Distance& front_sensor);
void reset_y(pros::Distance& sensor);
void reset_y(pros::Distance& left_sensor, pros::Distance& right_sensor);
