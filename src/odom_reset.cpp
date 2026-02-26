#include "main.h"
#include "odom_reset.hpp"
#include "particle_filter_mcl.hpp"
#include "subsystems.hpp"
#include <cmath>

static ParticleFilterMCL g_mcl;
static pros::Task* g_mcl_task = nullptr;

// Update frequency (milliseconds) for odometry updates
static int g_mcl_update_freq_ms = 100;

// From subsystems.hpp distance sensor offsets:
//   Front: -3.75 (left), +7.25 (forward)
//   Rear:  -5.25 (left), -5.25 (backward)
//   Left:  -3.0 (left), -4.75 (backward)
//   Right: +3.0 (right), -4.75 (backward)

struct MCLSensorConfig {
    float offset_x;       // inches from robot center
    float offset_y;
    float angle_offset;   // radians from robot heading
} g_sensor_config[4] = {
    {-3.75f, 7.25f, 0.0f},           // FRONT: facing forward
    {-5.25f, -5.25f, M_PI},          // REAR: facing backward
    {-3.0f, -4.75f, M_PI_2},         // LEFT: facing left
    {3.0f, -4.75f, -M_PI_2}          // RIGHT: facing right
};

/**
 * Read distance to wall from all 4 sensors.
 * Returns 0 (invalid) if: blocked, out of range, or low confidence.
 */
void read_all_sensors(float& front_mm, float& rear_mm, float& left_mm, float& right_mm) {
    // Front sensor
    front_mm = front_distance.get();
    if (front_distance.get_confidence() < 40 || front_mm < 40 || front_mm > 2000) {
        front_mm = 0;
    }
    
    // Rear sensor
    rear_mm = rear_distance.get();
    if (rear_distance.get_confidence() < 40 || rear_mm < 40 || rear_mm > 2000) {
        rear_mm = 0;
    }
    
    // Left sensor
    left_mm = left_distance.get();
    if (left_distance.get_confidence() < 40 || left_mm < 40 || left_mm > 2000) {
        left_mm = 0;
    }
    
    // Right sensor
    right_mm = right_distance.get();
    if (right_distance.get_confidence() < 40 || right_mm < 40 || right_mm > 2000) {
        right_mm = 0;
    }
}


void mcl_init(float x_start, float y_start, float spread) {
    g_mcl.init(x_start, y_start, spread);
}

void mcl_init_uniform() {
    g_mcl.init_uniform();
}

bool mcl_converge_and_reset(float x_guess, float y_guess, int iterations) {
    // Initialize particles around the guessed position
    g_mcl.init(x_guess, y_guess, 8.0f);
    
    // Run MCL in a loop while stationary (robot not moving)
    // No odometry, just sensor-based updates
    for (int i = 0; i < iterations; i++) {
        // Read sensors
        float front_mm, rear_mm, left_mm, right_mm;
        read_all_sensors(front_mm, rear_mm, left_mm, right_mm);
        
        // Get robot heading from IMU
        float heading_deg = imu.get_heading();
        
        // Update MCL with sensor readings (no odometry movement)
        g_mcl.update_and_resample(heading_deg, front_mm, rear_mm, left_mm, right_mm);
        
        pros::delay(20);  // Typical MCL update rate
    }
    
    // Check convergence
    if (!g_mcl.is_converged(4.0f)) {
        printf("[MCL] One-shot convergence FAILED\n");
        printf("  Position: (%.1f, %.1f)\n", g_mcl.est_x(), g_mcl.est_y());
        printf("  Spread: X=%.1f, Y=%.1f\n", g_mcl.spread_x(), g_mcl.spread_y());
        return false;
    }
    
    // Update EZ-Template odometry with MCL estimate
    float heading_deg = imu.get_heading();
    chassis.odom_xyt_set(g_mcl.est_x(), g_mcl.est_y(), heading_deg);
    
    printf("[MCL] One-shot converged!\n");
    printf("  Position: (%.1f, %.1f)\n", g_mcl.est_x(), g_mcl.est_y());
    printf("  Spread: X=%.1f, Y=%.1f\n", g_mcl.spread_x(), g_mcl.spread_y());
    
    return true;
}


/**
 * MCL background task function.
 * Runs in its own thread, continuously updating position.
 */
void mcl_background_task(void*) {
    while (true) {
        // Read all 4 sensors
        float front_mm, rear_mm, left_mm, right_mm;
        read_all_sensors(front_mm, rear_mm, left_mm, right_mm);
        
        // Get robot heading
        float heading_deg = imu.get_heading();
        
        // Update MCL (no odometry - sensors only!)
        g_mcl.update_and_resample(heading_deg, front_mm, rear_mm, left_mm, right_mm);
        
        // Periodically update chassis odometry
        static int update_counter = 0;
        update_counter++;
        if (update_counter * 20 >= g_mcl_update_freq_ms) {
            chassis.odom_xy_set(g_mcl.est_x(), g_mcl.est_y());
            update_counter = 0;
        }
        
        pros::delay(20);  // 50 Hz update rate for MCL
    }
}

void mcl_start_continuous(float x_start, float y_start, int update_freq_ms) {
    // Initialize MCL particles
    g_mcl.init(x_start, y_start, 5.0f);
    
    g_mcl_update_freq_ms = update_freq_ms;
    
    // Start background task if not already running
    if (!g_mcl_task) {
        g_mcl_task = new pros::Task(mcl_background_task, nullptr, "MCL");
        printf("[MCL] Continuous task started\n");
    }
}

void mcl_stop_continuous() {
    if (g_mcl_task) {
        g_mcl_task->remove();
        delete g_mcl_task;
        g_mcl_task = nullptr;
        printf("[MCL] Continuous task stopped\n");
    }
}


bool mcl_is_converged(float max_spread_inches) {
    return g_mcl.is_converged(max_spread_inches);
}

void mcl_get_position(float& x, float& y, float& spread_x, float& spread_y) {
    x = g_mcl.est_x();
    y = g_mcl.est_y();
    spread_x = g_mcl.spread_x();
    spread_y = g_mcl.spread_y();
}

float mcl_effective_particles() {
    return g_mcl.effective_particle_count();
}

void mcl_print_status() {
    printf("═══════════════════════════════════════════\n");
    printf("  MCL STATUS\n");
    printf("───────────────────────────────────────────\n");
    printf("  Position:     (%.2f, %.2f) inches\n", 
           g_mcl.est_x(), g_mcl.est_y());
    printf("  Uncertainty:  X=%.2f, Y=%.2f inches\n", 
           g_mcl.spread_x(), g_mcl.spread_y());
    printf("  Particles:    %d total, %.1f effective\n", 
           NUM_PARTICLES, g_mcl.effective_particle_count());
    printf("  Converged:    %s\n", 
           g_mcl.is_converged(3.0f) ? "YES" : "NO");
    printf("  Obstacle margin: %.1f inches\n", mcl_get_obstacle_margin());
    printf("═══════════════════════════════════════════\n");
}

void mcl_set_sensor_position(SensorID sensor, float offset_x, float offset_y, float angle_rad) {
    switch (sensor) {
        case FRONT:
            g_mcl.front_sensor_x_offset_ = offset_x;
            g_mcl.front_sensor_y_offset_ = offset_y;
            g_mcl.front_sensor_angle_ = angle_rad;
            break;
        case REAR:
            g_mcl.rear_sensor_x_offset_ = offset_x;
            g_mcl.rear_sensor_y_offset_ = offset_y;
            g_mcl.rear_sensor_angle_ = angle_rad;
            break;
        case LEFT:
            g_mcl.left_sensor_x_offset_ = offset_x;
            g_mcl.left_sensor_y_offset_ = offset_y;
            g_mcl.left_sensor_angle_ = angle_rad;
            break;
        case RIGHT:
            g_mcl.right_sensor_x_offset_ = offset_x;
            g_mcl.right_sensor_y_offset_ = offset_y;
            g_mcl.right_sensor_angle_ = angle_rad;
            break;
    }
}

// --------------------------------------------------------------------------
// Obstacle margin configuration
// --------------------------------------------------------------------------
void mcl_set_obstacle_margin(float inches) {
    g_mcl.set_obstacle_margin(inches);
}

float mcl_get_obstacle_margin() {
    return g_mcl.obstacle_margin();
}

// ============================================================================
// MOVEMENT HELPERS
// ============================================================================

bool mcl_move_to_point(float tx, float ty, float max_speed, float tolerance) {
    // simple proportional controller parameters
    const float Kp_turn = 0.8f;   // gain on heading error
    const float OBSTACLE_STOP = 12.0f; // inches

    while (true) {
        // get current estimate from MCL
        float cx, cy, sx, sy;
        mcl_get_position(cx, cy, sx, sy);
        float dx = tx - cx;
        float dy = ty - cy;
        float dist = std::hypot(dx, dy);
        if (dist <= tolerance) {
            chassis.drive_set(0,0);
            return true;
        }

        float target_ang = atan2(dy, dx) * 180.0f / M_PI;
        float heading = imu.get_heading();
        float err = target_ang - heading;
        while (err > 180) err -= 360;
        while (err < -180) err += 360;

        float turn    = err * Kp_turn;
        turn = std::clamp(turn, -127.0f, 127.0f);
        float forward = std::copysign(max_speed, dist);

        // obstacle detection: if front sensor detected something close and we
        // are mostly facing forward, abort movement
        float front_mm, rear_mm, left_mm, right_mm;
        read_all_sensors(front_mm, rear_mm, left_mm, right_mm);
        if (front_mm > 0 && front_mm < OBSTACLE_STOP && std::fabs(err) < 45.0f) {
            chassis.drive_set(0,0);
            return false; // stopped due to obstacle
        }

        chassis.drive_set(forward + turn, forward - turn);
        pros::delay(20);
    }
}
