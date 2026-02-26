/**
 * ============================================================================
 * particle_filter_mcl.cpp
 * Monte Carlo Localization Implementation - SENSOR ONLY (No Odometry)
 * ============================================================================
 * 
 * This file implements MCL using ONLY distance sensors for weighting particles.
 * No odometry movement is applied. Particles are:
 * 1. Initialized around a known position
 * 2. Weighted based on how well they predict actual sensor readings
 * 3. Resampled via systematic sampling to concentrate particles where likely
 * 
 * KEY INSIGHT: Distance sensors provide ABSOLUTE ground truth. When actual
 * sensor readings match a particle's predicted readings, that particle gets
 * high weight. Over multiple iterations, particles converge to the true position.
 */

#include "particle_filter_mcl.hpp"
#include <numeric>

// ============================================================================
// HELPER FUNCTIONS - UTILITIES
// ============================================================================

float ParticleFilterMCL::clamp(float v, float min_v, float max_v) {
    if (v < min_v) return min_v;
    if (v > max_v) return max_v;
    return v;
}

// ============================================================================
// RAYCASTING - Core MCL Function
// ============================================================================
/**
 * RAYCAST_TO_WALL: The heart of MCL weighting
 * 
 * Given a position (particle_x, particle_y) and a direction (angle_rad),
 * this function casts a ray and finds where it hits the field boundary.
 * 
 * The field is a square with walls at ±70.21 inches in X and Y.
 * We compute parametric ray: (x, y) = (px, py) + t * (cos(θ), sin(θ))
 * and find the minimum t > 0 where we hit a boundary.
 * 
 * Returns the distance along the ray (or -1 if no intersection).
 * This is what the sensor SHOULD read if at this particle location.
 */
float ParticleFilterMCL::raycast_to_wall(float particle_x, float particle_y, 
                                         float angle_rad, float max_dist) const {
    float cos_a = std::cos(angle_rad);
    float sin_a = std::sin(angle_rad);
    
    float best_dist = max_dist + 1.0f;  // Start beyond max
    
    // Check all 4 walls
    // Right wall: x = FIELD_MAX_X
    if (std::abs(cos_a) > 1e-6f) {
        float t = (FIELD_MAX_X - particle_x) / cos_a;
        if (t > 0.0f && t < best_dist) {
            float y_at_wall = particle_y + t * sin_a;
            if (y_at_wall >= FIELD_MIN_Y && y_at_wall <= FIELD_MAX_Y) {
                best_dist = t;
            }
        }
    }
    
    // Left wall: x = FIELD_MIN_X
    if (std::abs(cos_a) > 1e-6f) {
        float t = (FIELD_MIN_X - particle_x) / cos_a;
        if (t > 0.0f && t < best_dist) {
            float y_at_wall = particle_y + t * sin_a;
            if (y_at_wall >= FIELD_MIN_Y && y_at_wall <= FIELD_MAX_Y) {
                best_dist = t;
            }
        }
    }
    
    // Top wall: y = FIELD_MAX_Y
    if (std::abs(sin_a) > 1e-6f) {
        float t = (FIELD_MAX_Y - particle_y) / sin_a;
        if (t > 0.0f && t < best_dist) {
            float x_at_wall = particle_x + t * cos_a;
            if (x_at_wall >= FIELD_MIN_X && x_at_wall <= FIELD_MAX_X) {
                best_dist = t;
            }
        }
    }
    
    // Bottom wall: y = FIELD_MIN_Y
    if (std::abs(sin_a) > 1e-6f) {
        float t = (FIELD_MIN_Y - particle_y) / sin_a;
        if (t > 0.0f && t < best_dist) {
            float x_at_wall = particle_x + t * cos_a;
            if (x_at_wall >= FIELD_MIN_X && x_at_wall <= FIELD_MAX_X) {
                best_dist = t;
            }
        }
    }
    
    return (best_dist <= max_dist) ? best_dist : -1.0f;
}

/**
 * PREDICT_SENSOR_READING: Helper for weighting
 * 
 * Given a particle position and sensor pose (angle, world position),
 * predict what that sensor would read.
 * 
 * Uses raycast_to_wall() to find distance to boundary.
 */
float ParticleFilterMCL::predict_sensor_reading(float particle_x, float particle_y,
                                               float sensor_angle_world,
                                               float sensor_x_world, float sensor_y_world) const {
    // If sensor is far outside field, prediction is invalid
    if (sensor_x_world < FIELD_MIN_X - 5.0f || sensor_x_world > FIELD_MAX_X + 5.0f ||
        sensor_y_world < FIELD_MIN_Y - 5.0f || sensor_y_world > FIELD_MAX_Y + 5.0f) {
        return -1.0f;
    }
    
    return raycast_to_wall(sensor_x_world, sensor_y_world, sensor_angle_world, MAX_READING_IN);
}

// ============================================================================
// PUBLIC METHODS - MAIN API
// ============================================================================

/**
 * CONSTRUCTOR: Initialize empty MCL
 */
ParticleFilterMCL::ParticleFilterMCL()
    : particles_(NUM_PARTICLES),
      est_x_(0.0f), est_y_(0.0f),
      spread_x_(999.0f), spread_y_(999.0f) {
    // All particles start at origin with equal weight
    for (auto& p : particles_) {
        p.x = 0.0f;
        p.y = 0.0f;
        p.weight = 1.0f / NUM_PARTICLES;
    }
}

/**
 * INIT: Initialize particles around a known position
 * 
 * Use this at startup when you have a good idea where the robot is.
 * Particles are randomly scattered within 'spread' inches.
 * 
 * spread = 3-5 inches: High confidence initial position
 * spread = 10+ inches: Lower confidence
 */
void ParticleFilterMCL::init(float x0, float y0, float spread) {
    for (auto& p : particles_) {
        // Gaussian distribution centered at (x0, y0)
        float noise_x = rng_.gaussian(spread);
        float noise_y = rng_.gaussian(spread);
        
        p.x = clamp(x0 + noise_x, FIELD_MIN_X + 1.0f, FIELD_MAX_X - 1.0f);
        p.y = clamp(y0 + noise_y, FIELD_MIN_Y + 1.0f, FIELD_MAX_Y - 1.0f);
        p.weight = 1.0f / NUM_PARTICLES;
    }
    
    estimate_position();
}

/**
 * INIT_UNIFORM: Initialize particles across entire field
 * 
 * Use this if robot position is completely unknown.
 * Particles are uniformly distributed across the field.
 */
void ParticleFilterMCL::init_uniform() {
    for (auto& p : particles_) {
        p.x = rng_.uniform(FIELD_MIN_X + 2.0f, FIELD_MAX_X - 2.0f);
        p.y = rng_.uniform(FIELD_MIN_Y + 2.0f, FIELD_MAX_Y - 2.0f);
        p.weight = 1.0f / NUM_PARTICLES;
    }
    
    estimate_position();
}

/**
 * UPDATE_AND_RESAMPLE: Main MCL update with sensor readings
 * 
 * THIS IS THE KEY FUNCTION - Call this every ~20ms in your main loop.
 * 
 * Pass robot heading (from IMU) and distance sensor readings (in mm).
 * Function will:
 * 1. Build SensorReading array from inputs
 * 2. Weight particles based on sensor predictions vs actual
 * 3. Resample to concentrate particles
 * 4. Estimate new position
 * 
 * NO ODOMETRY - particles don't move, only get reweighted and resampled.
 */
void ParticleFilterMCL::update_and_resample(float heading_deg,
                                           float front_mm,
                                           float rear_mm,
                                           float left_mm,
                                           float right_mm) {
    // Convert heading to radians and precompute trig
    float heading_rad = heading_deg * M_PI / 180.0f;
    float cos_h = std::cos(heading_rad);
    float sin_h = std::sin(heading_rad);
    
    // Build sensor reading array
    std::vector<SensorReading> readings;
    
    // FRONT SENSOR
    if (front_mm > 0) {
        float dist_in = front_mm / 25.4f;  // mm to inches
        if (dist_in >= MIN_READING_IN && dist_in <= MAX_READING_IN) {
            SensorReading r;
            r.distance_in = dist_in;
            r.std_dev = SENSOR_STD_DEV;
            r.sensor_angle_offset = front_sensor_angle_;
            r.sensor_x_offset = front_sensor_x_offset_;
            r.sensor_y_offset = front_sensor_y_offset_;
            r.valid = true;
            readings.push_back(r);
        }
    }
    
    // REAR SENSOR
    if (rear_mm > 0) {
        float dist_in = rear_mm / 25.4f;
        if (dist_in >= MIN_READING_IN && dist_in <= MAX_READING_IN) {
            SensorReading r;
            r.distance_in = dist_in;
            r.std_dev = SENSOR_STD_DEV;
            r.sensor_angle_offset = rear_sensor_angle_;
            r.sensor_x_offset = rear_sensor_x_offset_;
            r.sensor_y_offset = rear_sensor_y_offset_;
            r.valid = true;
            readings.push_back(r);
        }
    }
    
    // LEFT SENSOR
    if (left_mm > 0) {
        float dist_in = left_mm / 25.4f;
        if (dist_in >= MIN_READING_IN && dist_in <= MAX_READING_IN) {
            SensorReading r;
            r.distance_in = dist_in;
            r.std_dev = SENSOR_STD_DEV;
            r.sensor_angle_offset = left_sensor_angle_;
            r.sensor_x_offset = left_sensor_x_offset_;
            r.sensor_y_offset = left_sensor_y_offset_;
            r.valid = true;
            readings.push_back(r);
        }
    }
    
    // RIGHT SENSOR
    if (right_mm > 0) {
        float dist_in = right_mm / 25.4f;
        if (dist_in >= MIN_READING_IN && dist_in <= MAX_READING_IN) {
            SensorReading r;
            r.distance_in = dist_in;
            r.std_dev = SENSOR_STD_DEV;
            r.sensor_angle_offset = right_sensor_angle_;
            r.sensor_x_offset = right_sensor_x_offset_;
            r.sensor_y_offset = right_sensor_y_offset_;
            r.valid = true;
            readings.push_back(r);
        }
    }
    
    // If no valid readings, don't update
    if (readings.empty()) {
        return;
    }
    
    // OBSTACLE FILTER: drop readings that disagree with the median prediction
    // The margin can be tuned via set_obstacle_margin(). A value of 0 disables
    // the filter. This helps ignore occasional close readings from obstacles.
    float margin = obstacle_margin_;
    if (margin > 0.0f) {
        for (auto &r : readings) {
            if (!r.valid) continue;
            std::vector<float> preds;
            preds.reserve(particles_.size());
            for (const auto &p : particles_) {
                float sx = p.x + r.sensor_x_offset * cos(heading_rad) - r.sensor_y_offset * sin(heading_rad);
                float sy = p.y + r.sensor_x_offset * sin(heading_rad) + r.sensor_y_offset * cos(heading_rad);
                float ang = heading_rad + r.sensor_angle_offset;
                float pred = raycast_to_wall(sx, sy, ang, MAX_READING_IN);
                if (pred >= 0.0f) preds.push_back(pred);
            }
            if (!preds.empty()) {
                std::sort(preds.begin(), preds.end());
                float median = preds[preds.size()/2];
                if (std::fabs(median - r.distance_in) > margin) {
                    // drop this measurement - likely an obstacle or unexpected object
                    r.valid = false;
                }
            }
        }
    }
    
    // WEIGHT STEP: Update particle weights based on sensors
    weight_particles(readings, heading_rad);
    
    // Check if we need to resample (degeneracy check)
    float n_eff = effective_particle_count();
    if (n_eff < RESAMPLE_THRESHOLD * NUM_PARTICLES) {
        resample_particles();
    }
    
    // ESTIMATE: Calculate position from particles
    estimate_position();
}

/**
 * IS_CONVERGED: Check if particles have converged
 * 
 * Returns true if spread in both X and Y is below max_spread.
 */
bool ParticleFilterMCL::is_converged(float max_spread) const {
    return (spread_x_ <= max_spread && spread_y_ <= max_spread);
}

// ============================================================================
// WEIGHTING - Gaussian Weight Calculation
// ============================================================================
/**
 * GAUSSIAN_WEIGHT: Calculate likelihood of sensor reading
 * 
 * Returns a weight in [0, 1] based on how close actual reading is to predicted.
 * Uses normal distribution (Gaussian curve):
 *   w = exp(-0.5 * (error / std_dev)^2)
 * 
 * Small error → weight ≈ 1.0 (good match)
 * Large error → weight ≈ 0.0 (bad match)
 * 
 * The std_dev parameter controls the "width" of acceptance:
 * - Small std_dev = strict (only near-perfect predictions get high weight)
 * - Large std_dev = lenient (wider acceptance)
 */
float ParticleFilterMCL::gaussian_weight(float measured, float expected, float std_dev) {
    float error = measured - expected;
    float normalized_error = error / std_dev;
    return std::exp(-0.5f * normalized_error * normalized_error);
}

// ============================================================================
// WEIGHTING STEP
// ============================================================================
/**
 * WEIGHT_PARTICLES: Update weight of each particle
 * 
 * For each particle:
 * 1. For each sensor reading:
 *    a. Calculate where sensor is in world frame (particle position + sensor offset)
 *    b. Find what distance sensor SHOULD read (raycast)
 *    c. Calculate weight as Gaussian of (actual - predicted)
 *    d. Multiply into particle's weight
 * 2. Normalize all weights to sum to 1.0
 * 
 * This concentration of particles where sensor predictions match reality.
 */
void ParticleFilterMCL::weight_particles(const std::vector<SensorReading>& readings, float heading_rad) {
    float cos_h = std::cos(heading_rad);
    float sin_h = std::sin(heading_rad);
    
    // Reset and weigh particles
    float max_weight = 0.0f;
    
    for (size_t i = 0; i < particles_.size(); i++) {
        float weight = 1.0f;
        
        for (const auto& reading : readings) {
            if (!reading.valid) continue;
            
            // Transform sensor position from robot frame to world frame
            float sensor_x_world = particles_[i].x + 
                reading.sensor_x_offset * cos_h - reading.sensor_y_offset * sin_h;
            float sensor_y_world = particles_[i].y + 
                reading.sensor_x_offset * sin_h + reading.sensor_y_offset * cos_h;
            
            // Sensor angle in world frame
            float sensor_angle_world = heading_rad + reading.sensor_angle_offset;
            
            // Predict what this sensor should read
            float predicted = predict_sensor_reading(particles_[i].x, particles_[i].y,
                                                     sensor_angle_world,
                                                     sensor_x_world, sensor_y_world);
            
            // If raycast failed, low weight
            if (predicted < 0.0f) {
                weight *= 0.01f;
            } else {
                // Calculate Gaussian weight
                float w = gaussian_weight(reading.distance_in, predicted, reading.std_dev);
                weight *= w;
            }
            
            // Early exit if weight becomes negligible
            if (weight < 1e-10f) {
                weight = 1e-10f;
                break;
            }
        }
        
        particles_[i].weight = weight;
        if (weight > max_weight) {
            max_weight = weight;
        }
    }
    
    // Normalize weights to sum to 1.0
    if (max_weight > 1e-10f) {
        float sum = 0.0f;
        for (auto& p : particles_) {
            p.weight /= max_weight;
            sum += p.weight;
        }
        
        if (sum > 1e-10f) {
            for (auto& p : particles_) {
                p.weight /= sum;
            }
        }
    } else {
        // All weights are zero - reset to uniform
        float uniform_w = 1.0f / NUM_PARTICLES;
        for (auto& p : particles_) {
            p.weight = uniform_w;
        }
    }
}

// ============================================================================
// RESAMPLING - Systematic Sampling
// ============================================================================
/**
 * RESAMPLE_PARTICLES: Concentrate particles where likely
 * 
 * Algorithm: Systematic resampling
 * 1. Imagine a "pie" where each particle gets a slice proportional to weight
 * 2. Divide pie into N equal segments
 * 3. Pick one random offset
 * 4. Sample at: offset, offset+1/N, offset+2/N, ..., offset+(N-1)/N
 * 5. For each sample point, find which slice it falls into
 * 6. Copy that particle to new generation
 * 
 * Result: High-weight particles duplicated, low-weight particles removed.
 * Particles converge to high-probability regions.
 * 
 * Time complexity: O(N) instead of O(N log N) or O(N^2)
 */
void ParticleFilterMCL::resample_particles() {
    std::vector<Particle> new_particles;
    new_particles.reserve(NUM_PARTICLES);
    
    // Compute cumulative weights
    float inv_n = 1.0f / NUM_PARTICLES;
    float random_offset = rng_.uniform() * inv_n;
    
    float cumsum = 0.0f;
    size_t j = 0;
    
    for (int i = 0; i < NUM_PARTICLES; i++) {
        // Sample point
        float sample = random_offset + i * inv_n;
        
        // Find particle whose cumulative weight includes this sample
        while (cumsum < sample && j < particles_.size() - 1) {
            j++;
            cumsum += particles_[j].weight;
        }
        
        // Copy selected particle (with equal weight after resampling)
        Particle new_p = particles_[j];
        new_p.weight = inv_n;
        new_particles.push_back(new_p);
    }
    
    particles_ = new_particles;
}

// ============================================================================
// ESTIMATION - Calculate Position from Particles
// ============================================================================
/**
 * ESTIMATE_POSITION: Compute weighted average of particles
 * 
 * Best estimate of robot position is weighted average of all particles.
 * Also compute spread (standard deviation) to quantify uncertainty.
 * 
 * Small spread = particles clustered (high confidence)
 * Large spread = particles dispersed (low confidence)
 */
void ParticleFilterMCL::estimate_position() {
    // Weighted average
    est_x_ = 0.0f;
    est_y_ = 0.0f;
    
    for (const auto& p : particles_) {
        est_x_ += p.x * p.weight;
        est_y_ += p.y * p.weight;
    }
    
    // Weighted standard deviation
    float var_x = 0.0f, var_y = 0.0f;
    for (const auto& p : particles_) {
        float dx = p.x - est_x_;
        float dy = p.y - est_y_;
        var_x += p.weight * dx * dx;
        var_y += p.weight * dy * dy;
    }
    
    spread_x_ = std::sqrt(var_x);
    spread_y_ = std::sqrt(var_y);
}

// ============================================================================
// EFFECTIVE PARTICLE COUNT - Measure Degeneracy
// ============================================================================
/**
 * EFFECTIVE_PARTICLE_COUNT: How many particles actually matter?
 * 
 * Particles can become "degenerate" where just a few have high weight
 * and most have negligible weight. This function computes N_eff,
 * which ranges from 1 (all weight on one particle) to N (uniform).
 * 
 * N_eff = 1 / sum(w_i^2)
 * 
 * If N_eff < threshold, it's time to resample.
 */
float ParticleFilterMCL::effective_particle_count() const {
    float sum_sq = 0.0f;
    for (const auto& p : particles_) {
        sum_sq += p.weight * p.weight;
    }
    return (sum_sq > 1e-10f) ? (1.0f / sum_sq) : 1.0f;
}

