// ============================================================================
//  particle_filter_mcl.cpp
//  Implementation of MCL particle filter + helper functions
// ============================================================================

#include "particle_filter_mcl.hpp"

// ════════════════════════════════════════════════════════════════════════════
//  Xorshift64 PRNG
// ════════════════════════════════════════════════════════════════════════════

Xorshift64::Xorshift64(uint64_t seed) : s(seed ? seed : 1ULL) {}

uint64_t Xorshift64::next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
}

double Xorshift64::uniform() {
    return (next() >> 11) * (1.0 / 9007199254740992.0);
}

double Xorshift64::uniform(double lo, double hi) {
    return lo + (hi - lo) * uniform();
}

double Xorshift64::gaussian(double mean, double stddev) {
    double u1 = uniform(), u2 = uniform();
    if (u1 < 1e-15) u1 = 1e-15;
    return mean + stddev * sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

// ════════════════════════════════════════════════════════════════════════════
//  ParticleFilterMCL — private helpers
// ════════════════════════════════════════════════════════════════════════════

double ParticleFilterMCL::clamp(double v, double lo, double hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

double ParticleFilterMCL::gaussian_likelihood(double measured, double expected, double sigma) {
    double d = measured - expected;
    return exp(-0.5 * (d * d) / (sigma * sigma));
}

double ParticleFilterMCL::ray_to_wall(double ox, double oy, double dx, double dy) {
    double best = 1e9;
    if (fabs(dx) > 1e-12) {
        double t = (WALL_POS_X - ox) / dx;  if (t > 0 && t < best) best = t;
               t = (WALL_NEG_X - ox) / dx;  if (t > 0 && t < best) best = t;
    }
    if (fabs(dy) > 1e-12) {
        double t = (WALL_POS_Y - oy) / dy;  if (t > 0 && t < best) best = t;
               t = (WALL_NEG_Y - oy) / dy;  if (t > 0 && t < best) best = t;
    }
    return best;
}

void ParticleFilterMCL::estimate() {
    double sx = 0, sy = 0;
    for (auto& p : particles_) {
        sx += p.x * p.weight;
        sy += p.y * p.weight;
    }
    est_x = sx;
    est_y = sy;

    double vx = 0, vy = 0;
    for (auto& p : particles_) {
        vx += p.weight * (p.x - est_x) * (p.x - est_x);
        vy += p.weight * (p.y - est_y) * (p.y - est_y);
    }
    spread_x = sqrt(vx);
    spread_y = sqrt(vy);
}

void ParticleFilterMCL::resample_if_needed() {
    double sum_sq = 0;
    for (auto& p : particles_) sum_sq += p.weight * p.weight;
    double n_eff = 1.0 / sum_sq;
    if (n_eff >= N_EFF_THRESHOLD * NUM_PARTICLES) return;

    std::vector<Particle> next(NUM_PARTICLES);
    double r = rng_.uniform() / NUM_PARTICLES;
    double c = particles_[0].weight;
    int i = 0;

    for (int m = 0; m < NUM_PARTICLES; m++) {
        double u = r + (double)m / NUM_PARTICLES;
        while (u > c && i < NUM_PARTICLES - 1) { i++; c += particles_[i].weight; }
        next[m] = particles_[i];
        next[m].weight = 1.0 / NUM_PARTICLES;
    }
    particles_ = next;

    for (auto& p : particles_) {
        p.x = clamp(p.x + rng_.gaussian(0, RESAMPLE_JITTER),
                     WALL_NEG_X + 0.5, WALL_POS_X - 0.5);
        p.y = clamp(p.y + rng_.gaussian(0, RESAMPLE_JITTER),
                     WALL_NEG_Y + 0.5, WALL_POS_Y - 0.5);
    }
}

// ════════════════════════════════════════════════════════════════════════════
//  ParticleFilterMCL — public methods
// ════════════════════════════════════════════════════════════════════════════

ParticleFilterMCL::ParticleFilterMCL(SensorMount front, SensorMount back,
                                     SensorMount left,  SensorMount right,
                                     uint8_t enabled,   uint64_t seed)
    : mount_front(front),
      mount_back(back),
      mount_left(left),
      mount_right(right),
      enabled_sensors(enabled),
      est_x(0), est_y(0),
      spread_x(999), spread_y(999),
      rng_(seed)
{
    particles_.resize(NUM_PARTICLES);
}

void ParticleFilterMCL::init(double x0, double y0, double spread) {
    for (auto& p : particles_) {
        p.x = clamp(rng_.gaussian(x0, spread), WALL_NEG_X + 1, WALL_POS_X - 1);
        p.y = clamp(rng_.gaussian(y0, spread), WALL_NEG_Y + 1, WALL_POS_Y - 1);
        p.weight = 1.0 / NUM_PARTICLES;
    }
    est_x = x0;
    est_y = y0;
}

void ParticleFilterMCL::init_uniform() {
    for (auto& p : particles_) {
        p.x = rng_.uniform(WALL_NEG_X + 2, WALL_POS_X - 2);
        p.y = rng_.uniform(WALL_NEG_Y + 2, WALL_POS_Y - 2);
        p.weight = 1.0 / NUM_PARTICLES;
    }
    estimate();
}

void ParticleFilterMCL::predict(double dx_field, double dy_field, double noise) {
    for (auto& p : particles_) {
        p.x += dx_field + rng_.gaussian(0, noise);
        p.y += dy_field + rng_.gaussian(0, noise);
        p.x = clamp(p.x, WALL_NEG_X + 0.5, WALL_POS_X - 0.5);
        p.y = clamp(p.y, WALL_NEG_Y + 0.5, WALL_POS_Y - 0.5);
    }
}

void ParticleFilterMCL::update(double heading_deg,
                               double front_mm, double back_mm,
                               double left_mm,  double right_mm)
{
    double h = heading_deg * M_PI / 180.0;
    double sh = sin(h), ch = cos(h);

    // ── Rotation from robot-local frame to field frame ──
    //  field_x = local_x * cos(h) - local_y * sin(h)
    //  field_y = local_x * sin(h) + local_y * cos(h)
    //
    // Sensor facing directions in field frame:
    //  FRONT (local 0,+1) → (-sin h, cos h)
    //  BACK  (local 0,-1) → ( sin h,-cos h)
    //  LEFT  (local -1,0) → (-cos h,-sin h)
    //  RIGHT (local +1,0) → ( cos h, sin h)

    struct SensorInfo {
        uint8_t      flag;
        SensorMount  mount;       // robot-local position
        double       dir_x, dir_y; // facing direction in field frame
        double       reading_mm;
    };

    SensorInfo sensors[4] = {
        { MCL_FRONT, mount_front, -sh,  ch, front_mm },
        { MCL_BACK,  mount_back,   sh, -ch, back_mm  },
        { MCL_LEFT,  mount_left,  -ch, -sh, left_mm  },
        { MCL_RIGHT, mount_right,  ch,  sh, right_mm },
    };

    // Which sensors are usable this cycle?
    bool any_used = false;
    bool use[4];
    double reading_in[4];

    for (int s = 0; s < 4; s++) {
        reading_in[s] = sensors[s].reading_mm * MM_TO_IN;
        use[s] = (enabled_sensors & sensors[s].flag)
              && (reading_in[s] > MIN_READING_IN)
              && (reading_in[s] < MAX_READING_IN);
        if (use[s]) any_used = true;
    }

    if (!any_used) return;

    // ── Precompute sensor field-frame offsets (same for all particles) ──
    //  sensor_field_offset = R(h) * (local_x, local_y)
    double sensor_off_x[4], sensor_off_y[4];
    for (int s = 0; s < 4; s++) {
        if (!use[s]) continue;
        double lx = sensors[s].mount.local_x;
        double ly = sensors[s].mount.local_y;
        sensor_off_x[s] = lx * ch - ly * sh;
        sensor_off_y[s] = lx * sh + ly * ch;
    }

    // ── Weight each particle ──
    double total_w = 0.0;
    for (auto& p : particles_) {
        double w = 1.0;

        for (int s = 0; s < 4; s++) {
            if (!use[s]) continue;

            // Sensor position in field frame for this particle
            double sx = p.x + sensor_off_x[s];
            double sy = p.y + sensor_off_y[s];

            // Ray from sensor position in sensor facing direction → wall
            double expected = ray_to_wall(sx, sy,
                                          sensors[s].dir_x, sensors[s].dir_y);

            w *= (expected > 0.0)
                ? gaussian_likelihood(reading_in[s], expected, SENSOR_SIGMA)
                : WEIGHT_FLOOR;
        }

        if (w < WEIGHT_FLOOR) w = WEIGHT_FLOOR;
        p.weight = w;
        total_w += w;
    }

    // Normalise
    if (total_w > 1e-30) {
        for (auto& p : particles_) p.weight /= total_w;
    } else {
        init(est_x, est_y, 12.0);
        return;
    }

    estimate();
    resample_if_needed();
}

void ParticleFilterMCL::localise(double heading_deg,
                                 double front_mm, double back_mm,
                                 double left_mm,  double right_mm,
                                 double dx_field,  double dy_field)
{
    predict(dx_field, dy_field);
    update(heading_deg, front_mm, back_mm, left_mm, right_mm);
}

void ParticleFilterMCL::converge_stationary(double heading_deg,
                                            double front_mm, double back_mm,
                                            double left_mm,  double right_mm,
                                            int iterations)
{
    for (int i = 0; i < iterations; i++) {
        predict(0.0, 0.0, (i < 5) ? 1.5 : 0.3);
        update(heading_deg, front_mm, back_mm, left_mm, right_mm);
    }
}

bool ParticleFilterMCL::is_converged(double threshold) const {
    return (spread_x < threshold && spread_y < threshold);
}

const std::vector<Particle>& ParticleFilterMCL::particles() const {
    return particles_;
}

// ════════════════════════════════════════════════════════════════════════════
//  Global MCL instance + helper state
// ════════════════════════════════════════════════════════════════════════════

//  !! CHANGE THESE TO MATCH YOUR ROBOT !!
//  SensorMount { local_x, local_y }
//    local_x: + = right of center,  - = left of center
//    local_y: + = forward of center, - = backward of center
//    (inches from robot center to sensor face)

static ParticleFilterMCL mcl(
    { -3.75,   7.25 },   // FRONT sensor mount (left 3.75, forward 7.25)
    { -5.25,  -5.25 },   // BACK  sensor mount (left 5.25, backward 5.25)
    { -3.00,  -4.75 },   // LEFT  sensor mount (left 3.00, backward 4.75)
    {  3.00,  -4.75 },   // RIGHT sensor mount (right 3.00, backward 4.75)
    MCL_ALL
);

static pros::Task* mcl_task_ptr = nullptr;

static pros::Distance* mcl_front = nullptr;
static pros::Distance* mcl_back  = nullptr;
static pros::Distance* mcl_left  = nullptr;
static pros::Distance* mcl_right = nullptr;

// ════════════════════════════════════════════════════════════════════════════
//  Safe-read
// ════════════════════════════════════════════════════════════════════════════

double mcl_safe_read(pros::Distance& sensor) {
    double mm = sensor.get();
    if (mm < BLOCKED_MIN_MM || sensor.get_confidence() < MIN_CONFIDENCE)
        return 0;
    return mm;
}

// ════════════════════════════════════════════════════════════════════════════
//  One-shot reset
// ════════════════════════════════════════════════════════════════════════════

bool mcl_one_shot_reset(double start_x_guess, double start_y_guess,
                        pros::Distance* front, pros::Distance* back,
                        pros::Distance* left,  pros::Distance* right)
{
    mcl.init(start_x_guess, start_y_guess, 12.0);

    double heading = chassis.odom_theta_get();
    double f_mm = front ? mcl_safe_read(*front) : 0;
    double b_mm = back  ? mcl_safe_read(*back)  : 0;
    double l_mm = left  ? mcl_safe_read(*left)  : 0;
    double r_mm = right ? mcl_safe_read(*right) : 0;

    mcl.converge_stationary(heading, f_mm, b_mm, l_mm, r_mm, 25);

    if (!mcl.is_converged(4.0)) {
        if (mcl.spread_x < 8.0 && mcl.spread_y < 8.0) {
            chassis.odom_xyt_set(mcl.est_x, mcl.est_y, heading);
            printf("MCL one-shot fallback → (%.1f, %.1f)\n", mcl.est_x, mcl.est_y);
            return true;
        }
        printf("MCL one-shot FAILED (spread %.1f, %.1f)\n",
               mcl.spread_x, mcl.spread_y);
        return false;
    }

    chassis.odom_xyt_set(mcl.est_x, mcl.est_y, heading);
    printf("MCL one-shot → (%.1f, %.1f)\n", mcl.est_x, mcl.est_y);
    return true;
}

// ════════════════════════════════════════════════════════════════════════════
//  Continuous background task
// ════════════════════════════════════════════════════════════════════════════

static void mcl_task_fn(void*) {
    double prev_x = chassis.odom_x_get();
    double prev_y = chassis.odom_y_get();

    while (true) {
        double cur_x = chassis.odom_x_get();
        double cur_y = chassis.odom_y_get();
        double dx = cur_x - prev_x;
        double dy = cur_y - prev_y;
        prev_x = cur_x;
        prev_y = cur_y;

        double heading = chassis.odom_theta_get();

        double f_mm = mcl_front ? mcl_safe_read(*mcl_front) : 0;
        double b_mm = mcl_back  ? mcl_safe_read(*mcl_back)  : 0;
        double l_mm = mcl_left  ? mcl_safe_read(*mcl_left)  : 0;
        double r_mm = mcl_right ? mcl_safe_read(*mcl_right) : 0;

        mcl.localise(heading, f_mm, b_mm, l_mm, r_mm, dx, dy);

        pros::delay(20);
    }
}

void mcl_start(double start_x, double start_y,
               pros::Distance* front, pros::Distance* back,
               pros::Distance* left,  pros::Distance* right)
{
    mcl_front = front;
    mcl_back  = back;
    mcl_left  = left;
    mcl_right = right;

    mcl.init(start_x, start_y, 6.0);

    if (!mcl_task_ptr)
        mcl_task_ptr = new pros::Task(mcl_task_fn, nullptr, "MCL");
}

void mcl_stop() {
    if (mcl_task_ptr) {
        mcl_task_ptr->remove();
        delete mcl_task_ptr;
        mcl_task_ptr = nullptr;
    }
}

bool mcl_commit() {
    if (!mcl.is_converged(5.0)) {
        printf("MCL skip (spread %.1f, %.1f)\n", mcl.spread_x, mcl.spread_y);
        return false;
    }
    double heading = chassis.odom_theta_get();
    chassis.odom_xy_set(mcl.est_x, mcl.est_y);
    printf("MCL commit → (%.1f, %.1f)\n", mcl.est_x, mcl.est_y);
    return true;
}

void mcl_print_status() {
    printf("MCL  est=(%.1f, %.1f)  spread=(%.1f, %.1f)  %s\n",
           mcl.est_x, mcl.est_y,
           mcl.spread_x, mcl.spread_y,
           mcl.is_converged(4.0) ? "CONVERGED" : "---");
}

void reset_x_front(pros::Distance& front_sensor) {
    double heading = chassis.odom_theta_get();
    double h_rad   = heading * M_PI / 180.0;

    double dist_in = front_sensor.get() * MM_TO_IN;
    if (dist_in < 1.0 || dist_in > 60.0) return;  // bad reading

    // Sensor face position in field frame (relative to robot center)
    double sensor_fx = -3.75 * cos(h_rad) - 7.75 * sin(h_rad);

    // Front sensor direction in field X
    double dir_x = -sin(h_rad);

    // Which wall is the sensor seeing?
    double wall_x = (dir_x < 0) ? WALL_NEG_X : WALL_POS_X;

    // robot_x + sensor_fx + dist_in * dir_x = wall_x
    double robot_x = wall_x - sensor_fx - dist_in * dir_x;

    if (robot_x > WALL_NEG_X + 5 && robot_x < WALL_POS_X - 5) {
        chassis.odom_x_set(robot_x);
        printf("X reset → %.1f\n", robot_x);
    }
}

// One sensor
void reset_y(pros::Distance& sensor) {
    double heading = chassis.odom_theta_get();
    double h_rad   = heading * M_PI / 180.0;

    double dist_in = sensor.get() * MM_TO_IN;
    if (dist_in < 1.0 || dist_in > 60.0) return;

    // Figure out which sensor was passed by checking port
    double lx, ly, dir_y;
    if (&sensor == &right_distance) {
        lx = 3.0;  ly = -4.75;  dir_y = sin(h_rad);
    } else {
        lx = -3.0; ly = -4.75;  dir_y = -sin(h_rad);
    }

    double sensor_fy = lx * sin(h_rad) + ly * cos(h_rad);
    double wall_y    = (dir_y < 0) ? WALL_NEG_Y : WALL_POS_Y;
    double robot_y   = wall_y - sensor_fy - dist_in * dir_y;

    if (robot_y > WALL_NEG_Y + 5 && robot_y < WALL_POS_Y - 5) {
        chassis.odom_y_set(robot_y);
        printf("Y reset → %.1f\n", robot_y);
    }
}

// Two sensors — averages both
void reset_y(pros::Distance& left_sensor, pros::Distance& right_sensor) {
    double heading = chassis.odom_theta_get();
    double h_rad   = heading * M_PI / 180.0;

    double r_in = right_sensor.get() * MM_TO_IN;
    double l_in = left_sensor.get()  * MM_TO_IN;

    bool r_ok = (r_in > 1.0 && r_in < 60.0);
    bool l_ok = (l_in > 1.0 && l_in < 60.0);

    if (!r_ok && !l_ok) return;

    double total = 0;
    int count = 0;

    if (r_ok) {
        double sfy   = 3.0 * sin(h_rad) + (-4.75) * cos(h_rad);
        double dir_y = sin(h_rad);
        double wall  = (dir_y < 0) ? WALL_NEG_Y : WALL_POS_Y;
        total += wall - sfy - r_in * dir_y;
        count++;
    }

    if (l_ok) {
        double sfy   = (-3.0) * sin(h_rad) + (-4.75) * cos(h_rad);
        double dir_y = -sin(h_rad);
        double wall  = (dir_y < 0) ? WALL_NEG_Y : WALL_POS_Y;
        total += wall - sfy - l_in * dir_y;
        count++;
    }

    double robot_y = total / count;

    if (robot_y > WALL_NEG_Y + 5 && robot_y < WALL_POS_Y - 5) {
        chassis.odom_y_set(robot_y);
        printf("Y reset → %.1f\n", robot_y);
    }
}
