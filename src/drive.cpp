#include "drive.hpp"
#include <cmath>
#include <cstdlib>
#include <type_traits>
#include "EZ-Template/util.hpp"
#include "controls.hpp"
#include "main.h"  // IWYU pragma: keep
#include "okapi/api/units/QAngle.hpp"
#include "subsystems.hpp"


Coordinate currentPoint = {0, 0, 0};
vector<Coordinate> autonPath = {};

//
// Internal math
//

double get_distance(Coordinate point1, Coordinate point2) {
	double errorX = point2.x - point1.x;
	double errorY = point2.y - point1.y;
	return sqrt((errorX * errorX) + (errorY * errorY));
}

double get_theta(Coordinate point1, Coordinate point2, drive_directions direction) {
	auto new_direction = direction == rev ? 180 : 0;
	double errorX = point2.x - point1.x;
	double errorY = point2.y - point1.y;
	double theta = (atan2(errorX, errorY) * 180 / M_PI) + new_direction;
	theta = fmod(theta, 360);
	if(theta < 0) theta += 360;
	return theta;
}

double get_velocity(double voltage) { return (2 * M_PI * (voltage / 127 * chassis.drive_rpm_get()) * DRIVE_DIAMETER) / 120; }

double get_time_point(double distance, double velocity) { return distance / velocity; }

Coordinate get_point(Coordinate startPoint, double distance) {
	// Get the x and y error between the new point and the current point
	double errorX = distance * (sin(startPoint.t * M_PI / 180));
	double errorY = distance * (cos(startPoint.t * M_PI / 180));

	// Add the error to the start point to create the end point
	Coordinate endPoint = startPoint;
	endPoint.x += errorX;
	endPoint.y += errorY;

	return endPoint;
}

Coordinate get_point(Coordinate startPoint, double v_left, double v_right, double time) {
	// Get the coordinate within the reference frame of the robot of the end point
	double radius = (v_right + v_left) / (v_right - v_left) * ((double)TRACK_WIDTH / 2);
	double theta = ((v_right - v_left) / TRACK_WIDTH * time) + (startPoint.t * M_PI / 180);

	double relative_x = -((-radius * cos(theta) + radius) - (-radius * cos(startPoint.t * M_PI / 180) + radius));
	double relative_y = -((radius * sin(theta)) - (radius * sin(startPoint.t * M_PI / 180)));

	theta *= 180 / M_PI;
	theta = fmod(theta, 360);
	if(theta < 0) theta += 360;

	Coordinate point_relative = {relative_x, relative_y, theta};

	// Translate the point's x and y values by the start point's x and y values
	point_relative.x += startPoint.x;
	point_relative.y += startPoint.y;

	return point_relative;
}

std::vector<Coordinate> injectPoint(Coordinate startPoint, Coordinate endPoint, e_angle_behavior behavior, double left, double right, double theta,
									double lookAhead) {
	// Make sure theta is positive
	if(startPoint.t < 0) startPoint.t += 360;

	// Get wheel velocities and proper time
	double v_left = get_velocity(left);
	double v_right = get_velocity(right);
	double v_all = (v_left + v_right) / 2;
	if(v_all == 0) v_all = v_left;

	double time = abs(get_time_point(lookAhead, v_all));

	std::vector<Coordinate> pointsBar;
	Coordinate newPoint = startPoint;
	double iter = 0;

	theta = fmod(theta, 360);
	if(theta < 0) theta += 360;

	if(left != KEY) {
		if(left != right) {
			// Make sure the robot travels in the correct direction
			if(left == -right)
				time *= -1;
			else if(((left > right && behavior == cw) || (right > left && behavior == ccw)))
				time *= -1;
			// Inject points along curve
			while(!(newPoint.t > theta - abs((v_right - v_left) / TRACK_WIDTH * time * 180 / M_PI) &&
					newPoint.t < theta + abs((v_right - v_left) / TRACK_WIDTH * time * 180 / M_PI))) {
				newPoint = get_point(startPoint, v_left, v_right, iter);
				newPoint.left = left;
				newPoint.right = right;
				iter += time;
				pointsBar.push_back(newPoint);
			}
		} else {
			// Set direction
			if(left < 0) lookAhead *= -1;

			// Inject points along straight line
			while(get_distance(startPoint, newPoint) < get_distance(startPoint, endPoint)) {
				newPoint = get_point(startPoint, iter);
				newPoint.left = left;
				newPoint.right = right;
				iter += lookAhead;
				pointsBar.push_back(newPoint);
			}
		}
	} else
		pointsBar.push_back(endPoint);

	return pointsBar;
}

std::vector<Coordinate> injectPath(std::vector<Coordinate> coordList, double lookAhead) {
	if(coordList.size() > 1) {
		std::vector<Coordinate> injectedList = {};
		for(int i = 0; i < coordList.size() - 1; i++) {
			std::vector<Coordinate> segList = injectPoint(coordList[i], coordList[i + 1], coordList[i + 1].behavior, coordList[i + 1].left,
														  coordList[i + 1].right, coordList[i + 1].t, lookAhead);
			injectedList.insert(injectedList.end(), segList.begin(), segList.end());
		}
		injectedList.push_back(coordList.back());
		return injectedList;
	}
	return coordList;
}

//
// Set position wrappers
//

void set_position(double x, double y, double t) {
	currentPoint.x = x;
	currentPoint.y = y;
	currentPoint.t = t;
	
	if(matchState != MatchStates::DISABLED) chassis.odom_xyt_set(currentPoint.x, currentPoint.y, t);
	autonPath.push_back(currentPoint);
}

//
// Wait wrappers
//

void wait(Wait type) {
	switch (matchState) {
		case AUTO:
			switch (type) {
				case WAIT:
					chassis.pid_wait();
					break;
				case QUICK:
					chassis.pid_wait_quick();
					break;
				case CHAIN:
					chassis.pid_wait_quick_chain();
					break;
			}
		default:
			break;
	}
}

void wait(int millis, bool ignore) {
	switch(matchState) {
		case MatchStates::AUTO:
			pros::delay(millis);
			break;
		default:
			break;
	}
	if(!ignore) {
	currentPoint.left = KEY;
	currentPoint.right = millis;
	autonPath.push_back(currentPoint);
	}
}

void wait_until(double target) {
	switch(matchState) {
		case MatchStates::AUTO:
			chassis.pid_wait_until(target);
			break;
		default:
			break;
	}
}

void wait_until(Coordinate coordinate) {
	switch(matchState) {
		case MatchStates::AUTO:
			chassis.pid_wait_until({coordinate.x * okapi::inch, coordinate.y * okapi::inch});
			break;
		default:
			break;
	}
}

//
// Move to point wrappers
//

void set_mtp(Coordinate newpoint, int speed, drive_directions direction, bool slew) {
	switch(matchState) {
		case AUTO:
			chassis.pid_odom_set({{newpoint.x * okapi::inch, newpoint.y * okapi::inch}, direction, speed}, slew);
			currentPoint.t = get_theta({currentPoint.x, currentPoint.y}, newpoint, direction);
			currentPoint.x = newpoint.x;
			currentPoint.y = newpoint.y;
			currentPoint.left = speed * (direction == fwd ? 1 : -1);
			currentPoint.right = speed * (direction == fwd ? 1 : -1);
			autonPath.push_back(currentPoint);
			break;
		default:
			set_turn(get_theta(currentPoint, newpoint, direction));
			wait();
			set_drive(get_distance(currentPoint, newpoint), speed, slew);
			break;
	}
}

void set_boom(Coordinate newpoint, int speed, drive_directions direction, bool slew) {
	switch(matchState) {
		case AUTO:
			chassis.pid_odom_boomerang_set({{newpoint.x * okapi::inch, newpoint.y * okapi::inch, newpoint.t * okapi::degree}, direction, speed}, slew);
				currentPoint.t = get_theta({currentPoint.x, currentPoint.y}, newpoint, direction);
				currentPoint.x = newpoint.x;
				currentPoint.y = newpoint.y;
				currentPoint.left = speed * (direction == fwd ? 1 : -1);
				currentPoint.right = speed * (direction == fwd ? 1 : -1);
				autonPath.push_back(currentPoint);
			break;
		default:
			set_turn(get_theta(currentPoint, newpoint, direction));
			wait();
			set_drive(get_distance(currentPoint, newpoint), speed, slew);
			wait();
			set_turn(newpoint.t, speed);
			break;
	}
}

//
// Drive set wrappers
//
void set_drive(int speed) {
	drive_directions direction = speed < 0 ? rev : fwd;
	chassis.drive_set(speed, speed);
	currentPoint.left = speed * (direction == fwd ? 1 : -1);
	currentPoint.right = speed * (direction == fwd ? 1 : -1);
	currentPoint.t = currentPoint.t;
	autonPath.push_back(currentPoint);
}

void set_drive(double distance, int speed, bool slew, bool correction) {
	drive_directions direction = distance > 0 ? fwd : rev;
	switch(matchState) {
		case MatchStates::AUTO:
			if (correction == false) {
				chassis.pid_drive_set(distance * okapi::inch, speed, slew, correction);
			} else {
				chassis.pid_odom_set(distance * okapi::inch, speed, slew);

			}
			currentPoint.x = chassis.odom_x_get();
			currentPoint.y = chassis.odom_y_get();
			break;
		default:
			break;
	}
	currentPoint = get_point(currentPoint, distance);
	currentPoint.left = speed * (direction == fwd ? 1 : -1);
	currentPoint.right = speed * (direction == fwd ? 1 : -1);
	autonPath.push_back(currentPoint);
}

//
// Turn set wrappers
//

void set_turn(double theta, int speed, e_angle_behavior behavior, bool slew) {
	switch(matchState) {
		case MatchStates::AUTO:
			chassis.pid_turn_set(theta * okapi::degree, speed, behavior, slew);
			break;
		default:
			break;
	}

	if(behavior == shortest) behavior = (util::turn_shortest(theta, currentPoint.t) < currentPoint.t) ? ccw : cw;

	if(behavior == ccw) speed *= -1;

	currentPoint.t = theta;
	currentPoint.left = speed;
	currentPoint.right = -speed;
	currentPoint.behavior = behavior;
	autonPath.push_back(currentPoint);
}

void set_turn(Coordinate newpoint, drive_directions direction, int speed, e_angle_behavior behavior, bool slew) {
	switch(matchState) {
		case MatchStates::AUTO:
			chassis.pid_turn_set({newpoint.x * okapi::inch, newpoint.y * okapi::inch, newpoint.t * okapi::degree}, direction, speed, behavior, slew);
			break;
		default:
			break;
			currentPoint.t = get_theta({currentPoint.x, currentPoint.y}, newpoint, direction);
			currentPoint.x = newpoint.x;
			currentPoint.y = newpoint.y;
			currentPoint.left = speed * (direction == fwd ? 1 : -1);
			currentPoint.right = speed * (direction == fwd ? 1 : -1);
			autonPath.push_back(currentPoint);
	}
}

void set_turn_relative(double theta, int speed, e_angle_behavior behavior) {
	switch(matchState) {
		case MatchStates::AUTO:
			theta += chassis.odom_theta_get();
			break;
		default:
			theta += currentPoint.t;
			break;
	}
	fmod(theta, 360);
	if(theta < 0) theta += 360;
	set_turn(theta, speed, behavior);
}

void set_turn_relative(double theta, int speed) {
	e_angle_behavior behavior = (util::turn_shortest(theta, currentPoint.t) < 0) ? ccw : cw;
	switch(matchState) {
		case MatchStates::AUTO:
			behavior = (util::turn_shortest(theta, chassis.odom_theta_get()) < 0) ? ccw : cw;
			theta += chassis.odom_theta_get();
			break;
		default:
			theta += currentPoint.t;
			break;
	}
	fmod(theta, 360);
	if(theta < 0) theta += 360;
	set_turn(theta, speed, behavior);
}

//
// Swing set wrappers
//

void set_swing(e_swing side, double theta, double main, double opp, e_angle_behavior behavior) {
	switch(matchState) {
		case MatchStates::AUTO:
			chassis.pid_swing_set(side, theta * okapi::degree, main, opp, behavior);
			break;
		default:
			break;
	}

	// Convert main/opposite voltages to left/right voltages
	double right = side == RIGHT_SWING ? main : opp;
	double left = side == LEFT_SWING ? main : opp;

	// Convert voltage to velocity
	double v_left = get_velocity(left);
	double v_right = get_velocity(right);
	double v_all = (v_left + v_right) / 2;

	// Get radius and arc length
	double new_t = theta - currentPoint.t;
	fmod(new_t, 360);
	if(new_t < 0) new_t += 360;
	double radius = (v_right + v_left) / (v_right - v_left) * ((double)TRACK_WIDTH / 2);
	double arcLength = radius * new_t * M_PI / 180;

	currentPoint = get_point(currentPoint, v_left, v_right, get_time_point(arcLength, v_all));

	currentPoint.left = left;
	currentPoint.right = right;
	currentPoint.behavior = behavior;
	autonPath.push_back(currentPoint);
}

void set_swing(ez::e_swing side, double theta, double main, ez::e_angle_behavior behavior) { set_swing(side, theta, main, 0, behavior); }

void set_swing(ez::e_swing side, double theta, double main, double opp) {
	e_angle_behavior behavior = (util::turn_shortest(theta, currentPoint.t) < 0) ? ccw : cw;
	switch(matchState) {
		case MatchStates::AUTO:
			behavior = (util::turn_shortest(theta, chassis.odom_theta_get()) < 0) ? ccw : cw;
			break;
		default:
			break;
	}
	set_swing(side, theta, main, opp, behavior);
}

void swingSet(ez::e_swing side, double theta, double main) {
	e_angle_behavior behavior = (util::turn_shortest(theta, currentPoint.t) < 0) ? ccw : cw;
	switch(matchState) {
		case MatchStates::AUTO:
			behavior = (util::turn_shortest(theta, chassis.odom_theta_get()) < 0) ? ccw : cw;
			break;
		default:
			break;
	}
	set_swing(side, theta, main, 0, behavior);
}

//
// Print path
//

void getPath() {
	cout << "===========================================" << endl;
	for(auto point : autonPath) {
		cout << "(" << point.x << ", " << point.y << ")" << endl;
	}
	cout << "===========================================" << endl;
}

void getPathInjected() {
	auto injected = injectPath(autonPath, 2);
	cout << "===========================================" << endl;
	for(auto point : injected) {
		cout << "(" << point.x << ", " << point.y << ")" << endl;
	}
	cout << "===========================================" << endl;
}





//distance sensor op function

static int clampi(int v, int lo, int hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}


void drive_until_distance(
  int target_mm,
  drive_directions direction,
  DistSensor sensorChoice,
  int speed,
  bool slowDown ,         // <-- NEW: turn slowdown on/off
  int slowWindow_mm,       // start slowing when within this many mm of target
  int minSpeed,             // lowest drive speed near target
  int gentlePushSpeed,
  int gentlePushMs
) {
  pros::Distance& sensor =
    (sensorChoice == SENSOR_FRONT) ? front_distance : rear_distance;

  int dir = (direction == 0) ? 1 : -1;

  // Sensor validity limits (tune if needed)
  const int minValid = 30;
  const int maxValid = 2500;

  // Stability + timeout
  int stable = 0;
  uint32_t t0 = pros::millis();

  // Start at full speed
  int cmd = speed;
  chassis.drive_set(dir * cmd, dir * cmd);

  while (true) {
    int d = sensor.get_distance(); // mm

    // Skip junk readings
    if (d < minValid || d > maxValid) {
      if (pros::millis() - t0 > 2500) break; // don't get stuck forever
      pros::delay(20);
      continue;
    }

    // How far from target in the direction we care about
    // For FWD, we want d to go DOWN to target
    // For REV, we want d to go UP to target
    int error_mm = (direction == 0) ? (d - target_mm) : (target_mm - d);
    // error_mm > 0 means "not there yet"
    // error_mm <= 0 means "past/at target"

    // Optional slowdown as we approach target
    if (slowDown) {
      int absErr = (error_mm >= 0) ? error_mm : -error_mm;

      // Only slow when we're in the approach window
      if (absErr <= slowWindow_mm) {
        // Linear ramp from speed -> minSpeed as absErr goes to 0
        // absErr = slowWindow_mm => cmd ~ speed
        // absErr = 0            => cmd = minSpeed
        int ramp = minSpeed + (speed - minSpeed) * absErr / slowWindow_mm;
        cmd = clampi(ramp, minSpeed, speed);
      } else {
        cmd = speed;
      }
      chassis.drive_set(dir * cmd, dir * cmd);
    }

    // Check goal condition + stability (3 consecutive good frames)
    bool met = (direction == 0) ? (d <= target_mm) : (d >= target_mm);
    if (met) stable++;
    else stable = 0;

    if (stable >= 3) break;
    if (pros::millis() - t0 > 2500) break;

    pros::delay(20);
  }

  // Stop + settle
  chassis.drive_set(0, 0);
  pros::delay(60);

  // Gentle push in same direction (optional; set gentlePushMs=0 to disable)
  if (gentlePushMs > 0 && gentlePushSpeed > 0) {
    chassis.drive_set(dir * gentlePushSpeed, dir * gentlePushSpeed);
    pros::delay(gentlePushMs);
    chassis.drive_set(0, 0);
  }
}


void loaderdrive(int loadSpeed, int loadtime_ms, BallMode mode, int extrawait) {
	const int loader_target_mm = 160;
	const int PROX_THRESHOLD = 200;
	const int EMPTY_TIMEOUT_MS = 300;
	const int UNJAM_TIME_MS = 750;
	const int UNJAM_DURATION_MS = 150;

	const double kP = 0.5;
	const int max_speed = loadSpeed;
	const int min_speed = 50;

	if(mode != BallMode::ALL){
		if (mode == BallMode::EMPTY) {
			loadercolor.set_led_pwm(75);
		} else {
			loadercolor.set_led_pwm(100);
		}
	}	

	set_rollers(INTAKE);

	// --- Phase 1: PID drive in, detect color early ---
	bool rejected = false;
	uint32_t t0 = pros::millis();

	set_piston(loader_p, true);


	chassis.pid_drive_set(10_in, loadSpeed, true);  // overshoot — we exit early via sensor

	while (front_distance.get_distance() > loader_target_mm && (pros::millis() - t0) < 1500) {
		int prox = loadercolor.get_proximity();
		if (prox > PROX_THRESHOLD) {
			double hue = loadercolor.get_hue();
			bool isBlue = (hue > 180 && hue < 270);
			bool isRed  = (hue < 30 || hue > 330);

			if (mode == BallMode::BLUE_ONLY && isRed)  { rejected = true; break; }
			if (mode == BallMode::RED_ONLY  && isBlue)  { rejected = true; break; }
		}
		pros::delay(10);
	}

	// kill the PID so it doesn't keep driving
	chassis.drive_set(0,0);

	if (rejected) {
		set_rollers(STOP);
		set_piston(loader_p, false);
		chassis.drive_set(-127, -127);
		pros::delay(200);
		chassis.drive_set(0, 0);
		loadercolor.set_led_pwm(0);
		return;
	}

	// --- Phase 2: Stay seated, keep checking ---
	chassis.drive_set(35, 35);

	uint32_t tStart = pros::millis();
	uint32_t lastBallSeen = 0;        // don't seed with current time
	bool unjammed = false;
	bool seenAtLeastOne = false;

	while ((int)(pros::millis() - tStart) < loadtime_ms) {
		int elapsed = (int)(pros::millis() - tStart);

		if (!unjammed && elapsed >= UNJAM_TIME_MS) {
			set_rollers(OUTTAKE);
			pros::delay(UNJAM_DURATION_MS);
			set_rollers(INTAKE);
			unjammed = true;
			continue;
		}

		double hue = loadercolor.get_hue();
		int prox = loadercolor.get_proximity();   // actually read prox in phase 2

		bool isBlue = (hue > 180 && hue < 270);
		bool isRed  = (hue < 30 || hue > 330);
		bool ballPresent = (isBlue || isRed) && (prox > 5);
		
		// debug — remove later
		pros::screen::print(pros::E_TEXT_SMALL, 3, "h:%d p:%d b:%d s:%d", (int)hue, prox, (int)ballPresent, (int)seenAtLeastOne);
		
		if (ballPresent) {
			lastBallSeen = pros::millis();
			seenAtLeastOne = true;
		}

		if (mode == BallMode::BLUE_ONLY && ballPresent && isRed)  { rejected = true; break; }
		if (mode == BallMode::RED_ONLY  && ballPresent && isBlue)  { rejected = true; break; }
		if (mode == BallMode::EMPTY && seenAtLeastOne) {
			if ((pros::millis() - lastBallSeen) > EMPTY_TIMEOUT_MS) break;
		}

		pros::delay(10);
	}

	chassis.drive_set(0, 0);

	set_rollers(STOP);

	if (rejected) {
		set_piston(loader_p, false);
		chassis.drive_set(-127, -127);
		pros::delay(200);
		chassis.drive_set(0, 0);
	} else {
		pros::delay(extrawait);
		chassis.drive_set(0, 0);
		chassis.pid_drive_set(-2,110,false);
		chassis.pid_wait_quick_chain();
	}
}

void driveTowardsLoader3(int target_mm, pros::Distance& sensor, bool front_facing) {
	const int tolerance = 3;
	const int settle_count = 5;
	const int max_direction_changes = 4;
	const double lookahead_ms = 40.0;
	const double velocity_filter = 0.15;
	const double brake_zone_ms = 60.0; // if predicted to arrive within this, hard brake

	ez::PID sensorPID{0.15, 0.001, 2.0, 0, "loader"};
	sensorPID.target_set(target_mm);

	int dir = front_facing ? 1 : -1;
	int count = 0;
	int direction_changes = 0;
	int last_sign = 0;

	int prev_distance = sensor.get_distance();
	double velocity = 0.0;

	while (count < settle_count && direction_changes <= max_direction_changes) {
		int raw_distance = sensor.get_distance();

		double raw_velocity = (raw_distance - prev_distance) / 10.0;
		velocity = velocity_filter * raw_velocity + (1.0 - velocity_filter) * velocity;
		prev_distance = raw_distance;

		double dynamic_lookahead = lookahead_ms * fmin(fabs(velocity) / 1.0, 1.0);
		double predicted_distance = raw_distance + velocity * dynamic_lookahead;

		int raw_error = raw_distance - target_mm;

		// check if velocity is carrying us past the target
		double predicted_brake = raw_distance + velocity * brake_zone_ms;
		bool will_cross = (raw_error > 0 && predicted_brake < target_mm) ||
		                  (raw_error < 0 && predicted_brake > target_mm);

		if (abs(raw_error) < tolerance) {
			chassis.drive_set(0, 0);
			count++;
		} else if (will_cross && abs(raw_error) < 80) {
			// close to target and about to cross — hard brake to kill momentum
			int brake_sign = (velocity > 0) ? -1 : 1;
			int brake_power = fmin(abs(velocity) * 30, 60);
			chassis.drive_set(brake_power * brake_sign * dir, brake_power * brake_sign * dir);
			count = 0;
		} else {
			count = 0;

			sensorPID.compute(predicted_distance);
			int error = predicted_distance - target_mm;
			int current_sign = (error > 0) ? 1 : -1;

			if (last_sign != 0 && current_sign != last_sign)
				direction_changes++;
			last_sign = current_sign;

			if (direction_changes > max_direction_changes)
				break;

			int speed = abs((int)sensorPID.output);
			if (speed > 90) speed = 90;
			if (speed < 15) speed = 15;

			int drive_speed = speed * current_sign * dir;
			chassis.drive_set(drive_speed, drive_speed);
		}
		pros::delay(10);
	}

	chassis.drive_set(0, 0);
}

void driveTowardsLoader2(int target_mm, pros::Distance& sensor, bool front_facing) {
	const int tolerance = 3;
	const int settle_count = 5;
	const int max_direction_changes = 2;

	ez::PID sensorPID{0.15, 0.001, 1.5, 0, "loader"};
	sensorPID.target_set(target_mm);

	int dir = front_facing ? 1 : -1;
	int count = 0;
	int direction_changes = 0;
	int last_sign = 0;

	while (count < settle_count && direction_changes <= max_direction_changes) {
		int d = sensor.get_distance();
		sensorPID.compute(d);

		int error = d - target_mm;

		if (abs(error) < tolerance) {
			chassis.drive_set(0, 0);
			count++;
		} else {
			count = 0;

			// direction based on actual error, not PID output
			int current_sign = (error > 0) ? 1 : -1;

			if (last_sign != 0 && current_sign != last_sign)
				direction_changes++;
			last_sign = current_sign;

			if (direction_changes > max_direction_changes)
				break;

			int speed = abs((int)sensorPID.output);
			if (speed > 80) speed = 80;
			if (speed < 15) speed = 15;

			int drive_speed = speed * current_sign * dir;
			chassis.drive_set(drive_speed, drive_speed);
		}
		pros::delay(10);
	}

	chassis.drive_set(0, 0);
}



void driveTowardsLoader(int target_mm, pros::Distance& sensor, bool front_facing, bool correct_overshoot,int slow_zone) {
	const int tolerance = 4;
	const int settle_count = 5;
	const int max_direction_changes = correct_overshoot ? 2 : 0;
	// const int slow_zone = 150;

	int dir = front_facing ? 1 : -1;

	// Phase 1: use chassis PID to cover most of the distance (stays straight)
	int d = sensor.get_distance();
	if (abs(d - target_mm) > slow_zone) {
		double rough_inches = (abs(d - target_mm) - slow_zone) / 25.4;
		int drive_sign = (d > target_mm) ? 1 : -1;
		chassis.pid_drive_set(rough_inches * drive_sign * dir, 80, true);
		chassis.pid_wait_quick();
	}

	// Phase 2: tiny sensor-based corrections with drive_set
	int count = 0;
	int direction_changes = 0;
	int last_sign = 0;

	while (count < settle_count && direction_changes <= max_direction_changes) {
		d = sensor.get_distance();
		int error = d - target_mm;

		if (abs(error) < tolerance) {
			chassis.drive_set(0, 0);
			count++;
		} else {
			count = 0;
			int current_sign = (error > 0) ? 1 : -1;

			if (last_sign != 0 && current_sign != last_sign)
				direction_changes++;
			last_sign = current_sign;

			if (direction_changes > max_direction_changes)
				break;

			int speed = 20;
			chassis.drive_set(speed * current_sign * dir, speed * current_sign * dir);
		}
		pros::delay(10);
	}

	chassis.drive_set(0, 0);
}


/**
 * Aligns the robot's back to the goal using distance + inertial sensor.
 *
 * @param use_left       true = left distance sensor, false = right
 * @param target_heading 0 or 180 depending on orientation
 */
// Returns shortest angle error from current to target, handles all wrapping
double angleError(double target, double current) {
    double error = fmod(target - current, 360.0);
    if (error > 180) error -= 360;
    if (error < -180) error += 360;
    return error;
}

void alignToGoal(bool use_left, double target_heading) {
    const int TARGET_DIST = 455;
    const int DIST_TOLERANCE = 4;
    const double HEADING_TOLERANCE = 5;

    // Wider tolerances for early exit
    const int EARLY_DIST_TOLERANCE = 7;
    const double EARLY_HEADING_TOLERANCE = 5;

    const int align_drive_speed = 127;
    const int align_turn_speed = 127;
    const int BUMP_TIME = 200;
    const int MAX_ATTEMPTS = 10;

    auto getError = [&]() {
        double err = target_heading - imu.get_heading();
        if (err > 180) err -= 360;
        if (err < -180) err += 360;
        return err;
    };

    // EARLY EXIT: already close enough, skip alignment
    int early_dist = use_left ? left_distance.get() : right_distance.get();
    double early_heading_err = getError();
    if (abs(early_dist - TARGET_DIST) <= EARLY_DIST_TOLERANCE && fabs(early_heading_err) <= EARLY_HEADING_TOLERANCE) {
        pros::screen::print(pros::E_TEXT_SMALL, 4, "pre aligned: early exit d:%d h:%.1f", early_dist, early_heading_err);
        return;
    }

    // STEP 1: If heading is roughly straight but shifted, one turn + drive back
    double heading_error = getError();

    if (fabs(heading_error) <= HEADING_TOLERANCE + 2) {
        int current_dist = use_left ? left_distance.get() : right_distance.get();
        int error = current_dist - TARGET_DIST;

        if (abs(error) > DIST_TOLERANCE) {
            int shift_turn_time = std::clamp(abs(error) * 8, 120, 300);

            pros::screen::print(pros::E_TEXT_SMALL, 4, "s1 dist:%d err:%d left:%d tgt:%.0f",
                                current_dist, error, (int)use_left, target_heading);

            bool turn_right;

            if (target_heading == 0) { //manually tune directions
                if ((use_left && error > 0) || (!use_left && error < 0))
                    turn_right = true;
                else
                    turn_right = false;
            } else {
                if ((use_left && error > 0) || (!use_left && error < 0))
                    turn_right = true;
                else
                    turn_right = false;
            }

            if (turn_right) {
                chassis.drive_set(align_turn_speed, -align_turn_speed);
            } else {
                chassis.drive_set(-align_turn_speed, align_turn_speed);
            }
            pros::delay(shift_turn_time);
            chassis.drive_set(0, 0);

            chassis.drive_set(-align_drive_speed, -align_drive_speed);
            pros::delay(BUMP_TIME);
            chassis.drive_set(0, 0);
        }
    }

    // STEP 2: Fix heading with bump turns
    chassis.drive_set(-align_drive_speed, -align_drive_speed);
    pros::delay(BUMP_TIME);
    chassis.drive_set(0, 0);

    int attempts = 0;

    while (attempts < MAX_ATTEMPTS) {
        double err = getError();

        if (fabs(err) <= HEADING_TOLERANCE) break;

        attempts++;
        int turn_time = std::clamp((int)(fabs(err) * 5), 100, 150);

        pros::screen::print(pros::E_TEXT_SMALL, 5, "s2 head:%.1f err:%.1f tt:%d", imu.get_heading(), err, turn_time);

        if (err > 0) {
            chassis.drive_set(align_turn_speed, -align_turn_speed);
        } else {
            chassis.drive_set(-align_turn_speed, align_turn_speed);
        }
        pros::delay(turn_time);
        chassis.drive_set(0, 0);

        chassis.drive_set(-align_drive_speed, -align_drive_speed);
        pros::delay(BUMP_TIME);
        chassis.drive_set(0, 0);
    }

    chassis.drive_set(0, 0);
}