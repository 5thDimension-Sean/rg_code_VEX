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
void drive_until_distance(
  int target_mm,
  DriveDir direction,
  DistSensor sensorChoice,
  int speed
) {
  // Pick sensor
  pros::Distance& sensor =
    (sensorChoice == SENSOR_FRONT) ? front_distance : rear_distance;

  // Determine drive direction
  int dir = (direction == DRIVE_FWD) ? 1 : -1;

  // Start driving
  chassis.drive_set(dir * speed, dir * speed);

  int stable = 0;
  uint32_t t0 = pros::millis();

  while (true) {
    int d = sensor.get_distance(); // mm

    bool conditionMet =
      (direction == DRIVE_FWD) ? (d <= target_mm) : (d >= target_mm);

    if (conditionMet) stable++;
    else stable = 0;

    // Stop after multiple stable reads or timeout
    if (stable >= 3) break;
    if (pros::millis() - t0 > 2500) break;

    pros::delay(20); // distance sensor update friendly
  }

  // Stop + settle
  chassis.drive_set(0, 0);
}


//drive into match loader
void loaderdrive(int loadSpeed, int loadtime) {
	// --- Drive into match loader (sensor gate + encoder finish) ---
  const int loader_target_mm = 160;   // adjust to the distance you want when "in" the loader
  const int loader_gate_mm   = 320;   // when to start the slow finish
  const double loader_lead_in = 0.6;  // small lead for roll-in (tune 0.3–1.2)

  // Phase 1: push in using loadSpeed until we're near the loader
  chassis.drive_set(loadSpeed, loadSpeed);
  uint32_t t0 = pros::millis();
  while (front_distance.get_distance() > loader_gate_mm && (pros::millis() - t0) < 1500) {
    pros::delay(20);
  }
  chassis.drive_set(0, 0);
  pros::delay(60);

  // Phase 2: finish slowly using encoders (more accurate than sensor timing)
  int d2 = front_distance.get_distance();
  double remaining2_in = (d2 - loader_target_mm) / 25.4;
  remaining2_in -= loader_lead_in;

  // clamp for safety
  if (remaining2_in < 0) remaining2_in = 0;
  if (remaining2_in > 10) remaining2_in = 10;

  set_drive(remaining2_in, loadSpeed, false, false);
  wait();

  // optional: keep a gentle push to stay seated in the loader
  chassis.drive_set(8, 8);
  wait(loadtime);
  chassis.drive_set(0, 0);
}


// ---------- Your loaderdrive with filtering ----------
void loaderdrive(int loadSpeed, int loadtime_ms, BallMode mode) {
  // --- Drive into match loader (sensor gate + encoder finish) ---
  const int loader_target_mm = 160;   // distance when "in" the loader

   // turn optical light ON
  loadercolor.set_led_pwm(100);

  // Phase 1: push in using loadSpeed until we're near the loader
  chassis.drive_set(loadSpeed, loadSpeed);
  uint32_t t0 = pros::millis();
  while (front_distance.get_distance() > loader_target_mm && (pros::millis() - t0) < 1500) {
    pros::delay(20);
  }

  // Phase 3: stay seated + hue check
  chassis.drive_set(20, 20);

  uint32_t tStart = pros::millis();
  while ((int)(pros::millis() - tStart) < loadtime_ms) {
    double hue = loadercolor.get_hue();
    int prox = loadercolor.get_proximity();

	bool isBlue = (hue > 180 && hue < 270);
	bool isRed  = (hue < 30 || hue > 330);

	if (mode == BallMode::BLUE_ONLY && isRed) break;
	if (mode == BallMode::RED_ONLY  && isBlue) break;
    
    pros::delay(2);
  }

  set_piston(piston_loader,false);

  chassis.drive_set(0, 0);

  // turn optical light OFF
  loadercolor.set_led_pwm(0);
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