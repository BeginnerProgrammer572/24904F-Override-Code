#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(20.0, 0.0, 100.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

///
// Drive Example
///
void drive_example() {
  // The first parameter is target inches
  // The second parameter is max speed the robot will drive at
  // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
  // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Turn Example
///
void turn_example() {
  // The first parameter is the target in degrees
  // The second parameter is max speed the robot will drive at

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Combining Turn + Drive
///
void drive_and_turn() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Wait Until and Changing Max Speed
///
void wait_until_change_speed() {
  // pid_wait_until will wait until the robot gets to a desired position

  // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
  // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
  // The second parameter is the target in degrees
  // The third parameter is the speed of the moving side of the drive
  // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

  chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
  chassis.pid_wait();
}

///
// Motion Chaining
///
void motion_chaining() {
  // Motion chaining is where motions all try to blend together instead of individual movements.
  // This works by exiting while the robot is still moving a little bit.
  // To use this, replace pid_wait with pid_wait_quick_chain.
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  // Your final motion should still be a normal pid_wait
  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Auto that tests everything
///
void combining_movements() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Interference example
///
void tug(int attempts) {
  for (int i = 0; i < attempts - 1; i++) {
    // Attempt to drive backward
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    // If failsafed...
    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    // If the robot successfully drove back, return
    else {
      return;
    }
  }
}

// If there is no interference, the robot will drive forward and turn 90 degrees.
// If interfered, the robot will drive forward and then attempt to drive backward.
void interfered_example() {
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  if (chassis.interfered) {
    tug(3);
    return;
  }

  chassis.pid_turn_set(90_deg, TURN_SPEED);
  chassis.pid_wait();
}

///
// Odom Drive PID
///
void odom_drive_example() {
  // This works the same as pid_drive_set, but it uses odom instead!
  // You can replace pid_drive_set with pid_odom_set and your robot will
  // have better error correction.

  chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  // Drive to 0, 0 backwards
  chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit Wait Until
///
void odom_pure_pursuit_wait_until_example() {
  chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
  // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
  chassis.pid_wait();
  // Intake.move(0);  // Turn the intake off
}

///
// Odom Boomerang
///
void odom_boomerang_example() {
  chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Odom Boomerang Injected Pure Pursuit
///
void odom_boomerang_injected_pure_pursuit_example() {
  chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
                        {{12_in, 24_in}, fwd, DRIVE_SPEED},
                        {{24_in, 24_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

  chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
                       true);
  chassis.pid_wait();
}

///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  // Number of times to test
  int iterations = 10;

  // Our final offsets
  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  // Reset all trackers if they exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    // Reset pid targets and get ready for running an auton
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

    // Turn to target at half power
    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    // Calculate delta in angle
    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    // Calculate delta in sensor values that exist
    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    // Calculate the radius that the robot traveled
    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  // Average all offsets
  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  // Set new offsets to trackers that exist
  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}

// . . .
// Make your own autonomous functions here!

// ---------- Start mode ----------
const bool START_AT_GOAL = false;  // true = begin at the goal scoring the preload,
                                   // false = full routine from the toggle

// ---------- Tuning values ----------
// Start (toggle start)
const double PIN_OFF_WALL_IN = 3;
const double RETURN_TO_TOGGLE_IN = 2;
const double TOGGLE_OUT_IN = 4;
const double TOGGLE_BACK_IN = 7;
const double SCORE_FWD_IN = 6;
const double SCORE_BACK_IN = 15;
const int    TOGGLE_COUNT = 2; //toggles before scoring, same for red and blue.

// Preload score
const double GOAL_START_FWD_IN = 1;    // forward drive before anything else when starting at the goal
const double LIFT_UP_TOL = 60;         // how close to "fully up" before lowering
const int    LIFT_UP_TIMEOUT_MS = 600; // max wait before lowering anyway
const double SCOOT_IN = 2.5;
const double CLEAR_GOAL_IN = 17;
const double GOAL_HEADING_DEG = -90;   // heading at the goal

// Second pin
const double PIN2_TURN_DEG_CLOSESIDEAAUTON = -134;  // CloseSideAuton and SkillsAuton
const double PIN2_TURN_DEG = -133.5;                  // Pin3Auton
const double PIN2_REVERSE_IN = 26.5;
const double PIN2_SLOW_LAST_IN = 9;
const int    PIN2_SLOW_SPEED = 15;
const int    PIN2_SETTLE_MS = 5;
const double PIN2_RETURN_EXTRA_IN = 0;
const double PIN2_SCORE_LIFT = 900;
const double PIN2_LIFT_START_BEFORE_END_IN = 6;
const double PIN2_BACK_EXTRA_IN = 2;
const double PIN2_SCOOT_IN = 3;
const double PIN2_CLEAR_IN = 11;
const double PIN2_END_BACK1_IN = 11;

// Skills Park
const int    SKILLS_DRIVE_SPEED = 110;
const int    SKILLS_TURN_SPEED = 90;
const double SKILLS_FWD_IN = 8;
const double SKILLS_LEFT_TURN_DEG = 90;
const double SKILLS_REVERSE_IN = 12;

// Pin3Auton: scoring the 2nd pin (new route)
const double P3_PIN2_REVERSE1_IN = 11.5;      // reverse right after the claw closes (3rd pin: reverse the same distance)
const int    P3_PIN2_CLOSE_DELAY_MS = 12;     // wait before the turn
const double P3_PIN2_RIGHT_TURN_DEG = 132;    // right turn while the lift rises
const double P3_PIN2_REVERSE2_IN = 28;        // reverse into the goal
const double P3_PIN2_SCOOT_IN = 2.5;          // forward, away from goal
const int    P3_PIN2_RELEASE_DELAY_MS = 20;   // extra wait after the lift is down, before the claw opens

// Pin3Auton: 3rd pin pickup
const double P3_PIN3_FWD_IN = 18.25;             // forward after releasing
const double P3_PIN3_LEFT_TURN_DEG = -45.25;     // left turn into the 3rd pin
const double P3_PIN3_REV1_IN = 27.25;          // drive into the 3rd pin

// Pin3Auton: scoring the 3rd pin (its own values, not shared with the 2nd pin)
const double P3_PIN3_SCORE_RIGHT_TURN_DEG = 135;  // right turn after driving with the 3rd pin
const double P3_PIN3_SCORE_REVERSE_IN = 24;       // reverse into the goal
const double P3_PIN3_SCORE_SCOOT_IN = 2;          // forward, away from goal
const int    P3_PIN3_SCORE_DELAY_MS = 40;         // wait after lowering the lift, before the claw opens
const double P3_PIN3_EXIT_REVERSE_IN = 20;        // reverse after scoring
const double P3_PIN3_EXIT_RIGHT_TURN_DEG = 90;    // right turn while the lift lowers

// FrontToggleAuton: start facing forward, front side toggle, preload, then pins
const int    FT_DRIVE_SPEED = 110;
const int    FT_TURN_SPEED = 90;
const double FT_REV1_IN = 4;            // reverse while the lift raises small
const double FT_FWD1_IN = 6;            // forward while the lift goes to floor
const int    FT_WAIT1_MS = 20;
const double FT_REV2_IN = 6;            // reverse
const double FT_REV3_IN = 5;            // reverse, chained into the right turn
const double FT_RIGHT1_DEG = 90;
const double FT_REV4_IN = 11.5;           // reverse
const int    FT_WAIT2_MS = 20;          // after lowering the claw, before it opens
const double FT_FWD2_IN = 12.5;           // forward, chained into the left turn
const double FT_LEFT1_DEG = 46;
const double FT_REV5_IN = 10;           // reverse into the pin
const double FT_REV6_IN = 4;            // reverse, chained into the right turn
const double FT_RIGHT2_DEG = 135;
const double FT_REV7_IN = 12;           // reverse into the goal
const double FT_FWD3_IN = 12;           // forward, chained into the left turn
const double FT_LEFT2_DEG = 45;
const double FT_REV8_IN = 4;            // reverse, chained into the right turn
const double FT_RIGHT3_DEG = 135;
const double FT_REV9_IN = 12;           // reverse into the goal
const double FT_FWD4_IN = 12;           // forward, then turn left 90
const double FT_LEFT3_DEG = 90;

// ===== Sections 1-4 (shared by every auton): toggle, score the preload, grab the 2nd pin =====
// pin2_turn_deg is the heading turned to before grabbing the 2nd pin.
// Ends with the claw closed on the 2nd pin.
static void ToggleScorePreloadGrabPin2(double pin2_turn_deg) {
  if (START_AT_GOAL) {
    // ===== START: robot backed into the goal, aligned, pin in the claw, lift at rest =====
    chassis.drive_angle_set(GOAL_HEADING_DEG * 1_deg);   // heading at the goal is -90
    lift_set(LIFT_UP_SMALL);                             // lift up, as it is after the back-in
    claw_vert.set(VERT_OUT);                             // vert out, as it is after the approach
    chassis.pid_drive_set(GOAL_START_FWD_IN * 1_in, 85, true);   // forward 1 in before anything else
    chassis.pid_wait();
  } else {
    // ===== 1. Pull the pin off the wall, raise the lift, return to the toggle =====
    chassis.pid_drive_set(PIN_OFF_WALL_IN * 1_in, 85, true);
    chassis.pid_wait();
    lift_set(LIFT_UP_SMALL);
    lift_wait(300, 800);
    chassis.pid_drive_set(-RETURN_TO_TOGGLE_IN * 1_in, 85, true);
    chassis.pid_wait();

    // ===== 2. Toggles (twice, red or blue) =====
    for (int i = 0; i < TOGGLE_COUNT; i++) {
      chassis.pid_drive_set(TOGGLE_OUT_IN * 1_in, 80, true);
      chassis.pid_wait();
      chassis.pid_drive_set(-TOGGLE_BACK_IN * 1_in, 110, false);
      chassis.pid_wait();
    }

    // ===== 3a. Approach the goal =====
    claw_vert.set(VERT_OUT);
    chassis.pid_drive_set(SCORE_FWD_IN * 1_in, 95, true);
    chassis.pid_wait_quick_chain();
    chassis.pid_swing_set(ez::RIGHT_SWING, -90_deg, 90);
    chassis.pid_wait();
    chassis.pid_drive_set(-SCORE_BACK_IN * 1_in, 95, true);
    chassis.pid_wait();
  }

  // ===== 3b. Score the preload =====
  lift_wait(LIFT_UP_TOL, LIFT_UP_TIMEOUT_MS);   // lift (nearly) fully up
  lift_set(LIFT_FLOOR);                         // lift goes down while scooting forward
  chassis.pid_drive_set(SCOOT_IN * 1_in, 85, true);
  chassis.pid_wait();
  claw.set(CLAW_OPEN);
  pros::delay(30);
  chassis.pid_drive_set(CLEAR_GOAL_IN * 1_in, 85, true);
  chassis.pid_wait();
  lift_set(LIFT_FLOOR);
  lift_wait(40);

  // ===== 4. Grab the second pin =====
  chassis.pid_turn_set(pin2_turn_deg * 1_deg, 90);   // left toward the pin
  chassis.pid_wait();
  chassis.pid_drive_set(-PIN2_REVERSE_IN * 1_in, 110, true);
  chassis.pid_wait_until(-(PIN2_REVERSE_IN - PIN2_SLOW_LAST_IN) * 1_in);
  chassis.pid_speed_max_set(PIN2_SLOW_SPEED);   // very slow for the last stretch into the pin
  chassis.pid_wait();
  claw.set(CLAW_CLOSED);
  pros::delay(150);                         // let the claw close
}

static void CloseSideRoutine(bool skills_ending = false) {
  ToggleScorePreloadGrabPin2(PIN2_TURN_DEG_CLOSESIDEAAUTON);
  lift_set(LIFT_PICKUP_CLEAR);              // up a bit so the pin doesn't drag
  pros::delay(PIN2_SETTLE_MS);              // let the pin adjust

  // ===== 5. Score the second pin: retrace the trip back into the goal =====
  const double pin2_fwd_in = PIN2_REVERSE_IN + PIN2_RETURN_EXTRA_IN;
  chassis.pid_drive_set(pin2_fwd_in * 1_in, 110, true);
  chassis.pid_wait_until((pin2_fwd_in - PIN2_LIFT_START_BEFORE_END_IN) * 1_in);
  lift_set(PIN2_SCORE_LIFT);                // start raising near the end of the forward drive
  chassis.pid_wait();
  chassis.pid_turn_set(GOAL_HEADING_DEG * 1_deg, 90);                // undo the left turn
  chassis.pid_wait();
  chassis.pid_drive_set(-(CLEAR_GOAL_IN + SCOOT_IN + PIN2_BACK_EXTRA_IN) * 1_in, 95, true);
  chassis.pid_wait();
  chassis.pid_drive_set(PIN2_SCOOT_IN * 1_in, 85, true);             // forward before lowering
  chassis.pid_wait();
  lift_set(LIFT_FLOOR);                     // lower to the floor
  lift_wait(40, 800);
  pros::delay(5);
  claw.set(CLAW_OPEN);                      // release the pin
  lift_set(LIFT_UP_SMALL);                  // raise back up
  chassis.pid_drive_set(PIN2_CLEAR_IN * 1_in, 110, true);
  chassis.pid_wait();
  lift_set(LIFT_FLOOR);                     // lift back to rest after driving away

  // ===== Skills ending (replaces sections 6-7): forward, left 90, reverse to park =====
  if (skills_ending) {
    chassis.pid_drive_set(SKILLS_FWD_IN * 1_in, SKILLS_DRIVE_SPEED, true);
    chassis.pid_wait();
    chassis.pid_turn_set((GOAL_HEADING_DEG - SKILLS_LEFT_TURN_DEG) * 1_deg, SKILLS_TURN_SPEED);   // left 90 = -180 absolute
    chassis.pid_wait();
    chassis.pid_drive_set(-SKILLS_REVERSE_IN * 1_in, SKILLS_DRIVE_SPEED, true);
    chassis.pid_wait();
    return;
  }

  // ===== 6. Finish =====
  chassis.pid_turn_set(-45_deg, 90);        // right 45
  chassis.pid_wait();
  chassis.pid_drive_set(-PIN2_END_BACK1_IN * 1_in, 110, true);
  chassis.pid_wait();
  lift_set(LIFT_FLOOR);                     // lift at rest before the swing turn
  chassis.pid_swing_set(ez::LEFT_SWING, -90_deg, 90);   // left 45 in a swing turn
  chassis.pid_wait();
}

// ===== Pin3Auton section A: score the 2nd pin, pick up the 3rd pin, score the 3rd pin =====
// Starts with the claw closed on the 2nd pin, facing PIN2_TURN_DEG.
static void Pin3ScorePin2() {
  // Score the 2nd pin
  lift_set(LIFT_UP_MID);                                            // lift rises while reversing and turning right
  pros::delay(5);
  chassis.pid_drive_set(-P3_PIN2_REVERSE1_IN * 1_in, 110, true);    // reverse right after the claw closes
  chassis.pid_wait();
  pros::delay(P3_PIN2_CLOSE_DELAY_MS);
  chassis.pid_turn_set((PIN2_TURN_DEG + P3_PIN2_RIGHT_TURN_DEG) * 1_deg, 90);
  chassis.pid_wait();
  chassis.pid_drive_set(-P3_PIN2_REVERSE2_IN * 1_in, 95, true);     // reverse into the goal
  chassis.pid_wait();
  chassis.pid_drive_set(P3_PIN2_SCOOT_IN * 1_in, 110, true);        // away from goal
  lift_set(LIFT_FLOOR);
  lift_wait(40, 800);                                               // wait until the lift is down (800 ms max)
  pros::delay(P3_PIN2_RELEASE_DELAY_MS);
  claw.set(CLAW_OPEN);                                              // release the pin

  // Pin 3 pickup
  chassis.pid_drive_set(P3_PIN3_FWD_IN * 1_in, 110, true);          // forward, lift lowers halfway through
  chassis.pid_wait_until((P3_PIN3_FWD_IN / 2) * 1_in);
  lift_set(LIFT_FLOOR);
  chassis.pid_wait();
  pros::delay(30);
  chassis.pid_turn_set(P3_PIN3_LEFT_TURN_DEG * 1_deg, 90);          // left turn into the 3rd pin
  chassis.pid_wait();
  chassis.pid_drive_set(-P3_PIN3_REV1_IN * 1_in, 110, true);        // drive into the 3rd pin
  chassis.pid_wait();
  claw.set(CLAW_CLOSED);                                            // grab the 3rd pin
  pros::delay(5);

  // Score the 3rd pin
  lift_set(LIFT_UP_MID);
  pros::delay(5);
  chassis.pid_drive_set(-P3_PIN2_REVERSE1_IN * 1_in, 110, true);    // reverse, same distance as pin 2
  chassis.pid_wait();
  pros::delay(P3_PIN2_CLOSE_DELAY_MS);
  chassis.pid_turn_set((P3_PIN3_LEFT_TURN_DEG + P3_PIN3_SCORE_RIGHT_TURN_DEG) * 1_deg, 90);   // right 135
  chassis.pid_wait();

  chassis.pid_drive_set(-P3_PIN3_SCORE_REVERSE_IN * 1_in, 50, true);   // reverse into the goal
  chassis.pid_wait();
  chassis.pid_drive_set(P3_PIN3_SCORE_SCOOT_IN * 1_in, 110, true);     // forward away from goal
  lift_set(LIFT_FLOOR);
  lift_wait(40, 800);
  pros::delay(P3_PIN3_SCORE_DELAY_MS);
  claw.set(CLAW_OPEN);                                              // release the 3rd pin

  // Exit: reverse, then turn right 90 while the lift lowers
  lift_set(LIFT_FLOOR);
  chassis.pid_wait();

}

// ===== Pin3Auton section B: pick up the 3rd pin (not used, moved into section A) =====
static void Pin3PickUp() {
}

// ===== Pin3Auton section C: score the 3rd pin (not used, moved into section A) =====
static void Pin3Score() {
}

// ===== FrontToggleAuton: drive, then chain straight into a turn to an absolute heading =====
static void DriveThenTurn(double drive_in, double heading_deg) {
  chassis.pid_drive_set(drive_in * 1_in, FT_DRIVE_SPEED, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(heading_deg * 1_deg, FT_TURN_SPEED);
  chassis.pid_wait();
}

void FrontToggleAuton() {
  double h = 0;                                   // running heading in degrees, robot starts facing forward

  // ===== Toggle and score the preload =====
  lift_set(LIFT_UP_SMALL);                        // lift raises while reversing
  chassis.pid_drive_set(-FT_REV1_IN * 1_in, FT_DRIVE_SPEED, true);
  chassis.pid_wait();
  lift_set(LIFT_FLOOR);                           // lift lowers while driving forward
  chassis.pid_drive_set(FT_FWD1_IN * 1_in, FT_DRIVE_SPEED, true);
  chassis.pid_wait();
  pros::delay(FT_WAIT1_MS);
  chassis.pid_drive_set(-FT_REV2_IN * 1_in, FT_DRIVE_SPEED, true);   // reverse
  chassis.pid_wait();
  h += FT_RIGHT1_DEG;                             // turn right 90
  DriveThenTurn(-FT_REV3_IN, h);                  // reverse 5, chained into the turn
  chassis.pid_drive_set(-FT_REV4_IN * 1_in, FT_DRIVE_SPEED, true);   // reverse
  chassis.pid_wait();
  claw_vert.set(VERT_OUT);                        // lower the claw
  pros::delay(FT_WAIT2_MS);
  claw.set(CLAW_OPEN);                            // release the preload

  // ===== Pin 2 =====
  h -= FT_LEFT1_DEG;                              // turn left 46
  DriveThenTurn(FT_FWD2_IN, h);                   // forward, chained into the turn
  chassis.pid_drive_set(-FT_REV5_IN * 1_in, FT_DRIVE_SPEED, true);
  chassis.pid_wait();
  claw.set(CLAW_CLOSED);                          // grab the pin
  lift_set(LIFT_UP_SMALL);
  h += FT_RIGHT2_DEG;                             // turn right 135
  DriveThenTurn(-FT_REV6_IN, h);                  // reverse 4, chained into the turn
  chassis.pid_drive_set(-FT_REV7_IN * 1_in, FT_DRIVE_SPEED, true);
  chassis.pid_wait();
  lift_set(LIFT_FLOOR);
  claw.set(CLAW_OPEN);                            // release the pin

  // ===== Pin 3 =====
  //h -= FT_LEFT2_DEG;                              // turn left 45
  //DriveThenTurn(FT_FWD3_IN, h);                   // forward, chained into the turn
  //claw.set(CLAW_CLOSED);                          // grab the pin
  //lift_set(LIFT_UP_MID);
  //h += FT_RIGHT3_DEG;                             // turn right 135
  //DriveThenTurn(-FT_REV8_IN, h);                  // reverse 4, chained into the turn
  //chassis.pid_drive_set(-FT_REV9_IN * 1_in, FT_DRIVE_SPEED, true);
  //chassis.pid_wait();
  //lift_set(LIFT_UP_SMALL);
  //claw.set(CLAW_OPEN);                            // release the pin
  //chassis.pid_drive_set(FT_FWD4_IN * 1_in, FT_DRIVE_SPEED, true);
  //chassis.pid_wait();
  //h -= FT_LEFT3_DEG;                              // turn left 90
  //chassis.pid_turn_set(h * 1_deg, FT_TURN_SPEED);
  //chassis.pid_wait();
}

void CloseSideAuton()  { CloseSideRoutine(); }   // close quadrant, toggles twice
void SkillsAuton()     { CloseSideRoutine(true); }  //28 point skills auton
void Pin3Auton() {                               // toggle, preload, 2nd pin (new route), 3rd pin
  ToggleScorePreloadGrabPin2(PIN2_TURN_DEG);
  Pin3ScorePin2();
  Pin3PickUp();
  Pin3Score();
}
