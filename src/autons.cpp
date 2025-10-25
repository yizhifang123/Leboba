#include "main.h"
#include "pros/rtos.hpp"
#include "subsystems.hpp"

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(20.0, 0.0, 100.0);
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);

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

  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);
  chassis.odom_boomerang_distance_set(16_in);
  chassis.odom_boomerang_dlead_set(0.625);

  chassis.pid_angle_behavior_set(ez::shortest);
}

///
// Drive Example
///
void drive_example() {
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
  chassis.pid_drive_set(24_in, 30, true);
  chassis.pid_wait_until(6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

  chassis.pid_drive_set(-24_in, 30, true);
  chassis.pid_wait_until(-6_in);
  chassis.pid_speed_max_set(DRIVE_SPEED);
  chassis.pid_wait();
}

///
// Swing Example
///
void swing_example() {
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
  chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_turn_set(45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(-45_deg, TURN_SPEED);
  chassis.pid_wait_quick_chain();

  chassis.pid_turn_set(0_deg, TURN_SPEED);
  chassis.pid_wait();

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
    printf("i - %i", i);
    chassis.pid_drive_set(-12_in, 127);
    chassis.pid_wait();

    if (chassis.interfered) {
      chassis.drive_sensor_reset();
      chassis.pid_drive_set(-2_in, 20);
      pros::delay(1000);
    }
    else {
      return;
    }
  }
}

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
  chassis.pid_odom_set(18_in, DRIVE_SPEED, true);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();

  chassis.pid_odom_set(-12_in, DRIVE_SPEED);
  chassis.pid_wait();
}

void odom_drive_example_two() {
  chassis.pid_odom_set(18_in, DRIVE_SPEED, true);
  chassis.pid_wait();
}

///
// Odom Pure Pursuit
///
void odom_pure_pursuit_example() {
  chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
                        {{0_in, 20_in}, fwd, DRIVE_SPEED},
                        {{0_in, 30_in}, fwd, DRIVE_SPEED}},
                       true);
  chassis.pid_wait();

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
  chassis.pid_wait_until_index(1);
  chassis.pid_wait();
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
// Autonomous Routine - Follows the complex path from path.jerryio
///
void cool_auton() {
 
        bottomscore.move(127);
  chassis.odom_xyt_set(-45_in, 17_in, 70_deg);
    chassis.pid_drive_set(30_in, 60);
    chassis.pid_wait();

  chassis.pid_turn_set(46_deg, 90);
      chassis.pid_wait();
    chassis.pid_drive_set(24_in, 60);
      chassis.pid_wait();
          chassis.pid_drive_set(-24_in, 60);
      chassis.pid_wait();
  chassis.pid_odom_set({{-30_in, 55_in, 0_deg}, fwd, 110});
    chassis.pid_wait();
    chassis.pid_turn_set(278_deg, 90);
        chassis.pid_wait();
    chassis.pid_drive_set(-24_in, 80);
        chassis.pid_wait();
          topscore.move(127);
     matchload.set(true);
    pros::delay(1800);
    topscore.move(0);

      chassis.pid_drive_set(30.5_in, 67);
        chassis.pid_wait();
        pros::delay(600);
      chassis.pid_drive_set(-35_in, 80);
              chassis.pid_wait();
      topscore.move(127);
}

///
// Autonomous Routine (Non-Odom) - Follows the complex path using drive/turn functions
///
void cool_auton_non_odom() {
  bottomscore.move(127);
  chassis.odom_xyt_set(-45_in, 17_in, 70_deg);
    chassis.pid_drive_set(30_in, 60);
       pros::delay(1000); 
         matchload.set(true);
    chassis.pid_wait();
  chassis.pid_odom_set({{-30_in, 53_in, 0_deg}, fwd, 110});
    chassis.pid_wait();
    chassis.pid_turn_set(270_deg, 90);
        chassis.pid_wait();
    chassis.pid_drive_set(-24_in, 80);
        chassis.pid_wait();
          topscore.move(127);

    pros::delay(1800);
    topscore.move(0);
      chassis.pid_drive_set(5_in, 50);
      chassis.pid_wait();
    chassis.pid_turn_set(275_deg, 90);
      chassis.pid_wait();
      chassis.pid_drive_set(30.7_in, 50);
        chassis.pid_wait();
        pros::delay(320);
      chassis.pid_drive_set(-35_in, 80);
              chassis.pid_wait();
      topscore.move(127);
        pros::delay(2000);
      topscore.move(0);
                  chassis.pid_drive_set(10_in, 90);
              chassis.pid_wait();
            chassis.pid_drive_set(-11_in, 127);
              chassis.pid_wait();
            topscore.move(127);
      
      
}

// void cool_auton_non_odom() {
//   // doinker.set(false);

//   chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();

//   chassis.pid_turn_set(270_deg, 90);
//   chassis.pid_wait();

//   middlescore.move(120);
//   bottomscore.move(120);
//   chassis.pid_drive_set(32_in, 60);
//     chassis.pid_wait();
//   chassis.pid_drive_set(-5_in, 60);
//   // bottomfront.move(60);
//   // bottommid.move(60);
//   // bottomback.move(60);
//   middlescore.move(0);
//   bottomscore.move(0);
//   chassis.pid_wait();
  
//   chassis.pid_turn_set(180_deg, 75);
//   chassis.pid_wait();

  
  
//   // bottomfront.move(0);
//   // bottommid.move(0);

//   // doinker.set(true);
//   chassis.pid_drive_set(20_in, 75);
//     matchload.set(true);
//   chassis.pid_wait();

//   chassis.pid_turn_set(270_deg, 75);
//   chassis.pid_wait();



//   chassis.pid_drive_set(17_in, 75);
//   chassis.pid_wait();
//   chassis.pid_turn_set(180_deg, 75);
//   chassis.pid_wait();

//   chassis.pid_drive_set(15_in, 90);


//   chassis.pid_wait();

//   middlescore.move(120);
//   bottomscore.move(120);
//   topscore.move(120);
//     pros::delay(500);
//   chassis.pid_drive_set(-5_in, 90);
//   chassis.pid_wait();
//   chassis.pid_drive_set(5_in, 90);
//     middlescore.move(120);
//   bottomscore.move(120);
//   topscore.move(120);
//   pros::delay(500);
//   middlescore.move(0);
//   bottomscore.move(0);
//   chassis.pid_drive_set(-20_in, 90);

//   chassis.pid_wait();
//   chassis.pid_drive_set(-12_in, 75);
//   chassis.pid_wait();
//   while(true){
//     topscore.move(120);
//     middlescore.move(120);
//     bottomscore.move(120);
//   }
// }
///
// Calculate the offsets of your tracking wheels
///
void measure_offsets() {
  int iterations = 10;

  double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
  for (int i = 0; i < iterations; i++) {
    chassis.pid_targets_reset();
    chassis.drive_imu_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
    chassis.odom_xyt_set(0_in, 0_in, 0_deg);
    double imu_start = chassis.odom_theta_get();
    double target = i % 2 == 0 ? 90 : 270;

    chassis.pid_turn_set(target, 63, ez::raw);
    chassis.pid_wait();
    pros::delay(250);

    double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

    double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
    double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
    double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
    double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

    l_offset += l_delta / t_delta;
    r_offset += r_delta / t_delta;
    b_offset += b_delta / t_delta;
    f_offset += f_delta / t_delta;
  }

  l_offset /= iterations;
  r_offset /= iterations;
  b_offset /= iterations;
  f_offset /= iterations;

  if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
  if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
  if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
  if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
}