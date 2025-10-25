#include "main.h"
#include "subsystems.hpp"

// Chassis constructor
ez::Drive chassis(
    
    {-20, -8, -10}, 
    {14, 3, 5},  
    
    4,      // IMU Port
    2.75,   // Wheel Diameter
    450);   // Wheel RPM


ez::tracking_wheel horiz_tracker(-6, 2.75, 0);  // This tracking wheel is perpendicular to the drive wheels
ez::tracking_wheel vert_tracker(-7, 2.75, -1);   // This tracking wheel is parallel to the drive wheels

void initialize() {
  ez::ez_template_print();
  pros::delay(500);

  // Look at your horizontal tracking wheel and decide if it's in front of the midline of your robot or behind it
  //  - change `back` to `front` if the tracking wheel is in front of the midline
  //  - ignore this if you aren't using a horizontal tracker
  // chassis.odom_tracker_back_set(&horiz_tracker);
  // Look at your vertical tracking wheel and decide if it's to the left or right of the center of the robot
  //  - change `left` to `right` if the tracking wheel is to the right of the centerline
  //  - ignore this if you aren't using a vertical tracker
  // chassis.odom_tracker_left_set(&vert_tracker);

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(true);
  chassis.opcontrol_drive_activebrake_set(0.0);
  chassis.opcontrol_curve_default_set(2.1, 2.5);
  
  chassis.opcontrol_speed_max_set(127);

  default_constants();

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

  // Autonomous Selector using LLEMU
  ez::as::auton_selector.autons_add({
      {"Autonomous (Non-Odom)", cool_auton_non_odom},
      {"Autonomous (Odom)", cool_auton},
  });

  // Initialize chassis and auton selector
  chassis.initialize();
  ez::as::initialize();
  
  // Initialize piston to retracted state

  
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, follo either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
  // . . .
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
  // . . .
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
  chassis.pid_targets_reset();
  chassis.drive_imu_reset();
  chassis.drive_sensor_reset();
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);

  ez::as::auton_selector.selected_auton_call();
}

/**
 * Simplifies printing tracker values to the brain screen
 */
void screen_print_tracker(ez::tracking_wheel *tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());
  }
  ez::screen_print(tracker_value + tracker_width, line);
}

/**
 * Ez screen task
 * Adding new pages here will let you view them during user control or autonomous
 * and will help you debug problems you're having
 */
void ez_screen_task() {
  while (true) {
    if (!pros::competition::is_connected()) {
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        if (ez::as::page_blank_is_on(0)) {
          ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                               "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                               "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
                           1);

          screen_print_tracker(chassis.odom_tracker_left, "l", 4);
          screen_print_tracker(chassis.odom_tracker_right, "r", 5);
          screen_print_tracker(chassis.odom_tracker_back, "b", 6);
          screen_print_tracker(chassis.odom_tracker_front, "f", 7);
        }
      }
    }
    else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
pros::Task ezScreenTask(ez_screen_task);

/**
 * Gives you some extras to run in your opcontrol:
 * - run your autonomous routine in opcontrol by pressing DOWN and B
 *   - to prevent this from accidentally happening at a competition, this
 *     is only enabled when you're not connected to competition control.
 * - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  if (!pros::competition::is_connected()) {
    if (master.get_digital_new_press(DIGITAL_X))
      chassis.pid_tuner_toggle();

    if (master.get_digital(DIGITAL_B) && master.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    chassis.pid_tuner_iterate();
  }
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  chassis.drive_brake_set(MOTOR_BRAKE_COAST); 
 bool wing = false;
  // Set intake motor brake modes
  topscore.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  bottomscore.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  // topmid.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  // topback.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  // bottommid.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  // bottomback.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  
  while (true) {
    ez_template_extras();

    chassis.opcontrol_arcade_standard(ez::SPLIT);
    // Intake Control - L1 Button (All motors forward)
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
      topscore.move(120);
      bottomscore.move(120);
      // topmid.move(120);
      // topback.move(120);
      // bottommid.move(120);
      // bottomback.move(120);
    }
    // Intake Control - L2 Button (All motors reverse)
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      bottomscore.move(-120);
      topscore.move(-120);
      // topmid.move(-120);
      // topback.move(-120);
      // bottommid.move(-120);
      // bottomback.move(-120);
    }
    // Intake Control - R1 Button (All motors forward except bottomscore reverse)
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) || master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      // chassis.opcontrol_curve_default_set(5.0, 10.0);
            bottomscore.move(120);
    }

    // Stop all intake motors when no buttons are pressed
    else {
      topscore.move(0);
      bottomscore.move(0);
      // topmid.move(0);
      // topback.move(0);
      // bottommid.move(0);
      // bottomback.move(0);
    }
    if(master.get_digital(pros::E_CONTROLLER_DIGITAL_B)){
            if(wing == false){
                top.set(false);
                bottom.set(true);
                wing = true;
            }
            else{
                top.set(true);
                bottom.set(true);
                wing = false;
            }
            
            pros::delay(500);
    }
    


    matchload.button_toggle(master.get_digital(pros::E_CONTROLLER_DIGITAL_A));
    pros::delay(ez::util::DELAY_TIME);
  } 
}
