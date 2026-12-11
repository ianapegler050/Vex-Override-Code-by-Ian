#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "main.h"


float trackwidth=11.25;
int rpm=450;
int hdrift=8;
ASSET(ToRight_txt);

pros::MotorGroup left_motors({-10, -20,}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({6, 11}, pros::MotorGearset::blue); 
pros::MotorGroup lift1({14}, pros::MotorGearset::red);
pros::MotorGroup lift2({-19}, pros::MotorGearset::red);
pros::MotorGroup intake({3}, pros::MotorGearset::green);
pros::MotorGroup outtake({-18}, pros::MotorGearset::green);
pros::MotorGroup claw({12}, pros::MotorGearset::red);

lemlib::Drivetrain drivetrain (&left_motors, &right_motors, trackwidth, lemlib::Omniwheel::NEW_275,rpm, hdrift );




pros::IMU imu(21); //intertial sensor on port 10
lemlib::OdomSensors sensors(nullptr,nullptr,nullptr, nullptr, &imu);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(0, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              0, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(0, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              0, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);


// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttle_curve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);


lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors, // odometry sensors
                        &throttle_curve,
                        &steer_curve
);



/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}


pros::Controller controller(pros::E_CONTROLLER_MASTER);

void opcontrol() {
    // loop forever
    bool in=false;
    bool out=false;
    bool inR=false;
    bool outR=false;


    while (true) {
        
        // get left y and right x positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // move the robot
        chassis.arcade(leftY, rightX);


        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP))
        {
            lift1.move(60);
            lift2.move(60);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            lift1.move(-60);
            lift2.move(-60);
        }
        else {
            lift1.brake();
            lift2.brake();
        }


        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X))
        {
            claw.move_absolute(-700, 60);
            pros::delay(1000);
            claw.brake();

    
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B))
        {
            claw.move_absolute(-10, 60);
            pros::delay(1000);
            claw.brake();
        }

        


        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
        {
            in=!in;
            inR=false;
        }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
        {
            out=!out;
            outR=false;
        }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2))
        {
            inR=!inR;
            in=false;
        }
        if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2))
        {
            outR=!outR;
            out=false;
        }
        
        
        if (in)
        {
            intake.move(110);
        }
        else if (inR)
        {
            intake.move(-110);
        }
        else{
            intake.move(0);
        }


        if (out)
        {
            outtake.move(90);
        }
        else if (outR)
        {
            outtake.move(-90);
        }
        else{
            outtake.move(0);
        }






        // delay to save resources
        pros::delay(25);
    }
}


/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	chassis.calibrate(); // calibrate sensors
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // delay to save resources
            pros::delay(20);
        }
    });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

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
void autonomous() 
{
    chassis.setPose(-63,-7,270);

    chassis.follow(ToRight_txt, 15, 2000, false);

    claw.move_absolute(-700, 60);
    pros::delay(1000);
    claw.brake();

    outtake.move(90);
    pros::delay(1000);
    outtake.move(0);
    
    
}
