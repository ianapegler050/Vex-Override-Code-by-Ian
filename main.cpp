#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "liblvgl/llemu.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/distance.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "main.h"
#include <cstdlib>
#include <vector>
#include <string>

float trackwidth=11.417;
int rpm=450;
int hdrift=8;
ASSET(ToRight_txt);


pros::MotorGroup left_motors({-2, -3,-4}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({19,18,17}, pros::MotorGearset::blue); 
pros::MotorGroup liftL({-1}, pros::MotorGearset::red);
pros::MotorGroup liftR({20}, pros::MotorGearset::red);
pros::MotorGroup claw({-10}, pros::MotorGearset::green);
pros::MotorGroup flipper({5}, pros::MotorGearset::green);


lemlib::Drivetrain drivetrain (&left_motors, &right_motors, trackwidth, lemlib::Omniwheel::NEW_275,rpm, hdrift );




pros::IMU imu(15); //intertial sensor
pros::Distance frontDist(11);
pros::Distance backDist(12);





lemlib::OdomSensors sensors(nullptr,nullptr,nullptr, nullptr, &imu);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(10, // proportional gain (kP)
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
lemlib::ControllerSettings angular_controller(2, // proportional gain (kP)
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



int selectedAuton=0;
const std::vector<std::string> autons= {
    "Do nothing",
    "Left Blue",
    "Left Red",
    "Right Blue",
    "Right Red"
};

void updateScreen() {
    pros::lcd::clear_line(1);
    pros::lcd::print(1, "Selected %s", autons[selectedAuton].c_str());
}

void onLeftButton() {
    selectedAuton--;
    if (selectedAuton<0) {
     selectedAuton=autons.size()-1;
    }
    updateScreen();
}

void onRightButton() {
    selectedAuton++;
    if (selectedAuton>=autons.size()) {
     selectedAuton=0;
    }
    updateScreen();
}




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
    // bool in=false;
    // bool out=false;
    // bool inR=false;
    // bool outR=false;

    bool open=false;
    bool close=false;

    while (true) {
        
        // get left y and right x positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        // move the robot
        chassis.arcade(leftY, rightX);


        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP))
        {
            liftL.move(60);
            liftR.move(60);
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            liftL.move(-60);
            liftR.move(-60);
        }
        else {
            liftL.brake();
            liftR.brake();
        }


        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2))
        {
            open=!open;
            close=false;
    
        }
        else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2))
        {
            close=!close;
            open=false;
        }
        
        if (open) {
            claw.move(90);
        }
        else if (close) {
            claw.move(-60);
        }
        else {
            claw.brake();
        }
        

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X))
        {
            flipper.move(60);
    
        }
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B))
        {
            flipper.move(-60);
        }
        else {
            flipper.brake();
        }


        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y))
        {
            flipper.move_relative(-720,30);
        }



        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
        // {
        //     in=!in;
        //     inR=false;
        // }
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
        // {
        //     out=!out;
        //     outR=false;
        // }
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2))
        // {
        //     inR=!inR;
        //     in=false;
        // }
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2))
        // {
        //     outR=!outR;
        //     out=false;
        // }
        
        
        // if (in)
        // {
        //     intake.move(110);
        // }
        // else if (inR)
        // {
        //     intake.move(-110);
        // }
        // else{
        //     intake.move(0);
        // }


        // if (out)
        // {
        //     outtake.move(90);
        // }
        // else if (outR)
        // {
        //     outtake.move(-90);
        // }
        // else{
        //     outtake.move(0);
        // }





        pros::lcd::print(0,"Front Sensor: %d mm", frontDist.get());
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
    liftL.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftR.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    
    updateScreen();
    pros::lcd::register_btn0_cb(onLeftButton);
    pros::lcd::register_btn2_cb(onRightButton);
    pros::lcd::register_btn1_cb(autonomous);
    
    bool selecting=true;
    while (selecting){
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)){
                onLeftButton();
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)){
                onRightButton();
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)){
            selecting=false;    
            autonomous();
        }
        pros::delay(20);
    }


    // print position to brain screen
    // pros::Task screen_task([&]() {
    //     while (true) {
    //         // print robot location to the brain screen
    //         // pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
    //         // pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
    //         // pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading

    //         // pros::lcd::print(0,"Front Sensor: %d mm", frontDist.get());


    //         // delay to save resources
    //         pros::delay(20);
    //     }
    // });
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
void competition_initialize() {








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
void autonomous() 
{
    bool nothing=false;
    bool red=false;
    bool right=false;
    switch (selectedAuton) {
        case 0:
            nothing=true;
            break;
        case 1:
            red=false;
            right=false;
            break;
        case 2:
            red=true;
            right=false;
            break;
        case 3:
            red=false;
            right=true;
            break;
        case 4:
            red=true;
            right=true;
            break;
    }

    if (nothing)
    {
        opcontrol();
        return;
    }
    chassis.setPose(-62.598, -7.283,90);

    claw.move(90);


    if(red) {
        flipper.move_relative(-1080, 60);
    }
    else{
        flipper.move_relative(-360,60);
    }

    while(std::abs(flipper.get_actual_velocity())>0) {
        pros::delay(25);
    }

    liftL.move_relative(1000, 100);
    liftR.move_relative(1000,100);


    chassis.moveToPoint(-46.85, -7.283,9999, {.maxSpeed = 60});
    
    if (right) {
        chassis.turnToHeading(180, 9999, {.maxSpeed = 60});//Right
        chassis.moveToPoint(-46.85,-14.78,9999, {.maxSpeed = 60});
    }
    else{
        chassis.turnToHeading(0, 9999, {.maxSpeed = 60});//Left
        chassis.moveToPoint(-46.85,.212,9999, {.maxSpeed = 60});
    }
    
    pros::delay(1000);

    liftL.move_relative(-700, 100);
    liftR.move_relative(-700,100);


    pros::delay(500);
    claw.move(-60);


    
}


