#include "main.h"
#include "auton.h"
#include "lemlib/api.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"

#include <cmath>
#include <cstddef>
#include <iostream>

// ==========================================
// CONTROLLER & PNEUMATICS
// ==========================================

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::Distance clampie (11);
pros::adi::DigitalOut wedge('D');
pros::adi::DigitalOut clawy('G');
pros::adi::DigitalOut centipede ('E');
// pros::adi::DigitalOut toggleToucher('D'); //y, activated is when piston is deactivated
// pros::adi::DigitalOut scraper('D');

pros::Distance frontDistance(20);
pros::Distance rightDistance(15);
pros::Distance backDistance(4);
pros::Distance leftDistance(5);



// ==========================================
// DRIVE MOTOR GROUPS
// ==========================================

pros::MotorGroup leftMotors(
    {-7, -6, 8},
    pros::MotorGearset::blue
);

pros::MotorGroup rightMotors(
    {18, 17, -19},
    pros::MotorGearset::blue
);

// ==========================================
// LEMLIB DRIVETRAIN
// ==========================================

pros::Imu imu(3);

pros::Rotation horizontal_encoder(-21);
pros::Rotation vertical_encoder(16); 

lemlib::TrackingWheel horizontal_tracking_wheel(
    &horizontal_encoder,
    lemlib::Omniwheel::NEW_275,
    5.5
);

lemlib::TrackingWheel vertical_tracking_wheel(
    &vertical_encoder,
    lemlib::Omniwheel::NEW_2,
    2.75
);


lemlib::OdomSensors sensors(
    &vertical_tracking_wheel,
    nullptr,
    &horizontal_tracking_wheel,
    nullptr,
    &imu
);

lemlib::Drivetrain drivetrain(
    &leftMotors,
    &rightMotors,
    11.5,
    lemlib::Omniwheel::NEW_275,
    450,
    2
);

// ==========================================
// LEMLIB PID SETTINGS
// ==========================================

lemlib::ControllerSettings lateral(
    6.3,    // kP
    0.0,    // kI
    5,      // kD
    0,      // Anti-windup
    0.5,    // Small error range
    100,    // Small error timeout
    0.7,    // Large error range
    2000,   // Large error timeout
    20      // Maximum acceleration
);


lemlib::ControllerSettings angular(
    1.7,   // kP //0.97
    0.00,   // kI
    8,    // kD//1.7
    3,      // Anti-windup
    0.4,    // Small error range
    500,    // Small error timeout
    1,      // Large error range
    800,    // Large error timeout
    20      // Maximum acceleration
);

lemlib::ExpoDriveCurve throttle(3, 10, 1.019);
lemlib::ExpoDriveCurve steer(1, 10, 1);

lemlib::Chassis chassis(
    drivetrain,
    lateral,
    angular,
    sensors,
    &throttle,
    &steer
);

// ==========================================
// MECHANISMS
// ==========================================

pros::MotorGroup cascade({13, -10});
pros::Motor toggle(9);

// ==========================================
// GLOBAL STATES
// ==========================================
//wedge, toggle
bool clawOpen = true;
bool wedgeDown = true;
bool toggleTouched = true; //piston activated
bool centipedeDown = true; 

bool clawPressedLast = false;
bool centipedePressedLast = false; 
bool wedgePressedLast = false;
bool togglePressedLast = false;
bool clawActionRunning = false;

bool scoring = false;            // true while the auto score is running
bool scorePressedLast = false;
bool scoreWasMoving = false;
std::uint32_t scoreStart = 0;
std::uint32_t scoreLastFast = 0;

// one small step of downUntilScore, called every loop so you can still drive
void scoreStep() {
    const double MOVING_RPM = 60;   // has to be higher than HIT_RPM
    const double HIT_RPM = 50;      // below this = hit something
    const int SLOW_TIME = 300;      // ms below HIT_RPM before letting go anyway
    const int SLOW_SPEED = 80;      // lowering speed, tune this
    const int TIMEOUT = 500;        // ms

    cascade.move(-SLOW_SPEED);
    toggle.move(-SLOW_SPEED);

    std::uint32_t now = pros::millis();
    double rpm = -cascade.get_actual_velocity();   // positive = going down

    if (std::isfinite(rpm)) {
        if (rpm > MOVING_RPM) scoreWasMoving = true;
        if (rpm >= HIT_RPM) scoreLastFast = now;

        bool dropped = scoreWasMoving && rpm < HIT_RPM;
        bool stuck = now - scoreLastFast > SLOW_TIME;

        if (dropped || stuck) {
            clawy.set_value(true);   // open the claw
            clawOpen = false;        // clawOpen is opposite, keeps L1 in sync
            scoring = false;
        }
    }

    if (now - scoreStart >= TIMEOUT) scoring = false;

    if (!scoring) {                  // finished, stop moving down
        cascade.move(0);
        toggle.move(0);
    }
}


// ==========================================
// LCD / CONTROLLER DISPLAY
// ==========================================

void screen() {
    while (true) {
        lemlib::Pose pose = chassis.getPose();

       controller.print(0, 0, "X: %.2f | Y: %.2f", pose.x, pose.y);
        pros::lcd::print(1, "Heading: %.2f", pose.theta);
        pros::lcd::print(2, "Distance Clampie: %d", clampie.get());

        
       //controller.print(0, 0, "Angle: %.1f", pose.theta);

        pros::delay(50);
    }
}

// ==========================================
// INITIALIZATION
// ==========================================

void initialize() {
    pros::lcd::initialize();

    chassis.calibrate();
    chassis.setPose(0, 0, 0);

    horizontal_encoder.reset_position();

    leftMotors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    rightMotors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    cascade.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    pros::delay(2000);

    pros::Task screenTask(screen);

    wedge.set_value(false);
}

// ==========================================
// COMPETITION CALLBACKS
// ==========================================

void disabled() {}

void competition_initialize() {}

// ==========================================
// AUTONOMOUS
// ==========================================

void autonomous() {
    leftMotors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    rightMotors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
   // clawy.set_value(true);
   //allenAuton(); 
   //oneGoalAllen(); 
  //skills();
    ttp();
   //farDoubleWallPin(); 


//testyFar(); 

   // clawy.set_value(true);
    //farSidePreload(); BAD
	//allenAutonOneGoal();
    //allenAutonthreepingoal();
   //allenAuton();
    //wrongAllenAuton();
    //doubleWallPin();
    
    
    //skillsBeg();
    // BAD fourpinclose();
    //oneSideWallPin();
    //flippedAllenAuton();
}

// ==========================================
// DRIVER CONTROL
// ==========================================

// void uppy()
// {
//     pros::delay(100);
//     cascadeUp(250);
// }

void opcontrol() {
    leftMotors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    rightMotors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    clawy.set_value(false); //CHANGE DEPENDING ON WHAT THEY WANT
    centipede.set_value(false); // start retracted
   // pros::Task autoclampTask(autoclamp, nullptr);
    while (true) {

        int leftY = controller.get_analog(
            pros::E_CONTROLLER_ANALOG_LEFT_Y
        );

        int rightX = controller.get_analog(
            pros::E_CONTROLLER_ANALOG_RIGHT_X
        );

        chassis.arcade(leftY, rightX);

        bool cascadeUp = controller.get_digital(
            pros::E_CONTROLLER_DIGITAL_R1
        );

        bool cascadeDown = controller.get_digital(
            pros::E_CONTROLLER_DIGITAL_R2
        );

        bool toggleReverse = controller.get_digital(
            pros::E_CONTROLLER_DIGITAL_L2
        );

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        {
            AC = true;
            max = 50;

            if (closed) clawOpen = true; //clawOPen is opposite
        }
        else
        {
            AC = false;
        }

                // LEFT starts the auto score, pressing it again cancels
        bool scorePressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);

        if (scorePressed && !scorePressedLast) {
            scoring = !scoring;
            scoreWasMoving = false;
            scoreStart = pros::millis();
            scoreLastFast = pros::millis();
        }
        scorePressedLast = scorePressed;

        // moving the lift yourself also cancels it
        if (cascadeUp || cascadeDown) scoring = false;

        if (scoring) {
            scoreStep();
        }
        else if (cascadeUp) {
            cascade.move(127);
            toggle.move(127);
        }
        else if (cascadeDown) {
            if (clawOpen) {
            cascade.move(-80);
            toggle.move(-80);
            } else {
                cascade.move(-127);
                toggle.move(-127);
            }
        }
        else {
            cascade.move(0);
            toggle.move(toggleReverse ? -127 : 0);
        }

        bool wedgePressed = controller.get_digital(
            pros::E_CONTROLLER_DIGITAL_RIGHT
        );

        if (wedgePressed && !wedgePressedLast) {
            wedgeDown = !wedgeDown;
            wedge.set_value(!wedgeDown);
        }

        wedgePressedLast = wedgePressed;

        bool clawPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);

        if (clawPressed && !clawPressedLast) {
            clawOpen = !clawOpen;
            clawy.set_value(!clawOpen);
        }

        clawPressedLast = clawPressed;

        // Centipede: true while Y is held, false when released
        // If it's backwards on the robot, use: !controller.get_digital(...)
        centipede.set_value(
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)
        );

        pros::delay(20); // keeps other tasks (screen, autoclamp) running
    }
}
