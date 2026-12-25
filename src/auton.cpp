#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"   
#include "main.h"
#include "pros/rotation.h"
#include "pros/rtos.hpp"
#include <ctime>
#include <cmath>
#include <initializer_list>
#include "lemlib/chassis/odom.hpp"

#include <cmath>

#include <cmath>

bool AC = false;
int max; 
bool closed = false;                       // updated automatically by autoclamp

void close() {
    clawy.set_value(false); 
}

void open() {
    clawy.set_value(true); 
}

void spin(int time)
{
    toggle.move(-127); 
    pros::delay(time); 
    toggle.move(0); 
}

void cascadeUp(int time, bool wait = true) {
    cascade.move(127);
    toggle.move(127);

    if (wait) {
        pros::delay(time);
        cascade.move(0);
        toggle.move(0);
    }
    else {
        pros::Task([time]() {
            pros::delay(time);
            cascade.move(0);
            toggle.move(0);
        });
    }
}

void cascadeDownfull(int time, bool wait = true) {
    cascade.move(-127); 
    toggle.move(-127);

    if (wait) {
        pros::delay(time);
        cascade.move(0);
        toggle.move(0);
    }
    else {
        pros::Task([time]() {
            pros::delay(time);
            cascade.move(0);
            toggle.move(0);
        });
    }
}
void cascadeDown(int time, bool wait = true) {
    cascade.move(-55); //prev 60
    toggle.move(-55);

    if (wait) {
        pros::delay(time);
        cascade.move(0);
        toggle.move(0);
    }
    else {
        pros::Task([time]() {
            pros::delay(time);
            cascade.move(0);
            toggle.move(0);
        });
    }
}
// Run once at startup (initialize()) so get_position() returns rotations:
// cascade.set_encoder_units(pros::E_MOTOR_ENCODER_ROTATIONS);
// cascade.tare_position();   // set the fully-lowered position as 0

static void stopCascade() {
    cascade.move(0);
    toggle.move(0);
}

void cascadeTo(double target, bool wait = true, int timeoutMs = 3000) {
    auto run = [target, timeoutMs]() {
        const double tolerance = 0.03;   // rotations; how close counts as "there"
        uint32_t start = pros::millis();

        double pos = cascade.get_position();
        if (fabs(target - pos) <= tolerance) return;   // already there

        bool goingUp = target > pos;
        int speed = goingUp ? 127 : -127;

        cascade.move(speed);
        toggle.move(speed);

        while (pros::millis() - start < (uint32_t)timeoutMs) {
            pos = cascade.get_position();

            // stop once we reach or pass the target in the direction we're moving
            if (goingUp && pos >= target - tolerance) break;
            if (!goingUp && pos <= target + tolerance) break;

            pros::delay(10);
        }

        cascade.move(0);
        toggle.move(0);
    };

    if (wait) {
        run();
    } else {
        pros::Task([run]() { run(); });
    }
}



void autoclamp(void*) {
    while (true) {

        if (AC) {
            int distance = clampie.get();

            if (distance > 0 && distance < max) {
                clawy.set_value(false);
                closed = true;
            }
            else
            {
                closed = false;
            }
        }

        pros::delay(5);
    }
}


void biasedSwing(int rightSpeed, int leftSpeed, int time) {
    rightMotors.move(rightSpeed);
    leftMotors.move(leftSpeed);

    pros::delay(time);

    rightMotors.move(0);
    leftMotors.move(0);
}



#include <cmath>

// Replace your old enum { FRONT, RIGHT, BACK, LEFT } and the old
// distanceReset template + distanceResetCore with this.
enum Sensor { NONE = -1, FRONT, RIGHT, BACK, LEFT };

constexpr double FIELD = 144.0;   // inner wall to wall, tune if needed

// Pick which sensor reads each wall. Origin = close-left corner.
// x: 0 = left wall, 144 = right wall. y: 0 = close wall, 144 = far wall.
// Heading 0 = facing the far wall (LemLib standard).
void distanceReset(Sensor close, Sensor far, Sensor right, Sensor left, int time)
{
    pros::Distance* sens[4] = {&frontDistance, &rightDistance, &backDistance, &leftDistance};
    const double fwd[4]   = {6.0,  3.5,  2.5,    -0.5};
    const double rgt[4]   = {0.25,  5.1,  -5.125,  -4.75};
    const double mount[4] = {0, 90, 180, -90};   // direction each sensor faces vs. robot front

    // wall order: 0 = close, 1 = far, 2 = right, 3 = left
    Sensor assign[4] = {close, far, right, left};

    bool needed[4] = {false, false, false, false};
    for (int w = 0; w < 4; w++)
        if (assign[w] != NONE) needed[assign[w]] = true;

    double total[4] = {0};
    int samples[4] = {0};

    int start = pros::millis();
    while (pros::millis() - start < time)
    {
        for (int i = 0; i < 4; i++)
        {
            if (!needed[i]) continue;
            double mm = sens[i]->get();
            if (mm > 0 && mm < 2000) { total[i] += mm; samples[i]++; }
        }
        pros::delay(10);
    }

    lemlib::Pose pose = chassis.getPose();
    double th = pose.theta * M_PI / 180.0;

    double xSum = 0, ySum = 0;
    int xN = 0, yN = 0;

    for (int w = 0; w < 4; w++)
    {
        if (assign[w] == NONE) continue;
        int i = assign[w];
        if (samples[i] == 0) continue;

        double d = (total[i] / samples[i]) / 25.4;      // mm -> in
        double a = th + mount[i] * M_PI / 180.0;        // beam direction in field frame
        double sa = sin(a), ca = cos(a);                // +x and +y components of the beam

        // The beam has to actually point at the wall you assigned (within ~25 deg of square)
        const double MIN_ALIGN = 0.9;

        if (w == 0 && ca < -MIN_ALIGN)                  // close wall, y = 0
        {
            ySum += (0 - d * ca) - fwd[i] * cos(th) + rgt[i] * sin(th);
            yN++;
        }
        else if (w == 1 && ca > MIN_ALIGN)              // far wall, y = 144
        {
            ySum += (FIELD - d * ca) - fwd[i] * cos(th) + rgt[i] * sin(th);
            yN++;
        }
        else if (w == 2 && sa > MIN_ALIGN)              // right wall, x = 144
        {
            xSum += (FIELD - d * sa) - fwd[i] * sin(th) - rgt[i] * cos(th);
            xN++;
        }
        else if (w == 3 && sa < -MIN_ALIGN)             // left wall, x = 0
        {
            xSum += (0 - d * sa) - fwd[i] * sin(th) - rgt[i] * cos(th);
            xN++;
        }
    }

    if (xN || yN)
        chassis.setPose(xN ? xSum / xN : pose.x,
                        yN ? ySum / yN : pose.y,
                        pose.theta);
}

void move(double power, double turn, bool swing=false, double time=10000) {
    chassis.cancelAllMotions();

    int left = power + turn;
    int right = power - turn;
    // double t = time; 

    if (swing && left < 0) {left = 0;}
    if (swing && right < 0) {right = 0;}
    leftMotors.move(left);
    rightMotors.move(left);
    pros::delay(time);
    leftMotors.brake();
    rightMotors.brake();
}


// void moveIntoPin(int count)
// {
//     int start = 0;
//     while(closed == false && start <= count) 
//     {
//         move(-20,0,0,25);
//         start++;
//         pros::delay(10);
//     }
// }
double getHeadingDifference(double current, double start)
{
    double difference = current - start;

    while (difference > 180)
        difference -= 360;

    while (difference < -180)
        difference += 360;

    return difference;
}
// Lowers slowly, then lets go when the motor slows down from hitting something.
// Returns true if it let go, false if it timed out (claw stays closed)
bool downUntilScore(int timeout = 1000)
{
    const double MOVING_RPM = 20;   // has to pass this to count as moving
    const double HIT_RPM = 50;      // below this = hit something
    const int SLOW_TIME = 300;      // ms below HIT_RPM before letting go anyway
    const int SLOW_SPEED = 80; //this is speed it mvoes at to not descore a pin , tune this
    bool wasMoving = false;
    bool scored = false;
    std::uint32_t start = pros::millis();
    std::uint32_t lastFast = start;   // last time it was at HIT_RPM or faster

    while (pros::millis() - start < (std::uint32_t)timeout)
    {
        cascade.move(-SLOW_SPEED);
        toggle.move(-SLOW_SPEED);
        pros::delay(10);

        double rpm = -cascade.get_actual_velocity();   // positive = going down
        if (!std::isfinite(rpm)) continue;             // bad reading

        if (rpm > MOVING_RPM) wasMoving = true;
        if (rpm >= HIT_RPM) lastFast = pros::millis();

        bool dropped = wasMoving && rpm < HIT_RPM;                // was moving, then slowed down
        bool stuck = pros::millis() - lastFast > SLOW_TIME;       // slow for over 0.2 s

        if (dropped || stuck)
        {
            open();
            scored = true;
            break;
        }
    }

    // stop moving down
    cascade.move(0);
    toggle.move(0);
    return scored;
}


// limit is in mm, returns true if it found a pin
bool turnToPin(float minAngle, float maxAngle, int limit, int timeout = 2000, int maxSpeed = 60, int minSpeed = 20)
{
    while (chassis.isInMotion()) pros::delay(10);   // let the last motion finish
    clawy.set_value(true);                          // open the claw

    // shift the angles to the rotation the robot is on now (e.g. 90 becomes 450 if we're at 444)
    float heading = chassis.getPose().theta;
    float middle = heading + std::remainder((minAngle + maxAngle) / 2 - heading, 360.0f);
    float low = middle - (maxAngle - minAngle) / 2;
    float high = middle + (maxAngle - minAngle) / 2;

    // start by turning to the closer limit
    float targetTheta = (heading > middle) ? high : low;
    bool found = false;

    lemlib::ExitCondition smallExit(1, 100);   // done when within 1 degree for 100 ms
    std::uint32_t start = pros::millis();
    chassis.angularPID.reset();                // your tuned angular PID

    // main loop
    while (pros::millis() - start < (std::uint32_t)timeout && !smallExit.getExit())
    {
        heading = chassis.getPose().theta;

        if (!found)
        {
            int distance = clampie.get();
            bool inRange = heading >= low && heading <= high;

            if (inRange && distance > 0 && distance < limit)
            {
                // keep turning a bit to get from the edge to the middle of the pin
                // linear: 5 degrees at 80 mm, 2 degrees at 380 mm (60 mm is the closest it counts)
                float extra = 5.8 - 0.014 * std::fmax(distance, 60);
                if (extra < 0) extra = 0;
                if (pros::millis() - start < 20) extra = 0;   // already on the pin when we started

                // lock on to it
                found = true;
                targetTheta = heading + (targetTheta == high ? extra : -extra);
                chassis.angularPID.reset();
                start = pros::millis();        // up to 200 ms to settle on it
                timeout = 200;
            }
            else if (targetTheta == high && heading >= high)
            {
                targetTheta = low;             // nothing this way, sweep back
                chassis.angularPID.reset();
            }
            else if (targetTheta == low && heading <= low)
            {
                targetTheta = high;
                chassis.angularPID.reset();
            }
        }

        // calculate the speed
        float deltaTheta = targetTheta - heading;
        float motorPower = chassis.angularPID.update(deltaTheta);

        if (found) smallExit.update(deltaTheta);
        else if (std::fabs(motorPower) < minSpeed || motorPower * deltaTheta < 0)
            motorPower = (deltaTheta > 0) ? minSpeed : -minSpeed;

        // cap the speed
        if (motorPower > maxSpeed) motorPower = maxSpeed;
        else if (motorPower < -maxSpeed) motorPower = -maxSpeed;

        // move the drivetrain (positive = clockwise)
        leftMotors.move(motorPower);
        rightMotors.move(-motorPower);

        pros::delay(10);
    }

    // stop the drivetrain
    leftMotors.move(0);
    rightMotors.move(0);
    return found;
}

// Backs into the pin, then closes the claw and stops at 80 mm or lower.
// Returns true if it closed, false if it timed out
bool moveIntoPin(int timeout = 1500, int maxSpeed = 80, int minSpeed = 20)
{
    const int CLOSE_AT = 85;   // mm

    while (chassis.isInMotion()) pros::delay(10);   // let the last motion finish
    AC = false;                                     // this does its own closing
    clawy.set_value(true);                          // open the claw
    closed = false;

    chassis.lateralPID.reset();                     // your tuned lateral PID
    std::uint32_t start = pros::millis();

    while (pros::millis() - start < (std::uint32_t)timeout)
    {
        int distance = clampie.get();
        bool seesPin = distance > 0 && distance < 2000;

        // close enough: grab it and stop
        if (seesPin && distance <= CLOSE_AT)
        {
            close();
            closed = true;
            break;
        }

        // PID on the claw distance, in inches like the lateral PID expects
        float power = minSpeed;                     // creep if the sensor loses the pin
        if (seesPin) power = chassis.lateralPID.update((distance - CLOSE_AT) / 25.4);
        if (power > maxSpeed) power = maxSpeed;
        if (power < minSpeed) power = minSpeed;

        // backwards, because the claw is on the back
        leftMotors.move(-power);
        rightMotors.move(-power);
        pros::delay(10);
    }

    leftMotors.brake();
    rightMotors.brake();
    return closed;
}
void searchPin(int range, int max, int timeout)
{
    open();

    double og = chassis.getPose().theta;
    uint32_t startTime = pros::millis();

    while (pros::millis() - startTime < timeout)
    {
        int distance = clampie.get();

        // Pin detected
        if (distance > 0 && distance < max)
            goto finished;

        // Scan toward positive boundary
        while (getHeadingDifference(chassis.getPose().theta, og) < range)
        {
            distance = clampie.get();

            if (distance > 0 && distance < max)
                goto finished;

            if (pros::millis() - startTime >= timeout)
                goto finished;

            biasedSwing(-27, 27, 25);
        }

        // Scan toward negative boundary
        while (getHeadingDifference(chassis.getPose().theta, og) > -range)
        {
            distance = clampie.get();

            if (distance > 0 && distance < max)
                goto finished;

            if (pros::millis() - startTime >= timeout)
                goto finished;

            biasedSwing(27, -27, 25);
        }
    }

finished:
    leftMotors.move(0);
    rightMotors.move(0);
}

void skills() {
    chassis.setPose(0,0,180); 
    
    pros::Task autoclampTask(autoclamp, nullptr);

    centipede.set_value(true); 

    cascadeTo(225,false);  //prev 225

    pros::delay(250); 


    //move to score preload
    chassis.moveToPoint(0,6.5,600,{.forwards = false, .minSpeed = 90}, true);
    pros::delay(200);
    chassis.turnToHeading(270,200); 
    chassis.turnToPoint(23.7, 16, 300, {.forwards = false,.minSpeed = 30}, true);
    chassis.moveToPoint(23.7, 16, 300, {.forwards = false,.minSpeed=70}, false);
    chassis.moveToPoint(23.7, 16, 300, {.forwards = false,.maxSpeed=60}, false);
    move(-30,0,0,70);

    //Score preload
    cascadeDownfull(250);
    pros::delay(50); 
    open();
    pros::delay(300);

    //move out of preload
    chassis.turnToPoint(5, 14.633, 300); 
    chassis.moveToPoint(5, 14.633, 600); 
    chassis.turnToHeading(217, 300);
    centipede.set_value(false); 
    cascadeDownfull(200,false); 

    
    // // //move to first pin
    AC = true; 
    max = 80; 
    chassis.turnToPoint(19.7,  34.7, 300, {.forwards = false}, true);
    chassis.moveToPoint(19.7,  34.7, 950, {.forwards = false}, false);
    close(); 
    pros::delay(100);
    
    AC = false; 

    cascadeUp(300, false); 
    chassis.turnToHeading(355, 600); 

    chassis.turnToPoint(25, 16.25, 300, {.forwards = false}, true);
    chassis.moveToPoint(25, 16.25, 1000, {.forwards = false}, false);
    pros::delay(70); 
    //score first pin
    cascadeDown(300); 

    open(); 
    pros::delay(50); 

    //align to second pin    

    
    chassis.turnToPoint(23.5, 29, 300, {.forwards = true}, true);
    chassis.moveToPoint(23.5, 29, 800, {.forwards = true}, false);
    cascadeDownfull(500,false); 
    chassis.turnToHeading(300.23, 350); 

    // // //go to second pin
    AC = true; 
    max = 80; 
    chassis.turnToPoint(44, 16.8, 300, {.forwards = false}, true);
    chassis.moveToPoint(44, 16.8,700, {.forwards = false}, false);
    close(); 
    pros::delay(200); 

    AC = false; 

    //align to goal
    chassis.turnToHeading(444, 400); 
    cascadeUp(450,false); 

    // //move to goal 
    chassis.turnToPoint(24.9, 11.4, 200, {.forwards = false}, true);
    chassis.moveToPoint(24.9, 11.4,  1000, {.forwards = false, .maxSpeed = 60}, false);

    cascadeDown(400); 

    pros::delay(70); 
    open(); 


    //loader 1 x1
    chassis.turnToPoint(54.99, 17.9, 500, {.forwards = true}, true);
    chassis.moveToPoint(54.99, 17.9, 800, {.forwards = true}, false);
    cascadeDownfull(700, false); 
    chassis.turnToHeading(360,300); 
    chassis.turnToPoint(61.43, -5, 500, {.forwards = false}, true);
    chassis.moveToPoint(61.43, -5, 800, {.forwards = false}, false);

    //move(-50,0,0,100); 
    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);

    pros::delay(100); 
    //go out

    chassis.turnToPoint(133, 20.97, 300, {.forwards = true}, true);
    chassis.moveToPoint(133, 20.97, 500, {.forwards = true}, false);
    chassis.turnToHeading(451, 600); 

    cascadeTo(1100, false); 

    //move to goal
    chassis.turnToPoint(99, 24.8, 400, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(99, 24.8, 500, {.forwards = false, .maxSpeed = 90}, false);
    chassis.moveToPoint(98, 24.8, 400, {.forwards = false, .maxSpeed = 60}, false);
    move(-30,0,0,200); 
    cascadeDown(300,true);
    pros::delay(70);  
    open(); 

    //go back second load

    chassis.turnToPoint(128.83, 28, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(128.83, 28,  800, {.forwards = true, .maxSpeed = 90}, false);
    
    cascadeDownfull(500,true);
    chassis.turnToHeading(0,400); 

    // 1 x2 
    chassis.turnToPoint(132.5, 9.07, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.5, 9.07, 700, {.forwards = false, .maxSpeed = 90}, false);
    
    
    close(); 

    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);

    pros::delay(100); 
    //go out

    chassis.turnToPoint(131, 20.97, 200, {.forwards = true}, true);
    chassis.moveToPoint(131, 20.97, 500, {.forwards = true}, false);
    chassis.turnToHeading(451, 600); 

    cascadeTo(1400,false); 

    //move to goal
    chassis.turnToPoint(99, 24.8, 400, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(99, 24.8, 600, {.forwards = false, .maxSpeed = 90}, false);
    chassis.moveToPoint(99, 24.8, 300, {.forwards = false, .maxSpeed = 60}, false);
    move(-20,0,0,150); 
    pros::delay(300);
    cascadeDown(250,true); 
    open(); 

    //go back to third
    chassis.turnToPoint(128.83, 28, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(128.83, 28,  800, {.forwards = true, .maxSpeed = 90}, false);

    cascadeDownfull(800, false);
    chassis.turnToHeading(0,500); 

    //third load
    chassis.turnToPoint(133.7, 9.57, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(133.7, 9.57, 700, {.forwards = false, .maxSpeed = 90}, false);

    //move(-20,0,0,50); 
    close(); 
   
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //back up to other goal

    chassis.turnToPoint(132.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,350); 

    cascadeTo(360,false); 

    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //go to other goal (pin)
    chassis.turnToPoint(119, 52, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(119, 52, 400, {.forwards = false, .maxSpeed = 90}, false);
    chassis.moveToPoint(119, 52, 400, {.forwards = false, .maxSpeed = 50}, false);
    move(30,0,0,50); 
    cascadeDownfull(300,true); 
    pros::delay(60); 
    open(); 
    
    chassis.turnToPoint(132, 35.65, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132, 35.65,  700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 

    cascadeDownfull(300,false); 
    chassis.turnToPoint(132, 7.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(132, 7.41, 700, {.forwards = false, .maxSpeed = 90}, false);
    cascade.tare_position();

    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //second goal second pin
    chassis.turnToPoint(132.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,300); 

    cascadeTo(600,false); 

    //go to other goal 
    chassis.turnToPoint(121.57, 52, 500, {.forwards = false, .maxSpeed = 90}, true);
     chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 90}, false);
    chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 50}, false);
    cascadeDown(350,true); 

    open(); 
    chassis.turnToPoint(132, 35.65, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132, 35.65,  700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 
    cascadeDownfull(900, false); 
    
    chassis.turnToPoint(132.5, 11.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.5, 11.41, 700, {.forwards = false, .maxSpeed = 90}, false);


    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //secomd goal third pin
    chassis.turnToPoint(133, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(133, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,350); 

    cascadeTo(800,false); 

    //go to other goal 
    chassis.turnToPoint(121.57, 52, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 90}, false);
    chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 50}, false);

    cascadeDown(200,true); 

    open(); 
    chassis.turnToPoint(132, 35.65, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132, 35.65,  700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 
    cascadeDownfull(1000, false); 


    
    chassis.turnToPoint(133, 11.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(133, 11.41, 700, {.forwards = false, .maxSpeed = 90}, false);



    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //second goal fourth pin

    chassis.turnToPoint(133.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(133.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,350); 

    cascadeTo(1100,false); 

    //go to other goal 
    chassis.turnToPoint(121.57, 52, 500, {.forwards = false, .maxSpeed = 90}, true);
     chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 90}, false);
    chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 50}, false);

    cascadeDown(300,true); 

    open(); 
    chassis.turnToPoint(132, 35.65, 300, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132, 35.65,  700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 


    cascadeDownfull(1200, false); 
    
    chassis.turnToPoint(132.7, 11.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.7, 11.41, 700, {.forwards = false, .maxSpeed = 90}, false);
    cascade.tare_position();
    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //second goal fifth pin
    chassis.turnToPoint(134.49, 25.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(134.49, 25.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,350); 

    cascadeTo(1300,false); 

    chassis.turnToPoint(121.57, 52, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 90}, false);
    chassis.moveToPoint(119.57, 52, 400, {.forwards = false, .maxSpeed = 50}, false);

    pros::delay(250); 
    cascadeDown(250,true); 

    open(); 
    









     //back out of goal
    chassis.turnToPoint(133.5, 35.65, 300, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(133.5, 35.65,  400, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 


    cascadeDownfull(1100, false); 
    
    chassis.turnToHeading(10,400); 

    chassis.turnToPoint(133.5, 57.14, 200, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(133.5, 57.14,  500, {.forwards = true, .maxSpeed = 90}, false);

    biasedSwing(30,127, 200);
    centipede.set_value(true); 
    biasedSwing(30,127, 450);
    move(100,0,0, 200); 
   
    // pros::delay(100);
    
    // spin(650); 
    //pros::delay(200); 
    move(-127,0,0, 850); 




}
void oneGoalAllen() {
    chassis.setPose(0,0,180); 
    
    pros::Task autoclampTask(autoclamp, nullptr);

    centipede.set_value(true); 

    cascadeTo(180,false);  //prev 225

    pros::delay(200); 


    //move to score preload
    chassis.moveToPoint(0,6.5,600,{.forwards = false, .minSpeed = 90}, true);
    pros::delay(200);
    chassis.turnToHeading(270,200); 
    chassis.turnToPoint(23.5, 15, 300, {.forwards = false,.minSpeed = 30}, true);
    chassis.moveToPoint(23.5, 15, 300, {.forwards = false,.minSpeed=70}, false);
    chassis.moveToPoint(23.5, 15, 300, {.forwards = false,.maxSpeed=60}, false);
    move(-20,0,0,100);
    cascadeDownfull(200,true);
    

    //Score preload
    
    pros::delay(50);
    open();
    pros::delay(150);



    // //align to wall pin #1
    
    chassis.moveToPoint(8.27, 10, 400, {}, false);

    centipede.set_value(false); 
    
    cascadeDownfull(300, false); 
    close(); 
    //move(-10,0,0,50); 
    chassis.turnToHeading(314, 400); 

    pros::delay(100); 
    chassis.turnToPoint(15.5, 0, 200, {.forwards = false}, true);
    chassis.moveToPoint(15.5, 0, 600, {.forwards = false, .maxSpeed =70}, false);

    
    // //weirdos movement to grab pin
    biasedSwing(-80, -35, 100);
    open();
    biasedSwing(-85, -30, 550);
    pros::delay(50); 
     //change to like -30 if no vert

    close();
    move(-60, 0,0,200);
    cascadeUp(150,true);
    
    //move(-40,0,0,100); 

    // //back up to align to goal
    chassis.turnToHeading(435, 500, {}, false);
    cascadeUp(300, false); 

    chassis.moveToPoint(33, 2, 500, {.minSpeed=50}, false);

    chassis.turnToHeading(480, 300); 
    
    //move to goal
    chassis.moveToPoint(26.7, 8, 400, {.forwards = false, .minSpeed = 63}, false);
    
    // //score wall pin
    move(-25,0,0,100);
    pros::delay(80); 
    cascadeDown(450); 
    pros::delay(50); 
    open();
    pros::delay(50); 


    // //back up from goal
    chassis.turnToPoint(38.72,-2, 200, {}, true);
    chassis.moveToPoint(38.72,-2,   500, {}, false);


    cascadeTo(5,false);

    //grab close pin
   
    AC = true; 
    max = 80; 
     chassis.turnToHeading(568, 200);
    //moveIntoPin(30); 
    chassis.turnToPoint(44.8, 7.8, 300,{.forwards = false},  true);
    chassis.moveToPoint(44.8, 7.8, 500, {.forwards = false}, false);
    close(); 
    //close(); 
    //pros::delay(100); 
    // searchPin(25, 280, 400);
    // moveIntoPin(15);
    pros::delay(100);
    AC = false; 


    // //  //go to goal
    chassis.turnToHeading(472,400); 
    cascadeTo(700, false);
    chassis.turnToPoint(27.76, 12.39, 200, {.forwards = false}, true);
    chassis.moveToPoint(27.76, 12.39, 1000, {.forwards=false, .maxSpeed = 90}, false);

    //move(-10,0,0,50);
    // //score second 

    cascadeDown(300);
    pros::delay(50); 
    open(); 
    
    //back up to align to third pin
    chassis.turnToPoint(41.38, 13.06, 200, {}, true);
    chassis.moveToPoint(41.38, 13.06, 400, {}, false);
    cascadeDownfull(400, false); 
    chassis.turnToHeading(500,400); 

    //get third pin
    AC = true; 
    max = 70; 
    chassis.turnToPoint(25.28, 33.37, 200, {.forwards = false}, true);
    chassis.moveToPoint(25.28, 33.37,600, {.forwards = false}, false);
    pros::delay(200); 

    AC = false; 
    close(); 
    // chassis.turnToHeading(360, 200); 

    // cascadeUp(800, false); 

    // chassis.turnToPoint(21.37, 20.4, 300, {.forwards = false}, true);
    // chassis.moveToPoint(21.37, 20.4, 800, {.forwards = false, .maxSpeed = 60}, false);

    // pros::delay(100); 
    // cascadeDown(700); 



}
// }
void allenAuton() {
//setup
chassis.setPose(0,0,180); 
    
    pros::Task autoclampTask(autoclamp, nullptr);

    centipede.set_value(true); 

    cascadeTo(180,false);  //prev 225

    pros::delay(200); 


    //move to score preload
    chassis.moveToPoint(0,6.5,600,{.forwards = false, .minSpeed = 90}, true);
    pros::delay(200);
    chassis.turnToHeading(270,200); 
    chassis.turnToPoint(23.5, 15, 300, {.forwards = false,.minSpeed = 30}, true);
    chassis.moveToPoint(23.5, 15, 300, {.forwards = false,.minSpeed=70}, false);
    chassis.moveToPoint(23.5, 15, 300, {.forwards = false,.maxSpeed=60}, false);
    move(-20,0,0,100);
    cascadeDownfull(200,true);
    

    //Score preload
    
    pros::delay(50);
    open();
    pros::delay(150);



    // //align to wall pin #1
    
    chassis.moveToPoint(8.27, 10, 400, {}, false);

    centipede.set_value(false); 
    
    cascadeDownfull(300, false); 
    close(); 
    //move(-10,0,0,50); 
    chassis.turnToHeading(314, 400); 

    pros::delay(100); 
    chassis.turnToPoint(15.5, 0, 200, {.forwards = false}, true);
    chassis.moveToPoint(15.5, 0, 600, {.forwards = false, .maxSpeed =70}, false);

    
    // //weirdos movement to grab pin
    biasedSwing(-80, -35, 100);
    open();
    biasedSwing(-85, -30, 500);
    pros::delay(100); 
    move(-60, 0,0,100); //change to like -30 if no vert

    close();
    
    cascadeUp(150,true);
    
    //move(-40,0,0,100); 

    // //back up to align to goal
    chassis.turnToHeading(435, 500, {}, false);
    cascadeUp(300, false); 

    chassis.moveToPoint(33, 2, 500, {.minSpeed=50}, false);

    chassis.turnToHeading(480, 300); 
    
    //move to goal
    chassis.moveToPoint(26.7, 8, 400, {.forwards = false, .minSpeed = 63}, false);
    
    // //score wall pin
    move(-25,0,0,100);
    pros::delay(80); 
    cascadeDown(450); 
    pros::delay(50); 
    open();
    pros::delay(50); 


    // //back up from goal
    chassis.turnToPoint(38.72,-2, 200, {}, true);
    chassis.moveToPoint(38.72,-2,   500, {}, false);


    cascadeTo(5,false);

    //grab close pin
   
    AC = true; 
    max = 80; 
     chassis.turnToHeading(568, 200);
    //moveIntoPin(30); 
    chassis.turnToPoint(44.8, 7.8, 300,{.forwards = false},  true);
    chassis.moveToPoint(44.8, 7.8, 500, {.forwards = false}, false);
    close(); 
    //close(); 
    //pros::delay(100); 
    // searchPin(25, 280, 400);
    // moveIntoPin(15);
    pros::delay(100);
    AC = false; 

//  //go to goal
    // chassis.turnToHeading(465,1000); 
    cascadeTo(400, false);
    chassis.turnToPoint(45.3, 33.53, 200, {.forwards = false}, true);
    chassis.moveToPoint(45.3, 33.53, 1000, {.forwards=false, .maxSpeed = 90}, false);

    //move(-10,0,0,50);
    // //score second 

    cascadeDown(200);
    pros::delay(50); 
    open(); 
    
    
    //chassis.turnToHeading(180,400); 

    //distanceReset(NONE, NONE, LEFT, NONE, 100);
    // // //back up to align to third pin
    chassis.turnToPoint(46.62, 21.14, 200, {}, true);
    chassis.moveToPoint(46.62, 21.14, 400, {}, false);

    cascadeDownfull(400, false); 
    chassis.turnToHeading(487, 300); 

    //get third pin
    AC = true; 
    max = 70; 
    chassis.turnToPoint(22, 36.6, 200, {.forwards = false}, true);
    chassis.moveToPoint(22, 36.6, 600, {.forwards = false}, false);
    pros::delay(200); 

    AC = false; 
    close(); 
    chassis.turnToHeading(433, 200); 

    cascadeUp(400, false); 

    chassis.turnToPoint(-24.73, 16, 400, {.forwards = false}, true);
    chassis.moveToPoint(-24.73, 16, 1050, {.forwards = false, .minSpeed = 90}, false);

    pros::delay(50); 
    cascadeDown(650); 





}
void ttp()
{
    // chassis.setPose(0,0,180); 
    // open();
    // // turnToPin(110, 135, 800, 700);
    // chassis.turnToHeading(chassis.getPose().theta, 600,{},true);   // hold the current heading, async
    // moveIntoPin(800);
    // close();
    downUntilScore(3000);
    cascadeDownfull(300,false);

}

void testyFar() {
    //setup
    chassis.setPose(0,0,180); 
    pros::Task autoclampTask(autoclamp, nullptr);

    //spin toggle
    spin(650); 
  //  centipede.set_value(true); 
    //lift up cascade
    cascadeTo(225,false); //prev 325

    //move to score preload
    chassis.moveToPoint(0,6,500,{.forwards = false, .minSpeed = 90}, false);
   

    chassis.turnToPoint(-20, 16.7, 300, {.forwards = false,.minSpeed = 50}, true);
    chassis.moveToPoint(-20, 16, 750, {.forwards = false,.maxSpeed=70}, false);
   
    pros::delay(50);
    move(-20,0,0,40);
    // pros::delay(100);

    //Score preload
    cascadeDownfull(300);
    open();

   // centipede.set_value(false);

    // //align to wall pin #1
    chassis.turnToPoint(-0.5, 15.8, 200, {}, true);
    chassis.moveToPoint(-0.5, 15.8, 400, {}, false);
    close();
    
    chassis.turnToHeading(52, 150); 

    cascadeDownfull(300, false); 
    chassis.turnToPoint(-13.3, 3.9, 400, {.forwards = false}, true);
    chassis.moveToPoint(-13.3, 3.9, 550, {.forwards = false}, false);

    
    // chassis.waitUntilDone();
    
    // //weirdos movement to grab pin
    biasedSwing(-30, -75, 200);
    open();
    biasedSwing(-30, -75, 550);
    move(-65, 0,0,50); //change to like -30 if no vert
    close();
    move(-65, 0,0,150);
    //pros::delay(50); 

    //out
    chassis.turnToHeading(72.8, 400); 
    cascadeUp(400,false); 

    //back up 
    chassis.turnToPoint(-2.37, 7.87, 150, {.forwards = true, .minSpeed=60}, true);
    chassis.moveToPoint(-2.37, 7.87, 800, {.forwards = true, .maxSpeed=70}, false);

    //align to goal 
    chassis.turnToHeading(115, 200); 

    chassis.turnToPoint(-15.67, 13.32, 400, {.forwards = false, .minSpeed=60}, true);
    chassis.moveToPoint(-15.67, 13.32,  800, {.forwards = false, .maxSpeed=60}, false);

    move(-50,0,0,50); 
    cascadeDown(300, true); 
    pros::delay(50);
    open(); 

   
    chassis.turnToPoint(-1, 13.09, 150, {.forwards = true, .minSpeed=60}, true);
    chassis.moveToPoint(-1, 13.09, 600, {.forwards = true, .maxSpeed=80}, false);
    cascadeDown(700, false); 


     //chassis.turnToHeading(-45, 300); 
     close(); 

     //go to wall
    chassis.turnToPoint(20, 1, 300, {.forwards = false, .maxSpeed=80}, true);
    chassis.moveToPoint(20, 1,  800, {.forwards = false, .maxSpeed=80}, false);
    
    //weirdos movement to grab pin (mirrored)
    biasedSwing(-75, -20, 480);

    open();
    biasedSwing(-75, -30, 250);

    move(-65, 0,0, 100); //change to like -30 if no vert prev 200

    close();
    move(-65, 0,0,140);
    //resetYBack(100);
    cascadeUp(275,false);

    chassis.turnToHeading(-90, 300); 

    chassis.turnToPoint(11, 3, 200, {.forwards = true, .minSpeed=60}, true);
    chassis.moveToPoint(11, 3, 600, {.forwards = true, .minSpeed=60}, false);

    cascadeUp(300,false);

    chassis.turnToHeading(-113, 200); 

    chassis.turnToPoint(32, 16, 200, {.forwards = false, .minSpeed=60}, true);
    chassis.moveToPoint(32, 16, 800, {.forwards = false, .maxSpeed=60}, false);
    pros::delay(80); 
    cascadeDown(500,true); 

    // pros::delay(50); 

    // open(); 


}

void farDoubleWallPin() {
    //setup
    chassis.setPose(0,0,180); 
    pros::Task autoclampTask(autoclamp, nullptr);

    //spin toggle
    spin(600); 
  //  centipede.set_value(true); 
    //lift up cascade
    cascadeTo(225,false); //prev 325

    //move to score preload
    chassis.moveToPoint(0,6,500,{.forwards = false, .minSpeed = 90}, false);
   

    chassis.turnToPoint(-20, 16.7, 300, {.forwards = false,.minSpeed = 50}, true);
    chassis.moveToPoint(-20, 16.7, 750, {.forwards = false,.maxSpeed=70}, false);
   
    pros::delay(50);
    move(-20,0,0,60);
    // pros::delay(100);

    //Score preload
    cascadeDownfull(300);
    open();

   // centipede.set_value(false);

    // //align to wall pin #1
    chassis.turnToPoint(-0.5, 15.8, 200, {}, false);
    chassis.moveToPoint(-0.5, 15.8, 400, {}, false);
    close();
    
    chassis.turnToHeading(52, 200); 

    cascadeDownfull(300, false); 
    chassis.turnToPoint(-13.3, 3.9, 400, {.forwards = false}, true);
    chassis.moveToPoint(-13.3, 3.9, 550, {.forwards = false}, false);

    
    // chassis.waitUntilDone();
    
    // //weirdos movement to grab pin
    biasedSwing(-30, -75, 200);
    open();
    biasedSwing(-30, -75, 550);
    move(-65, 0,0,100); //change to like -30 if no vert
    close();
    move(-65, 0,0,150);
    //pros::delay(50); 

    //out
    chassis.turnToHeading(72.8, 400); 
    cascadeUp(400,false); 

    //back up 
    chassis.turnToPoint(-2.37, 7.87, 150, {.forwards = true, .minSpeed=60}, true);
    chassis.moveToPoint(-2.37, 7.87, 800, {.forwards = true, .maxSpeed=70}, false);

    //align to goal 
    chassis.turnToHeading(115, 300); 

    chassis.turnToPoint(-15.67, 13.32, 150, {.forwards = false, .minSpeed=60}, true);
    chassis.moveToPoint(-15.67, 13.32,  800, {.forwards = false, .maxSpeed=60}, false);

    move(-50,0,0,100); 
    cascadeDown(300, true); 
    pros::delay(50);
    open(); 

   
    chassis.turnToPoint(-1, 13.09, 200, {.forwards = true, .minSpeed=60}, true);
    chassis.moveToPoint(-1, 13.09, 600, {.forwards = true, .maxSpeed=80}, false);
    cascadeDown(700, false); 


     //chassis.turnToHeading(-45, 300); 
     close(); 

     //go to wall
    chassis.turnToPoint(20, 1.5, 300, {.forwards = false, .maxSpeed=80}, true);
    chassis.moveToPoint(20, 1.5,  800, {.forwards = false, .maxSpeed=80}, false);
    
    //weirdos movement to grab pin (mirrored)
    biasedSwing(-75, -20, 450);

    open();
    biasedSwing(-75, -30, 250);

    move(-65, 0,0, 200); //change to like -30 if no vert

    close();
    move(-65, 0,0,140);
    //resetYBack(100);
    cascadeUp(275,false);

    chassis.turnToHeading(-90, 500); 

    chassis.turnToPoint(11, 3, 200, {.forwards = true, .minSpeed=60}, true);
    chassis.moveToPoint(11, 3, 600, {.forwards = true, .minSpeed=60}, false);

    cascadeUp(350,false);

    chassis.turnToHeading(-113, 300); 

    chassis.turnToPoint(32, 16, 200, {.forwards = false, .minSpeed=60}, true);
    chassis.moveToPoint(32, 16, 800, {.forwards = false, .maxSpeed=60}, false);
    pros::delay(80); 
    cascadeDown(550,true); 

    // pros::delay(50); 

    // open(); 

  
}
