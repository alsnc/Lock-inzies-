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


void moveIntoPin(int count)
{
    int start = 0;
    while(closed == false && start <= count) 
    {
        move(-20,0,0,25);
        start++;
        pros::delay(10);
    }
}
void resetXYFrontLeft(int time)
{
    const double MAX_VALID_MM = 2000;

    // Front sensor offsets (from your original code: +6 forward, 0.25 right)
    const double F_FWD   = 6.0;
    const double F_RIGHT = 0.25;

    // Left sensor offsets
    const double L_FWD   = -0.5;
    const double L_RIGHT = -4.75;

    double frontTotal = 0, leftTotal = 0;
    int frontSamples = 0, leftSamples = 0;
    int startTime = pros::millis();

    while (pros::millis() - startTime < time)
    {
        double f = frontDistance.get();
        double l = leftDistance.get();

        if (f > 0 && f < MAX_VALID_MM) { frontTotal += f; frontSamples++; }
        if (l > 0 && l < MAX_VALID_MM) { leftTotal  += l; leftSamples++;  }

        pros::delay(10);
    }

    lemlib::Pose pose = chassis.getPose();
    double th = pose.theta * M_PI / 180.0;

    double x = pose.x;
    double y = pose.y;

    // Front sensor -> Y (wall at y = 0)
    if (frontSamples > 0)
    {
        double d = (frontTotal / frontSamples) * 0.0394;   // mm -> inches
        y = -d * cos(th) - F_FWD * cos(th) + F_RIGHT * sin(th);
    }

    // Left sensor -> X (wall at x = 144), same math as resetXLeft
    if (leftSamples > 0)
    {
        double d = (leftTotal / leftSamples) * 0.0394;
        x = 144 + d * cos(th) - L_RIGHT * cos(th) - L_FWD * sin(th);
    }

    chassis.setPose(x, y, pose.theta);   // heading unchanged
}
double getHeadingDifference(double current, double start)
{
    double difference = current - start;

    while (difference > 180)
        difference -= 360;

    while (difference < -180)
        difference += 360;

    return difference;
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
    // //lift up cascade
    cascadeTo(225,false);  //prev 225

    pros::delay(100); 


    //move to score preload
    chassis.moveToPoint(0,6.5,600,{.forwards = false, .minSpeed = 90}, true);
    pros::delay(200);
    chassis.turnToHeading(270,500); 
    chassis.turnToPoint(21.55, 6.82, 300, {.forwards = false,.minSpeed = 50}, true);
    chassis.moveToPoint(21.55, 6.82, 515, {.forwards = false,.minSpeed=70}, false);
    move(-10,0,0,100);

    //Score preload
    cascadeDown(250);
    open();
    pros::delay(300);

    //move out of preload
    chassis.turnToPoint(9.57, 4.633, 300); 
    chassis.moveToPoint(9.57, 4.633, 600); 
    chassis.turnToHeading(216, 600);
    centipede.set_value(false); 
    cascadeDown(200); 

    AC = true; 
    max = 65; 
    
    //move to first pin
    chassis.turnToPoint(24.55, 27.65, 300, {.forwards = false}, true);
    chassis.moveToPoint(24.55, 27.65, 950, {.forwards = false}, false);
    close(); 
    pros::delay(100);
    AC = false; 

    cascadeUp(370, false); 
    chassis.turnToHeading(355, 600); 

    chassis.turnToPoint(25.05, 6.25, 300, {.forwards = false}, true);
    chassis.moveToPoint(25.05, 6.25, 1000, {.forwards = false}, false);

    //score first pin
    cascadeDown(300); 

    open(); 
    pros::delay(50); 

    //align to second pin    
    chassis.turnToPoint(24, 22.28, 1000, {.forwards = true}, true);
    chassis.moveToPoint(24, 22.28, 1000, {.forwards = true}, false);
    cascadeDown(500,false); 
    chassis.turnToHeading(300.23, 600); 

    //go to second pin
    AC = true; 
    max = 65; 
    chassis.turnToPoint(50.92, 5.9, 1000, {.forwards = false}, true);
    chassis.moveToPoint(50.92, 5.9, 1000, {.forwards = false}, false);
    close(); 
    AC = false; 
    pros::delay(100); 

    //align to goal
    chassis.turnToHeading(444, 400); 
    cascadeUp(560,false); 

    //move to goal 
    chassis.turnToPoint(24.9, 6.4, 200, {.forwards = false}, true);
    chassis.moveToPoint(24.74, 6.4,  700, {.forwards = false}, false);

    cascadeDown(350); 
    open(); 


    //loader 1 x1
    chassis.turnToPoint(54.99,7.9, 500, {.forwards = true}, true);
    chassis.moveToPoint(54.99,7.9, 1000, {.forwards = true}, false);
    cascadeDown(500, false); 
    chassis.turnToHeading(360,300); 
    chassis.turnToPoint(61.43,-14.93, 500, {.forwards = false}, true);
    chassis.moveToPoint(61.43,-14.93,1000, {.forwards = false}, false);

    move(-50,0,0,150); 
    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);

    pros::delay(100); 
    //go out

    chassis.turnToPoint(133, 20.97, 1000, {.forwards = true}, true);
    chassis.moveToPoint(133, 20.97, 1000, {.forwards = true}, false);
    chassis.turnToHeading(451, 600); 

    cascadeTo(1100, false); 

    //move to goal
    chassis.turnToPoint(99, 27.8, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(99, 27.8, 800, {.forwards = false, .maxSpeed = 90}, false);
    move(-60,0,0,150); 
    cascadeDown(300,true); 
    open(); 

    //go back second load

    chassis.turnToPoint(128.83, 28, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(128.83, 28,  800, {.forwards = true, .maxSpeed = 90}, false);

    cascadeTo(0,false); 
    chassis.turnToHeading(0,700); 

    // 1 x2 
    chassis.turnToPoint(132.55, 9.07, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.55, 9.07, 700, {.forwards = false, .maxSpeed = 90}, false);
    
    move(-50,0,0,150); 
    close(); 

    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);

     pros::delay(100); 
    //go out

    chassis.turnToPoint(131, 20.97, 200, {.forwards = true}, true);
    chassis.moveToPoint(131, 20.97, 1000, {.forwards = true}, false);
    chassis.turnToHeading(451, 600); 

    cascadeTo(1400,false); 

    //move to goal
    chassis.turnToPoint(99, 27.8, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(99, 27.8, 800, {.forwards = false, .maxSpeed = 90}, false);
    move(-50,0,0,150); 

    cascadeDown(200,true); 
    open(); 

    //go back to third
    chassis.turnToPoint(128.83, 28, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(128.83, 28,  800, {.forwards = true, .maxSpeed = 90}, false);

    cascadeTo(0, false); 
    chassis.turnToHeading(0,700); 

    //third load
    chassis.turnToPoint(132.55, 9.07, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.55, 9.07, 700, {.forwards = false, .maxSpeed = 90}, false);

    move(-50,0,0,150); 
    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //back up to other goal

    chassis.turnToPoint(132.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,600); 

    cascadeTo(300,false); 

    
    //go to other goal (pin)
    chassis.turnToPoint(121.57, 54, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(121.57, 54, 700, {.forwards = false, .maxSpeed = 90}, false);


    cascadeDown(200,true); 
    move(20,0,0,100); 
    open(); 
    
    chassis.turnToPoint(127.45, 44.66, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(127.45, 44.66, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 

    cascadeTo(0,false); 
    chassis.turnToPoint(131, 11.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(131, 11.41, 700, {.forwards = false, .maxSpeed = 90}, false);
    cascade.tare_position();

    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //second goal second pin
    chassis.turnToPoint(132.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,600); 

    cascadeTo(400,false); 

    //go to other goal 
    chassis.turnToPoint(121.57, 54, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(121.57, 54, 700, {.forwards = false, .maxSpeed = 90}, false);

    cascadeDown(200,true); 

    open(); 
    chassis.turnToPoint(127.45, 44.66, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(127.45, 44.66, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 
    cascadeTo(0,false); 
    cascade.tare_position();
    
    chassis.turnToPoint(131.7, 11.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(131.7, 11.41, 700, {.forwards = false, .maxSpeed = 90}, false);


    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //secomd goal third pin
    chassis.turnToPoint(132.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,600); 

    cascadeTo(800,false); 

    //go to other goal 
    chassis.turnToPoint(121.57, 54, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(121.57, 54, 700, {.forwards = false, .maxSpeed = 90}, false);

    cascadeDown(200,true); 

    open(); 
    chassis.turnToPoint(127.45, 44.66, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(127.45, 44.66, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 
    cascadeTo(0,false); 

    
    chassis.turnToPoint(131.7, 11.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(131.7, 11.41, 700, {.forwards = false, .maxSpeed = 90}, false);



    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //second goal fourth pin

    chassis.turnToPoint(132.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,600); 

    cascadeTo(1100,false); 

    //go to other goal 
    chassis.turnToPoint(121.57, 54, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(121.57, 54, 700, {.forwards = false, .maxSpeed = 90}, false);

    cascadeDown(700,true); 

    open(); 
    chassis.turnToPoint(127.45, 44.66, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(127.45, 44.66, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(-1,300); 

    cascadeTo(0,false); 
    
    
    chassis.turnToPoint(131.7, 11.41, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(131.7, 11.41, 700, {.forwards = false, .maxSpeed = 90}, false);
    cascade.tare_position();
    close(); 
    controller.rumble("."); 
    distanceReset(BACK, NONE, RIGHT, NONE, 100);
    //second goal fifth pin
    chassis.turnToPoint(132.49, 27.92, 500, {.forwards = true, .maxSpeed = 90}, true);
    chassis.moveToPoint(132.49, 27.92, 700, {.forwards = true, .maxSpeed = 90}, false);

    chassis.turnToHeading(160,600); 

    cascadeTo(1400,false); 

    chassis.turnToPoint(121.57, 54, 500, {.forwards = false, .maxSpeed = 90}, true);
    chassis.moveToPoint(121.57, 54, 700, {.forwards = false, .maxSpeed = 90}, false);

    cascadeDown(200,true); 

    open(); 
    









     //back out of goal
    chassis.turnToPoint(118.76,45.87, 300, {.forwards = true}, true);
    chassis.moveToPoint(118.76,45.87,  1000, {.forwards = true,.minSpeed = 40}, false);
    cascadeTo(0,false);

    chassis.turnToHeading(0,500); 

    chassis.turnToPoint(121.53, 63.40, 300, {}, true); 
    chassis.moveToPoint(121.53, 63.40, 600, {.minSpeed=90}, false); 

    biasedSwing(-10,127,600); 

    move(30,0,0,600); 

    spin(650);
    move(-127,0,0,850); 

}

// }
void allenAuton() {
//setup
    chassis.setPose(0,0,180); 
    
    pros::Task autoclampTask(autoclamp, nullptr);

    centipede.set_value(true); 
    // //lift up cascade
    cascadeTo(225,false);  //prev 225

    pros::delay(100); 
    //move to score preload
    chassis.moveToPoint(0,6.5,600,{.forwards = false, .minSpeed = 90}, true);
    pros::delay(200);
    chassis.turnToHeading(270,500); 
    chassis.turnToPoint(21.55, 6.82, 300, {.forwards = false,.minSpeed = 50}, true);
    chassis.moveToPoint(21.55, 6.82, 515, {.forwards = false,.minSpeed=70}, false);
    move(-10,0,0,100);

    // //Score preload
    // //cascadeTo(35);
    cascadeDown(250);
    open();
    pros::delay(300);

    // //align to wall pin #1
    
    chassis.moveToPoint(13.5, 6.86, 400, {.minSpeed=100}, false);
    centipede.set_value(false); 
    
    cascadeDown(300); 
    close(); 
    move(-10,0,0,50); 
    chassis.turnToHeading(316, 400); 
    chassis.turnToPoint(20.5, -10.2, 200, {.forwards = false}, true);
    chassis.moveToPoint(20.5, -10.2, 1000, {.forwards = false, .maxSpeed =70}, false);

  //  centipede.set_value(true); 
    chassis.waitUntilDone();
    

    
    // //weirdos movement to grab pin
    biasedSwing(-80, -35, 200);
    
    open();
    biasedSwing(-75, -30, 550);
    
    move(-70, 0,0,300); //change to like -30 if no vert

    close();
    
    cascadeUp(150,true);
    
    move(-40,0,0,100); 

    // //back up to align to goal
    chassis.turnToHeading(437, 500);
    cascadeTo(500, false); //prev 500
    chassis.moveToPoint(22, -9.29, 500, {.minSpeed=50}, false);

    chassis.turnToHeading(475.77, 800); 
    
    // // //move to goal
    chassis.turnToPoint(19.12, 0, 300, {.forwards=false}, false);
    chassis.moveToPoint(19.12, 0, 400, {.forwards = false, .minSpeed = 63}, false);
    
    // //score wall pin
    move(-25,0,0,100);
    
    cascadeDown(300); 
    pros::delay(50); 
    open();
    pros::delay(100); 


    // // //back up from goal
    // chassis.turnToPoint(32.03,-8, 400, {}, true);
    // chassis.moveToPoint(32.03,-8,  500, {}, false);
    cascadeTo(5,false);

    //grab close pin
   
    AC = true; 
    max = 60; 
    chassis.turnToHeading(506,500); 
    chassis.turnToPoint(26.5, -8, 300,{},  true);
    chassis.moveToPoint(26.5, -8,  500, {}, false);


    chassis.turnToHeading(567,500); 
    cascadeDown(200); 
    chassis.turnToPoint(38.87, 0.3, 300,{.forwards = false},  true);
    chassis.moveToPoint(38.87, 0.3, 500, {.forwards = false}, false);
    close(); 
    pros::delay(100); 
    // // searchPin(25, 280, 400);
    // // moveIntoPin(15);
    // pros::delay(100);
    // cascadeUp(100);

     //go to goal
    // chassis.turnToHeading(465,1000); 
    cascadeTo(560, false);
    chassis.turnToPoint(38.91, 27, 200, {.forwards = false}, true);
    chassis.moveToPoint(38.91, 27, 1000, {.forwards=false, .maxSpeed = 90}, false);

    move(-10,0,0,50);
    // //score second 

    cascadeDown(300);
    pros::delay(50); 
    open(); 

    //back up to align to third pin

    chassis.moveToPoint(37.58, 17.386, 400, {}, false);

    cascadeDown(400); 
    chassis.turnToHeading(472, 300); 

    //get third pin
    chassis.turnToPoint(14.1, 29.2, 200, {.forwards = false}, true);
    chassis.moveToPoint(14.1, 29.2, 600, {.forwards = false}, false);
   

    close(); 
    chassis.turnToHeading(422, 800); 

    cascadeUp(400, true); 

    chassis.turnToPoint(-32.74, 1.681, 200, {.forwards = false}, true);
    chassis.moveToPoint(-32.74, 1.681, 1000, {.forwards = false}, false);





}


// void farSidePreload()
// {
//     //setup
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false);

//     chassis.moveToPoint(0, 14, 1000, {.forwards = false}, false);
//     chassis.turnToPoint(21, 14, 1000, {.forwards = false}, false);
//     chassis.moveToPoint(21, 14, 1000, {.forwards = false}, false);

//     cascadeDown(100);
//     open();

//}

// void mill1() {
    
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false);

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.7, 17, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(15.7, 17, 600, {.forwards = false,.minSpeed=80}, false);
//     // //Back up into goal
//     move(-10,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     cascadeDown(250);
//     open();
//     pros::delay(300);

//     //align to wall pin #1
    
//     chassis.moveToPoint(9.5, 13, 400, {.minSpeed=100}, false);
//     close();
    
//     cascadeTo(5,false);
//     chassis.turnToPoint(17, -3, 400, {.forwards = false}, true);
//     chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
//     //chassis.moveToPoint(25, 0.2, 500, {.forwards = false,.maxSpeed = 40}, false);


//     //weirdos movement to grab pin
//     biasedSwing(-80, -35, 200);
    
//     open();
//     biasedSwing(-75, -30, 550);
    
//     move(-70, 0,0,300); //change to like -30 if no vert

//     close();
//     //move(-65, 0,0,300);
//     resetYBack(100);
    
//     cascadeUp(150,true);
    


// void allenAutonthreepingoal()
// {
// //setup
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false);  //prev 225

//     //move to score preload
//     chassis.moveToPoint(0,8,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.7, 17, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(15.7, 17, 600, {.forwards = false,.minSpeed=80}, false);
//     // //Back up into goal
//     move(-10,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     cascadeDown(250);
//     open();
//     pros::delay(300);

//     //align to wall pin #1
    
//     chassis.moveToPoint(9.5, 13, 400, {.minSpeed=100}, false);
//     close();
    
//     cascadeTo(5,false);
//     chassis.turnToPoint(17, -3, 400, {.forwards = false}, true);
//     chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
//     //chassis.moveToPoint(25, 0.2, 500, {.forwards = false,.maxSpeed = 40}, false);


//     //weirdos movement to grab pin
//     biasedSwing(-80, -35, 200);
    
//     open();
//     biasedSwing(-75, -30, 550);
    
//     move(-70, 0,0,300); //change to like -30 if no vert

//     close();
//     //move(-65, 0,0,300);
//     resetYBack(100);
    
//     cascadeUp(150,true);
    

//     //back up to align to goal
//     chassis.turnToPoint(43.18,7.75, 500, {.minSpeed=60}, false);
//     cascadeTo(500, false); //prev 500
//     chassis.moveToPoint(43.18, 7.75, 500, {.minSpeed=50}, false);
    
//     //move to goal
//     chassis.turnToPoint(34, 18, 300, {.forwards=false}, false);
//     chassis.moveToPoint(34, 18, 400, {.forwards = false, .minSpeed = 60}, false);
    
//     //score wall pin
//     move(-20,0,0,150);
    
//     cascadeDown(300); 
    
//     open();


//     // //back up from goal
//     chassis.turnToPoint(40,11, 400, {}, true);
//     chassis.moveToPoint(40,11, 500, {}, false);
//     cascadeTo(5,false);

//     //grab close pin
//     AC = true;
//     max = 65; 

//     chassis.turnToPoint(47, 23, 400, {.forwards = false, .minSpeed = 50}, true);
//     chassis.moveToPoint(47, 23, 500, {.forwards = false, .maxSpeed = 35}, false);
//     searchPin(25, 280, 400);
//     moveIntoPin(15);
//     pros::delay(100);
//     cascadeUp(100);

//     //go to goal
    
//     cascadeTo(500, false);
//     chassis.turnToPoint(36, 23, 200, {.forwards = false}, true);
//     chassis.moveToPoint(36, 23, 500, {.forwards=false, .minSpeed = 70}, false);
//     //score fourth pin
//     AC = false;
//     move(-40,0,0,150);
//     pros::delay(200); 
//     cascadeTo(5, false); 
    
//     open();

//     // //align to last pin
//     chassis.turnToPoint(54, 31, 500);
//     chassis.moveToPoint(54, 31, 500, {}, false);

//     cascadeDown(200, false);
//     open();
//     AC = true;

//     chassis.turnToPoint(25, 54, 250, {.forwards = false}, true);
//     chassis.moveToPoint(25, 54, 550, {.forwards = false}, false);
    
//     // // //go to pin and pick up (auto clamp)
//     searchPin(25, 260, 1000);
//     move(-20,0,0,150);
//     moveIntoPin(20);
//     pros::delay(100);
//     cascadeTo(100,true);


//     chassis.turnToPoint(-12.63, 33.54, 300, {.forwards = false}, true);
//     chassis.moveToPoint(-12.63, 33.54, 1000, {.forwards = false, .minSpeed = 80}, false);

//     cascadeDown(300); 
     


// }

// void wrongAllenAuton()
// {
//     //JUST FOR TESTING - ALL CASCADE VALUES ARE WRONG
//     //setup
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(350,false);  //prev 225

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.7, 17, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(15.7, 17, 600, {.forwards = false,.minSpeed=80}, false);
//     // //Back up into goal
//     move(-10,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     cascadeDown(250);
//     open();
//     pros::delay(300);

//     //align to wall pin #1
    
//     chassis.moveToPoint(9.5, 13, 400, {.minSpeed=100}, false);
//     close();
    
//     cascadeTo(5,false);
//     chassis.turnToPoint(17, -3, 400, {.forwards = false}, true);
//     chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
//     //chassis.moveToPoint(25, 0.2, 500, {.forwards = false,.maxSpeed = 40}, false);


//     //weirdos movement to grab pin
//     biasedSwing(-80, -35, 200);
    
//     open();
//     biasedSwing(-75, -30, 550);
    
//     move(-70, 0,0,300); //change to like -30 if no vert

//     close();
//     //move(-65, 0,0,300);
//     resetYBack(100);
    
//     cascadeUp(150,true);
    

//     //back up to align to goal
//     chassis.turnToPoint(43.18,7.75, 500, {.minSpeed=60}, false);
//     cascadeTo(650, false); //prev 500
//     chassis.moveToPoint(43.18, 7.75, 500, {.minSpeed=50}, false);
    
//     //move to goal
//     chassis.turnToPoint(30, 22, 300, {.forwards=false}, false);
//     chassis.moveToPoint(30, 22, 400, {.forwards = false, .minSpeed = 60}, false);
    
//     //score wall pin
//     move(-20,0,0,150);
    
//     cascadeDown(300); 
    
//     open();


//     // //back up from goal
//     chassis.turnToPoint(38,11, 400, {}, true);
//     chassis.moveToPoint(38,11, 500, {}, false);
//     cascadeTo(5,false);

//     //grab close pin
//     AC = true;
//     max = 80; 

//     chassis.turnToPoint(46, 23, 400, {.forwards = false, .minSpeed = 50}, true);
//     chassis.moveToPoint(47, 23, 500, {.forwards = false, .maxSpeed = 35}, false);
//     searchPin(25, 280, 400);
//     moveIntoPin(15);
//     pros::delay(100);
//     cascadeUp(100);

//     //go to goal
    
//     cascadeTo(500, false);
//     chassis.turnToPoint(48, 48, 200, {.forwards = false}, true);
//     chassis.moveToPoint(49, 48, 500, {.forwards=false, .minSpeed = 70}, false);
//     //score fourth pin
//     AC = false;
//     move(-40,0,0,350);
    
//     cascadeDown(200); 
    
//     open();
//     resetXYFrontLeft(100);

//     //align to last pin
//     chassis.turnToPoint(120.4, 31.45, 250, {}, true);
//     chassis.moveToPoint(120.4, 31.45, 300, {.minSpeed = 50}, false);
//     cascadeDown(200, false);
//     open();
//     AC = true;

//     // //go to pin and pick up (auto clamp)
//     chassis.turnToPoint(101.8, 45.35, 450, {.forwards=false}, false);
//     chassis.moveToPoint(101.68, 45.35, 600, {.forwards=false,.maxSpeed = 65}, false);
//     searchPin(25, 260, 1000);
//     move(-20,0,0,150);
//     moveIntoPin(20);
//     pros::delay(100);
//     cascadeTo(200,true);

//     //move to third goal
//     chassis.turnToPoint(55.1, 28.5, 350, {.forwards = false}, true);
//     cascadeTo(300,false);
//     chassis.moveToPoint(55.1, 28, 1100, {.forwards = false, .minSpeed = 70}, false);
//     //score final pin
//     AC = false;
//     move(-20,0,0,250);
    
//     cascadeDown(150); 
//     open();
// }

// void allenAutonOneGoal()
// {
//     //setup
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false);  //prev 225

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.5, 18.5, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(15.5, 18.5, 600, {.forwards = false,.minSpeed=80}, false);
//     // //Back up into goal
//     move(-10,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     cascadeDown(250);//250
//     open();
//     pros::delay(300);

//     //align to wall pin #1
    
//     chassis.moveToPoint(9.5, 13, 400, {.minSpeed=100}, false);
//     close();
    
//     cascadeTo(5,false);
//     chassis.turnToPoint(17, -3, 500, {.forwards = false}, true);
//     chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
//     //chassis.moveToPoint(25, 0.2, 500, {.forwards = false,.maxSpeed = 40}, false);


//     //weirdos movement to grab pin
//     biasedSwing(-75, -30, 200);
    
//     open();
//     biasedSwing(-75, -30, 550);
    
//     move(-65, 0,0,300); //change to like -30 if no vert

//     close();
//     move(-65, 0,0,200);
//     resetYBack(100);
    
//     cascadeUp(150,true);
    

//     //back up to align to goal
//     chassis.turnToPoint(43.18,7.75, 500, {.minSpeed=50}, false);
//     cascadeTo(400, false); //prev 400
//     chassis.moveToPoint(43.18, 7.75, 500, {.minSpeed=50}, false);
    
//     //move to goal
//     chassis.turnToPoint(30, 24, 350, {.forwards=false}, false);
//     chassis.moveToPoint(30, 24, 400, {.forwards = false, .minSpeed = 60}, false);
    
//     //score wall pin
//     move(-20,0,0,150);
//     cascadeDown(200); //200
//     open();
//     pros::delay(150);

//     // //back up from goal
//     chassis.turnToPoint(42,9, 500, {}, true);
//     chassis.moveToPoint(42,9, 500, {}, false);
//     cascadeTo(5,false);

//     //grab close pin
//     AC = true;
//     max = 60; 

//     chassis.turnToPoint(45.1, 24.3, 400, {.forwards = false, .minSpeed = 50}, true);
//     chassis.moveToPoint(45.1, 24.3, 500, {.forwards = false, .maxSpeed = 35}, false);
//     searchPin(25, 280, 400);
//     moveIntoPin(30);
    
//     cascadeUp(100);//100

//     //go to goal
    
//     cascadeTo(650, false);//500

//     chassis.turnToPoint(33.6, 30, 500, {.forwards = false}, true);
//     chassis.moveToPoint(33.6, 30, 500, {.forwards = false, .minSpeed = 50}, false);

//     //score
//     AC=false;
//     move(-20,0,0,150);
//     cascadeDown(300); 
//     open();
//     pros::delay(150);

//     // //back up to align to FINALpin
//     chassis.turnToPoint(50, 24.1, 300, {}, true);
//     cascadeTo(5, false);
//     chassis.moveToPoint(50, 24.1, 700, {}, false);

//     //get FINAL pin
//     AC = true;
//     max = 75; 

//     chassis.turnToPoint(31, 49, 300, {.forwards = false}, true);
//     chassis.moveToPoint(31, 49, 2000, {.forwards = false, .maxSpeed = 60}, false);
//     searchPin(25, 280, 1000);
//     moveIntoPin(20);
//     pros::delay(150);

//     // //go to goal
//     chassis.turnToPoint(31.13, 33.512, 1000, {.forwards = false}, true);
//     cascadeTo(680, false);//600
//     chassis.moveToPoint(29.13, 33.512, 1000, {.forwards = false, .minSpeed = 65}, false);

//     //score last pin
//     AC=false;
//     move(-30,0,0,150);
//     cascadeDown(300); //200
//     open();
//     pros::delay(150);
//     move(20,0,0,200);


//     chassis.turnToPoint(12.81, 69,800, {.forwards = true}, true);
//     chassis.moveToPoint(12.81, 69,800, {.forwards = true}, false);

// }


// void skillsBeg()
// {

    
//     // chassis.setPose(0,0,180); 
    
//     // pros::Task autoclampTask(autoclamp, nullptr);

//     // //spin toggle
//     // spin(650);
    
//     // //lift up cascade
//     // cascadeTo(350,false); //prev 225

//     // //move to score preload
//     // chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     // pros::delay(200);
//     // chassis.turnToPoint(15.5, 18.5, 500, {.forwards = false,.minSpeed = 50}, true);
//     // chassis.moveToPoint(15.5, 18.5, 600, {.forwards = false,.minSpeed=80}, false);
//     // // //Back up into goal
//     // move(-10,0,0,100);
//     // // pros::delay(100);

//     // //Score preload
//     // //cascadeTo(35);
//     // cascadeDown(250);
//     // open();
//     // pros::delay(100);


//     // //Back out of allinece goal
//     // chassis.turnToPoint(3.5, 11, 200, {.forwards = true}, false);
//     // chassis.moveToPoint(3.5, 11, 500, {.forwards = true,.minSpeed=40}, false);

//     // cascadeTo(0,false);
//     // AC = true;
//     // max = 55; 
//     // // second pin
//     // chassis.turnToPoint(22.7,36.7, 350, {.forwards = false}, false); //prev 300
//     // chassis.turnToPoint(22.7,36.7, 400, {.forwards = false}, true);
//     // chassis.moveToPoint(22.7,36.7, 900, {.forwards = false,.maxSpeed = 55}, false);
    
//     // clawy.set_value(false); 
//     // pros::delay(300); 
    
//     // cascadeTo(475); //prev 375
//     // AC = false;
//     // //Go to goal
//     // chassis.turnToPoint(22,22.51, 500, {.forwards = false}, false);
//     // chassis.turnToPoint(22,22.51, 300, {.forwards = false}, true);
//     // chassis.moveToPoint(22,22.51, 500, {.forwards = false,.minSpeed = 60}, false);
//     // move(-30,0,0,300);
//     // chassis.waitUntilDone(); 

//     // //SCORE Second Pin
//     // cascadeDown(100); 
//     // pros::delay(100); 
//     // clawy.set_value(true); 
//     // resetYBack(200);

//     // //back outa goal
//     // chassis.moveToPoint(23.4, 43.3, 500,{.forwards = true}, false);

//     // //go to third pin
//     // AC = true;
//     // max = 62; 
//     // cascadeTo(0,false);
//     // chassis.turnToPoint(44,25, 150, {.forwards = false}, false);
//     // chassis.turnToPoint(44,25, 400, {.forwards = false}, true);
//     // chassis.moveToPoint(44,25, 1200, {.forwards = false,.maxSpeed = 45}, false);
//     // clawy.set_value(false); 
//     // pros::delay(200);
    
//     // cascadeTo(750,false); //prev 700
//     // //go to score third pin
//     // AC = false;
//     // chassis.turnToPoint(30.74,22, 500, {.forwards = false}, false);
//     // chassis.turnToPoint(30.74,22, 200, {.forwards = false}, true);
//     // chassis.moveToPoint(30.74,22, 500, {.forwards = false,.minSpeed = 60}, false);
    
//     // //score third pin
//     // move(-30,0,0,150);
//     // chassis.waitUntilDone(); 
//     // cascadeDown(200); 
//     // pros::delay(100); 
//     // clawy.set_value(true); 
//     // pros::delay(150); 
// }

// void oneSideWallPin()
// {
//     //setup
//     chassis.setPose(0,0,180); 
//     open();
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(400,false);

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.5, 18, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(18, 18, 600, {.forwards = false,.minSpeed=50}, false);
//     // //Back up into goal
//     pros::delay(100);
//     move(-20,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     pros::delay(250);
//     cascadeDown(200);
//     pros::delay(100);
//     open();
//     pros::delay(200);

//     //align to wall pin #1
    
//     chassis.moveToPoint(8, 13, 400, {.minSpeed=80}, false);
//     close();
//     pros::delay(200);
//     cascadeTo(5,false);
//     chassis.turnToPoint(17, -3, 450, {.forwards = false}, true);
//     chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
    
//     //weirdos movement to grab pin
//     biasedSwing(-75, -30, 200);
    
//     open();
//     biasedSwing(-75, -30, 550);
    
//     move(-65, 0,0,300); //change to like -30 if no vert

//     close();
//     move(-65, 0,0,200);
//     resetXYBackRight(100);
//     pros::delay(150);
//     cascadeTo(125, true);
//     //cascadeUp(150,true);

//     //back to goal
//     chassis.turnToHeading(290,400,{.minSpeed = 60}, false); 
//     chassis.turnToPoint(72, 19, 450,{},true);
//     chassis.moveToPoint(72, 19, 750, {.minSpeed = 60}, false);
//     cascadeTo(540, false);
//     //cascadeUp(300, false); 

//     // //align to goal
//     chassis.turnToPoint(95, 22, 300, {.forwards = false}, false);
//     chassis.turnToPoint(95, 22, 300, {.forwards = false}, true);
    
//     chassis.moveToPoint(95, 22, 600, {.forwards = false, .minSpeed=30}, false);
//     pros::delay(400);
//     move(-30, 0, 0, 300);
//     pros::delay(300);
//     cascadeTo(180);
// }

// void flippedAllenAuton() {
//      chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false);  //prev 225

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(-15.7, 20, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(-15.7, 20, 600, {.forwards = false,.minSpeed=80}, false);
//     // //Back up into goal
//     move(-10,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     cascadeDown(250);
//     open();
//     pros::delay(300);

//     //align to wall pin #1
    
//     chassis.moveToPoint(-9.5, 13, 400, {.minSpeed=100}, false);
//     close();
    
//     cascadeTo(5,false);
//     chassis.turnToPoint(-21, -3, 400, {.forwards = false}, true);
//     chassis.moveToPoint(-21, -3, 600, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
//     //chassis.moveToPoint(25, 0.2, 500, {.forwards = false,.maxSpeed = 40}, false);


//     //weirdos movement to grab pin
//     biasedSwing(-30, -80, 200);
    
//     open();
//     biasedSwing(-30, -75, 550);
    
//     move(-70, 0,0,300); //change to like -30 if no vert

//     close();
//     //move(-65, 0,0,300);
//     resetYBack(100);
    
//     cascadeUp(150,true);
    
// //RESET WEIRD
//     //back up to align to goal
//     chassis.turnToHeading(-90,400,{.minSpeed = 60}, false);
//     chassis.turnToPoint(115,7.75, 500, {.minSpeed=60}, false);
//     cascadeTo(500, false); //prev 500
//     chassis.moveToPoint(115, 7.75, 500, {.minSpeed=50}, false);  
    
//     //move to goal
//     chassis.turnToPoint(130, 22, 300, {.forwards=false}, true);
//     chassis.moveToPoint(130, 22, 450, {.forwards = false, .minSpeed = 63}, false);
    
//     //score wall pin
//     move(-25,0,0,100);
    
//     cascadeDown(300); 
//     pros::delay(50); 
    
// }


// void farDoubleWallPin() {
//     //setup
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false); //prev 325

//     //move to score preload
//     chassis.moveToPoint(0,8,500,{.forwards = false, .minSpeed = 90}, false);
//     //pros::delay(200);
//     chassis.turnToPoint(-22.96, 20.83, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(-22.96, 20.83, 600, {.forwards = false,.minSpeed=60}, false);
//     // // //Back up into goal
//     pros::delay(100);
//     move(-20,0,0,100);
//     // pros::delay(100);

//     // //Score preload
//     // cascadeDown(200);
//     // pros::delay(100);
//     // open();
//     // pros::delay(200);

//     // //align to wall pin #1
    
//     // chassis.moveToPoint(-9.5, 13, 400, {.minSpeed=100}, false);
//     // close();
    
//     // cascadeTo(0,false);
//     // chassis.turnToPoint(-23, -3, 450, {.forwards = false}, true);
//     // chassis.moveToPoint(-23, -3, 550, {.forwards = false}, false);

    
//     // chassis.waitUntilDone();
    
//     // //weirdos movement to grab pin
//     // biasedSwing(-30, -75, 200);
//     // open();
//     // biasedSwing(-30, -75, 550);
//     // move(-65, 0,0,300); //change to like -30 if no vert
//     // close();
//     // move(-65, 0,0,200);


//     // resetXLeft(100);
    
//     // cascadeUp(150,true);

//     // //back to goal

//     // chassis.turnToPoint(212.5, 6.4, 450,{.minSpeed=50},true);
//     // chassis.moveToPoint(212.5, 6.4, 750, {.minSpeed = 60}, false);
//     // cascadeUp(300, false); 
//     // //align to goal
    
//     // // //chassis.turnToPoint(-32.57, 6.44, 300, {.forwards = false}, false);
//     // chassis.turnToPoint(196, 9, 300, {.forwards = false}, true);
    
//     // chassis.moveToPoint(196, 9, 600, {.forwards = false, .minSpeed=60}, false);

//     // // // //score second pin
//     // pros::delay(100);
//     // move(-20,0,0,50);
//     // chassis.waitUntilDone();
//     // pros::delay(100);
//     // cascadeDown(100); 
//     // open();
    

//     // // //backup from goal + cascade down
//     // chassis.turnToPoint(45.25, 19.5, 500, {.minSpeed=20}, true);
//     // cascadeDown(300, false);
//     // chassis.moveToPoint(45.25, 19.5, 700, {.minSpeed=80}, false);
//     // close();
//     // cascadeTo(0,false);

//     // // //align to wall pin #2
//     // chassis.turnToPoint(22.7, 7, 500, {.forwards = false}, false);
//     // chassis.moveToPoint(22.7, 7, 700, {.forwards = false, .minSpeed = 50}, false);

//     // chassis.waitUntilDone();

//     // //weirdos movement to grab pin (mirrored)
//     // biasedSwing(-75, -30, 200);

//     // open();
//     // biasedSwing(-75, -30, 550);

//     // move(-65, 0,0,300); //change to like -30 if no vert

//     // close();
//     // move(-65, 0,0,200);
//     // resetYBack(100);
//     // cascadeUp(150,false);

//     // //back to goal (mirrored)

//     // chassis.turnToHeading(124,200,{.minSpeed = 60}, false); 
//     // chassis.turnToPoint(34, 21.13, 450,{.minSpeed = 50},true);
//     // chassis.moveToPoint(20, 21.13, 750, {.minSpeed = 60}, false);
//     // cascadeTo(400, false);
//     // // //align to goal

//     // chassis.turnToPoint(15, 23, 250, {.forwards = false}, false);
//     // chassis.turnToPoint(15, 23, 200, {.forwards = false}, true);
//     // chassis.moveToPoint(15, 25, 650, {.forwards = false, .minSpeed=60}, false);

//     // // // //score second pin
//     // move(-20,0,0,250);
//     // chassis.waitUntilDone();
//     // cascadeDown(100); 
//     // //open();
// }
// void doubleWallPin()
// {
//    //setup
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false); //prev 325

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.5, 17.3, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(15.5, 17.3, 600, {.forwards = false,.minSpeed=60}, false);
//     // //Back up into goal
//     pros::delay(100);
//     move(-20,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
    
//     cascadeDown(200);
//     pros::delay(100);
//     open();
//     pros::delay(200);

//     //align to wall pin #1
    
//     chassis.moveToPoint(9.5, 13, 400, {.minSpeed=100}, false);
//     close();
    
//     cascadeTo(0,false);
//     chassis.turnToPoint(19, -3, 450, {.forwards = false}, true);
//     chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
    
//     //weirdos movement to grab pin
//     biasedSwing(-75, -30, 200);
    
//     open();
//     biasedSwing(-75, -30, 550);
    
//     move(-65, 0,0,300); //change to like -30 if no vert

//     close();
//     move(-65, 0,0,200);
//     resetXYBackRight(100);
    
//     cascadeUp(150,true);

//     //back to goal

//     chassis.turnToHeading(290,400,{.minSpeed = 60}, false); 
//     chassis.turnToPoint(73, 21.13, 450,{.minSpeed=50},true);
//     chassis.moveToPoint(73, 21.13, 750, {.minSpeed = 60}, false);
//     cascadeUp(300, false); 
//     // //align to goal
    
//     chassis.turnToPoint(91, 18, 300, {.forwards = false}, false);
//     chassis.turnToPoint(91, 18, 300, {.forwards = false}, true);
    
//     chassis.moveToPoint(91, 21, 600, {.forwards = false, .minSpeed=60}, false);

//     // // //score second pin
//     pros::delay(100);
//     move(-20,0,0,50);
//     chassis.waitUntilDone();
//     pros::delay(100);
//     cascadeDown(100); 
//     open();
    

//     // //backup from goal + cascade down
//     chassis.turnToPoint(81.25, 19.5, 500, {.minSpeed=20}, true);
//     cascadeDown(300, false);
//     chassis.moveToPoint(81.255, 19.5, 700, {.minSpeed=80}, false);
//     close();
//     cascadeTo(0,false);

//     // //align to wall pin #2
//     chassis.turnToPoint(58.7, 7, 500, {.forwards = false}, false);
//     chassis.moveToPoint(58.7, 7, 700, {.forwards = false, .minSpeed = 50}, false);

//     chassis.waitUntilDone();

//     //weirdos movement to grab pin (mirrored)
//     biasedSwing(-30, -75, 200);

//     open();
//     biasedSwing(-30, -75, 550);

//     move(-65, 0,0,300); //change to like -30 if no vert

//     close();
//     move(-65, 0,0,200);
//     resetYBack(100);
//     cascadeUp(150,false);
    

//     //back to goal (mirrored)

//     chassis.turnToHeading(70,200,{.minSpeed = 60}, false); 
//     chassis.turnToPoint(70, 21.13, 450,{.minSpeed = 50},true);
//     chassis.moveToPoint(66, 21.13, 750, {.minSpeed = 60}, false);
//     cascadeTo(400, false);
//     // //align to goal

//     chassis.turnToPoint(51, 23, 250, {.forwards = false}, false);
//     chassis.turnToPoint(51, 23, 200, {.forwards = false}, true);

//     chassis.moveToPoint(51, 25, 650, {.forwards = false, .minSpeed=60}, false);

//     // // //score second pin
//     move(-20,0,0,250);
//     chassis.waitUntilDone();
//     cascadeDown(100); 
//     //open();
// }

// void skills() {
    
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(225,false); 

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.5, 18.5, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(15.5, 18.5, 600, {.forwards = false,.minSpeed=80}, false);
//     // //Back up into goal
//     move(-10,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     cascadeDown(250);
//     open();
//     pros::delay(100);


//     //Back out of allinece goal
//     chassis.turnToPoint(3.5, 11, 200, {.forwards = true}, false);
//     chassis.moveToPoint(3.5, 11, 500, {.forwards = true,.minSpeed=40}, false);

//     cascadeTo(0,false);
//     AC = true;
//     max = 55; 
//     // second pin
//     chassis.turnToPoint(21.2,36.7, 500, {.forwards = false}, false); //prev 300
//     chassis.turnToPoint(21.2,36.7, 400, {.forwards = false}, true);
//     chassis.moveToPoint(22,36, 900, {.forwards = false,.maxSpeed = 50}, false);
//     searchPin(25, 280, 500);
//     moveIntoPin(25);
    
//     pros::delay(300); 
    
//     cascadeTo(375);
//     AC = false;
//     //Go to goal
//     chassis.turnToPoint(21.51,22.51, 500, {.forwards = false}, false);
//     chassis.turnToPoint(21.51,22.51, 300, {.forwards = false}, true);
//     chassis.moveToPoint(21.51,22.51, 500, {.forwards = false,.minSpeed = 60}, false);
//     move(-30,0,0,300);
//     chassis.waitUntilDone(); 

//     //SCORE Second Pin
//     cascadeDown(100); 
//     pros::delay(100); 
//     clawy.set_value(true); 
//     pros::delay(100); 
    


//     //back outa goal
//     chassis.moveToPoint(22.8, 28.3, 500,{.forwards = true}, false);

//     //go to third pin
//     AC = true;
//     max = 60; 
//     cascadeTo(0,false);
//     chassis.turnToPoint(44,14.2, 150, {.forwards = false}, false);
//     chassis.turnToPoint(44,14.2, 400, {.forwards = false}, true);
//     chassis.moveToPoint(44,14.2, 1200, {.forwards = false,.maxSpeed = 45}, false);
//     searchPin(25, 280, 500);
//     moveIntoPin(20);
//     pros::delay(200);    
    
//     cascadeTo(700,false);
//     //go to score third pin
//     AC = false;
//     chassis.turnToPoint(30.74,13, 500, {.forwards = false}, false);
//     chassis.turnToPoint(30.74,13, 200, {.forwards = false}, true);
//     chassis.moveToPoint(30.74,13, 500, {.forwards = false,.minSpeed = 60}, false);
    
//     //score third pin
//     move(-30,0,0,150);
//     chassis.waitUntilDone(); 
//     cascadeDown(200); 
//     pros::delay(100); 
//     clawy.set_value(true); 
//     pros::delay(150); 
    
//     // back out of goal 
    

//     chassis.turnToPoint(59,13, 300, {.forwards = true}, false);
//     chassis.turnToPoint(59,13, 400, {.forwards = true}, true);
//     chassis.moveToPoint(59,13, 700, {.forwards = true}, false);
    
//     //align for reset
//     move(60,0,0,150);
//     chassis.waitUntilDone();
//     pros::delay(100);

//     skillsreset(100);
//     //get first matchload
//     chassis.moveToPoint(131,25, 500, {.forwards = true}, false);
//     cascadeTo(0,false);
//     chassis.turnToPoint(130.5,7.9, 350, {.forwards = false}, false); //prev 700
//     chassis.turnToPoint(130.5,7.9, 400, {.forwards = false}, true);
//     chassis.moveToPoint(130.5,7.9, 1000, {.forwards = false,.maxSpeed = 65}, false); //prev 1200
//     move(-40,0,0,400);
//     chassis.waitUntilDone(); 
//     clawy.set_value(false); 
//     move(-40,0,0,300);
//     move(40,0,0,200);
//     cascadeTo(20);
//     move(-40,0,0,300);
    
    
//     //back up out of first load
//     chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
//     chassis.moveToPoint(130,23.5, 700, {.forwards = true}, false);
//     cascadeTo(1000,false);
//     // go to goal to score first load
//     chassis.turnToPoint(103,23.3, 200, {.forwards = false}, false);
//     chassis.turnToPoint(103,23.3, 500, {.forwards = false}, true);
//     chassis.moveToPoint(103,23.3, 1000, {.forwards = false,.minSpeed = 40}, false);
//     move(-30,0,0,150);
//     pros::delay(100);
//     chassis.waitUntilDone(); 
//     // Score first load
//     cascadeDown(150); 
//     pros::delay(100); 
//     clawy.set_value(true); 
//     pros::delay(200); 
    
//     // back out of goal
//     chassis.turnToPoint(133,23, 550, {.forwards = true,.minSpeed=40}, false);
//     chassis.turnToPoint(133,23, 400, {.forwards = true}, true);
//     chassis.moveToPoint(133,23, 900, {.forwards = true}, false);
//     //align for reset
//     move(60,0,0,150);
//     chassis.waitUntilDone();
//     pros::delay(100);
//     skillsreset(100);

//     //go for the second load 
//     chassis.moveToPoint(131,25, 500, {.forwards = true}, false);
//     cascadeTo(0,false);
//     chassis.turnToPoint(129.5,7.9, 700, {.forwards = false}, false);
//     chassis.turnToPoint(129.5,7.9, 350, {.forwards = false}, true);
//     chassis.moveToPoint(129.5,7.9, 1200, {.forwards = false,.maxSpeed = 60}, false);
//     move(-40,0,0,400);
//     chassis.waitUntilDone(); 
//     clawy.set_value(false); 
//     move(-40,0,0,300);
//     move(40,0,0,200);
//     cascadeTo(30);
//     move(-40,0,0,300);
    
//     // back up out of loader
//     chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
//     chassis.moveToPoint(130,23.5, 1200, {.forwards = true,.maxSpeed = 60}, false);
//     cascadeTo(1300,false); 
//     chassis.turnToPoint(103,25.3, 400, {.forwards = false}, false);
//     chassis.turnToPoint(103,25.3, 400, {.forwards = false}, true);
//     chassis.moveToPoint(103,25.3, 1000, {.forwards = false,.minSpeed = 40}, false);
    
//     // score second load
//     move(-30,0,0,300);
//     chassis.waitUntilDone(); 
//     cascadeDown(200); 
//     pros::delay(100); 
//     clawy.set_value(true); 
//     pros::delay(200); 

    
    
//     chassis.turnToPoint(134,24, 600, {.forwards = true,.minSpeed=40}, false);
//     chassis.turnToPoint(134,24, 300, {.forwards = true}, true);
//     chassis.moveToPoint(134,24, 1000, {.forwards = true}, false);

    
//     // align for reset
    
//     move(60,0,0,150);
//     chassis.waitUntilDone();
//     pros::delay(100); 
    
//     skillsreset(100);
    
//     //go to get pin load
//     chassis.moveToPoint(131,25, 200, {.forwards = true}, false);
//     cascadeTo(0,false);
//     chassis.turnToPoint(130.5,7.9, 400, {.forwards = false}, false);
//     chassis.turnToPoint(130.5,7.9, 350, {.forwards = false}, true);
//     chassis.moveToPoint(130.5,7.9, 1200, {.forwards = false,.maxSpeed = 60}, false);
//     move(-40,0,0,400);
//     chassis.waitUntilDone(); 
//     clawy.set_value(false); 
//     move(-40,0,0,300);
//     move(40,0,0,200);
//     cascadeTo(25);
//     move(-40,0,0,300);
    
    

//     //back out of pin load
//     chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
//     chassis.moveToPoint(130,23.5, 1000, {.forwards = true}, false);
//     cascadeTo(300,false);



//     chassis.turnToPoint(123.5,37.5, 500, {.forwards = false}, false);
//     chassis.turnToPoint(123.5,37.5, 300, {.forwards = false}, true);
//     chassis.moveToPoint(123.5,37.5, 1000, {.forwards = false,.minSpeed = 40}, false);
    
//     move(-30,0,0,300);
//     cascadeDown(200); 
//     move(20,0,0,150);
    
//     //score
//     clawy.set_value(true); 
//     pros::delay(100); 


//     //move back to loader 2x2 
//     chassis.turnToPoint(126.5,30.20, 300, {.forwards = true}, true);
//     chassis.moveToPoint(126.5,30.20, 800, {.forwards = true}, false);
//     cascadeTo(0,false);

    
//     chassis.turnToPoint(127.42,10, 500, {.forwards = false}, false);
//     chassis.turnToPoint(127.42,10, 350, {.forwards = false}, true);
//     chassis.moveToPoint(127.42,10, 1200, {.forwards = false,.maxSpeed = 60}, false);
    
//     //clamping motion 
//     move(-40,0,0,400);
//     chassis.waitUntilDone(); 
//     clawy.set_value(false); 
//     move(-40,0,0,300);
//     move(40,0,0,200);
//     cascadeTo(20);
//     move(-40,0,0,300);
    
//     chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
//     chassis.moveToPoint(130,23.5, 1000, {.forwards = true}, false);
//     cascadeUp(300,false); 

//     //go to goal
//     chassis.turnToPoint(119,46, 400, {.forwards = false}, false);
//     chassis.turnToPoint(119,46, 400, {.forwards = false}, true);
//     chassis.moveToPoint(119,46, 1400, {.forwards = false,.minSpeed = 60}, false);
//     move(-30,0,0,300);
//     cascadeDown(200);
//     pros::delay(100); 

//     //scoring 2x2
//     clawy.set_value(true); 
//     pros::delay(200); 


//     //back out of goal
//     chassis.turnToPoint(126.8,36.60, 300, {.forwards = true}, true);
//     chassis.moveToPoint(126.8,36.60, 1000, {.forwards = true,.minSpeed = 40}, false);
//     cascadeTo(0,false);
//     //go into loader to get 2x3
//     chassis.turnToPoint(124,14.2, 700, {.forwards = false}, false);
//     chassis.turnToPoint(124,14.2, 350, {.forwards = false}, true);
//     chassis.moveToPoint(124,14.2, 1200, {.forwards = false,.maxSpeed = 60}, false);
    
//     move(-40,0,0,400);
//     chassis.waitUntilDone(); 
//     clawy.set_value(false); 
//     move(-40,0,0,300);
//     move(40,0,0,200);
//     cascadeTo(20);
//     move(-40,0,0,300);
//     //back out of loader after getting 2x3
//     chassis.turnToPoint(125,30.5, 350, {.forwards = true}, true);
//     chassis.moveToPoint(125,30.5, 1200, {.forwards = true}, false);
//     cascadeTo(700,false);

//     //go to goal after getting 2x3
//     chassis.turnToPoint(116.5,47, 700, {.forwards = false}, false);
//     chassis.turnToPoint(116.5,47, 400, {.forwards = false}, true);
//     chassis.moveToPoint(116.5,47, 1400, {.forwards = false,.minSpeed = 60}, false);

//     //score
//     move(-30,0,0,150);
//     pros::delay(100); 
//     cascadeDown(200);
//     pros::delay(100); 
//     clawy.set_value(true); 
//     pros::delay(200); 
//     //go to toggle 

//     //back out of goal
//     chassis.turnToPoint(118.76,45.87, 300, {.forwards = true}, true);
//     chassis.moveToPoint(118.76,45.87,  1000, {.forwards = true,.minSpeed = 40}, false);
//     cascadeTo(0,false);

//     chassis.turnToHeading(0,500); 

//     chassis.turnToPoint(121.53, 63.40, 300, {}, true); 
//     chassis.moveToPoint(121.53, 63.40, 600, {.minSpeed=90}, false); 

//     biasedSwing(-10,127,600); 

//     move(30,0,0,600); 

//     spin(650);
//     move(-127,0,0,850); 
    
// }
// void fourpinclose() {
//     chassis.setPose(0,0,180); 
    
//     pros::Task autoclampTask(autoclamp, nullptr);

//     //spin toggle
//     spin(650);
    
//     //lift up cascade
//     cascadeTo(325,false); //prev 225

//     //move to score preload
//     chassis.moveToPoint(0,6.5,500,{.forwards = false, .minSpeed = 90}, true);
//     pros::delay(200);
//     chassis.turnToPoint(15.5, 18.5, 500, {.forwards = false,.minSpeed = 50}, true);
//     chassis.moveToPoint(15.5, 18.5, 600, {.forwards = false,.minSpeed=80}, false);
//     // //Back up into goal
//     move(-10,0,0,100);
//     // pros::delay(100);

//     //Score preload
//     //cascadeTo(35);
//     cascadeDown(250);
//     open();
//     pros::delay(100);

//     //align to wall pin #1
    
//     chassis.moveToPoint(9.5, 13, 400, {.minSpeed=100}, false);
//     close();
    
//     cascadeTo(5,false);
//     chassis.turnToPoint(17, -3, 500, {.forwards = false}, true);
//     chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);

    
//     chassis.waitUntilDone();
    


//     //weirdos movement to grab pin
//     biasedSwing(-75, -30, 200);
    
//     open();
//     biasedSwing(-75, -30, 550);
    
//     move(-65, 0,0,300); //change to like -30 if no vert

//     close();
//     move(-65, 0,0,200);
//     resetXYBackRight(100);
    
    
    
    
//     cascadeUp(150,true);

//     //back to goal

//     chassis.turnToHeading(290,1000,{.minSpeed = 60}, false); 
//     chassis.turnToPoint(74.4, 21.13, 450,{},true);
//     chassis.moveToPoint(74.4, 21.13, 750, {.minSpeed = 60}, false);
//     cascadeUp(300, false);
//     // //align to goal
    
//     chassis.turnToPoint(93.7, 20, 550, {.forwards = false}, false);
//     chassis.turnToPoint(93.7, 20, 300, {.forwards = false}, true);
    
//     chassis.moveToPoint(93.7, 20, 600, {.forwards = false, .minSpeed=60}, false);

//     // // //score second pin
//     move(-20,0,0,250);
//     chassis.waitUntilDone();
//     cascadeDown(100); 
//     open();

//     chassis.turnToPoint(81.25, 19.5, 500, {.minSpeed=20}, true);
//     cascadeDown(300, false);
//     chassis.moveToPoint(81.25, 19.5, 700, {.minSpeed=80}, false);
//     close();
    

//     cascadeTo(0,false);
//     AC = true;
//     max = 80; 
//     // second pin
//     chassis.turnToPoint(93.8,37.3, 500, {.forwards = false}, false); //prev 300
//     chassis.turnToPoint(93.8,37.3, 400, {.forwards = false}, true);
//     chassis.moveToPoint(93.8,37.3, 900, {.forwards = false,.maxSpeed = 90}, false);
    
//     clawy.set_value(false); 
//     pros::delay(300); 
    
//     cascadeTo(800);
//     AC = false;
//     //Go to goal
//     chassis.turnToPoint(98.3,28.29, 500, {.forwards = false}, false);
//     chassis.turnToPoint(98.3,28.29, 300, {.forwards = false}, true);
//     chassis.moveToPoint(98.3,28.29, 500, {.forwards = false,.minSpeed = 60}, false);
//     move(-20,0,0,300);
//     chassis.waitUntilDone(); 

//     // //SCORE Second Pin
//     // cascadeDown(100); 
//     // pros::delay(100); 
//     // clawy.set_value(true); 
//     // pros::delay(100); 
    


//     // //back outa goal
//     // chassis.moveToPoint(22.8, 28.3, 500,{.forwards = true}, false);

//     // //go to third pin
//     // AC = true;
//     // max = 70; 
//     // cascadeTo(0,false);
//     // chassis.turnToPoint(44,14.2, 150, {.forwards = false}, false);
//     // chassis.turnToPoint(44,14.2, 400, {.forwards = false}, true);
//     // chassis.moveToPoint(44,14.2, 1200, {.forwards = false,.maxSpeed = 45}, false);
//     // clawy.set_value(false); 
    
    
//     // cascadeTo(700,false);
//     // //go to score third pin
//     // AC = false;
//     // chassis.turnToPoint(30.74,13, 500, {.forwards = false}, false);
//     // chassis.turnToPoint(30.74,13, 200, {.forwards = false}, true);
//     // chassis.moveToPoint(30.74,13, 500, {.forwards = false,.minSpeed = 60}, false);
    
//     // //score third pin
//     // move(-30,0,0,150);
//     // chassis.waitUntilDone(); 
//     // cascadeDown(200); 
//     // pros::delay(100); 
//     // clawy.set_value(true); 
//     // pros::delay(150); 

// }

// // void awp() {

// //     pros::Task autoclampTask(autoclamp, nullptr);

// //     chassis.setPose(0,0,180);

// //     toggle.move(-127); 
// //     pros::delay(650); 
// //     toggle.move(0); 

// //     cascadeUp(175,false); 

// //     //MOVE FORWARD TO ALIGN WITH ALLIANCE GOAL
// //     chassis.moveToPoint(0,15,375,{.forwards = false, .maxSpeed = 70}, false);
// //     chassis.waitUntilDone(); 

// //     //pros::delay(3000); 

// //     // //MOVE TO FIRST SCORE
// //     chassis.turnToPoint(12,27, 280, {.forwards = false, .minSpeed = 80}, true);
// //     chassis.moveToPoint(11, 27, 300, {.forwards = false, .minSpeed = 80}, false);

// //     move(-30,0,0,550);
// //     chassis.waitUntilDone(); 

// //     //SCORE ALLIANCE PIN
// //     cascadeDown(100,true); 
// //     clawy.set_value(true); 
// //     pros::delay(700); 

    
// //     //MOVE BACK TO ALIGN
// //     chassis.moveToPoint(-4.86, 18.8, 400, {.forwards = true, .minSpeed = 80}, false);
// //     chassis.turnToHeading(302,600); 

// //     //go to WALL PIN
// //     chassis.moveToPoint(11.3, 12.5, 1100, {.forwards = false, .maxSpeed = 70}, false);

// //     cascadeDown(0,false); 


// //     //position for WALL PIN STRAIGHT
// //     rightMotors.move(-100);
// //     pros::delay(500); 
// //     rightMotors.move(0); 
// //     move(-50,0,0,250);
// //     clawy.set_value(false); 
// //     pros::delay(300); 
// //     cascadeUp(300); 


// //     //GO OUT OF WALL PIN
// //     move(-40,0,0,200); 
// //     chassis.turnToHeading(270,400); 
// //     chassis.moveToPoint(36.75, 6,1000, {.forwards = false, .maxSpeed = 80}, false);

    
// //     //TURN TO SCORE FIRST PIN
// //     chassis.turnToHeading(140, 700);
// //     cascadeUp(250); 
// //     chassis.moveToPoint(40.44, 12.67, 900, {.forwards = false, .maxSpeed = 80}, false);

   
// //     //SCORE FIRST PIN
// //     move(-45,0,0,200);

// //     cascade.move(-80); 
// //     toggle.move(-80); 
// //     pros::delay(250); 
// //     cascade.move(0); 
// //     toggle.move(0);
// //     pros::delay(100); 
// //     clawOpeny(); 
    
    
// //     //GO OUT OF FIRST GOAL
// //     chassis.turnToHeading(-237,1000); 
// //     // chassis.turnToPoint(50.88,0.69, 100, {.forwards = true, .minSpeed = 70}, true);
// //     chassis.moveToPoint(48.88,0.69,550, {.forwards = true, .maxSpeed = 50}, false);

// //     cascadeDown(150); 
// //     chassis.turnToHeading(219,400); 

// //     chassis.waitUntilDone(); 


// //     //MOVE TO SECOND PIN
    
// //     AC = true; 
// //     max = 60;
// //     chassis.moveToPoint(40.71,7.75,1000,{.forwards = false, .maxSpeed = 40}, false);
   
// //     pros::delay(100); 
// //     AC = false; 

// //     // // //ALIGN TOWARDS SCORING
// //     chassis.turnToHeading(185,300); 


// //     cascadeUp(250); 
    














   
// //     // // //SCORE SECOND
// //     // chassis.turnToPoint(60.5,35,200, {.forwards = false, .minSpeed = 40}, true);
// //     // chassis.moveToPoint(60.5,35,1100,{.forwards = false, .maxSpeed = 80}, false);
// //     // move(-30,0,0,200);

// //     // cascade.move(-60); 
// //     // toggle.move(-60); 
// //     // pros::delay(200); 
// //     // cascade.move(0); 
// //     // toggle.move(0);
// //     // clawOpeny(); 

// //     // // //MOVE BACK TO THIRD PIN
// //     // chassis.moveToPoint(53.7, 19.8, 500, {.forwards = true}, false);
// //     // chassis.turnToHeading(135.2,800); 
// //     // cascadeDown(300); 


// //     // // //MOVE TO THIRD PIN
// //     // AC = true; 
// //     // max = 75; 
// //     // chassis.turnToPoint(44.5, 39, 300 ,{.forwards = false}, true);
// //     // chassis.moveToPoint(44.5, 39,1000,{.forwards = false, .maxSpeed = 40}, false);

// //     // pros::delay(500); 
// //     // AC =false; 

// //     // //GO TO SCORE THIRD PIN
// //     // chassis.turnToHeading(69,1000);
// //     // cascadeUp(400);   

// //     // chassis.turnToPoint(-10.82, 29.14, 300, {.forwards = false}, true); 
// //     // chassis.moveToPoint(-10.82, 29.14, 1000, {.forwards = false, .maxSpeed = 90}, false); 
    
// //     // move(-30,0,0,300); 

// //     // //SCORE THIRD PIN
// //     // cascadeDown(300); 
// //     // clawOpeny(); 
// // }






// void resetXYBackRight(int time)
// {
//     const double MAX_VALID_MM = 2000;

//     // Back sensor offsets
//     const double B_FWD   = 2.5;
//     const double B_RIGHT = 5.125;

//     // Right sensor offsets
//     const double R_FWD   = -0.5;   // negative = behind robot center
//     const double R_RIGHT = 5.1;

//     double backTotal = 0, rightTotal = 0;
//     int backSamples = 0, rightSamples = 0;
//     int startTime = pros::millis();

//     while (pros::millis() - startTime < time)
//     {
//         double b = backDistance.get();
//         double r = rightDistance.get();

//         if (b > 0 && b < MAX_VALID_MM) { backTotal  += b; backSamples++;  }
//         if (r > 0 && r < MAX_VALID_MM) { rightTotal += r; rightSamples++; }

//         pros::delay(10);
//     }

//     lemlib::Pose pose = chassis.getPose();
//     double th = pose.theta * M_PI / 180.0;

//     double x = pose.x;
//     double y = pose.y;

//     // Back sensor -> Y (close wall, y = 0)
//     if (backSamples > 0)
//     {
//         double d = (backTotal / backSamples) * 0.0394;   // mm -> inches
//         y = d * cos(th) - B_FWD * cos(th) + B_RIGHT * sin(th);
//     }

//     // Right sensor -> X (right wall, x = 144)
//     if (rightSamples > 0)
//     {
//         double d = (rightTotal / rightSamples) * 0.0394;
//         x = 144 - d * cos(th) - R_FWD * sin(th) - R_RIGHT * cos(th);
//     }

//     chassis.setPose(x, y, pose.theta);   // heading unchanged
// }

// void resetYLeft(int time)
// {
//     const double MAX_VALID_MM = 2000;
//     const double L_FWD   = -0.5;    // negative = behind robot center
//     const double L_RIGHT = -4.75;   // negative = left of robot center

//     double total = 0;
//     int samples = 0;
//     int startTime = pros::millis();

//     while (pros::millis() - startTime < time)
//     {
//         double l = leftDistance.get();
//         if (l > 0 && l < MAX_VALID_MM)
//         {
//             total += l;
//             samples++;
//         }
//         pros::delay(10);
//     }

//     if (samples == 0) return;   // no valid readings, leave the pose alone

//     double d = (total / samples) * 0.0394;   // mm -> inches

//     lemlib::Pose pose = chassis.getPose();
//     double th = pose.theta * M_PI / 180.0;

//     // Left sensor looks at the close wall (y = 0)
//     double y = -d * sin(th) - L_FWD * cos(th) + L_RIGHT * sin(th);

//     chassis.setPose(pose.x, y, pose.theta);   // x and heading unchanged
// }

// double getHeadingDifference(double current, double start)
// {
//     double difference = current - start;

//     while (difference > 180)
//         difference -= 360;

//     while (difference < -180)
//         difference += 360;

//     return difference;
// }


// void skillsreset(int time)
// {
//     double frontTotal = 0;
//     double rightTotal = 0;
//     int samples = 0;

//     int startTime = pros::millis();

//     while (pros::millis() - startTime < time)
//     {
//         double front = frontDistance.get();
//         double right = rightDistance.get();

//         if (front > 0 && right > 0)
//         {
//             frontTotal += front;
//             rightTotal += right;
//             samples++;
//         }

//         pros::delay(10);
//     }

//     double frontDist = (frontTotal / samples) * 0.0394 +6;
//     double rightDist = (rightTotal / samples) * 0.0394 +5.1;

//     double theta = chassis.getPose().theta * M_PI / 180.0;

//     double x = 144 - frontDist * sin(theta);

//     double y = rightDist * sin(theta);

//     chassis.setPose(x, y, theta * 180.0 / M_PI);
// }
// void resetYBack(int time)
// {
//     const double MAX_VALID_MM = 2000;   // ignore readings past the sensor's useful range
//     const double BACK_FWD     = 2.5;    // sensor is 2.5" forward of robot center
//     const double BACK_RIGHT   = -5.125;  // sensor is 5.125" right of robot center

//     double total = 0;
//     int samples = 0;
//     int startTime = pros::millis();

//     while (pros::millis() - startTime < time)
//     {
//         double back = backDistance.get();
//         if (back > 0 && back < MAX_VALID_MM)
//         {
//             total += back;
//             samples++;
//         }
//         pros::delay(10);
//     }

//     if (samples == 0) return;   // no valid readings, leave the pose alone

//     double d = (total / samples) * 0.0394;   // mm -> inches

//     lemlib::Pose pose = chassis.getPose();
//     double theta = pose.theta * M_PI / 180.0;

//     // Sensor y position (wall at y = 0, sensor looking straight back along the robot's heading)
//     double sensorY = d * cos(theta);

//     // Shift from the sensor to the robot center, accounting for the sensor's offsets and heading
//     double y = sensorY - BACK_FWD * cos(theta) + BACK_RIGHT * sin(theta);

//     chassis.setPose(pose.x, y, pose.theta);   // x and heading unchanged
// }
// void resetXLeft(int time)
// {
//     const double MAX_VALID_MM = 2000;
//     const double RIGHT = -4.75;   // negative = left of robot center
//     const double FWD   = -0.5;    // negative = behind robot center

//     double total = 0;
//     int samples = 0;
//     int startTime = pros::millis();

//     while (pros::millis() - startTime < time)
//     {
//         double d = leftDistance.get();
//         if (d > 0 && d < MAX_VALID_MM)
//         {
//             total += d;
//             samples++;
//         }
//         pros::delay(10);
//     }

//     if (samples == 0) return;   // no valid readings, leave the pose alone

//     double dist = (total / samples) * 0.0394;   // mm -> inches

//     lemlib::Pose pose = chassis.getPose();
//     double th = pose.theta * M_PI / 180.0;

//     double x = 144 + dist * cos(th) - RIGHT * cos(th) - FWD * sin(th);

//     chassis.setPose(x, pose.y, pose.theta);
// }

// oid resetXYFrontLeft(int time)
// {
//     const double MAX_VALID_MM = 2000;

//     // Front sensor offsets (from your original code: +6 forward, 0.25 right)
//     const double F_FWD   = 6.0;
//     const double F_RIGHT = 0.25;

//     // Left sensor offsets
//     const double L_FWD   = -0.5;
//     const double L_RIGHT = -4.75;

//     double frontTotal = 0, leftTotal = 0;
//     int frontSamples = 0, leftSamples = 0;
//     int startTime = pros::millis();

//     while (pros::millis() - startTime < time)
//     {
//         double f = frontDistance.get();
//         double l = leftDistance.get();

//         if (f > 0 && f < MAX_VALID_MM) { frontTotal += f; frontSamples++; }
//         if (l > 0 && l < MAX_VALID_MM) { leftTotal  += l; leftSamples++;  }

//         pros::delay(10);
//     }

//     lemlib::Pose pose = chassis.getPose();
//     double th = pose.theta * M_PI / 180.0;

//     double x = pose.x;
//     double y = pose.y;

//     // Front sensor -> Y (wall at y = 0)
//     if (frontSamples > 0)
//     {
//         double d = (frontTotal / frontSamples) * 0.0394;   // mm -> inches
//         y = -d * cos(th) - F_FWD * cos(th) + F_RIGHT * sin(th);
//     }

//     // Left sensor -> X (wall at x = 144), same math as resetXLeft
//     if (leftSamples > 0)
//     {
//         double d = (leftTotal / leftSamples) * 0.0394;
//         x = 144 + d * cos(th) - L_RIGHT * cos(th) - L_FWD * sin(th);
//     }

//     chassis.setPose(x, y, pose.theta);   // heading unchanged
// }
