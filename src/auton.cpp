#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"   
#include "main.h"
#include "pros/rotation.h"
#include "pros/rtos.hpp"
#include <ctime>



bool AC = false;
int max; 
bool closed = false;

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
    cascade.move(-60);
    toggle.move(-60);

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
        int speed = goingUp ? 127 : -70;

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



void biasedSwing(int rightSpeed, int leftSpeed, int time) {
    rightMotors.move(rightSpeed);
    leftMotors.move(leftSpeed);

    pros::delay(time);

    rightMotors.move(0);
    leftMotors.move(0);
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

void skillsreset(int time)
{
    double frontTotal = 0;
    double rightTotal = 0;
    int samples = 0;

    int startTime = pros::millis();

    while (pros::millis() - startTime < time)
    {
        double front = frontDistance.get();
        double right = rightDistance.get();

        if (front > 0 && right > 0)
        {
            frontTotal += front;
            rightTotal += right;
            samples++;
        }

        pros::delay(10);
    }

    double frontDist = (frontTotal / samples) * 0.0394 +6;
    double rightDist = (rightTotal / samples) * 0.0394 +5.1;

    double theta = chassis.getPose().theta * M_PI / 180.0;

    double x = 144 - frontDist * sin(theta);

    double y = rightDist * sin(theta);

    chassis.setPose(x, y, theta * 180.0 / M_PI);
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

void allenAuton()
{
    //setup
    chassis.setPose(0,0,180); 
    pros::Task autoclampTask(autoclamp, nullptr);

    //spin toggle
    spin(650);
    
    //lift up cascade
    cascadeTo(225,false); 

    //move to score preload
    chassis.moveToPoint(0,6,500,{.forwards = false, .minSpeed = 90}, true);
    pros::delay(200);
    chassis.turnToPoint(13.17, 16, 500, {.forwards = false,.minSpeed = 50}, true);
    chassis.moveToPoint(13.17, 16, 500, {.forwards = false,.minSpeed=80}, false);
    //Back up into goal
    move(-30,0,0,100);
    pros::delay(100);

    //Score preload
    //cascadeTo(35);
    cascadeDown(250);
    open();
    pros::delay(100);

    //align to wall pin #1
    //delays so yoga doesn't yell at me
    chassis.moveToPoint(9, 13, 400, {.minSpeed=100}, false);
    close();
    pros::delay(200);
    cascadeTo(0);
    chassis.turnToPoint(16, -3, 525, {.forwards = false}, true);
    chassis.moveToPoint(17, -3, 550, {.forwards = false}, false);
    pros::delay(200);
    open();
    chassis.waitUntilDone();
    //chassis.moveToPoint(25, 0.2, 500, {.forwards = false,.maxSpeed = 40}, false);


    //weirdos movement to grab pin
    biasedSwing(-75, -30, 750);
    pros::delay(100);

    close();
    move(-80, 0,0,200);
    
    move(-80, 0,0,200);
    pros::delay(200);
    cascadeUp(150,true);
    cascadeUp(150,false);

    //back up to align to goal
    chassis.turnToPoint(46.5, -4, 500, {.minSpeed=50}, false);
    cascadeTo(500, false);
    chassis.moveToPoint(31, -4.5, 500, {.minSpeed=50}, false);
    pros::delay(100);
    //move to goal
    chassis.turnToPoint(26, 6, 450, {.forwards=false}, true);
    chassis.moveToPoint(26, 6, 400, {.forwards = false, .minSpeed = 50}, false);

    //score wall pin
    move(-30,0,0,50);
    pros::delay(150);
    cascadeDown(100); 
    open();


    //back up from goal
    chassis.turnToPoint(36.5, -6, 500, {}, true);
    chassis.moveToPoint(39, -11, 500, {}, false);
    cascadeTo(0);

    //grab close pin
    AC = true;
    max = 80; 

    chassis.turnToPoint(48.5, 19.5, 500, {.forwards = false, .minSpeed = 50}, true);
    chassis.moveToPoint(49, 19.5, 500, {.forwards = false, .maxSpeed = 35}, false);
    moveIntoPin(15);
    pros::delay(200);
    cascadeUp(100);

    //go to goal
    //cascadeUp(200, false);
    cascadeTo(400, false);
    chassis.turnToPoint(42, 34.4, 500, {.forwards = false}, true);
    chassis.moveToPoint(42, 39, 500, {.forwards=false, .minSpeed = 60}, false);

    //score fourth pin
    AC = false;
    move(-20,0,0,150);
    pros::delay(250);
    cascadeDown(300); 
    open();
    

    //align to second pin
    chassis.turnToPoint(39.2, 18, 450, {}, true);
    chassis.moveToPoint(39.2, 18, 450, {}, false);
    cascadeDown(200, false);
    open();
    AC = true;

    //go to pin and pick up (auto clamp)
    chassis.turnToPoint(28.5, 30, 500, {.forwards=false}, true);
    chassis.moveToPoint(28.5, 30, 500, {.forwards=false, .maxSpeed=50}, false);
    moveIntoPin(11);
    pros::delay(300);
    cascadeUp(200);

    //move to third goal
    chassis.turnToPoint(-13, 10.65, 500, {.forwards = false}, true);
    cascadeTo(500, false);
    chassis.moveToPoint(-13, 10.65, 1200, {.forwards = false, .minSpeed = 70}, false);

    //score final pin
    AC = false;
    move(-20,0,0,250);
    pros::delay(150);
    cascadeDown(300); 
    open();
}

void doubleWallPin()
{
    //uh so it worked once so I think this is the MOST consistent auton ever and YAY
    //also 17 seconds but that's later carissa's problem

    //setup
    chassis.setPose(0,0,180); 
    pros::Task autoclampTask(autoclamp, nullptr);

    //spin toggle
    spin(650);
    
    //lift up cascade
    cascadeUp(175,false); 

    //move to score preload
    chassis.moveToPoint(0,6,500,{.forwards = false, .minSpeed = 90}, true);
    pros::delay(200);
    chassis.turnToPoint(13.17, 16, 500, {.forwards = false,.minSpeed = 50}, true);
    chassis.moveToPoint(13.17, 16, 500, {.forwards = false,.minSpeed=80}, false);
    //Back up into goal
    move(-30,0,0,150);
    pros::delay(100);

    //Score preload
    cascadeDown(100);
    
    open();
    

    //align to wall pin #1
    //delays so yoga doesn't yell at me
    chassis.moveToPoint(12, 13, 450, {.minSpeed=100}, false);
    close();
    pros::delay(200);
    cascadeDown(200, false);
    chassis.turnToPoint(22, -0.5, 500, {.forwards = false,.minSpeed = 28}, true);
    chassis.moveToPoint(20, -0.5, 650, {.forwards = false,.minSpeed = 45}, false);
    pros::delay(300);
    open();
    chassis.waitUntilDone();
    //chassis.moveToPoint(25, 0.2, 500, {.forwards = false,.maxSpeed = 40}, false);

    //weirdos movement to grab pin
    biasedSwing(-70, -20, 750);
    pros::delay(100);
    close();
    pros::delay(200);
    cascadeUp(200);

    //back to goal
    chassis.turnToPoint(9, 10.4, 450, {.minSpeed = 40}, true);
    chassis.moveToPoint(13, 9, 750, {.minSpeed = 60}, false);
    cascadeUp(200, false);
    //align to goal
    chassis.turnToPoint(18.5, 10, 350, {.forwards = false}, true);
    chassis.moveToPoint(18.5, 11, 600, {.forwards = false, .minSpeed=60}, false);

    //score second pin
    move(-20,0,0,250);
    pros::delay(250);
    cascadeDown(100); 
    open();
    pros::delay(200);

    //backup from goal + cascade down
    chassis.turnToPoint(0, 10.5, 500, {.minSpeed=20}, true);
    cascadeDown(200, false);
    chassis.moveToPoint(8, 10.5, 700, {.minSpeed=80}, false);
    close();
    pros::delay(300);
    cascadeDown(100, false);

    //align to wall pin #2
    chassis.turnToPoint(-17, -1.5, 500, {.forwards = false}, false);
    chassis.moveToPoint(-22, -2, 700, {.forwards = false, .minSpeed = 50}, false);
    pros::delay(300);
    chassis.waitUntilDone();
    open();
    chassis.moveToPoint(-25, 0.2, 500, {.forwards = false}, false); //i think this is useless but idrk

    //weirdos movement to grab pin 2 part 2
    biasedSwing(0, -70, 750);
    pros::delay(100);
    close();
    pros::delay(300);
    cascadeUp(200);

    //backup to align to goal
    chassis.turnToPoint(-1, 6, 500, {}, false);
    cascadeUp(400, false);
    chassis.moveToPoint(-6, 5, 500, {.minSpeed=50}, false);

    //align to goal
    chassis.turnToPoint(-21.9, 7, 500, {.forwards = false}, true);
    chassis.moveToPoint(-21.9, 7, 500, {.forwards = false, .minSpeed=50}, false);
    move(-20,0,0,250);
    pros::delay(50);
    cascadeDown(300);
    pros::delay(250);
    open();
}

void skills() {
    
    //initalize auto clamp stuff
    pros::Task autoclampTask(autoclamp, nullptr);

    chassis.setPose(0,0,180); 
    
    
    //Spin toggle in beggining
    toggle.move(-127); 
    pros::delay(650); 
    toggle.move(0); 

    //lift claw up for going to first goal
    cascadeTo(155,false);
    chassis.moveToPoint(0,14.45,500,{.forwards = false}, false);
    chassis.waitUntilDone(); 

    

    // //MOVE TO FIRST SCORE
    chassis.turnToPoint(13.17, 16, 500, {.forwards = false,.minSpeed = 40}, false);
    chassis.moveToPoint(13.17, 16, 500, {.forwards = false,.minSpeed=50}, false);
    //Back up into it
    move(-30,0,0,300);
    chassis.waitUntilDone(); 

    //SCORE ALLIANCE PIN
    cascadeDown(100); 
    pros::delay(100); 
    clawy.set_value(true); 
    pros::delay(85); 
    //Back out of allinece goal
    chassis.turnToPoint(3.5, 11, 200, {.forwards = true}, false);
    chassis.moveToPoint(3.5, 11, 500, {.forwards = true,.minSpeed=40}, false);

    cascadeTo(0,false);
    AC = true;
    max = 55; 
    // second pin
	chassis.turnToPoint(20.2,35.7, 500, {.forwards = false}, false); //prev 300
    chassis.turnToPoint(20.2,35.7, 400, {.forwards = false}, true);
    chassis.moveToPoint(20.2,35.7, 900, {.forwards = false,.maxSpeed = 60}, false);
    
    clawy.set_value(false); 
    pros::delay(300); 
    
    cascadeTo(375);
    AC = false;
    //Go to goal
    chassis.turnToPoint(21.51,22.51, 500, {.forwards = false}, false);
    chassis.turnToPoint(21.51,22.51, 300, {.forwards = false}, true);
    chassis.moveToPoint(21.51,22.51, 500, {.forwards = false,.minSpeed = 60}, false);
    move(-30,0,0,300);
    chassis.waitUntilDone(); 

    //SCORE Second Pin
    cascadeDown(100); 
    pros::delay(100); 
    clawy.set_value(true); 
    pros::delay(100); 
    


	//back outa goal
	chassis.moveToPoint(22.8, 28.3, 500,{.forwards = true}, false);

    //go to third pin
    AC = true;
    max = 60; 
    cascadeTo(0,false);
    chassis.turnToPoint(43.5,14.7, 150, {.forwards = false}, false);
    chassis.turnToPoint(43.5,14.7, 400, {.forwards = false}, true);
    chassis.moveToPoint(43.5,14.7, 1200, {.forwards = false,.maxSpeed = 45}, false);
    clawy.set_value(false); 
    
    
    cascadeTo(700,false);
    //go to score third pin
    AC = false;
    chassis.turnToPoint(30.74,13, 500, {.forwards = false}, false);
    chassis.turnToPoint(30.74,13, 200, {.forwards = false}, true);
    chassis.moveToPoint(30.74,13, 500, {.forwards = false,.minSpeed = 60}, false);
    
    //score third pin
    move(-30,0,0,150);
    chassis.waitUntilDone(); 
    cascadeDown(200); 
    pros::delay(100); 
    clawy.set_value(true); 
    pros::delay(150); 
    
    // back out of goal 
    

    chassis.turnToPoint(59,13, 300, {.forwards = true}, false);
    chassis.turnToPoint(59,13, 400, {.forwards = true}, true);
    chassis.moveToPoint(59,13, 700, {.forwards = true}, false);
    
    //align for reset
    move(60,0,0,150);
	chassis.waitUntilDone();
    pros::delay(100);

    skillsreset(100);
    //get first matchload
    chassis.moveToPoint(131,25, 500, {.forwards = true}, false);
    cascadeTo(0,false);
    chassis.turnToPoint(130.5,7.9, 350, {.forwards = false}, false); //prev 700
    chassis.turnToPoint(130.5,7.9, 400, {.forwards = false}, true);
    chassis.moveToPoint(130.5,7.9, 1000, {.forwards = false,.maxSpeed = 65}, false); //prev 1200
    move(-40,0,0,400);
    chassis.waitUntilDone(); 
    clawy.set_value(false); 
    move(-40,0,0,300);
    move(40,0,0,200);
    cascadeTo(20);
    move(-40,0,0,300);
    
    
    //back up out of first load
    chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
    chassis.moveToPoint(130,23.5, 700, {.forwards = true}, false);
    cascadeTo(1000,false);
    // go to goal to score first load
    chassis.turnToPoint(103,23.3, 200, {.forwards = false}, false);
    chassis.turnToPoint(103,23.3, 500, {.forwards = false}, true);
    chassis.moveToPoint(103,23.3, 1000, {.forwards = false,.minSpeed = 40}, false);
    move(-30,0,0,150);
    pros::delay(100);
    chassis.waitUntilDone(); 
    // Score first load
    cascadeDown(150); 
    pros::delay(100); 
    clawy.set_value(true); 
    pros::delay(200); 
    
    // back out of goal
    chassis.turnToPoint(133,23, 550, {.forwards = true,.minSpeed=40}, false);
    chassis.turnToPoint(133,23, 400, {.forwards = true}, true);
    chassis.moveToPoint(133,23, 900, {.forwards = true}, false);
    //align for reset
    move(60,0,0,150);
	chassis.waitUntilDone();
    pros::delay(100);
    skillsreset(100);

    //go for the second load 
    chassis.moveToPoint(131,25, 500, {.forwards = true}, false);
    cascadeTo(0,false);
    chassis.turnToPoint(129.5,7.9, 700, {.forwards = false}, false);
    chassis.turnToPoint(129.5,7.9, 350, {.forwards = false}, true);
    chassis.moveToPoint(129.5,7.9, 1200, {.forwards = false,.maxSpeed = 60}, false);
    move(-40,0,0,400);
    chassis.waitUntilDone(); 
    clawy.set_value(false); 
    move(-40,0,0,300);
    move(40,0,0,200);
    cascadeTo(30);
    move(-40,0,0,300);
    
    // back up out of loader
    chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
    chassis.moveToPoint(130,23.5, 1200, {.forwards = true,.maxSpeed = 60}, false);
    cascadeTo(1300,false); 
    chassis.turnToPoint(103,25.3, 400, {.forwards = false}, false);
    chassis.turnToPoint(103,25.3, 400, {.forwards = false}, true);
    chassis.moveToPoint(103,25.3, 1000, {.forwards = false,.minSpeed = 40}, false);
    
    // score second load
    move(-30,0,0,300);
    chassis.waitUntilDone(); 
    cascadeDown(200); 
    pros::delay(100); 
    clawy.set_value(true); 
    pros::delay(200); 

    
    
    chassis.turnToPoint(134,24, 600, {.forwards = true,.minSpeed=40}, false);
    chassis.turnToPoint(134,24, 300, {.forwards = true}, true);
    chassis.moveToPoint(134,24, 1000, {.forwards = true}, false);

    
    // align for reset
    
    move(60,0,0,150);
	chassis.waitUntilDone();
    pros::delay(100); 
    skillsreset(100);
    
    //go to get pin load
    chassis.moveToPoint(131,25, 200, {.forwards = true}, false);
    cascadeTo(0,false);
    chassis.turnToPoint(130.5,7.9, 400, {.forwards = false}, false);
    chassis.turnToPoint(130.5,7.9, 350, {.forwards = false}, true);
    chassis.moveToPoint(130.5,7.9, 1200, {.forwards = false,.maxSpeed = 60}, false);
    move(-40,0,0,400);
    chassis.waitUntilDone(); 
    clawy.set_value(false); 
    move(-40,0,0,300);
    move(40,0,0,200);
    cascadeTo(25);
    move(-40,0,0,300);
    
    

    //back out of pin load
    chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
    chassis.moveToPoint(130,23.5, 1000, {.forwards = true}, false);
    cascadeTo(300,false);



    chassis.turnToPoint(123.5,37.5, 500, {.forwards = false}, false);
    chassis.turnToPoint(123.5,37.5, 300, {.forwards = false}, true);
    chassis.moveToPoint(123.5,37.5, 1000, {.forwards = false,.minSpeed = 40}, false);
    
    move(-30,0,0,300);
    cascadeDown(200); 
    move(20,0,0,150);
    
    //score
    clawy.set_value(true); 
    pros::delay(100); 


    //move back to loader 2x2 
    chassis.turnToPoint(126.5,30.20, 300, {.forwards = true}, true);
    chassis.moveToPoint(126.5,30.20, 800, {.forwards = true}, false);
    cascadeTo(0,false);

    
    chassis.turnToPoint(127.42,10, 500, {.forwards = false}, false);
    chassis.turnToPoint(127.42,10, 350, {.forwards = false}, true);
    chassis.moveToPoint(127.42,10, 1200, {.forwards = false,.maxSpeed = 60}, false);
    
    //clamping motion 
    move(-40,0,0,400);
    chassis.waitUntilDone(); 
    clawy.set_value(false); 
    move(-40,0,0,300);
    move(40,0,0,200);
    cascadeTo(20);
    move(-40,0,0,300);
    
    chassis.turnToPoint(130,23.5, 350, {.forwards = true}, true);
    chassis.moveToPoint(130,23.5, 1000, {.forwards = true}, false);
    cascadeUp(300,false); 

    //go to goal
    chassis.turnToPoint(119,46, 400, {.forwards = false}, false);
    chassis.turnToPoint(119,46, 400, {.forwards = false}, true);
    chassis.moveToPoint(119,46, 1400, {.forwards = false,.minSpeed = 60}, false);
    move(-30,0,0,300);
    cascadeDown(200);
    pros::delay(100); 

    //scoring 2x2
    clawy.set_value(true); 
    pros::delay(200); 


    //back out of goal
    chassis.turnToPoint(126.8,36.60, 300, {.forwards = true}, true);
    chassis.moveToPoint(126.8,36.60, 1000, {.forwards = true,.minSpeed = 40}, false);
    cascadeTo(0,false);
    //go into loader to get 2x3
    chassis.turnToPoint(124,14.2, 700, {.forwards = false}, false);
    chassis.turnToPoint(124,14.2, 350, {.forwards = false}, true);
    chassis.moveToPoint(124,14.2, 1200, {.forwards = false,.maxSpeed = 60}, false);
    
    move(-40,0,0,400);
    chassis.waitUntilDone(); 
    clawy.set_value(false); 
    move(-40,0,0,300);
    move(40,0,0,200);
    cascadeTo(20);
    move(-40,0,0,300);
    //back out of loader after getting 2x3
    chassis.turnToPoint(125,30.5, 350, {.forwards = true}, true);
    chassis.moveToPoint(125,30.5, 1200, {.forwards = true}, false);
    cascadeTo(700,false);

    //go to goal after getting 2x3
    chassis.turnToPoint(116.5,47, 700, {.forwards = false}, false);
    chassis.turnToPoint(116.5,47, 400, {.forwards = false}, true);
    chassis.moveToPoint(116.5,47, 1400, {.forwards = false,.minSpeed = 60}, false);

    //score
    move(-30,0,0,150);
    pros::delay(100); 
    cascadeDown(200);
    pros::delay(100); 
    clawy.set_value(true); 
    pros::delay(200); 
    //go to toggle 

    //back out of goal
    chassis.turnToPoint(118.76,45.87, 300, {.forwards = true}, true);
    chassis.moveToPoint(118.76,45.87,  1000, {.forwards = true,.minSpeed = 40}, false);
    cascadeTo(0,false);

    chassis.turnToHeading(0,500); 

    chassis.turnToPoint(121.53, 63.40, 300, {}, true); 
    chassis.moveToPoint(121.53, 63.40, 600, {.minSpeed=90}, false); 

    biasedSwing(-10,127,600); 

    move(50,0,0,600); 

    spin(650);
    move(-127,0,0,850); 
    
}

// void awp() {

//     pros::Task autoclampTask(autoclamp, nullptr);

//     chassis.setPose(0,0,180);

//     toggle.move(-127); 
//     pros::delay(650); 
//     toggle.move(0); 

//     cascadeUp(175,false); 

//     //MOVE FORWARD TO ALIGN WITH ALLIANCE GOAL
//     chassis.moveToPoint(0,15,375,{.forwards = false, .maxSpeed = 70}, false);
//     chassis.waitUntilDone(); 

//     //pros::delay(3000); 

//     // //MOVE TO FIRST SCORE
//     chassis.turnToPoint(12,27, 280, {.forwards = false, .minSpeed = 80}, true);
//     chassis.moveToPoint(11, 27, 300, {.forwards = false, .minSpeed = 80}, false);

//     move(-30,0,0,550);
//     chassis.waitUntilDone(); 

//     //SCORE ALLIANCE PIN
//     cascadeDown(100,true); 
//     clawy.set_value(true); 
//     pros::delay(700); 

    
//     //MOVE BACK TO ALIGN
//     chassis.moveToPoint(-4.86, 18.8, 400, {.forwards = true, .minSpeed = 80}, false);
//     chassis.turnToHeading(302,600); 

//     //go to WALL PIN
//     chassis.moveToPoint(11.3, 12.5, 1100, {.forwards = false, .maxSpeed = 70}, false);

//     cascadeDown(0,false); 


//     //position for WALL PIN STRAIGHT
//     rightMotors.move(-100);
//     pros::delay(500); 
//     rightMotors.move(0); 
//     move(-50,0,0,250);
//     clawy.set_value(false); 
//     pros::delay(300); 
//     cascadeUp(300); 


//     //GO OUT OF WALL PIN
//     move(-40,0,0,200); 
//     chassis.turnToHeading(270,400); 
//     chassis.moveToPoint(36.75, 6,1000, {.forwards = false, .maxSpeed = 80}, false);

    
//     //TURN TO SCORE FIRST PIN
//     chassis.turnToHeading(140, 700);
//     cascadeUp(250); 
//     chassis.moveToPoint(40.44, 12.67, 900, {.forwards = false, .maxSpeed = 80}, false);

   
//     //SCORE FIRST PIN
//     move(-45,0,0,200);

//     cascade.move(-80); 
//     toggle.move(-80); 
//     pros::delay(250); 
//     cascade.move(0); 
//     toggle.move(0);
//     pros::delay(100); 
//     clawOpeny(); 
    
    
//     //GO OUT OF FIRST GOAL
//     chassis.turnToHeading(-237,1000); 
//     // chassis.turnToPoint(50.88,0.69, 100, {.forwards = true, .minSpeed = 70}, true);
//     chassis.moveToPoint(48.88,0.69,550, {.forwards = true, .maxSpeed = 50}, false);

//     cascadeDown(150); 
//     chassis.turnToHeading(219,400); 

//     chassis.waitUntilDone(); 


//     //MOVE TO SECOND PIN
    
//     AC = true; 
//     max = 60;
//     chassis.moveToPoint(40.71,7.75,1000,{.forwards = false, .maxSpeed = 40}, false);
   
//     pros::delay(100); 
//     AC = false; 

//     // // //ALIGN TOWARDS SCORING
//     chassis.turnToHeading(185,300); 


//     cascadeUp(250); 
    














   
//     // // //SCORE SECOND
//     // chassis.turnToPoint(60.5,35,200, {.forwards = false, .minSpeed = 40}, true);
//     // chassis.moveToPoint(60.5,35,1100,{.forwards = false, .maxSpeed = 80}, false);
//     // move(-30,0,0,200);

//     // cascade.move(-60); 
//     // toggle.move(-60); 
//     // pros::delay(200); 
//     // cascade.move(0); 
//     // toggle.move(0);
//     // clawOpeny(); 

//     // // //MOVE BACK TO THIRD PIN
//     // chassis.moveToPoint(53.7, 19.8, 500, {.forwards = true}, false);
//     // chassis.turnToHeading(135.2,800); 
//     // cascadeDown(300); 


//     // // //MOVE TO THIRD PIN
//     // AC = true; 
//     // max = 75; 
//     // chassis.turnToPoint(44.5, 39, 300 ,{.forwards = false}, true);
//     // chassis.moveToPoint(44.5, 39,1000,{.forwards = false, .maxSpeed = 40}, false);

//     // pros::delay(500); 
//     // AC =false; 

//     // //GO TO SCORE THIRD PIN
//     // chassis.turnToHeading(69,1000);
//     // cascadeUp(400);   

//     // chassis.turnToPoint(-10.82, 29.14, 300, {.forwards = false}, true); 
//     // chassis.moveToPoint(-10.82, 29.14, 1000, {.forwards = false, .maxSpeed = 90}, false); 
    
//     // move(-30,0,0,300); 

//     // //SCORE THIRD PIN
//     // cascadeDown(300); 
//     // clawOpeny(); 
// }





