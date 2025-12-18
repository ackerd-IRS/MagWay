#ifndef SPULE_H
#define SPULE_H

#include <Arduino.h>
#include <TomIBT2.h>

//------------------------------- Coil Class -------------------------------
class Spule {
    TomIBT2 motor; // Motor driver instance

public:
    // Constructor: assign control pins
    Spule(int r_en, int l_en, int rpwm, int lpwm)
        : motor(r_en, l_en, rpwm, lpwm) {}

    // Initialize motor driver
    void begin() {
        motor.begin();
    }

    // Turn motor on with speed (-100..100)
    void on(int speed) {
        speed = constrain(speed, -100, 100);
        int pwm = map(abs(speed), 0, 100, 0, 255);

        if (speed > 0) {
            // Forward: make sure CCW is off first
            motor.rotate(0, TomIBT2::CCW);
            motor.rotate(pwm, TomIBT2::CW);
        } 
        else if (speed < 0) {
            // Backward: make sure CW is off first
            motor.rotate(0, TomIBT2::CW);
            motor.rotate(pwm, TomIBT2::CCW);
        } 
        else {
            off();
        }
    }

    // Turn motor off
    void off() {
        motor.rotate(0, TomIBT2::CW);
        motor.rotate(0, TomIBT2::CCW);
    }
};

//------------------------------- Coil Control Function -------------------------------
// Controls three coils (spule1-3) depending on direction and timing
// direction: 0=stop, 1=forward, 2=backward, 8=all off
// stepTime: active time per step
// pauseTime: pause between steps
// position: current position (not used in this function yet)
void coilControll(Spule& spule1, Spule& spule2, Spule& spule3,
                  int direction, unsigned long stepTime, unsigned long pauseTime, int position) {

    static unsigned long stepStartTime = 0; // timestamp for step timing
    static int step = 0;                     // current step in sequence
    unsigned long now = millis();

    switch (direction) {
        case 0: // Only middle coil always on
            spule1.off();
            spule2.on(100);
            spule3.off();
            break;

        case 1: // Forward sequence
            switch(step) {
                case 0:
                    spule1.on(100);
                    spule2.on(-100);
                    stepStartTime = now;
                    step++;
                    break;
                case 1:
                    if (now - stepStartTime >= stepTime) {
                        spule1.off();
                        spule2.off();
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 2:
                    if (now - stepStartTime >= pauseTime) {
                        spule2.on(100);
                        spule3.on(-100);
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 3:
                    if (now - stepStartTime >= stepTime) {
                        spule2.off();
                        spule3.off();
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 4:
                    if (now - stepStartTime >= pauseTime) {
                        spule3.on(100);
                        spule1.on(-100);
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 5:
                    if (now - stepStartTime >= stepTime) {
                        spule1.off();
                        spule3.off();
                        stepStartTime = now;
                        step = 0; // repeat sequence
                    }
                    break;
            }
            break;

        case 2: // Backward sequence (mirrored)
            switch(step) {
                case 0:
                    spule3.on(-100);
                    spule1.on(100);
                    stepStartTime = now;
                    step++;
                    break;
                case 1:
                    if (now - stepStartTime >= stepTime) {
                        spule1.off();
                        spule3.off();
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 2:
                    if (now - stepStartTime >= pauseTime) {
                        spule2.on(-100);
                        spule3.on(100);
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 3:
                    if (now - stepStartTime >= stepTime) {
                        spule2.off();
                        spule3.off();
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 4:
                    if (now - stepStartTime >= pauseTime) {
                        spule1.on(-100);
                        spule2.on(100);
                        stepStartTime = now;
                        step++;
                    }
                    break;
                case 5:
                    if (now - stepStartTime >= stepTime) {
                        spule1.off();
                        spule2.off();
                        stepStartTime = now;
                        step = 0; // repeat sequence
                    }
                    break;
            }
            break;

        case 8: // All coils off
            spule1.off();
            spule2.off();
            spule3.off();
            break;
    }
}

#endif
