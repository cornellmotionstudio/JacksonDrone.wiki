# Before You Go Too Far...

You will need some experience with microcontroller programming(best if you use Pico) and some familiarity with C. In this document, we divide the software into **TWO** categories.

**APIs**: Libraries that do the messy work(The tools). They do work, but they also serve as guidance for new developers to improve and modify. For example, the radio library reads the UART data from the radio receiver and decodes the hex string. It works, but if a new protocol is being used, developers can print out the hex string themselves and figure out which controls which with minor modifications.

**Demo Codes**: Part of the code/libraries is written as a reference. For example, a minimal state estimation and a PID controller are implemented. Readers might want to design more sophisticated controllers/estimators.

# System Overview

Let's start with an overview of a minimalistic flight control system. Such a flight controller is a one-core, single-threaded system with interrupts. There are two kinds of control: **Human Input** and **Stabilization**. Human Input is an outer-loop control signal, whereas stabilization control is an inner-loop signal.

**Outer Loop Flow Chart:**

Handheld Controller ==> Radio Receiver ==> Thrust A

**Inner Loop Flow Chart:**

IMU Data ==> Denoise => State Estimation ==> State Control ==> Thrust B

The final thrust will be the combination of the two, for example:

Final Thrust = Thrust A + Thrust B

This value will be passed into the ESC library to operate the motors.

# API Documentation

## PWM Electronic Speed Control (ESC) 

**Related files:** `ESC/esc.h`, `ESC/esc.c`

As for our ESC, which is loaded with the BLHeli Based firmware([Datasheet](https://raw.githubusercontent.com/bitdump/BLHeli/master/BLHeli_32%20ARM/BLHeli_32%20manual%20ARM%20Rev32.x.pdf)), its control signal to the motors is represented by a three-phase voltage signal.

To command the ESC from Pico, we need to send PWM signals with different duty cycles to represent 0%-100% throttle. Turns out, it expects a 
`50Hz` PWM signal, with a `5% duty-cycle` representing `min throttle(0%)` and a `10% duty-cycle` representing `max throttle(100%)`. 

The ESC library consists of a struct `ESC` to store information and several functions:

- `esc_setup()` takes in an `ESC` struct, PWM pin information, and other PWM characteristics to initialize the corresponding Pin with the desired frequency/wrap/slice/level and enables the PWM.

- `cali_motor()` calibrates the ESC to determine the min and max throttle. It should be done on an occasional basis; every time the ESC is calibrated, the calibration information is stored on the ESC memory.

- `arm_motor()` initiates the arming sequence PWM to the ESC to start taking in motor control commands. In our case, it sends the 0% throttle(10% duty-cycle) PWM signal until two beeps are heard.

- `motor_control()` takes in an `ESC` struct, a `percent_throttle` variable in `[0, 100]`, and a `MOTOR_NUM` variable. It converts the throttle signal to the corresponding PWM signal and sends it to the desired motor.

### Example

The following code calibrates the ESC, arms it, and makes each motor spin at 30%.

```
#include "../lib/ESC/esc.h"

// ESC const
#define PWM_WRAP 100000 // counts
#define PWM_FREQ 50     // hz
#define MAX_DUTY 0.1    // 10%
#define MIN_DUTY 0.05   // 5%

// PIN definition
#define PIN_PWM1 21
#define PIN_PWM2 20
#define PIN_PWM3 19
#define PIN_PWM4 18

static ESC esc;

int main()

{

  uint32_t PWM_PIN[4] = {PIN_PWM1, PIN_PWM2, PIN_PWM3, PIN_PWM4};
  esc_setup(&esc, PWM_PIN, PWM_FREQ, PWM_WRAP, MIN_DUTY, MAX_DUTY);

  //only needs to be done once with new batteries/motors
  //it makes a long sequence of beeps (check BLHeli Datasheet)
  cali_motor(&esc);
  //arm the motor, so it can be commanded to spin
  //it makes a lower tone beep followed by a higher tone beep
  arm_motor(&esc);

  //set to be 30% throttle for all four motors
  motor_control(&esc, 30, 1);
  motor_control(&esc, 30, 2);
  motor_control(&esc, 30, 3);
  motor_control(&esc, 30, 4);


}

```


## Radio

## MPU9250 Inertia Measurement Unit (IMU)

# Demo Code









<p align="center">
<img width="900" alt="fc" src="https://github.com/MotionStudioCornell/JacksonDrone/assets/39002684/dcb553ef-0629-4466-8bb1-fde7198eaa32">
</p>











