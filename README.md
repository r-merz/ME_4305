# ME 4305: Autonomous Romi Final Term Project

**Mercy Rangel-Lopez** | ME 4305 | Fall 2026

[ME 4305 Project Portfolio](https://r-merz.github.io/ME_4305/) | [Project Repo](https://github.com/r-merz/ME_4305) | [Official demo video](https://youtube.com/shorts/UUqvkD3PhsI) |

## Project overview

Welcome to the ME 4305 Final Term Project repo! My name is Mercy Rangel-Lopez, a 4th-year mechanical engineering student with a concentration in mechatronics, and this project documents my journey in designing, building, and programming an autonomous Polulu Romi robot for a time-tiral challenge. For the ME 4305 term project, I programmed a Romi mobile robot to complete an autonomous course involving line following, a garage maneuver, cup placement, a circular loop, and a final reverse maneuver. Romi used feedback from a line-sensor array, wheel encoders, an inertial measurement unit (IMU), and an ultrasonic sensor to navigate the course. The robot ran MicroPython on a Nucleo microcontroller and used a cooperative task scheduler to coordinate sensing, decision-making, and motor control.

The objective was to complete the course reliably and accurately while reducing the total run time. The course required Romi to respond to both continuous sensor information and discrete events, including detecting a line, reaching a travel distance, completing a turn, and identifying when to transition to the next maneuver. Romi integrates multiple subsystems, including: 

- **Motor and Encoder Drivers** for precise wheel control and odometry. 
- **IR Sensor Array** for line following with calibrated readings. 
- **Ultrasonic Sensor** to prevent collision with the garage wall.
- **Closed-Loop Control** using a P-based system for quick, smooth movement along the game path.
- **Task-Based Multitasking** for efficient coordination between system components. 

This repo includes the full **codebase, circuit diagrams, state machine logic,** and **test results.** Below you will find a structured breakdown of my implementation, challenges, and optimizations. 

## Table of Contents

- [Project Overview](#project-overview)
- [Required Parts and Materials](#required-parts-and-materials)
- [Romi Assembly](#romi-assembly)
- [The Challenge](#the-challenge)
- [Course Strategy and Sequence](#course-strategy-and-sequence)
- [System Overview](#system-overview)
- [Wiring Diagram](#wiring-diagram)
- [Software Architecture](#software-architecture)
- [Task Diagram](#task-diagram)
- [Source-File Guide](#source-file-guide)
- [Finite State Machines](#finite-state-machines)
- [Control Theory and Implementation](#control-theory-and-implementation)
- [IR Centroid and Feedback Control](#ir-centroid-and-feedback-control)
- [Kinematics of the Romi Robot](#kinematics-of-the-romi-robot)
- [Testing, Tuning, and Troubleshooting](#testing-tuning-and-troubleshooting)
- [Results and Demonstration](#results-and-demonstration)
- [Limitations and Future Improvements](#limitations-and-future-improvements)
- [Using the Code](#using-the-code)
- [Conclusion and Results](#conclusion-and-results)

<img width="998" height="1194" alt="image" src="https://github.com/user-attachments/assets/b2315b38-9498-4590-9e16-1c6421a50aaf" /> 
<img width="944" height="1146" alt="image" src="https://github.com/user-attachments/assets/856d07e2-f434-4f60-b1c8-fb4ad500fe33" />
**Figure 1** Completed Romi with STM32 Nucleo microcontroller, ShoeOfBrian, motor driver, Arduino UNO HC-SR04 ultrasonic sensor, QTR line sensor, and IMU sensor. 

## Required Parts and Materials 
| Quantity | Item |
| --- | --- |
| 1x | [120pcs 20cm Dupont Ribbon](https://www.amazon.com/dp/B07GCY6CH7) | 
| 1x | [NiMH AA Battery Charger](https://www.amazon.com/dp/B00JHKSLM8) | 
| 6x |[NiMH AA Batteries ](https://www.amazon.com/dp/B0D2JCY87L) | 
| 2x | [1x6 Pin Dupont Housing](https://www.pololu.com/product/1905) | 
| 2x | [2x6 Pin Dupont Housing](https://www.pololu.com/product/1914) | 
| 2x | [2x13 Pin Dupont Housing](https://www.pololu.com/product/1969) | 
| 1x | [HC-SR04 Ultrasonic Sensor](amazon.com/WWZMDiB-HC-SR04-Ultrasonic-Distance-Measuring/dp/B0B1MJJLJP/ref=sr_1_3?crid=FVT69KONIBEH&dib=eyJ2IjoiMSJ9.SdiLh2whZEJH-Hm8SzELzVkeOD09VgsyXDvXuWH6ocPxuYdi3_Zsj-PHBvXk0dTCH6AsCKDNwToevI09x6ysKBIR4dBVBlqQlPmxGvMqZcLfIhr0qF8MmvCDz-SGLVPXQuhcL9zMsj1rB6bbUX0rk7-zzXQoJW3T8qeAl9WP5PsAGcc3m6UxOiI5gFgE00-FoIhzs1_2f29ZZxLc42kY3jM0yZ7WMuAzQpJVdt7CM1v24syWelvHp4uxod3Z8wcFnrB39l_TvCNShfshRG_tl0kKl1eor1Uc0ex2VT4Rli8.eAqbfsoLS9tIb-Tu47azeXLcbV5Ia9rRohqR4Vl2txk&dib_tag=se&keywords=hc+sr04&qid=1797831789&sprefix=hc+sr04+%2Caps%2C389&sr=8-3) | 
| 1x | [IR Reflectance Sensors](https://www.pololu.com/category/123) | 
| 1x | [USB-Mini-B to USB-C Cable or USB-A to USB-Mini B Cable](https://www.amazon.com/dp/B082F3M1HW)| 
| 1x| USB-C to USB Adapter (optional) | 

## Miscellaneous Components 
| Quantity | Component| 
| --- | --- |
| 4x | M2.5 x 8mm Standoff | 
| 4x | M2.5 x 10mm Standoff | 
| 4x | M2.5 x 30mm Standoff | 
| 4x | M2.5 x 6mm Socket Head Cap Screw | 
| 4x | M2.5 x 8mm Socket Head Cap Screw | 
| 4x | M2.5 x 10mm Socket Head Cap Screw | 
| 4x | M2.5 Nylon Flat Washer | 
| 4x | M2.5 Nylon Lock Nuts | 
| 8x | M2.5 Nyon Washer | 
| 1x | Acrylic Romi-to-Shoe Adapter | 
| 1x | BNO055 IMU Breakout Board | 
| 1x | Modified Shoe of Brian (w/o Bead or Resistors) | 
| 1x | Extra Nucleo L476RG | 
| 1x | Romi Chassis w/ Motor, Encoders, Wheels and Casters | 

## Tools Required 
| Quantity | Tool | 
| --- | --- | 
| 1x | 2mm Hex Driver (for M2.5 SHCS) | 
| 1x | 5mm Nut Driver (for M2.5 Nuts) | 
| 1x | Small Adjustable Wrench or Parallel Pliers | 
| 1x | 1.8mm Slotted/Flat Blade Screwdriver or Small Pry Bar | 

## Romi Assembly 
> Note: The following manual is taken from the ME 4305 Lab Manuals provided by Professor Charlie Refvem throughout the Fall Semester of 2026 at the California Polytechnic State University in San Luis Obispo. 


## The Challenge
The objective of the project was to program an autonomous Romi robot to navigate a course as quickly and reliably as possible. The course combined line following with maneuvers that could not be completed using the line sensor alone.

After starting, Romi performed a lane change and followed the course toward a garage. Inside the garage, the robot had to travel between pillars and approach a wall. It then reversed toward a cross, positioned itself to move a cup toward the goal, and returned toward checkpoint 3.

From checkpoint 3, Romi traveled along a straight section toward a circular loop. After following the loop, it crossed a gap to acquire the exit line and continued through the curved section toward the final checkpoints. At checkpoint 7, Romi turned and reversed toward checkpoint 8.

Completing the course required several sensing and control methods:
- Line sensing to locate and follow the marked path.
- Wheel encoders to estimate wheel velocity and traveled distance.
- IMU heading feedback to control turns and help maintain a desired direction.
- Ultrasonic ranging to support the garage wall approach.
- State-based control to select the appropriate action and transition between maneuvers.
A major challenge was maintaining accuracy when the line sensor was over white space. During these segments, Romi relied on heading and wheel-motion estimates, which could be affected by wheel slip, battery condition, initial placement, and sensor readings.

## What's Unique about My Design? 
My design combined several feedback methods within a single autonomous mission rather than relying on line following for the entire course. The robot selected its behavior based on its current maneuver and the available sensor information.

The main features of the implementation were:
1. Different navigation methods for different parts of the track. Romi used line following on marked sections, encoder-based travel for selected distances, IMU heading measurements for turns and straight segments, and ultrasonic sensing during the garage approach.
2. A state-based mission sequence. The course was divided into smaller maneuvers. Each state commanded a specific action and monitored a condition—such as distance traveled, heading change, line detection, or a sensor reading—before transitioning to the next state.
3. Independent wheel control. Each wheel had its own motor task and encoder feedback. This allowed the navigation logic to request separate left and right wheel speeds while the wheel controllers regulated the motors.
4. Line-loss recovery. The mission logic included search and recovery behavior for situations where Romi expected to find a line but detected white space.
5. Untethered operation. After the program and calibration data were loaded onto the robot, the mission could be started onboard and run without a continuous USB connection.
6. Memory-conscious MicroPython implementation. Large mission modules were compiled into .mpy files for deployment after memory-allocation issues were encountered during development.
The project also provided an opportunity to investigate a Bluetooth-based controller. Further development of wireless control is a potential next step; it was not required for the autonomous run described here.

## Course strategy and sequence
<img width="2728" height="1016" alt="image" src="https://github.com/user-attachments/assets/e996ef9a-e592-4ce6-972c-b8d910c42f0a" />
**Figure 2** Annotated track map. 

Romi was started with the on-board button and ran the sequence automatically. The course was divided into smaller maneuvers so that the robot could use the sensing method best suited to each portion of the track.

1. **Start and approach:** Romi departed the initial line, performed the lane maneuver, acquired the target line, and continued toward the estimated location of checkpoint 2.
2. **Garage:** Romi aligned with the garage, traveled toward the wall, and used the ultrasonic sensor as part of the garage sequence. The automatic mission controller then requested the next stage.
3. **Cross and cup:** Romi reversed toward the cross, turned and traveled into position, then reversed into the cup. Encoder distance estimates and IMU heading feedback controlled the travel and turns. Romi then returned toward the cross and proceeded to checkpoint 3.
4. **Approach to the loop:** From checkpoint 3, Romi aligned and traveled approximately 18.5 inches toward the loop entrance at CP4A. It then searched for and acquired the loop line.
5. **Loop and exit:** Romi followed the loop while tracking changes in IMU heading to estimate progress around it. After the loop, it aligned for the exit, crossed the gap, and searched for the line toward CP5.
6. **CP5 through CP8:** Romi followed the line through the curved section toward CP6 and CP7. The supplied mission code estimates CP7 using encoder travel from CP5; it then commands a clockwise turn and reverses toward CP8.

The exact order and settings should be checked against the final version on the robot, especially if the loop exit or CP7 logic was changed after the supplied code was saved. Distances are estimates based on wheel rotation and can be affected by slip.

## System Overview - Hardware and sensing
Romi is a differential-drive mobile robot with two independently driven wheels. A Nucleo microcontroller runs MicroPython and coordinates the robot’s sensors, motor controllers, and mission logic.

| Component | Function |
| --- | --- |
| STM32 Nucleo | Runs the MicroPython program and coordinates the robot’s tasks. |
| QTR line-sensor array | Measures surface reflectance and estimates the line’s position relative to the robot. |
| Left and right encoders | Measure wheel rotation for velocity feedback and travel-distance estimates. |
| BNO055 IMU | Supplies heading information for turns and heading correction. |
| Ultrasonic sensor | Provides distance information during the garage maneuver. |
| Motor drivers | Apply control commands to the left and right motors. |
| Motors and wheels | Produce the forward, reverse, and turning motion needed to navigate the course. |

## Wiring Diagram
<img width="987" height="1307" alt="image" src="https://github.com/user-attachments/assets/99d601a3-246b-427f-82b3-a6d072adc7b5" />
**Figure 3** Wiring Diagram showing the electrical connections between the STM32 Nucleo, motor drivers, encoders, line sensor, IMU, and ultrasonic sensor. The Nucleo receives sensor data, executes the control program, and commands the motor drivers to move Romi through the course.

The two motor drivers each use pulse-width modulation (PWM), a direction signal, and an enable signal to control a wheel motor. The corresponding wheel encoders provide position measurements that are used to estimate wheel speed and distance traveled.

The QTR reflectance sensor array connects to analog inputs on the Nucleo. The BNO055 IMU communicates with the microcontroller to provide heading measurements. The ultrasonic sensor provides a distance measurement during the garage maneuver. All devices share a common ground.

The following tables summarize the connections shown in the diagram. The final connections should be checked against the physical robot and the pin definitions in the final code.

### Table 1. Motors and Encoders

| Component | Signal | Nucleo pin |
| --- | --- | --- |
| Left motor driver | PWM | PA8 |
| Left motor driver | Direction | PB5 |
| Left motor driver | nSLEEP | PB10 |
| Right motor driver | PWM | PA10 |
| Right motor driver | Direction | PB4 |
| Right motor driver | nSLEEP | PB3 |
| Left encoder | Channel A | PC6 |
| Left encoder | Channel B | PC7 |
| Right encoder | Channel A | PB6 |
| Right encoder | Channel B | PB7 |

### Table 2. Line Sensor

The 13-channel Pololu QTR-HD-13A sensor array uses the following channel-to-pin mapping in the inspected line-sensor source file:

| Sensor channel | Nucleo pin | Sensor channel | Nucleo pin |
| --- | --- | --- | --- |
| 1 | PA0 | 8 | PA6 |
| 2 | PA1 | 9 | PA5 |
| 3 | PA4 | 10 | PC2 |
| 4 | PB0 | 11 | PC3 |
| 5 | PC1 | 12 | PC4 |
| 6 | PC0 | 13 | PC5 |
| 7 | PA7 | — | — |

### Table 3. BNO055 IMU Sensor 

| Signal | Nucleo pin |
|---|---|
| SCL | PB13 |
| SDA | PB14 |
| GND | GND |
| VIN | 3V3 | 
| RST | Left unconnected | 

### Table 4. HC-SR04 Ultrasonic Sensor 

| Signal | Nucleo pin |
|---|---|
| TRIG | PC8 |
| ECHO | PC9 |
| VIN | 5V | 
|GND | GND | 

### Nucleo pinout reference

The following reference shows the Nucleo-L476RG Arduino and Morpho
header pin locations and alternate functions:

[Nucleo-L476RG pinout reference — MicroControllersTech](https://microcontrollerstech.com/nucleo-l476rg-pinout/)

The wiring diagram and tables above describe the connections used for this Romi. The general pinout reference can be used to locate the corresponding pins on the Nucleo headers.

## Software architecture

The software is organized into cooperative tasks. The user task handles start and stop commands, the mission task coordinates the overall sequence, and the line and mission logic determine the wheel-speed requests for the active maneuver. The two motor tasks use encoder feedback to regulate the individual wheel speeds.

A typical control sequence is:
1. Sensors provide line position, wheel motion, heading, or distance information.
2. The active mission state determines the appropriate maneuver.
3. The navigation controller requests left and right wheel velocities.
4. The wheel controllers compare requested and measured wheel velocities.
5. The motor drivers apply the resulting motor commands.
6. Updated sensor readings provide feedback for the next control cycle.

### Table 5. Tasks and Responsibilities

| Task or module | Responsibility |
| --- | --- |
| User task | Handles user commands and the start/stop interface. |
| Mission task | Coordinates the automatic sequence and requests the next maneuver when the preceding stage is complete. |
| Line task and mission logic | Reads line information, selects the current navigation state, and requests wheel speeds for the current maneuver. The later mission logic is implemented in `mission3.py`. |
| Ultrasonic task | Measures distance to support the garage sequence. |
| Left and right motor tasks | Read encoder information and regulate the two wheel speeds independently. |

A typical control path is: **sensor readings → maneuver/state decision → left and right wheel-speed requests → motor velocity controllers → motor drivers and wheels**. Encoder feedback closes the wheel-speed loops, while line and heading measurements provide higher-level feedback for navigation.

## Task Diagram 
<img width="2407" height="1560" alt="image" src="https://github.com/user-attachments/assets/96c810f2-d060-4f30-9e96-add6802b5405" />
**Figure 4.** Finalized cooperative task diagram for autonomous Romi robt, showing how the shared data or requests between tasks and list each task's actual period and priority from the final program. Rectangles represent tasks, and arrows carry the names and types of shared data from producer to consumer. The arros show the main automatic-run data flow. The shared values are entries in Python dictionaries. The user and mission tasks initiate and coordinate maneuvers through shared dictionaries. The line task combines sensor and mission information to request wheel speeds, while the motor tasks regulate each wheel and report encoder feedback. Periods are nominal scheduler periods, and actual execution intervals depend on task execution and yielding. Mission priority 4 comes from the runtime profile after fixing scheduling delays, while main has a priority of 1. Mission3_step runs as part of the line task and is not a separately scheduled task. 

## Source-File Guide 
The editable Line and mission sources are taskline.py and mission3.py. The supplied main.py imports taskline_compiled, and the Line task imports mission3_compiled; therefore, those sources must be compiled to the corresponding .mpy module names for the documented deployment. The tested board also contained compiled device-task modules. The older taskmission.py, taskmotor.py, and taskuser.py should not be assumed to be the files used at runtime simply because they are present in the repository.

### Table 6. File Guide 

| File | Purpose |
|---|---|
| `main.py` | Entry point; creates the hardware interfaces, shared data, and scheduled tasks, then runs the scheduler. |
| `taskuser_device.py` | Handles the blue button, user commands, requests, and output. |
| `taskmission_device.py` | Coordinates the high-level mission sequence and monitors maneuver completion. |
| `taskline.py` | Implements line following, lane-change and garage behavior, and calls the later mission logic. |
| `mission3.py` | Implements the cross, cup, CP3, loop, exit, recovery, CP7, and final reverse states. |
| `taskmotor_device.py` | Runs the wheel motor task: encoder updates, velocity feedback, and motor-effort commands. |
| `taskultrasonic.py` | Measures ultrasonic echo timing and supplies distance-related information for the garage maneuver. |
| `motor.py` | Interfaces with a motor driver using PWM, direction, and enable signals. |
| `encoder.py` | Interfaces with a wheel encoder and supplies position and velocity information. |
| `ClosedLoop.py` | Implements the wheel velocity controller. |
| `linesensor.py` | Reads and processes the line-sensor array and calculates the line centroid. |
| `line_calibration.py` / `line_calibration.json` | Support and store the robot’s line-sensor calibration. |
| `imu.py` | Interfaces with the BNO055 for heading and related IMU readings. |
| `imu_calibration.py` / `imu_calibration.json` | Support and store the robot’s IMU calibration profile. |
| `cotask` | Provides cooperative task scheduling; the exact version used on the robot still needs to be identified. |
| `PC_auto_plotter.py` | Computer-side serial interaction and plotting utility; describe only the functions you actually used. |

### State-based control

The navigation logic advances through states instead of treating the full course as a single timed motion. Each state has an action and a condition for transitioning to the next state. For example, a turn state commands opposing wheel speeds while comparing the current IMU heading with the heading recorded at the start of the turn. Once the requested change in heading is reached, Romi stops turning and enters the next travel state. Other transitions use encoder distance, line detection, or an ultrasonic measurement.

Timeouts and line-loss checks provide ways to stop or recover when an expected event does not occur. These checks are important because a distance estimate or a sensor reading may be incorrect if the wheels slip, the line is missed, or lighting and battery conditions change.

## Finite State Machines (FSMs)

## TaskMotor FSM and Wheel-Velocity Controller

<img width="2080" height="1338" alt="image" src="https://github.com/user-attachments/assets/6fe7396e-c0f8-4b68-bca7-9334dc5e0360" />
**Figure 5** TaskMotor FSM. WAIT waits for a following command or wheel-test request. FOLLOW reads encoder, calculculates wheel velocity, and updates motor effort using line_setpoint_rad_s. TEST runs the requested motor test and records its measurements. Line following condition takes precedence over a test request in WAIT. The arrows into WAIT describe the software's return to its waiting state and does not mean the program restarts after shutdown. 

Each wheel has a TaskMotor instance that manages its operating state, reads its encoder, and commands its motor. During closed-loop operation, TaskMotor calls the `ClosedLoop` controller to calculate the motor effort from the requested and measured wheel velocities.

`ClosedLoop.py` is a controller class called by TaskMotor rather than a separately scheduled task. Its integral value is retained between updates, and its reset method clears that value when requested. Figure 5 therefore shows the task-level states, while the wheel-control block diagram shows the feedback calculation performed within closed-loop operation.

## TaskMission FSM
<img width="1882" height="1414" alt="image" src="https://github.com/user-attachments/assets/2fc52c89-0428-4831-849a-91183bf63863" />
**Figure 6** TaskMission FSM with automatic and manual transitons for the automatic run specifically. This task coordinates the overall sequence by sending requests to TaskLine and checking when each maneuver finishes. WAIT_AUTO_PUSH and RUN_AUTO_PUSH is for a separate cup-push path, while WAIT_FOR_ONE is for manual sequencing. 

## TaskLine / MasterMind FSM 
<img width="1866" height="1370" alt="image" src="https://github.com/user-attachments/assets/55eb651d-c171-4d2e-84a8-02274d738ea8" />
**Figure 7** TaskLine FSM. For the initial line and lane change branch, as represented in black, for any active state, stop request or shutdown / stop maneuver and return to WAIT. WAIT waits for a maneuver request. LANE_FOLLOW_START follows the initial line and monitors departure distance. LANE_DEPART steers away from the intial line, estimates lateral movement, and watches for white space. LANE_RETURN steers toward the parallel line and checks for valid line readings. LANE_FOLLOW_TARGET follows the acquired line toward the estimated location of CP2. The full run starts the departure after an estimated 0.25m of travel. The standalone lane-change test instead uses a time delay. 

DISTANCE_TEST follows the line and measures the distance traveled from the CP2 estimate. GARAGE_ADVANCE drives forward while measuring the encoder distance. GARAGE_TURN turns CW while measuring the change in IMU heading. 

<img width="1608" height="1232" alt="image" src="https://github.com/user-attachments/assets/418c22cf-e1bf-49b4-8b02-e9945a1cd7c8" />
The garage sequence begins after TaskMission receives GARAGE_TURN_COMPLETE and sends TaskLine a garage_request. GARAGE_DRIVE drives forward and measures encoder distance. GARAGE RIGHT_TURN turns CW and monitors the IMU heading change. GARAGE_WALL_APPROACH drives forward the wall using encoder distance, then using ultrasonic readings to finish the approach. 

After GARAGE_SEQUENCE_COMPLETE, TaskMission requests mission 3 and ends as Romi begins traveling toward CP3. The next TaskLine section begins reversing from the garage toward the cross. Note: MISSION3_TURN_CW commands a CCW turn and MISSION3_REACQUIRE_LINE travels a fixed encoder distance without requiring line detection. For the other states, MISSION3_REVERSE_TO_LINE waits for both motor tasks to become active and records the IMU heading. MISSION3_TURN_CW turns CCW while monitoring IMU heading. MISSION3_REACQUIRE_LINE travels the configured distance using encoder feedback and heading correction. MISSION3_TURN_CCW continues the next turn while accumulating IMU heading changes. MISSION3_CUP_APPROACH reverses toward and pushes the cup while holding the selected heading. MISSION3_RETURN_CORSS travels forward toward the cross using encoder distance and heading correction. MISSION3_TURN_TO_CP3 turns toward CP3 approach while monitoring IMU heading. All non-WAIT states have a self-loop to each moving state: target not reached and no fault / continue state's action. All non-WAIT states also return to WAIT for timeout, wrong turn direction, or motor stopped. 

MISSION_CP3_ADVANCE travels toward CP3 using encoder distance and IMU heading correction. MISSION_CP3_SECOND_TURN turns CW while monitoring the IMU heading change. 
MISSION4_LINE_FOLLOW travels toward the loop using encoder distance and heading correction. MISSION4_LOOOP_ACQUIRE turn and move to search for the loop line, then confirm line detection. MISSION4_LOOP_FOLLOW follows the loop line while accumulating IMU heading changes. From an active state: applicable timeout, motor stopped, wrong turn direction, or line lost beyond the allowed limit / stop and report the corresponding completion reason. Note: For failure transitions from an active state: applicable timeout, motor stopped, wrong turn direction, or line lost beyond the allowed limit / stop and report corresponding completion reason. MISSION4_LOOP_ACQUIRE contains several internal phases controlled by target_line_count, represented by one state on this high-level FSM. There is turn, forward movement, and line confirmation inside this circle. 

<img width="2130" height="732" alt="image" src="https://github.com/user-attachments/assets/9eb0beb8-2cbf-4809-b41a-ecd26991a8ed" />
MISSION4_EXIT_SEARCH uses IMU heading to align Romi for the loop exit. MISSION4_GAP_CROSS causes Romi to drive across the gap while holding the heading and looking for the CP5 exit lline. The exit line is not found by normal distance limit. Instead, Romi performs the configured IMU turn, then searches forward for up to one square. If the line is confirmed, MISSION4_EXIT_FOLLOW is entered. Otherwise, Romi stops and reports MISSION4_CP5_RECOVERY_LINE_NOT_FOUND. Recovery uses internal phases within MISSION4_GAP_CROSS. In MISSION4_EXIT_FOLLOW, Romi follows the exit and slalom, estimating distance from the CP5 line pickup. MISSION4_RIGHT_SEARCH, Romi searches for a lost line by sweeping in one direction and then the other. MISSION4_CP7_TURN, Romi turns CW while monitoring the IMU heading change. MISSION4_FINISH_REVERSE, Romi reverses toward CP8 using encoder distance and heading correction. The same usual fault note for applicable timeouts, stopped motors, and wrong turn direction applies. The CP7 angle, CP5 recovery direction, and distance threshold were tuned. 

## Ultrasonic Sensor Task FSM 
<img width="1878" height="1206" alt="image" src="https://github.com/user-attachments/assets/0d5b1afe-078a-4320-a29a-624dd927757d" />
**Figure 8** Ultrasonic task FSM, which supports garage-wall approach and uses a waiting flag instead of named self.state value, making this a behavioral FSM. READY waits until it is time to send another ultrasonic triger. WAIT_FOR_ECHO waits for the echo interrupt to record the pulse. Note: Interrupt callback - while waiting is true, the echo interrupt records the rising-edge time and then the falling-edge time. The scheduled ultrasonic task copies those timestamps with interrupts briefly disabled and calculates the pulse duration. The ultrasonic task runs at a period of 10ms and a priority of 4. The echo callback is asynchronous and is not a separate scheduled task. The 80ms interval is measured from the previous trigger. 

<img width="1928" height="1344" alt="image" src="https://github.com/user-attachments/assets/c1ebb981-f07d-4ba5-b709-c2bf85f1665e" />
**Figure 9** TaskUser FSM. This task reads the blue button and incommind commands, then writes requests for TaskMission and TaskLine. This task does not use self.state, instead using pending and numeric variables for input behavior. WAIT_FOR_COMMAND means no numeric value is pending while ENTER_NUMBER means a setting command was received and its numeric value is collected. The blue button starts the automated game track sequence, which is done by polling and debouncing the button. A stable press requests mission command 0. Button handling occurs in the task looo alongside the input parser and is not a separate state in this diagram. Commands x and e request shutdon, and the task handles logging and Bluetooth heartbeat checks alongside command inut. These two behaviors are not captured by the two parser states. TaskUser runs at a period of 10ms and priority 4. Command 1 runs the garage sequence of the game track, starting from the garage entrance and ending at the garage wall, command 3 runs from the garage wall to the cup sequence, loop, slalom, and ends at CP8. 
[Insert updated state-transition diagrams for the garage sequence and the later mission. Label each transition with its measured event or condition and its resulting action.]

## Control theory and implementation

### Line following

The line array measures reflected light at several locations across the front of the robot. After calibration, the sensor readings are used to calculate a weighted line centroid. In general form,

$$
 x_{line}=\frac{\sum_i w_i x_i}{\sum_i w_i}
$$


where $$(x_i\)$$ is the position of sensor element $$(i\)$$ and $$(w_i\)$$ is its line-detection weight. A centroid away from the desired sensor center indicates a lateral line-following error. If the sensor array does not detect enough line signal, the navigation logic treats the line as lost rather than relying on an invalid centroid.

The line controller changes the requested wheel velocities based on that error. For the sign convention used in the supplied line-control code, the form is:

```python
correction = self.line_kp * centroid
self._set_wheels(self.base_speed + correction,
                 self.base_speed - correction)
```

The common base speed moves Romi along the course, while the difference between the two wheel requests steers it toward the line. The motor tasks then work to make the actual wheel speeds match those requests.

### Heading and distance feedback

The IMU is used to measure a change in heading relative to a recorded starting heading. For a turn, Romi records its heading at the beginning of the maneuver and compares it with subsequent readings. Wrapping the difference keeps the angle comparison consistent around the heading boundary. During straight travel, the difference between the target and current heading can be used to adjust the left and right wheel-speed requests and reduce drift.

Wheel encoders provide a travel estimate. For left and right wheel angular displacements $$(\Delta\theta_L\)$$ and $$(\Delta\theta_R\)$$, with effective wheel radius $$(r\)$$, the estimated distance along the robot's path is

$$
 d \approx \frac{r}{2}(\Delta\theta_L+\Delta\theta_R).
$$

This estimate is useful for the garage, cup, gap, and checkpoint maneuvers, but it measures wheel rotation rather than the robot's exact position on the floor. Wheel slip, uneven contact, and uncertainty in wheel radius can therefore cause the estimated and actual positions to differ.

### Wheel velocity control

Each motor task uses encoder-based wheel-speed measurements and a closed-loop velocity controller. The supplied `ClosedLoop.py` implements a proportional–integral (PI) form:

$$
 e_k=\omega_{request,k}-\omega_{measured,k},\qquad
 u_k=K_p e_k+I_k.
$$

The output is limited to the allowed range. The controller conditionally updates the integral term to reduce windup when the requested output saturates. This inner loop helps the wheels reach their requested velocities while the higher-level line and heading controllers decide what those requests should be. Confirm the deployed gains and whether the integral gain was enabled in the final run before reporting their numerical values.

<img width="2985" height="1580" alt="image" src="https://github.com/user-attachments/assets/e6232053-7afb-49e7-89e7-801510a5d6a8" />
**Figure 10** Line-following and wheel-speed control block diagram showing the line controller, requested wheel speeds, the two wheel controls, motors, encoders, and sensor feedback for left and right wheels. The line sensor estimates the line centroid, and the line controller adjusts the left and right wheel-speed requests around a base speed. Each motor task compares its requested speed with encoder-based velocity feedback and updates motor effort. The line controller converts the signed centroid into a steering correction. The mixer combines correction with the base speed to produce a request for each wheel. Each wheel controller compares its request with encoder-measured speed and commands its motor. The two motors move Romi, changing what the line sensor measures and closing the outer loop. This shows the normal encoder-measured velocity mode. The wheel controllers are P controllers, although PI control is supported. ClosedLoop.py supports PI control, but the available main.py initializes ki_s to 0.00, which makes the wheel controller P-only for that configuration. The ClosedLoop class supports proportional–integral control and output limiting. In the inspected configuration, the integral gain is set to zero, so the wheel-velocity controllers operate as proportional controllers. Verify the final deployed gains before reporting them as demonstration settings.

<img width="3140" height="1580" alt="image" src="https://github.com/user-attachments/assets/a542ea4b-47f8-4e21-86c6-c6d8304de570" />
**Figure 11** IMU heading-hold controller block diagram with both wheel controllers and encoder-feedback loops, used during straight driving and turns. Romi maintains a selected heading during straight segments, including the garage approach and cup reversal. Romi's IMU-controlled turns use separate state logic that compares a heading change with a turn target and commands a turn until a target is reached. Heading hold helps Romi maintain the heading it was given. It does not by itself correct a sideways offset from a line or guarantee that the initial heading was aligned with the track. Romi compares a stored target heading with the current BNO055 heading and adjusts the two wheel-speed requests. A bounded correction adjusts the left and right wheel-speed requests, while the inner, independent encoder-feedback controllers regulate both wheel individual speeds as Romi maintains the selected heading. 

## IR Centroid and Feedback Control
In the inspected code, line following is proportional, and the wheel-controller class supports PI.

### Measuring line position
The QTR-HD-13A sensor array uses 13 infrared reflectance sensors to measure the surface beneath Romi. Each channel produces a reading that is compared with previously recorded black and white calibration values.

For sensor channel $$(i\)$$, the inspected driver calculates a normalized black-line weight using:
$$
w_i =
\operatorname{clip}
\left(
\frac{r_i-r_{i,\mathrm{white}}}
{r_{i,\mathrm{black}}-r_{i,\mathrm{white}}},
0,1
\right)
$$

where:

- $$(r_i\)$$ is the current sensor reading.
- $$(r_{i,\mathrm{white}}\)$$ is the calibrated white-surface reading.
- $$(r_{i,\mathrm{black}}\)$$ is the calibrated black-surface reading.
- $$(w_i\)$$ is the normalized weight, limited to the range from 0 to 1.

A larger weight indicates that the sensor is detecting a surface closer to its calibrated black reading. Because each channel is calibrated individually, the calculation helps account for differences between sensors.

The line position, or centroid, is calculated as a weighted average of the sensor positions:
$$
x_c = \frac{\sum_{i=1}^{13} x_i w_i}{\sum_{i=1}^{13} w_i}
$$
Here, $$(x_i\)$$ is the lateral position of sensor $$(i\)$$, and $$(x_c\)$$ is the estimated line position relative to the center of the array. In the inspected driver, the sensor positions range from $$(-24\)$$ mm to $$(+24\)$$ mm in 4 mm increments.

If the total weight is zero, the centroid is undefined. The program can then treat the line as undetected and use the appropriate search or recovery behavior.

### Example centroid calculation
Suppose three adjacent sensors have the following positions and normalized weights:

Sensor position $$(x_i\)$$	Weight $$(w_i\)$$
$$(-4\) mm	0.2$$
$$(0\) mm	0.8$$
$$(+4\) mm	0.4$$
The estimated centroid is:
$$
x_c =
\frac{(-4)(0.2)+(0)(0.8)+(4)(0.4)}
{0.2+0.8+0.4}
\approx 0.57\text{ mm}
$$
This example places the estimated line slightly on the positive side of the sensor center. The direction Romi turns for a positive centroid depends on the sensor orientation, motor wiring, and sign convention used in the program.

### Line-following control
The inspected taskline.py uses proportional control to adjust the wheel-speed requests based on the centroid:
$$
u_{\mathrm{line}} = K_{\mathrm{line}}x_c
$$

$$
\omega_{L,\mathrm{ref}} =
\omega_{\mathrm{base}} + u_{\mathrm{line}}
$$

$$
\omega_{R,\mathrm{ref}} =
\omega_{\mathrm{base}} - u_{\mathrm{line}}
$$
where:
- $$(K_{\mathrm{line}}\)$$ is the proportional line-following gain.
- $$(\omega_{\mathrm{base}}\)$$ is the requested base wheel speed.
- $$(\omega_{L,\mathrm{ref}}\)$$ and $$(\omega_{R,\mathrm{ref}}\)$$ are the requested left and right wheel speeds.
- $$(u_{\mathrm{line}}\)$$ is the differential correction.
When the centroid moves away from the sensor center, the controller changes the wheel-speed requests in opposite directions. The resulting difference in wheel speeds causes Romi to steer toward the line.

A larger gain produces a stronger correction for the same centroid error, but too much gain can cause oscillation or make the robot overshoot the line.

### Wheel-velocity PI control
The line controller produces wheel-speed requests; separate wheel controllers then regulate the actual motor speeds. For each wheel, the velocity error is:
$$
e_{\omega}[k] =
\omega_{\mathrm{ref}}[k] -
\omega_{\mathrm{measured}}[k]
$$

The inspected ClosedLoop.py calculates an unsaturated control effort using proportional and integral terms:
$$
V_{\mathrm{raw}}[k] =
K_p e_{\omega}[k] + I[k]
$$

When integration is allowed, the integral state is updated as:
$$
I[k+1] = I[k] + K_{i,s}e_{\omega}[k]
$$
The requested effort is limited to the configured output range. Conditional integration reduces integral windup when the requested output is saturated.

The proportional term responds to the current velocity error, while the integral term accumulates error over time to help reduce persistent differences between the requested and measured wheel speeds. This is a PI controller: the inspected implementation does not include a derivative term.

### IMU Heading Correction 
For maneuvers that require Romi to hold a heading, the controller compares the desired heading with the IMU measurement. Because headings wrap around, the difference should be interpreted as a wrapped angular error:
$$
e_{\psi} = \operatorname{wrap}(\psi_{\mathrm{target}}-\psi)
$$
A heading correction can then change the left and right wheel-speed requests in opposite directions. This helps Romi maintain the selected orientation while traveling through sections such as the garage.

The exact heading-control gain, correction limits, and sign convention should be taken from the final taskline.py or mission3.py before adding numerical values.

## Kinematics of the Romi Robot 
Romi uses differential drive: its motion depends on the velocities of its left and right wheels. If both wheels travel at the same speed in the same direction, Romi moves approximately straight. If the wheels travel at different speeds, Romi follows a curved path. If they turn in opposite directions, Romi can rotate approximately in place.


Let:
- $$(r\)$$ = wheel radius.
- $$(b\)$$ = distance between the centers of the left and right wheels.
- $$(\omega_L\)$$, $$(\omega_R\)$$ = left and right wheel angular velocities.
- $$(v\)$$ = forward velocity of the robot’s center.
- $$(\dot{\psi}\)$$ = robot yaw rate.
The forward velocity is:
$$
v = \frac{r}{2}\left(\omega_R+\omega_L\right)
$$
Using the convention that positive yaw is counterclockwise, the angular velocity is:
$$
\dot{\psi} = \frac{r}{b}\left(\omega_R-\omega_L\right)
$$
These equations describe the connection between individual wheel speeds and robot motion. The actual signs used in software depend on how the encoders, motors, and heading measurements are configured.

### Estimating distance from encoder motion
If the wheel angular displacements over a maneuver are $$(\Delta\theta_L\)$$ and $$(\Delta\theta_R\)$$, an estimate of the robot’s forward displacement is:
$$
\Delta s \approx
\frac{r}{2}
\left(
\Delta\theta_L+\Delta\theta_R
\right)
$$
This estimate is useful for fixed-distance portions of the mission, including segments where the line sensor cannot detect a line. Its accuracy depends on the wheel-radius estimate and assumes the wheels roll without significant slip.

For example, if both wheels rotate by $$(5\)$$ radians and the wheel radius is $$(0.035\)$$ m, the estimated travel is:
$$
\Delta s =
\frac{0.035}{2}(5+5)
= 0.175\text{ m}
$$
This numerical example illustrates the calculation; the wheel radius used for the final robot should be taken from the final program or a measurement.

### Turning and heading feedback
In an ideal in-place turn, the wheels rotate in opposite directions. In practice, differences in traction, motor response, and battery condition can cause the actual rotation to differ from an encoder-only estimate. Romi therefore uses IMU heading feedback for selected turns and heading corrections.

The IMU can help maintain or reach a desired orientation, but it does not directly measure lateral position. A robot that starts offset from the desired path can remain offset even while holding a consistent heading.

## Testing, tuning, and troubleshooting

I tested the project incrementally, using observations of Romi's position and heading together with serial messages and sensor feedback to adjust individual maneuvers. In addition to tuning line following, I adjusted distance and heading targets for the cup, the approach to the loop, the loop exit, and the final maneuver. Testing both tethered and untethered was important because the robot needed to complete the run independently.

One recurring challenge was **line acquisition at the loop and exit**. Romi could reach an expected checkpoint with its sensor over white space or reacquire the wrong section of line. The response was to revise the order and magnitude of the heading and travel maneuvers and to use line-detection checks and recovery behavior. This remained sensitive to the robot's position and heading at the start of the maneuver.

Another challenge was **latency between mission stages**. Diagnostic messages showed long pauses between the garage and later commands. The cooperative scheduler and task priorities were examined, and the user-observed delay improved after the mission task priority was changed. The scheduling example shows why task priority and yielding matter even when individual motor tasks have short nominal periods. A nominal task period does not guarantee that a task actually runs at every scheduled instant.

The project also encountered **MicroPython memory limits** during initialization. Compiled modules were used as part of the deployed software arrangement. The final repository should identify which source files are compiled, how to rebuild them, and the MicroPython/`mpy-cross` versions used so that the deployed configuration can be reproduced.

<img width="1064" height="304" alt="image" src="https://github.com/user-attachments/assets/c5acec20-3aa3-4a88-8eee-9fa892894aa6" />
**Figure 12**Final scheduler profiling snapshot with reported periods, priorities, and largest observed update gaps. Add a plot or other measured evidence if available. Add a profiler snapshot from a representative run and explain the task periods, priorities, and observed motor-update gaps.

## Results and demonstration

### Table 7. Trial Results 

| Run | Date / video | Outcome | Recorded time | Observations and penalties |
| --- | --- | --- | --- | --- |
| Official demonstration | 12/18 / [Official Demo Video](https://youtube.com/shorts/UUqvkD3PhsI) | Completed entire track | 1:30| No penalties, cup inside dotted circle. First trial during demo day failed due to batteries. This is the second attempt on demo day. |
| Additional trial 1 | 12/16 / [Trial 1 Video](https://cpslo-my.sharepoint.com/:v:/r/personal/mrangell_calpoly_edu/_layouts/15/stream.aspx?id=%2Fpersonal%2Fmrangell_calpoly_edu%2FDocuments%2Fme%204305%2FFinal%20Term%20Project%20Videos%2FTrial2.mp4&nav=eyJyZWZlcnJhbEluZm8iOnsicmVmZXJyYWxBcHAiOiJTdHJlYW1XZWJBcHAiLCJyZWZlcnJhbFZpZXciOiJTaGFyZURpYWxvZy1MaW5rIiwicmVmZXJyYWxBcHBQbGF0Zm9ybSI6IldlYiIsInJlZmVycmFsTW9kZSI6InZpZXcifX0%3D&share=cQoZN9NS46uWTLVYHIddB__EEgUDJ--mdYYOGSHiRpivFmFd6w)| Best run, Completed entire track | 1:47 | No penalties, cup inside dotted circle
| Additional trial 2 | 12/16 / [Trial 2 Video](https://cpslo-my.sharepoint.com/:v:/r/personal/mrangell_calpoly_edu/_layouts/15/stream.aspx?id=%2Fpersonal%2Fmrangell_calpoly_edu%2FDocuments%2Fme%204305%2FFinal%20Term%20Project%20Videos%2FTrial3.mp4&nav=eyJyZWZlcnJhbEluZm8iOnsicmVmZXJyYWxBcHAiOiJTdHJlYW1XZWJBcHAiLCJyZWZlcnJhbFZpZXciOiJTaGFyZURpYWxvZy1MaW5rIiwicmVmZXJyYWxBcHBQbGF0Zm9ybSI6IldlYiIsInJlZmVycmFsTW9kZSI6InZpZXcifX0%3D&share=cQrLVTArrNPCTKFAaXpc7eDdEgUDEH6Myad15Rqxh0Bc__C2PQ) | Best run and second best time, completed entire track | 1:43 | No penalties, cup inside dotted circle|
| Additional trial 3 | 12/16 / [Trial 3 Video](https://cpslo-my.sharepoint.com/:v:/r/personal/mrangell_calpoly_edu/_layouts/15/stream.aspx?id=%2Fpersonal%2Fmrangell_calpoly_edu%2FDocuments%2Fme%204305%2FFinal%20Term%20Project%20Videos%2FTrial4.mp4&nav=eyJyZWZlcnJhbEluZm8iOnsicmVmZXJyYWxBcHAiOiJTdHJlYW1XZWJBcHAiLCJyZWZlcnJhbFZpZXciOiJTaGFyZURpYWxvZy1MaW5rIiwicmVmZXJyYWxBcHBQbGF0Zm9ybSI6IldlYiIsInJlZmVycmFsTW9kZSI6InZpZXcifX0%3D&share=cQrsViM0I9QlTpwYXhdbkakJEgUDHgbAKloITB8SrjGKTul8Dw) | Best run and best time, completed entire track | 1:34 | No penalties, cup inside dotted circle |
| Additional trial 4 | 12/17 / [Trial 4 Video](https://cpslo-my.sharepoint.com/:v:/r/personal/mrangell_calpoly_edu/_layouts/15/stream.aspx?id=%2Fpersonal%2Fmrangell_calpoly_edu%2FDocuments%2Fme%204305%2FFinal%20Term%20Project%20Videos%2FTrial7.mp4&nav=eyJyZWZlcnJhbEluZm8iOnsicmVmZXJyYWxBcHAiOiJTdHJlYW1XZWJBcHAiLCJyZWZlcnJhbFZpZXciOiJTaGFyZURpYWxvZy1MaW5rIiwicmVmZXJyYWxBcHBQbGF0Zm9ybSI6IldlYiIsInJlZmVycmFsTW9kZSI6InZpZXcifX0%3D&share=cQrEDodlABRcS54Z5MgWvXkqEgUDNiXjbvn09iRLqHXemJ5Oiw) | Best clean run, completed entire track | 1:44 | No penalties, cup inside dotted line |
| Additional trial 5 | 12/17 / [Trial 5 Video](https://cpslo-my.sharepoint.com/:v:/r/personal/mrangell_calpoly_edu/_layouts/15/stream.aspx?id=%2Fpersonal%2Fmrangell_calpoly_edu%2FDocuments%2Fme%204305%2FFinal%20Term%20Project%20Videos%2FTrial8.mp4&nav=eyJyZWZlcnJhbEluZm8iOnsicmVmZXJyYWxBcHAiOiJTdHJlYW1XZWJBcHAiLCJyZWZlcnJhbFZpZXciOiJTaGFyZURpYWxvZy1MaW5rIiwicmVmZXJyYWxBcHBQbGF0Zm9ybSI6IldlYiIsInJlZmVycmFsTW9kZSI6InZpZXcifX0%3D&share=cQpuJdG8Ye5hR5cDmOMV00VkEgUDWdUP--Ak5VSLv5jJDNKVnA) | Completes entire track | 1:45 | Cup center at dotted circle |
| Additional trial 6 | 12/17 / [Trial 6 Video](https://cpslo-my.sharepoint.com/:v:/r/personal/mrangell_calpoly_edu/_layouts/15/stream.aspx?id=%2Fpersonal%2Fmrangell_calpoly_edu%2FDocuments%2Fme%204305%2FFinal%20Term%20Project%20Videos%2FTrial11.mp4&nav=eyJyZWZlcnJhbEluZm8iOnsicmVmZXJyYWxBcHAiOiJTdHJlYW1XZWJBcHAiLCJyZWZlcnJhbFZpZXciOiJTaGFyZURpYWxvZy1MaW5rIiwicmVmZXJyYWxBcHBQbGF0Zm9ybSI6IldlYiIsInJlZmVycmFsTW9kZSI6InZpZXcifX0%3D&share=cQoRzlUXc8I5SpmiMVsV66MuEgUDQ1VBt3XFhNlWLDVDZO3_Yw) | Completes entire track | 1:47 | No penalties, cup center inside dotted circle|
| Additional trial 7 | 12/17 / [Trial 7 Video](https://cpslo-my.sharepoint.com/:v:/r/personal/mrangell_calpoly_edu/_layouts/15/stream.aspx?id=%2Fpersonal%2Fmrangell_calpoly_edu%2FDocuments%2Fme%204305%2FFinal%20Term%20Project%20Videos%2FTrial12.mp4&nav=eyJyZWZlcnJhbEluZm8iOnsicmVmZXJyYWxBcHAiOiJTdHJlYW1XZWJBcHAiLCJyZWZlcnJhbFZpZXciOiJTaGFyZURpYWxvZy1MaW5rIiwicmVmZXJyYWxBcHBQbGF0Zm9ybSI6IldlYiIsInJlZmVycmFsTW9kZSI6InZpZXcifX0%3D&share=cQr1ljX9fsb3S6FzBZMwml8iEgUDjHomNnughZURZYcjLnDqRw)| Completes entire track | 1:47| No penalties, cup center inside dotted circle |


The additional trials document repeatability and show how the robot behaved under more than one run. For each video, identify whether Romi completed the track, where it stopped or deviated if applicable, and any differences in setup or battery condition that were recorded. Separate practice results from the official demonstration.

For each video, add a short “what to watch” note—for example, garage approach and wall stop, loop exit and line reacquisition, or final CP7 turn and reverse. The assignment asks the videos to communicate what was completed and the remaining limitations.

## Limitations and future improvements

The navigation system combines line sensing with estimated distance and heading. As a result, its accuracy depends on consistent starting alignment, sensor calibration, wheel contact, and reliable acquisition of each line segment. In particular, encoder distance does not establish an absolute checkpoint location, and the supplied implementation's CP7 distance threshold is an estimate from CP5 rather than proof that a physical checkpoint marker was detected.

Future improvements could include more robust detection of the loop exit and checkpoints, additional testing across battery conditions, and better logging of sensor and timing data during untethered runs. Performance could also be improved by measuring run-to-run variation and tuning the wheel and line-following speeds only after the course remains reliable at each new setting. Another potential future improvement is further exploring a Bluetooth implementation using an ESP32 microcontroller to debug and command the Romi robot without the need of constantly having to connect the USB cable to flash the code. 

Future work includes improving loop-exit and checkpoint recognition, testing battery and starting-position sensitivity, and profiling the cooperative scheduler before further speed increases. Another direction is to further develop the Bluetooth controller for untethered commands and diagnostic telemetry. This could allow mission state, line position, IMU heading, and fault messages to be monitored during a run without a USB cable. The interface should be tested for connection reliability, loss-of-connection behavior, and stop-command response. USB-based firmware upload remained part of the documented workflow; wireless firmware flashing is a separate future capability.

---
## Using the Code 
Notes: 
1) Due to connectivity issues with the ShoeOfBrian board, all tests were run by directly connecting to the USB port on the STM32 Nucleo board and using the mpremote connect command in the terminal on MacOS to upload all files (e.g. mpremote connect /dev/cu.usbmodem1103 fs cp main.py :main.py where usbmodem1103 is the communication port that the Nucleo is connected to, cp for copy, main.py is the name of the actual file, and :main.py is the name of the file you would like to have it saved as or registered to in the Nucleo board). The jumper was kept in the U5V position for both upload and tethered testing. Instead of referencing the USB VCP virtual communication port in the code, UART was used. PuTTY was used to run all flashed files.
2) For untethered testing, make sure to switch the turn of the motor driver board first, disconnect the USB cable, and move the jumper over to the E5V position. After turning on the motor driver board and pressing the blue reset button 1-3 times, Romi should begin its pre-programmed sequence.
3) All files and commands are for MacOS. The source files are located within the src folder. 

# Hardware Setup 
The tested platform consists of a differential-drive Romi chassis with wheel encoders and motor drivers, a Nucleo-L476RG running MicroPython, a line-sensor array, a BNO055 IMU, and an ultrasonic sensor. The blue Nucleo button initiates the automatic run. A USB data connection is used to upload files and inspect serial output; the course run is performed untethered.

The wiring diagram and pin table document the connections used for this robot. Before running another robot, verify motor polarity, encoder channels and signs, line-sensor channel order, IMU mounting and I²C wiring, ultrasonic wiring, power, and common ground.

### Firmware and runtime dependencies

Romi runs MicroPython on an STM32 Nucleo-L476RG. The application uses board-specific MicroPython modules, including `pyb`, and a cooperative task scheduler imported as `cotask`.

The motor-task source also imports `ulab`. The tested robot must therefore have a compatible `ulab` installation or firmware build available. The exact firmware build and scheduler version used for the demonstration
should be recorded before attempting to reproduce the setup on a fresh board.

The `taskline.py` and `mission3.py` source files are compiled to `taskline_compiled.mpy` and `mission3_compiled.mpy`, respectively, for the documented deployment. The `mpy-cross` version must be compatible with the MicroPython firmware running on the Nucleo.

# Software and dependencies 
The application requires the tested Nucleo MicroPython firmware, board-specific modules such as pyb, the cooperative scheduler cotask, and any additional modules imported by the final source, including ulab where applicable. The host computer uses Python, mpremote, and a compatible mpy-cross compiler.

The exact scheduler source used on the tested robot remains to be identified. Although cotask was importable on the board, it was not available as a readable root-level source file during the check. The scheduler from another project has not been verified as identical.

# Building and starting 
Use the following commands to update and flash the taskline and mission3 modules. Replace 2103 with the USB port identified on the computer. The commands update the modules, NOT a complete fresh-board installation. The board contains compiled device-task modules, drivers, and calibration files. The first two commands are necessary to bypass the memory allocation error. 

```bash
mpy-cross -O3 -o mission3_compiled.mpy mission3.py
mpy-cross -O3 -o taskline_compiled.mpy taskline.py

mpremote connect /dev/cu.usbmodem2103 fs cp mission3_compiled.mpy :mission3_compiled.mpy
mpremote connect /dev/cu.usbmodem2103 fs cp taskline_compiled.mpy :taskline_compiled.mpy
```

# Operation 
Place Romi consistently at CP0, disconnect the USB data cable, and press the blue button. In the supplied user-task implementation, the debounced button press requests command 0, which starts the automatic sequence. Command 1 runs the garage sequence as a standalone test; it does not initiate the complete automatic run.

# Conclusion and Results
The final system combined reflectance-based line following, encoder-based wheel control and distance estimation, BNO055 heading feedback, ultrasonic wall detection, and cooperative mission sequencing. The published practice table records seven full-course runs with times ranging from 1:34 to 1:47, demonstrating that the integrated system could complete the course repeatedly under the recorded conditions.

A demonstration-day run is listed at 1:30 with the cup inside the dotted circle and no penalties. The table notes that this was a second attempt following a battery-related failure; the official scoring designation should match the instructor’s record and shared timing spreadsheet.

Testing showed that initial placement, battery condition, wheel slip, line reacquisition, and scheduler timing affected repeatability. In particular, CP7 was estimated from encoder travel after CP5 rather than confirmed as an absolute position, so variations in line pickup or wheel motion could shift the estimated turn location.

## Acknowledgments and references

- ME 4305 course materials and lab manuals by Professor Charlie Refvem.
- [Nucleo-L476RG pinout reference](https://microcontrollerstech.com/nucleo-l476rg-pinout/).

