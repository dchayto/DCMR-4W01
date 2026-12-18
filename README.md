# DCMR-4W01 - a custom mobile robot project
DCMR-4W01 is a personal project I've been working on, the primary aims of which were to familiarize myself with the ROS2 stack, to get some C++ coding experience, and to explore some basic controls (and in the future, autonomy) concepts.

To briefly summarize the status of the project: the robot is functional to a basic degree - it drives reasonably well (aside from lateral movements, which it struggles with due to poor wheel traction), and is teleoperable using keyboard controls from an offboard computer. There are a number of future developments I would like to explore: namely, adding a camera feed to aid teleoperation, looking towards LIO SLAM, and afterwards some basic autonomy, but these will require (or at least benefit greatly from) a series of hardware improvements - mainly targeting improvements towards the electrical performance of the system and replacing some cheap COTS parts.

Some operational demonstrations are provided as follows:

[UNTETHERED ON MAT](library/proto/vid_untethered_mat.mp4)&emsp;[UNTETHERED NO MAT](library/proto/vid_untethered.mp4)&emsp;
[CATWALK](library/proto/vid_catwalk_mat.mp4)&emsp;[SEE YOU SPACE COWBOY](library/proto/vid_my-planet-needs-me.mp4)

**NOTE:** unfortunately, the video demos for this project are too large to be embedded within this README (>10Mb). For the present moment, I have just included hyperlinks to download the files (hosted in this repo).
<br>


**UPDATES DECEMBER 2026:** 
The helper PCB design for this project, which replaces the breadboard circuit, relay module, and motor drivers, as well as connection routing including enabling proper onboard harnessing, has been put on order from JLCPCB (components already received, waiting on bare boards). Software has been updated to work with new board connections, and skeleton code for enabling lights and ultrasonic sensors has been written (still need to finish input handling for lights and review new ROS messaging).
<p float="right">
  <img src="library/PCB/brd_schematic.svg" width="100%"/>
</p>
<p float="right">
  <img src="library/PCB/brd.png" width="98.5%"/>
</p>
<p float="right">
  <img src="library/PCB/brd_render_top.png" width="49%"/>
  <img src="library/PCB/brd_render_bot.png" width="49%"/>
</p>
<br>
Mechanical design has been updated to use new COTS components and new PCB design, including increased space for extended battery bank. Top chassis design was completed (pending review) complete with mounting for LED COBs, camera, and LiDAR.
<p float="right">
  <img src="mech/screenshots/full_iso1.png" width="48.2%"/>
  <img src="mech/screenshots/full_iso2.png" width="50%"/>
</p>
<p float="right">
  <img src="mech/screenshots/full_front1.png" width="49.8%"/>
  <img src="mech/screenshots/full_side1.png" width="48.5%"/>
</p>
<p float="right">
  <img src="mech/screenshots/full_toptrans.png" width="98.8%"/>
</p>

Next stages for the project will be assembling the PCB when received, printing new chassis parts, and building the new assembly. Following this, the new design will need testing, and controllers will need re-tuning.
<br>

## Table of contents
[Prototype build](#prototype-build)<br>
[Project status](#project-status)<br>
[Future plans](#future-plans)<br>
&emsp;[Mapping and localization (LIO SLAM)](#mapping-and-localization-lio-slam)<br>
&emsp;[Position control](#position-control)<br>
&emsp;[Planning, autonomy, and multi-robot coordination](#planning-autonomy-and-multi-robot-coordination)<br>
[Housekeeping work](#housekeeping-work)<br>
&emsp;[Electrical cleanup](#electrical-cleanup)<br>
&emsp;[COTS component swap-out](#cots-component-swap-out)<br>
&emsp;[Software cleanup](#software-cleanup)<br>
<br>

### Prototype build:
For ease-of-sourcing and prototyping, the platform was built using a variety of common COTS components, many of which I already had available. For this prototype, a Raspberry Pi 3B+ running Ubuntu server 22.04 was used as the compute module, and an Arduino Due was used as a motor control module - while not ideal for these purposes, these were selected out of convenience, as I already had them from previous projects. During untethered operation, the Due is powered off of the Pi via USB connection, and the Pi is powered off a universal power supply that I had left over from [my FYDP](https://github.com/dchayto/FYDP).

The robot's chassis is custom designed, and 3D printed from PETG. COTS mecanum wheels were sourced from Amazon. The system is actuated by 4 FIT0458 motors, which are driven off 2 L298n motor drivers. The motors have built-in encoders for wheel odometry measurements. Also in the current sensor stack is a BNO085 9-DOF IMU. For onboard auxiliary power, 4 rechargable AA batteries were run in series. This power circuit is switched by a 5V relay module controlled by the Due's 5V power bus (i.e., when the Due switches on, the motor/auxiliary power also comes online).

Completing the electrical design is a small breadboard circuit, which consists of a main power bus with some voltage stabilizing capacitors, voltage dividers to bring encoder ticks to levels compatible with the Due's GPIO pins (3v3), and some routing for various connections. 

The robot also has 4 ultrasonic sensors integrated into its chassis for future collision detection/last-measure obstacle avoidance, though they haven't been integrated yet due to an already-present internal clutter issue. All new components were purchased off DigiKey or Amazon.
<p float="right">
  <img src="library/proto/chassis_iso3.jpg" width="49%" />
  <img src="library/proto/chassis_wiring.jpg" width="49%" />
</p>
<br>

### Project status
The system is able to run untethered (controlled via teleoperation over wifi). At the moment, this is being done by remote connection into the Pi via ssh from my dev computer, but with some amount of setup this could be configured to run over ros2 through my LAN - my dev computer is running a newer ros2 version than the Pi though (Jazzy on dev computer, Humble on Pi - the Pi is running outdated Ubuntu, so it had to run outdated ros2 as well), so there may be some compatibility issues: the prospect of which put a low priority on investigating this, especially when ssh access had other advantages during development.

Wheel PIDs were written into the motor control module firmware, and seem to be performing well (at least when battery power remains high: as the power drains, the wheel PIDs seem to have trouble tracking inputs, requiring higher command inputs to achieve a given speed).

[WHEEL CONTROLLER TRACKING](library/proto/wheel_controller_echos.mp4)&emsp;[RUNNING WHEELS](library/proto/wheel_controller_wheels.mp4)


IMU and encoder measurements were integrated into the sensing stack, and are currently being used for closed-loop control on both the wheel speed controllers (encoder only), and the body velocity controller (encoder + IMU). Other than issues resulting from excessive wheel slip (the COTS mecanum wheels I sourced have very poor traction on most surfaces, leading to poor lateral motion), the robot is performing reasonably well, noting trade-offs in controller tuning that I opted for to try to mitigate the wheel slip issue.

[FORWARD TRACKING](library/proto/vid_forward.mp4)&emsp;[YAW TRACKING](library/proto/vid_angular_tracking.mp4)

The body velocity controllers could certainly use some further tweaking, as the pose estimate is still oscillating about most mid-to-high gain setpoints (which is where the robot will be operating for the most part). It is difficult to tune this properly, as increased integral and derivative gains are required if there is any hope at keeping lateral motion stable with respect to other directions, but increasing these gains also raises the propensity for oscillations and integral windup. Tuning was also made difficult by battery life concerns requiring frequent swapping and charging of the motor/auxiliary power bank.
**NOTE:** right now, I have been tuning by monitoring echoed topics: to achieve a better parameter set, it would be beneficial to record the full dataset for an input response and plot and analyze the data to quantify parameters such as overshoot, rise time, and magnitude/decay rate of observed oscillations.

<p align="center">
  <img src="overview/DCMR_controller_rotated.png" width="40%">
  </p>
<br>

The chassis is built, aside from the top shell - the design of which has been roughed out, but is awaiting final detailing before printing (it would have been be more of an inconvenience for platform development anyways). It will be used to mount the camera module and LiDAR scanner (see the subsection titled ["Future plans"](#future-plans) for details) and will thus need to be designed and printed before those developments can begin.
<p float="right">
  <img src="library/proto/CAD_iso.png">
  </p>
<br>

### Future plans
The long-term aim of this project was always to touch on some higher-level autonomy concepts, but given that this requires many other parts of the system to be in good working order to begin, it was always going to be fairly late on the priority list (many basic requirements needed to be met first). While it would be nice to continue with a robot I designed and built myself, it might be best to look at some of these concepts with a more vetted platform (though any capable of handling these new requirements are likely to be very expensive, and at lower price points could carry many of the issues left to resolve with this project - if not more).

Before starting on some of the projections listed below, there is some "cleanup" of the prototype that needs to be done - see the ["Housekeeping work"](#housekeeping-work) section below. 

#### Mapping and localization (LIO SLAM)
After the core platform is working, the natural next area of focus for the project is setting up for higher-level autonomy. The addition of a LiDAR scanner would allow for the robot to perform simultaneous localization and mapping (SLAM), optionally with the integration of inertial measurement (IMU) and wheel odometry (encoder) data into the estimate. While a custom package could be written to handle this, SLAM integration could be greatly facilitated by leaning on pre-built packages such as slam_toolbox and Nav2.

However, it is likely that whatever SLAM system is designed will not be able to run onboard the Pi3B+ as originally intended - the CPU cores are already running upwards of 70% capacity under load with the current running processes (upwards of 90% when echoing high-frequency topics), so adding the data processing, memory caching, and computations required for effective SLAM would almost certainly exceed the processing capabilities of the SBC. In order to implement SLAM with the current hardware stack, the best route may be to try to pipe LiDAR data (as well as pose estimates from other sensors) to an offboard PC, which runs the SLAM stack and returns a map with a global pose estimate to the Pi, which then dead reckons until receiving the next update. Offboarding would also allow other autonomy features (e.g., planning) to be handled by a different compute unit, allowing the onboard computer to remain free for low-level pathing (e.g., implementing sequences of velocity commands, short-range position control, obstacle avoidance, etc.) and control.
<p float="right">
  <img src="library/proto/cpu_no_echo.png" width="49%" />
  <img src="library/proto/cpu_with_echo.png" width="49%" />
</p>

Depending on the feasibility of offboarding SLAM (e.g., considering how realistic the data pipelining is, and what sort of update latency would be realized), it may make more sense to just opt to purchase a better compute module - a Raspberry Pi 4B+ should be a drop-in upgrade for the features I actually care about (mounting and footprint compatibility), and would provide a far more performant processor, with purchase options that provide more built-in memory (based on [table 9 of this review](https://www.mdpi.com/2218-6581/15/8/142), the Pi 4B should be able to support LIO SLAM at 10-30Hz). The upgraded computer would also certainly be able to run Ubuntu server 24.04, which would allow me to match ros2 versions with my dev PC, and also supports 5GHz WiFi, allowing for lower network latency when close to a network router.

#### Position control
Position control has not yet been implemented due to lack of global reference frame in the current design (it was also decidedly less important to core usability than developments done to date). Additionally, any position estimate is likely to be poor given the current sensor stack and the traction issues - wheel odometry can be relied on to a reasonable degree for forwards and turning motions (magnetometer data from the IMU would also give reliable yaw estimates), but any derived lateral motion estimates are completely untrustworthy, and 2nd order integration of velocity data from an IMU is certain to drift far too much to be reliable over time.

#### Planning, autonomy, and multi-robot coordination
Once mapping, localization, and position control have been realized, I can look into running some basic autonomous missions (given the platform, this will probably be limited to "go from location A to B and inspect the area"). It would make sense to lean on ros2 packages such as Nav2 to implement these features.

Given the relatively low cost of the robot, it would also be interesting to explore multi-robot coordination in the future - some possible exercises could include collaborative map exploration, shared task handling, and pathing coordination including co-operator avoidance.
<br><br>

### Housekeeping work
What follows is a list of "backburner" tasks that were put off in favour of more active development - the time that would need to be taken for some of these tasks, both in terms of physical workload, and in some cases the additional knowledge required to achieve them, made them decidedly not worth doing at early stages in the project. However, now that the core platform is approaching something usable, certain steps should be taken for overall system performance.

Of course, when these changes are implemented, wheel and body velocity controllers may require some adjustments to match the changes (e.g., if changing wheels, or if motor supply power changes).

#### Electrical cleanup 
The breadboard circuit, power bus, and several of the COTS components would be much better replaced with a custom PCB, both in terms of packaging, but also in terms of efficiency, as connectors and lengths of wire could be replaced with on-board routing, and circuits could be designed with intent specifically for the system. 

The L928n motor drivers, which were used for simplicity's sake, are fairly inefficient (50-70%), and should be replaced with either a more performance COTS driver, or, preferably, integrated into a custom PCB. Said PCB could also have standoffs for mounting the relay (or, the relay circuit could be built into the board) to improve its packaging. Having a custom PCB would also allow many of the DuPont connectors, breadboard connections, and wire nuts to be removed for more reliable connectors - better from a servicing perspective, more mechanically reliable, and likely to have some marginal electrical performance benefits.

It would make the most sense to design a custom PCB as a hat board for the Due (i.e., mounting using the GPIO headers on the Due, which also serve as electrical connection points), as it interfaces with the most peripherals, which in turn interface with the power system; other than interacting with the UPS, the IMU, and the Due, the compute module is fairly isolated.

Power concerns are also a high-value target area for improvement. Monitoring of the auxiliary power batteries (at least some basic monitoring, i.e., lighting an LED when it drops below some threshold) would be very beneficial from a usability perspective, as currently, observing degraded driving performance is the main indication that batteries need charging.

Upgrades for the batteries themselves should also be investigated: at the moment, the system is being powered using 2300mAh rechargable AA batteries in series - this leads to a relatively short life between battery swaps or charges (anywhere between 15 minutes and a few hours, depending on driving performance requirements and usage). Higher-capacity rechargable batteries would make the system a lot more usable, especially where autonomous operation (where a human may not be around at a given time to swap the batteries) may be concerned. Another (probably simpler) option would be to add one or more redundant battery banks, but this would require either more room in the chassis, or more space on the undercarriage - though both of these could be accomplished fairly easily if certain COTS components are swapped out.
<p float="right">
  <img src="library/proto/battholder_closed.jpg" width="49%" />
  <img src="library/proto/battholder_open.jpg" width="49%" />
</p>

#### COTS component swap-out
**Wheels:** I used very cheap mecanum wheels sourced off Amazon for this project, whose rollers are made of a hard, slippery plastic (likely ABS or HDPE), and have very poor traction. This leads to excessive slipping in the roller-axis directions, which makes holonomic movement (which was supposed to be the advantage of using the mecanum wheels) inconsistent and inefficient, in addition to having negative implications on the validity of the encoder odometry. The wheels have especially poor traction on the vinyl flooring in my apartment (they drive a little better on a rubber mat or on thin rugs), and they tend to get caught up in the carpeted flooring elsewhere in the apartment.
[NO MAT LATERAL TRACKING](library/proto/vid_untethered_lateral)

I've tried my best to smooth out the controls - I've increased the integral and derivative gains in the driving direction and weighted the linear movement readings from the IMU higher than I might otherwise have in order to try to stabilize about the x=x0 operating point, so that it can at least drive (albeit slowly) in this direction - but I fear I am approaching the limit of what can practicably be done with this hardware regarding compensating for wheel slippage in terms of state estimation with the current compute and sensor stack.
[LATERAL TRACKING](library/proto/vid_lateral_mat)&emsp;[LOW GAIN LATERAL TRACKING](library/proto/vid_lateral_mat_low-gain)

These wheels should be swapped out, either with more performant mecanum wheels (i.e., ones with better roller traction), or with regular wheels with better traction (this would require disabling lateral movement commands). Note that part of the traction issues may also be a result of the uneven flooring in my apartment in junction with the lack of a suspension system for the robot - it is probable that at least one wheel is seeing reduced contact with the ground due to printing and assembly tolerances, as well as differences in flooring profile.

**L298n motor drivers:** As stated in the electrical section, the motor drivers used for this stage of the prototype were selected for simplicity, not performance - they are bulky and inefficient, and the headers on the board chosen require the use of DuPont connectors, which are mechanically unreliable and generally perform poorer than e.g., JST PH connectors. As mentioned, they should be swapped out with a more performance COTS driver, or preferably, integrated into a custom PCB.


#### Software cleanup
Several (small) corners were cut on the software side in order to push on key areas of development without getting bogged down writing and testing features that did not matter at the time, or reading documentation to work with certain ros2 tools. First on the list, it may be worth writing a proper URDF, rather than relying on configuration headers and launch-file based joint transform publishers to fill the gaps left in its absence. Having a URDF would also allow me to get some experience working certain ros2 tools that require one, such as ros2_control as well as simulation tools (Gazebo/RViz2/MoveIt). This seemed like overkill for this project, but seems very useful to familiarize myself with for more complicated projects with non-static joint transforms (e.g., if I wanted to work on something like an arm next).

The input handler could also use a rework or a rewrite - I would like something more reliable than the little TTY interface I wrote myself, which drops commands occasionally, particularly when the compute module's CPU gets bogged down - at the moment, this causes choppy commands to be sent, which likely would not be an issue with a handler that looks for key-pressed/key-released events. It would also be nice to have something that can handle combined inputs that weren't pre-coded, as is the case with the current input handler.

As mentioned, the chassis-mounted ultrasonic sensors still have yet to be integrated into the system (this is waiting on a custom PCB, as currently, the wiring is enough of a mess as-is). These sensors would be used for collision detection and/or short-term obstacle avoidance.
