/*
 * Copyright (c) 2025 Base 10 Assets, LLC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of NAME nor the names of its contributors may be used to
 * endorse or promote products derived from this software without specific prior
 * written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
 * TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

/*
 * BIOBUZZ (2026-2027) Autonomous for a goBILDA® StarterBot-style robot with a MECANUM drivetrain,
 * one launcher motor, two feeder CR servos, and a webcam for AprilTag aiming.
 *
 * WHAT THIS AUTO DOES (30 seconds, no drivers):
 *   1. DRIVE_OFF_WALL  - drive forward off the perimeter wall. This earns LEAVE (3 pts, manual 10.5.4).
 *   2. FIND_CELL       - turn slowly until the camera sees OUR alliance's AprilTag cluster.
 *   3. AIM             - use the cluster to turn toward the CELL and move to the best shooting distance.
 *   4. LAUNCH x4       - fire the 4 preloaded POLLEN into the upward-facing CELL. Enough balls TIP the
 *                        HIVE (20 pts). We re-aim before every shot, because after a TIP the OTHER CELL
 *                        of our HIVE is now the upward one and the target has moved ~19 in.
 *   5. COMPLETE        - stop everything before AUTO ends (G403: no movement during the transition).
 *   If no webcam is configured, or no tag is seen in time, it shoots from where it is instead.
 *
 * BIOBUZZ AprilTags (manual 9.9, SDK v12 "clusters"):
 *   Each CELL has a CLUSTER of 4 tags on its BOTTOM face, pointing DOWN at the floor.
 *   That means a camera on the robot can only see the cluster under the UPWARD-facing CELL -
 *   which is exactly the CELL we want to shoot into. The SDK reports the cluster's origin at the
 *   CENTER OF THE CELL OPENING, so aiming at the cluster = aiming at the opening.
 *     Cluster name (SDK)   Tag IDs        Location
 *     "RED SCORING"        30 31 32 33    red CELL, far side from audience
 *     "RED AUDIENCE"       34 35 36 37    red CELL, audience side
 *     "BLUE AUDIENCE"      38 39 40 41    blue CELL, audience side
 *     "BLUE SCORING"       42 43 44 45    blue CELL, far side from audience
 *   The tags MOVE when the HIVE tips, so don't use them to work out where the robot is on the field.
 *   CAMERA MOUNTING: the upward CELL's opening is 53.5-65.6 in above the floor (manual Figure 9-10)
 *   and the tags face DOWN, so tilt the camera UP (about 30-45°) so it can see under the CELL from
 *   your shooting distance.
 *
 * SETUP RULES TO REMEMBER (G304): start touching the perimeter wall, fully on your alliance's side,
 * NOT in the LOADING ZONE, NOT touching a FLOWER, with exactly 4 POLLEN preloaded.
 * Point the launcher roughly toward the HIVE before INIT.
 *
 * This program leverages a "state machine" - an Enum which captures the state of the robot
 * at any time. As it moves through the autonomous period and completes different functions,
 * it will move forward in the enum. This allows us to run the autonomous period inside of our
 * main robot "loop," continuously checking for conditions that allow us to move to the next step.
 */

/*
 * preselectTeleOp makes the Driver Station queue up our TeleOp as soon as AUTO ends, so the
 * driver only has to press INIT and START during the 8-second transition.
 */
@Autonomous(name="StarterBotAutoNew", group="BIOBUZZ", preselectTeleOp="StarterBotTeleopMecanums")
//@Disabled
public class StarterBotAutoNew extends OpMode
{

    final double FEED_TIME = 0.20; //The feeder servos run this long when a shot is requested.

    /*
     * When we control our launcher motor, we are using encoders. These allow the control system
     * to read the current speed of the motor and apply more or less power to keep it at a constant
     * velocity. Here we are setting the target and minimum velocity that the launcher should run
     * at. The minimum velocity is a threshold for determining when to fire.
     * TUNE: use the same POLLEN speed you found in TeleOp (StarterBotTeleopMecanums D-pad tuning).
     */
    final double LAUNCHER_TARGET_VELOCITY = 1125;
    final double LAUNCHER_MIN_VELOCITY = 1075;

    /*
     * The number of seconds that we wait between each shot so the launcher recovers its speed
     * and the HIVE has time to finish tipping (the manual warns that a ball hitting a tipping
     * HIVE can stop the TIP from completing).
     */
    final double TIME_BETWEEN_SHOTS = 1.0;

    /*
     * Robots start the match holding exactly 4 POLLEN (G304), and may never CONTROL more than 4 (G407).
     */
    final int PRELOADED_POLLEN = 4;

    /*
     * Here we capture a few variables used in driving the robot. DRIVE_SPEED is from 0-1, with 1
     * being full speed. Encoder ticks per revolution is specific to the drive motor; if you're
     * using a different motor, this value can be found on the product page for the motor.
     *   goBILDA 5203 312 RPM = 537.7 ticks/rev    goBILDA 5203 435 RPM = 384.5 ticks/rev
     * goBILDA mecanum wheels are 104 mm in diameter.
     */
    final double DRIVE_SPEED = 0.5;
    final double WHEEL_DIAMETER_MM = 104;
    final double ENCODER_TICKS_PER_REV = 537.7;
    final double TICKS_PER_MM = (ENCODER_TICKS_PER_REV / (WHEEL_DIAMETER_MM * Math.PI));

    /*
     * How far to drive forward off the wall at the start. Must be enough to stop touching the
     * perimeter wall (LEAVE). TUNE for your starting spot.
     */
    final double DRIVE_OFF_WALL_INCHES = 18;

    /*
     * AprilTag aiming. The robot turns until the cluster is straight ahead (bearing = 0) and drives
     * until the camera is SHOOT_RANGE_INCHES from the CELL opening. Find SHOOT_RANGE_INCHES by
     * driving to your best TeleOp shooting spot and reading "Range" from this OpMode's INIT telemetry.
     * GAINs work like the SDK sample: power = error x gain. Smaller = smoother, larger = faster.
     */
    final double SHOOT_RANGE_INCHES = 60;      // TUNE
    final double RANGE_TOLERANCE_INCHES = 3;
    final double BEARING_TOLERANCE_DEG = 2;
    final double SPEED_GAIN = 0.02;            // 50% power at 25 in of error
    final double TURN_GAIN = 0.01;             // 25% power at 25° of error
    final double MAX_AIM_SPEED = 0.4;
    final double MAX_AIM_TURN = 0.3;
    final double SEARCH_TURN_SPEED = 0.2;      // How fast to turn while looking for the cluster.
    final double FIND_TIMEOUT_SECONDS = 4;     // Give up searching and shoot anyway after this.
    final double AIM_TIMEOUT_SECONDS = 3;      // Max time to line up the first shot.
    final double REAIM_TIMEOUT_SECONDS = 1.5;  // Max time to re-aim between shots.
    final double AIM_HOLD_SECONDS = 0.25;      // Must stay lined up this long before firing.

    /*
     * Mount the camera centered left-right, facing the same way as the launcher. If it has to sit
     * off to one side, the robot will line the CAMERA up with the CELL and the shots will miss to
     * that side. Fix it here: at your shooting spot, point the LAUNCHER at the CELL by hand, read
     * "Range / Bearing" on the INIT screen, and put that bearing here. Positive = CELL appears to the left.
     */
    final double AIM_BEARING_OFFSET_DEG = 0;   // TUNE only if the camera isn't centered

    /*
     * CAMERA (Arducam). Any UVC USB camera is legal (R707/R708) and appears in the robot config as a
     * "Webcam". Name it CAMERA_NAME in the config.
     *
     * Resolution: the camera must support this exact size or it won't start. 640x480 is the SDK
     * default. If the INIT screen never says STREAMING, check your Arducam's supported sizes
     * (many global-shutter Arducams use 640x400 or 1280x800) and change these two numbers.
     *
     * Lens intrinsics: the SDK has built-in calibrations only for some Logitech/Microsoft/goBILDA
     * cameras, NOT Arducam. Without them, "Range" is only approximate. That's OK for this auto,
     * because SHOOT_RANGE_INCHES is measured with the SAME camera, so the error cancels out. For
     * accurate numbers, calibrate your camera (or use your model's published values) at the
     * resolution above, put fx, fy, cx, cy here, and set USE_CUSTOM_LENS_INTRINSICS = true.
     */
    final String CAMERA_NAME = "Webcam 1";
    final int CAMERA_WIDTH = 640;
    final int CAMERA_HEIGHT = 480;
    final boolean USE_CUSTOM_LENS_INTRINSICS = false;
    final double LENS_FX = 0; // focal length x, in pixels
    final double LENS_FY = 0; // focal length y, in pixels
    final double LENS_CX = 0; // principal point x, in pixels (about CAMERA_WIDTH / 2)
    final double LENS_CY = 0; // principal point y, in pixels (about CAMERA_HEIGHT / 2)

    /*
     * AUTO is 30 s. We stop everything a little early so nothing is moving when AUTO ends (G403).
     */
    final double AUTO_SAFETY_STOP_SECONDS = 28.5;

    int shotsToFire = PRELOADED_POLLEN; //The number of shots to fire in this auto.

    /*
     * Here we create timers which we use in different parts of our code. Each of these is an
     * "object," so even though they are all an instance of ElapsedTime(), they count independently
     * from each other.
     */
    private ElapsedTime shotTimer = new ElapsedTime();
    private ElapsedTime feederTimer = new ElapsedTime();
    private ElapsedTime driveTimer = new ElapsedTime();
    private ElapsedTime stateTimer = new ElapsedTime(); // Time spent in the current AutonomousState.
    private ElapsedTime aimHoldTimer = new ElapsedTime();
    private ElapsedTime autoTimer = new ElapsedTime();  // Time since START.

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private CRServo leftFeeder = null;
    private CRServo rightFeeder = null;

    // AprilTag vision. Both stay null if no webcam named "Webcam 1" is configured.
    private VisionPortal visionPortal = null;
    private AprilTagProcessor aprilTag = null;

    /*
     * The latest view of our alliance's CELL cluster. Updated every loop by updateTarget().
     */
    private boolean targetFound = false;
    private String targetName = "none";
    private double targetRange = 0;    // inches from camera to the CELL opening
    private double targetBearing = 0;  // degrees; positive = target is to the LEFT
    private int targetPercentFound = 0;

    /*
     * TECH TIP: State Machines
     * We use "state machines" in a few different ways in this auto. The first step of a state
     * machine is creating an enum that captures the different "states" that our code can be in.
     * The core advantage of a state machine is that it allows us to continue to loop through code,
     * and only run the bits of code we need to at different times. This state machine is called the
     * "LaunchState." It reflects the current condition of the shooter motor when we request a shot.
     * It starts at IDLE. When a shot is requested from the user, it'll move into PREPARE then LAUNCH.
     * We can use higher level code to cycle through these states, but this allows us to write
     * functions and autonomous routines in a way that avoids loops within loops, and "waits."
     */
    private enum LaunchState {
        IDLE,
        PREPARE,
        LAUNCH,
    }

    /*
     * Here we create the instance of LaunchState that we use in code. This creates a unique object
     * which can store the current condition of the shooter. In other applications, you may have
     * multiple copies of the same enum which have different names. Here we just have one.
     */
    private LaunchState launchState;

    /*
     * Here is our auto state machine enum. This captures each action we'd like to do in auto.
     */
    private enum AutonomousState {
        DRIVE_OFF_WALL,
        FIND_CELL,
        AIM,
        LAUNCH,
        WAIT_FOR_LAUNCH,
        COMPLETE;
    }

    private AutonomousState autonomousState;

    /*
     * Here we create an enum not to create a state machine, but to capture which alliance we are on.
     */
    private enum Alliance {
        RED,
        BLUE;
    }

    /*
     * When we create the instance of our enum we can also assign a default state.
     */
    private Alliance alliance = Alliance.RED;

    /*
     * Which way to turn while searching for the CELL cluster. Depends on where you start;
     * pick the direction that turns the camera toward the HIVE fastest.
     */
    private boolean searchTurnRight = true;

    /*
     * This code runs ONCE when the driver hits INIT.
     */
    @Override
    public void init() {
        /*
         * Here we set the first step of our autonomous state machine.
         * Later in our code, we will progress through the state machine by moving to other enum members.
         * We do the same for our launcher state machine, setting it to IDLE before we use it later.
         */
        autonomousState = AutonomousState.DRIVE_OFF_WALL;
        launchState = LaunchState.IDLE;

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step (using the FTC Robot Controller app on the driver's station).
         * These names match StarterBotTeleopMecanums so both OpModes use the same config.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        launcher = hardwareMap.get(DcMotorEx.class,"launcher");
        leftFeeder = hardwareMap.get(CRServo.class, "left_feeder");
        rightFeeder = hardwareMap.get(CRServo.class, "right_feeder");

        /*
         * Mecanum motor directions - these MUST match StarterBotTeleopMecanums. If the robot drives
         * correctly in TeleOp, copy the same four lines here.
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * Here we reset the encoders on our drive motors before we start moving.
         */
        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode." This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain, as the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        launcher.setZeroPowerBehavior(BRAKE);

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, and it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself.
         */
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        /*
         * Here we set the aforementioned PID coefficients. You shouldn't have to do this for any
         * other motors on this robot.
         */
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,new PIDFCoefficients(300,0,0,10));

        /*
         * Much like our drivetrain motors, we set the left feeder servo to reverse so that they
         * both work to feed the ball into the robot.
         */
        leftFeeder.setDirection(DcMotorSimple.Direction.REVERSE);

        /*
         * Start the camera and AprilTag processor. The default processor uses the current game's
         * tag library, which in SDK v12 is BIOBUZZ.
         */
        initAprilTag();

        // Tell the driver that initialization is complete.
        telemetry.addData("Status", "Initialized");
    }

    /*
     * This code runs REPEATEDLY after the driver hits INIT, but before they hit START.
     */
    @Override
    public void init_loop() {
        /*
         * We also set the servo power to 0 here to make sure that the servo controller is booted
         * up and ready to go.
         */
        rightFeeder.setPower(0);
        leftFeeder.setPower(0);

        /*
         * Here we allow the driver to select which alliance we are on using the gamepad,
         * and which way to turn while searching for the CELL.
         */
        if (gamepad1.b) {
            alliance = Alliance.RED;
        } else if (gamepad1.x) {
            alliance = Alliance.BLUE;
        }
        if (gamepad1.dpad_left) {
            searchTurnRight = false;
        } else if (gamepad1.dpad_right) {
            searchTurnRight = true;
        }

        telemetry.addLine("=== SETUP (gamepad 1) ===");
        telemetry.addData("Press X / B", "BLUE / RED");
        telemetry.addData("Selected Alliance", alliance);
        telemetry.addData("D-pad left / right", "search turn direction");
        telemetry.addData("Search Turn", searchTurnRight ? "RIGHT (clockwise)" : "LEFT (counter-clockwise)");

        /*
         * Live camera check before the match. Point the robot at the HIVE: you should see your
         * alliance's cluster here. Also use this to measure SHOOT_RANGE_INCHES.
         */
        telemetry.addLine("=== CAMERA CHECK ===");
        if (aprilTag == null) {
            telemetry.addData("Camera", "\"%s\" NOT configured - will shoot without aiming", CAMERA_NAME);
        } else {
            // Should say STREAMING within a few seconds. If it stays on another state, the
            // resolution is probably not supported by the camera (see CAMERA_WIDTH/HEIGHT).
            telemetry.addData("Camera State", visionPortal.getCameraState());
            telemetry.addData("Lens Calibration", USE_CUSTOM_LENS_INTRINSICS ? "custom" : "SDK default (Range approximate)");
            updateTarget();
            if (targetFound) {
                telemetry.addData("Sees", "%s (%d%% of cluster)", targetName, targetPercentFound);
                telemetry.addData("Range / Bearing", "%.1f in / %.1f°", targetRange, targetBearing);
            } else {
                telemetry.addData("Sees", "no %s cluster yet", alliance);
            }
        }
        telemetry.addLine("Checklist: touching wall, own side, not in LOADING ZONE, 4 POLLEN loaded.");
    }

    /*
     * This code runs ONCE when the driver hits START.
     */
    @Override
    public void start() {
        autoTimer.reset();
        stateTimer.reset();
        driveTimer.reset();
    }

    /*
     * This code runs REPEATEDLY after the driver hits START but before they hit STOP.
     */
    @Override
    public void loop() {
        updateTarget();

        /*
         * Safety net: whatever state we're in, stop before AUTO ends so the robot is motionless
         * during the AUTO-to-TELEOP transition (G403).
         */
        if (autoTimer.seconds() > AUTO_SAFETY_STOP_SECONDS && autonomousState != AutonomousState.COMPLETE) {
            goToState(AutonomousState.COMPLETE);
        }

        /*
         * TECH TIP: Switch Statements
         * switch statements are an excellent way to take advantage of an enum. They work very
         * similarly to a series of "if" statements, but allow for cleaner and more readable code.
         * We switch between each enum member and write the code that should run when our enum
         * reflects that state. We end each case with "break" to skip out of checking the rest
         * of the members of the enum for a match, since if we find the "break" line in one case,
         * we know our enum isn't reflecting a different state.
         */
        switch (autonomousState){
            case DRIVE_OFF_WALL:
                /*
                 * drive() returns "true" once the robot has been within tolerance of the target
                 * position for "holdSeconds." Then we switch the motors back to normal power
                 * control so the aiming code can drive them directly.
                 */
                if (drive(DRIVE_SPEED, DRIVE_OFF_WALL_INCHES, DistanceUnit.INCH, 0.2)) {
                    setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    if (aprilTag == null) {
                        goToState(AutonomousState.LAUNCH); // No camera: shoot from here.
                    } else {
                        goToState(AutonomousState.FIND_CELL);
                    }
                }
                break;

            case FIND_CELL:
                /*
                 * Spin slowly until our cluster is in view. Spin up the launcher at the same time
                 * so the first shot is ready sooner.
                 */
                launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
                if (targetFound) {
                    mecanumDrive(0, 0, 0);
                    goToState(AutonomousState.AIM);
                } else if (stateTimer.seconds() > FIND_TIMEOUT_SECONDS) {
                    mecanumDrive(0, 0, 0);
                    goToState(AutonomousState.LAUNCH); // Couldn't find it: shoot anyway.
                } else {
                    mecanumDrive(0, 0, searchTurnRight ? SEARCH_TURN_SPEED : -SEARCH_TURN_SPEED);
                }
                break;

            case AIM:
                /*
                 * The first aim gets more time; re-aims between shots are kept short.
                 */
                double aimTimeout = (shotsToFire == PRELOADED_POLLEN) ? AIM_TIMEOUT_SECONDS : REAIM_TIMEOUT_SECONDS;
                launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
                if (aimAtCell() || stateTimer.seconds() > aimTimeout) {
                    mecanumDrive(0, 0, 0);
                    goToState(AutonomousState.LAUNCH);
                }
                break;

            /*
             * In LAUNCH we call our .launch() function with "true" in the parameter.
             * This "true" value informs our launch function that we'd like to start the process of
             * firing a shot. We will call this function with a "false" in the next case. This
             * "false" condition means that we are continuing to call the function every loop,
             * allowing it to cycle through and continue the process of launching the ball.
             */
            case LAUNCH:
                launch(true);
                goToState(AutonomousState.WAIT_FOR_LAUNCH);
                break;

            case WAIT_FOR_LAUNCH:
                /*
                 * A technique we leverage frequently in this code are functions which return a
                 * boolean. This function actually moves the motors and servos in a way that
                 * launches the ball, but it also "talks back" to our main loop by returning either
                 * "true" or "false". After the shot we requested has been fired, the function will
                 * return "true" for one cycle. Then we remove one from shotsToFire. If shots remain,
                 * we re-aim (the HIVE may have TIPPED and the upward CELL moved) and fire again.
                 */
                if(launch(false)) {
                    shotsToFire -= 1;
                    if (shotsToFire <= 0) {
                        goToState(AutonomousState.COMPLETE);
                    } else if (aprilTag != null) {
                        goToState(AutonomousState.AIM);
                    } else {
                        goToState(AutonomousState.LAUNCH);
                    }
                }
                break;

            case COMPLETE:
                /*
                 * Everything off. We've already driven off the wall, so LEAVE is earned.
                 */
                mecanumDrive(0, 0, 0);
                launcher.setVelocity(0);
                leftFeeder.setPower(0);
                rightFeeder.setPower(0);
                break;
        }

        /*
         * Here is our telemetry that keeps us informed of what is going on in the robot. Since this
         * part of the code exists outside of our switch statement, it will run once every loop.
         * No matter what state our robot is in. This is the huge advantage of using state machines.
         */
        telemetry.addData("Auto Time", "%.1f s", autoTimer.seconds());
        telemetry.addData("AutoState", "%s (%.1f s)", autonomousState, stateTimer.seconds());
        telemetry.addData("LauncherState", launchState);
        telemetry.addData("Shots Left", shotsToFire);
        telemetry.addData("Launcher Velocity", "%.0f / %.0f", launcher.getVelocity(), LAUNCHER_TARGET_VELOCITY);
        telemetry.addLine("=== APRILTAG ===");
        if (aprilTag == null) {
            telemetry.addData("Camera", "not configured");
        } else if (targetFound) {
            telemetry.addData("Target", "%s (%d%% of cluster)", targetName, targetPercentFound);
            telemetry.addData("Range / Bearing", "%.1f in / %.1f°", targetRange, targetBearing);
        } else {
            telemetry.addData("Target", "not visible");
        }
        telemetry.addLine("=== DRIVE ENCODERS ===");
        telemetry.addData("Front (L / R)", "%d / %d",
                leftFrontDrive.getCurrentPosition(), rightFrontDrive.getCurrentPosition());
        telemetry.addData("Back  (L / R)", "%d / %d",
                leftBackDrive.getCurrentPosition(), rightBackDrive.getCurrentPosition());
        telemetry.update();
    }

    /*
     * This code runs ONCE after the driver hits STOP.
     */
    @Override
    public void stop() {
        mecanumDrive(0, 0, 0);
        launcher.setVelocity(0);
        leftFeeder.setPower(0);
        rightFeeder.setPower(0);
        if (visionPortal != null) {
            visionPortal.close(); // Free the camera for the TeleOp OpMode.
        }
    }

    /*
     * Move to a new AutonomousState and restart the timer that measures time spent in it.
     */
    void goToState(AutonomousState newState) {
        autonomousState = newState;
        stateTimer.reset();
        aimHoldTimer.reset();
    }

    /**
     * Launches one ball, when a shot is requested spins up the motor and once it is above a minimum
     * velocity, runs the feeder servos for the right amount of time to feed the next ball.
     * @param shotRequested "true" if the user would like to fire a new shot, and "false" if a shot
     *                      has already been requested and we need to continue to move through the
     *                      state machine and launch the ball.
     * @return "true" for one cycle after a ball has been successfully launched, "false" otherwise.
     */
    boolean launch(boolean shotRequested){
        switch (launchState) {
            case IDLE:
                if (shotRequested) {
                    launchState = LaunchState.PREPARE;
                    shotTimer.reset();
                }
                break;
            case PREPARE:
                launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
                if (launcher.getVelocity() > LAUNCHER_MIN_VELOCITY){
                    launchState = LaunchState.LAUNCH;
                    leftFeeder.setPower(1);
                    rightFeeder.setPower(1);
                    feederTimer.reset();
                }
                break;
            case LAUNCH:
                if (feederTimer.seconds() > FEED_TIME) {
                    leftFeeder.setPower(0);
                    rightFeeder.setPower(0);

                    if(shotTimer.seconds() > TIME_BETWEEN_SHOTS){
                        launchState = LaunchState.IDLE;
                        return true;
                    }
                }
        }
        return false;
    }

    /**
     * Drives straight forward (or backward with a negative distance) using all four mecanum wheels.
     * @param speed From 0-1
     * @param distance In specified unit
     * @param distanceUnit the unit of measurement for distance
     * @param holdSeconds the number of seconds to wait at position before returning true.
     * @return "true" if the motors are within tolerance of the target position for more than
     * holdSeconds. "false" otherwise.
     */
    boolean drive(double speed, double distance, DistanceUnit distanceUnit, double holdSeconds) {
        final double TOLERANCE_MM = 10;
        /*
         * In this function we use a DistanceUnits. This is a class that the FTC SDK implements
         * which allows us to accept different input units depending on the user's preference.
         * To use these, put both a double and a DistanceUnit as parameters in a function and then
         * call distanceUnit.toMm(distance). This will return the number of mm that are equivalent
         * to whatever distance in the unit specified.
         */
        int targetPosition = (int) (distanceUnit.toMm(distance) * TICKS_PER_MM);

        /*
         * Driving straight on mecanum = every wheel turns the same amount in the same direction.
         */
        leftFrontDrive.setTargetPosition(targetPosition);
        rightFrontDrive.setTargetPosition(targetPosition);
        leftBackDrive.setTargetPosition(targetPosition);
        rightBackDrive.setTargetPosition(targetPosition);

        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

        leftFrontDrive.setPower(speed);
        rightFrontDrive.setPower(speed);
        leftBackDrive.setPower(speed);
        rightBackDrive.setPower(speed);

        /*
         * Here we check if we are within tolerance of our target position or not. We calculate the
         * absolute error (distance from our setpoint regardless of if it is positive or negative)
         * and compare that to our tolerance. If we have not reached our target yet, then we reset
         * the driveTimer. Only after we reach the target can the timer count higher than our
         * holdSeconds variable.
         */
        if(Math.abs(targetPosition - leftFrontDrive.getCurrentPosition()) > (TOLERANCE_MM * TICKS_PER_MM)){
            driveTimer.reset();
        }

        return (driveTimer.seconds() > holdSeconds);
    }

    /**
     * Turns toward our CELL's AprilTag cluster and moves to SHOOT_RANGE_INCHES from it.
     * @return "true" once the robot has stayed lined up for AIM_HOLD_SECONDS.
     */
    boolean aimAtCell() {
        if (!targetFound) {
            // Lost the tag (maybe the HIVE is tipping). Hold still and wait for it to reappear.
            mecanumDrive(0, 0, 0);
            aimHoldTimer.reset();
            return false;
        }

        double rangeError = targetRange - SHOOT_RANGE_INCHES; // + = too far away
        double bearingError = targetBearing - AIM_BEARING_OFFSET_DEG; // + = target is to our LEFT

        /*
         * power = error x gain, clipped to a safe max. Bearing is positive to the LEFT but our
         * mecanumDrive() turns RIGHT for positive rotate, so we flip the sign.
         */
        double forward = Range.clip(rangeError * SPEED_GAIN, -MAX_AIM_SPEED, MAX_AIM_SPEED);
        double rotate = Range.clip(-bearingError * TURN_GAIN, -MAX_AIM_TURN, MAX_AIM_TURN);
        mecanumDrive(forward, 0, rotate);

        boolean linedUp = Math.abs(rangeError) < RANGE_TOLERANCE_INCHES
                && Math.abs(bearingError) < BEARING_TOLERANCE_DEG;
        if (!linedUp) {
            aimHoldTimer.reset();
        }
        return aimHoldTimer.seconds() > AIM_HOLD_SECONDS;
    }

    /*
     * Same mecanum math as StarterBotTeleopMecanums. Positive rotate turns the robot clockwise.
     */
    void mecanumDrive(double forward, double strafe, double rotate) {
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

        leftFrontDrive.setPower((forward + strafe + rotate) / denominator);
        rightFrontDrive.setPower((forward - strafe - rotate) / denominator);
        leftBackDrive.setPower((forward - strafe + rotate) / denominator);
        rightBackDrive.setPower((forward + strafe - rotate) / denominator);
    }

    void setDriveMode(DcMotor.RunMode mode) {
        leftFrontDrive.setMode(mode);
        rightFrontDrive.setMode(mode);
        leftBackDrive.setMode(mode);
        rightBackDrive.setMode(mode);
    }

    /*
     * Creates the AprilTag processor and opens the camera. tryGet() returns null instead of
     * crashing if CAMERA_NAME isn't in the robot config, so the auto still runs without a camera.
     */
    void initAprilTag() {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
        if (webcam == null) {
            return;
        }

        AprilTagProcessor.Builder tagBuilder = new AprilTagProcessor.Builder();
        if (USE_CUSTOM_LENS_INTRINSICS) {
            tagBuilder.setLensIntrinsics(LENS_FX, LENS_FY, LENS_CX, LENS_CY);
        }
        aprilTag = tagBuilder.build();

        /*
         * Decimation trades detection range for speed. 2 is a good start; if the cluster is only
         * seen up close, try 1.
         */
        aprilTag.setDecimation(2);

        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(aprilTag)
                .build();
    }

    /*
     * Looks through the current AprilTag detections for a CLUSTER belonging to our alliance and
     * saves its range and bearing. In SDK v12 every detection is either a single tag or a cluster,
     * so we check the type before using it (see the README "Breaking Changes" for v12).
     * If both of our CELL clusters are visible, we pick the closer one.
     */
    void updateTarget() {
        targetFound = false;
        if (aprilTag == null) {
            return;
        }

        String alliancePrefix = (alliance == Alliance.RED) ? "RED" : "BLUE";
        double bestRange = Double.MAX_VALUE;

        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue; // BIOBUZZ tags only come in clusters; ignore stray single tags.
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.ftcPose == null
                    || !cluster.metadata.shortName.startsWith(alliancePrefix)) {
                continue; // Not our alliance's CELL.
            }
            if (cluster.ftcPose.range < bestRange) {
                bestRange = cluster.ftcPose.range;
                targetFound = true;
                targetName = cluster.metadata.shortName;
                targetRange = cluster.ftcPose.range;
                targetBearing = cluster.ftcPose.bearing;
                targetPercentFound = cluster.percentClusterFound;
            }
        }
    }
}
