/*
 * Copyright (c) 2025 FIRST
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
 * Neither the name of FIRST nor the names of its contributors may be used to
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

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * BIOBUZZ (2026-2027) TeleOp for a goBILDA® StarterBot-style robot with a MECANUM drivetrain.
 *
 * Robot layout:
 *   - 4 mecanum drive motors (omni-directional: drive, strafe, rotate)
 *   - 1 high-speed "launcher" motor spinning the flywheels (closed-loop velocity control)
 *   - 2 continuous-rotation (CR) "feeder" servos that push one ball into the launcher
 *   - OPTIONAL: 1 "intake" motor to pick balls up off the TILES / out of a FLOWER's bottom.
 *     If no motor named "intake" is in the robot config, the code still runs - intake is just skipped.
 *
 * ---------------------------------------------------------------------------------------------
 * BIOBUZZ GAME SUMMARY (from the 2026-2027 Competition Manual, TU09) - what matters for this code
 * ---------------------------------------------------------------------------------------------
 *   SCORING ELEMENTS (9.8):
 *     POLLEN = ~2.8 in (7.1 cm) yellow ball.   NECTAR = ~3.6 in (9.1 cm) red/blue ball.
 *     They are DIFFERENT sizes/weights, so they may need DIFFERENT launcher speeds (see GamePiece below).
 *     NOTE: DECODE balls were 5 in, so a StarterBot built for DECODE needs its feeder/launcher
 *     gap adjusted mechanically before it will grip these smaller balls.
 *
 *   HIVE / CELL (9.6, 10.5.1): LAUNCH balls into your alliance's UPWARD-facing CELL (opening ~20 x 14 in,
 *     HIVE pivot ~44 in above the TILES). Enough balls make the HIVE TIP = 20 pts (AUTO or TELEOP).
 *     Balls left in an upward CELL at the end = 2 pts each.
 *     G417: LAUNCHING into the upward CELL is the ONLY legal way to tip it. Don't hit/ram the HIVE.
 *
 *   FLOWERS (10.5.2, G410, G418): place balls into the TOP of a FLOWER (opening ~4 in, 21.5 in high).
 *     NECTAR may only go into a FLOWER in the LAST 60 SECONDS (MAJOR FOUL per NECTAR otherwise).
 *     POLLEN may only be removed from the BOTTOM of a FLOWER.
 *
 *   G407: a robot may CONTROL at most 4 SCORING ELEMENTS at a time. Robots start with 4 POLLEN preloaded.
 *   G408: never CONTROL the OPPONENT's NECTAR color.
 *   G409: don't catch balls falling out of a tipping HIVE.
 *   PARK (10.5.4): end the match at least partially in your LOADING ZONE = 5 pts.
 *   G404: no powered movement after TELEOP ends - press STOP on the Driver Station.
 *
 * Robot Configuration names (must match the Driver Station config EXACTLY):
 *   left_front_drive, right_front_drive, left_back_drive, right_back_drive  (Motors)
 *   launcher                                                                (Motor, encoder plugged in!)
 *   left_feeder, right_feeder                                               (CR Servos)
 *   intake                                                                  (Motor, OPTIONAL)
 *
 * CONTROLS (Gamepad 1):
 *   Left stick  Y  : drive forward / backward
 *   Left stick  X  : strafe left / right
 *   Right stick X  : rotate (turn) left / right
 *   Left trigger   : run intake IN (pick up balls)
 *   Left bumper    : run intake OUT (spit balls out - use this if you're holding more than 4, G407)
 *   X              : switch launcher speed between POLLEN and NECTAR
 *   D-pad up/down  : fine-tune the launcher speed for the current ball (+/- 25 ticks/s) - for practice tuning
 *   Y              : spin up the launcher (and keep it spinning)
 *   B              : stop the launcher AND cancel any shot in progress
 *   Right bumper   : fire one shot (spins up first if needed, then feeds automatically)
 *
 * Closed-loop velocity control: the SDK reads the launcher's encoder and adjusts power to hold a
 * target speed ("RUN_USING_ENCODER"). This keeps every shot consistent even as the battery drains.
 * Launcher wheels behave differently from most mechanisms, so we use custom PIDF coefficients.
 */

@TeleOp(name = "StarterBotTeleopMecanumsNew", group = "BIOBUZZ")

public class StarterBotTeleopMecanumsNew extends OpMode {
    final double FEED_TIME_SECONDS = 0.20; // The feeder servos run this long when a shot is requested. TUNE: exactly 1 ball per shot.
    final double STOP_SPEED = 0.0;          // We send this power to the servos when we want them to stop.
    final double FULL_SPEED = 1.0;
    final double INTAKE_SPEED = 1.0;        // Power for the optional intake motor.

    /*
     * When we control our launcher motor, we are using encoders. These allow the control system
     * to read the current speed of the motor and apply more or less power to keep it at a constant
     * velocity. Units are encoder ticks per second.
     *
     * POLLEN (2.8 in) and NECTAR (3.6 in) are different sizes, so each gets its own target speed.
     * Both start at the DECODE StarterBot value - TUNE THEM on a real HIVE: stand where you plan to
     * shoot, use D-pad up/down until balls land in the upward CELL, then copy the number from
     * telemetry into these constants.
     */
    final double POLLEN_TARGET_VELOCITY = 1125; // TUNE
    final double NECTAR_TARGET_VELOCITY = 1125; // TUNE
    final double VELOCITY_TUNE_STEP = 25;       // How much each D-pad press changes the target speed.

    /*
     * We only feed a ball once the launcher is within this many ticks/s of its target. This is the
     * "minimum velocity" threshold for deciding when to fire.
     */
    final double LAUNCHER_READY_TOLERANCE = 50;

    /*
     * If the launcher can't reach speed within this many seconds, something is wrong
     * (encoder unplugged, low battery, jam). We show a warning on telemetry so the driver knows.
     */
    final double SPIN_UP_WARNING_SECONDS = 2.0;

    /*
     * BIOBUZZ match timing (Table 9-1): TELEOP is 2:00. FLOWER ownership / NECTAR-in-FLOWER (G410)
     * unlocks with 1:00 left. "Final 20 seconds" whistle at 0:20.
     * Our timer starts when the driver presses START, so it is only APPROXIMATE - the FIELD timer
     * display is always the official one (G410). Press START right when TELEOP begins.
     */
    final double TELEOP_SECONDS = 120;
    final double FLOWER_UNLOCK_SECONDS_LEFT = 60;
    final double ENDGAME_SECONDS_LEFT = 20;

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private CRServo leftFeeder = null;
    private CRServo rightFeeder = null;
    private DcMotor intake = null; // Optional - stays null if not in the robot config.

    ElapsedTime feederTimer = new ElapsedTime();  // How long the feeders have been running this shot.
    ElapsedTime spinUpTimer = new ElapsedTime();  // How long we've been waiting for the launcher to reach speed.
    ElapsedTime matchTimer = new ElapsedTime();   // Time since START was pressed (approximate TELEOP clock).
    ElapsedTime loopTimer = new ElapsedTime();    // Time each loop() takes (useful for spotting lag).

    int shotsFired = 0;                  // Count of shots fired this match, shown on telemetry.
    boolean flowerAlertGiven = false;    // So we only rumble once at 1:00 left.
    boolean endgameAlertGiven = false;   // So we only rumble once at 0:20 left.

    /*
     * Which ball we are about to launch. The driver switches this with X so the launcher uses the
     * correct speed for that ball's size and weight.
     */
    private enum GamePiece {
        POLLEN,
        NECTAR,
    }

    private GamePiece selectedPiece = GamePiece.POLLEN; // Robots start with 4 POLLEN preloaded.
    double pollenTargetVelocity = POLLEN_TARGET_VELOCITY; // Live values; D-pad tuning changes these.
    double nectarTargetVelocity = NECTAR_TARGET_VELOCITY;

    /*
     * TECH TIP: State Machines
     * We use a "state machine" to control our launcher motor and feeder servos in this program.
     * The first step of a state machine is creating an enum that captures the different "states"
     * that our code can be in.
     * The core advantage of a state machine is that it allows us to continue to loop through all
     * of our code while only running specific code when it's necessary. We can continuously check
     * what "State" our machine is in, run the associated code, and when we are done with that step
     * move on to the next state.
     * This enum is called the "LaunchState". It reflects the current condition of the shooter
     * motor and we move through the enum when the user asks our code to fire a shot.
     *
     *   IDLE      -> waiting for the driver to press Right Bumper
     *   SPIN_UP   -> launcher speeding up; waits until it is within LAUNCHER_READY_TOLERANCE of target
     *   LAUNCH    -> turns the feeder servos on (lasts exactly one loop)
     *   LAUNCHING -> feeders run for FEED_TIME_SECONDS, then stop and go back to IDLE
     *
     * Because nothing ever "waits" inside loop(), the driver can keep driving while shooting.
     */
    private enum LaunchState {
        IDLE,
        SPIN_UP,
        LAUNCH,
        LAUNCHING,
    }

    private LaunchState launchState;

    // Setup a variable for each drive wheel to save power level for telemetry
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;
    double intakePower;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {
        launchState = LaunchState.IDLE;

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step. If a name is wrong, the app will show an error on INIT naming the missing device.
         */
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftFeeder = hardwareMap.get(CRServo.class, "left_feeder");
        rightFeeder = hardwareMap.get(CRServo.class, "right_feeder");

        /*
         * tryGet() returns null instead of crashing when the device isn't configured, so robots
         * without an intake can still run this OpMode.
         */
        intake = hardwareMap.tryGet(DcMotor.class, "intake");

        /*
         * To drive forward, most robots need the motors on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these lines based on your first test drive.
         *
         * MECANUM TEST (do this on blocks, wheels off the ground):
         *   - Left stick forward : all 4 wheels spin "forward".   If one spins backward, flip ITS direction.
         *   - Left stick right   : front-left & back-right forward, front-right & back-left backward.
         *   - Right stick right  : left wheels forward, right wheels backward (robot turns clockwise).
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        launcher.setZeroPowerBehavior(BRAKE);

        /*
         * If the intake spins the wrong way (pushes balls out when the left trigger is pressed),
         * change FORWARD to REVERSE here.
         */
        if (intake != null) {
            intake.setDirection(DcMotor.Direction.FORWARD);
            intake.setZeroPowerBehavior(BRAKE);
        }

        /*
         * set Feeders to an initial value to initialize the servo controller
         */
        leftFeeder.setPower(STOP_SPEED);
        rightFeeder.setPower(STOP_SPEED);

        /*
         * PIDF tuning for the launcher. F (10) does most of the work holding speed; P (300) corrects
         * quickly after a shot slows the wheel down. If the speed on telemetry oscillates a lot,
         * lower P. If it recovers too slowly between shots, raise P.
         */
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, 0, 10));

        /*
         * Much like our drivetrain motors, we set the left feeder servo to reverse so that they
         * both work to feed the ball into the robot.
         */
        leftFeeder.setDirection(DcMotorSimple.Direction.REVERSE);

        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Season", "BIOBUZZ 2026-2027");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
        // Pre-match checklist on the Driver Station screen.
        telemetry.addData("Status", "Initialized - waiting for START");
        telemetry.addData("Intake motor", intake != null ? "found" : "NOT configured (intake controls disabled)");
        // Spin the flywheel by hand: the velocity should change from 0. If it stays 0, check the encoder cable.
        telemetry.addData("Launcher Velocity (spin by hand to test)", "%.0f", launcher.getVelocity());
        telemetry.addLine("Checklist: 4 POLLEN preloaded (G407 max 4), robot in starting spot,");
        telemetry.addLine("press START right when TELEOP begins so the match timer is accurate.");
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
        matchTimer.reset();
        loopTimer.reset();
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        /*
         * Here we call a function called mecanumDrive. It takes the joystick inputs and works out
         * how much power each of the four wheels needs so the robot can drive, strafe sideways,
         * and turn - all at the same time.
         * Note: the SDK reports joystick "up" as NEGATIVE, so we flip left_stick_y.
         */
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        /*
         * Intake (LOADING). Left trigger pulls balls in, left bumper pushes them back out.
         * Remember G407: never hold more than 4 balls, and G408: never pick up the opponent's NECTAR.
         */
        runIntake();

        /*
         * X switches between POLLEN and NECTAR speeds. D-pad up/down fine-tunes the current one.
         */
        if (gamepad1.xWasPressed()) {
            selectedPiece = (selectedPiece == GamePiece.POLLEN) ? GamePiece.NECTAR : GamePiece.POLLEN;
        }
        if (gamepad1.dpadUpWasPressed()) {
            adjustTargetVelocity(VELOCITY_TUNE_STEP);
        } else if (gamepad1.dpadDownWasPressed()) {
            adjustTargetVelocity(-VELOCITY_TUNE_STEP);
        }

        /*
         * Here we give the user control of the speed of the launcher motor without automatically
         * queuing a shot. Pre-spinning with Y while driving to the shooting spot saves time.
         */
        if (gamepad1.y) {
            launcher.setVelocity(getTargetVelocity());
        } else if (gamepad1.b) { // stop flywheel
            launcher.setVelocity(STOP_SPEED);
            /*
             * Also cancel any shot in progress. Without this, if B is pressed during SPIN_UP the
             * state machine immediately sets the launcher back to full speed, so B "does nothing".
             */
            if (launchState != LaunchState.IDLE) {
                leftFeeder.setPower(STOP_SPEED);
                rightFeeder.setPower(STOP_SPEED);
                launchState = LaunchState.IDLE;
            }
        }

        /*
         * Now we call our "Launch" function.
         */
        launch(gamepad1.rightBumperWasPressed());

        /*
         * Rumble the controller at key BIOBUZZ match moments so the driver doesn't have to look away.
         */
        matchTimeAlerts();

        addTelemetry();
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        // G404: no powered movement after the match. The SDK stops motors anyway, but be explicit.
        mecanumDrive(0, 0, 0);
        launcher.setVelocity(STOP_SPEED);
        leftFeeder.setPower(STOP_SPEED);
        rightFeeder.setPower(STOP_SPEED);
        if (intake != null) {
            intake.setPower(STOP_SPEED);
        }
    }

    void mecanumDrive(double forward, double strafe, double rotate){

        /* the denominator is the largest motor power (absolute value) or 1
         * This ensures all the powers maintain the same ratio,
         * but only if at least one is out of the range [-1, 1]
         */
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

        /*
         * Standard mecanum math. Each wheel's rollers are angled 45°, so combining the wheels in
         * these +/- patterns produces forward, sideways, and turning motion.
         */
        leftFrontPower = (forward + strafe + rotate) / denominator;
        rightFrontPower = (forward - strafe - rotate) / denominator;
        leftBackPower = (forward - strafe + rotate) / denominator;
        rightBackPower = (forward + strafe - rotate) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);

    }

    void runIntake() {
        if (gamepad1.left_trigger > 0.1) {
            intakePower = gamepad1.left_trigger * INTAKE_SPEED; // Pull balls in; squeeze harder = faster.
        } else if (gamepad1.left_bumper) {
            intakePower = -INTAKE_SPEED;                        // Spit balls out.
        } else {
            intakePower = STOP_SPEED;
        }

        if (intake != null) {
            intake.setPower(intakePower);
        }
    }

    double getTargetVelocity() {
        return (selectedPiece == GamePiece.POLLEN) ? pollenTargetVelocity : nectarTargetVelocity;
    }

    void adjustTargetVelocity(double change) {
        if (selectedPiece == GamePiece.POLLEN) {
            pollenTargetVelocity = Math.max(0, pollenTargetVelocity + change);
        } else {
            nectarTargetVelocity = Math.max(0, nectarTargetVelocity + change);
        }
    }

    void launch(boolean shotRequested) {
        switch (launchState) {
            case IDLE:
                if (shotRequested) {
                    spinUpTimer.reset();
                    launchState = LaunchState.SPIN_UP;
                }
                break;
            case SPIN_UP:
                // Keep asking for target speed; only feed once the wheel is fast enough.
                launcher.setVelocity(getTargetVelocity());
                if (launcher.getVelocity() > getTargetVelocity() - LAUNCHER_READY_TOLERANCE) {
                    launchState = LaunchState.LAUNCH;
                }
                break;
            case LAUNCH:
                // Push one ball into the spinning launcher wheels.
                leftFeeder.setPower(FULL_SPEED);
                rightFeeder.setPower(FULL_SPEED);
                feederTimer.reset();
                launchState = LaunchState.LAUNCHING;
                break;
            case LAUNCHING:
                // Wait (without blocking) until the feed time is over, then stop the feeders.
                if (feederTimer.seconds() > FEED_TIME_SECONDS) {
                    launchState = LaunchState.IDLE;
                    leftFeeder.setPower(STOP_SPEED);
                    rightFeeder.setPower(STOP_SPEED);
                    shotsFired++;
                }
                break;
        }
    }

    double secondsLeft() {
        return Math.max(0, TELEOP_SECONDS - matchTimer.seconds());
    }

    void matchTimeAlerts() {
        // 1:00 left -> NECTAR may now go into FLOWERS (G410) and humans can enter all NECTAR (G426).
        if (!flowerAlertGiven && secondsLeft() <= FLOWER_UNLOCK_SECONDS_LEFT) {
            gamepad1.rumbleBlips(2);
            flowerAlertGiven = true;
        }
        // 0:20 left -> time to head for the LOADING ZONE to PARK.
        if (!endgameAlertGiven && secondsLeft() <= ENDGAME_SECONDS_LEFT) {
            gamepad1.rumble(1000);
            endgameAlertGiven = true;
        }
    }

    /*
     * Everything shown on the Driver Station screen. Grouped so the drive team can find
     * information fast during a match. (OpMode sends telemetry automatically after each loop().)
     */
    void addTelemetry() {
        double launcherVelocity = launcher.getVelocity();
        double targetVelocity = getTargetVelocity();
        boolean launcherReady = launcherVelocity > targetVelocity - LAUNCHER_READY_TOLERANCE;
        double secondsLeft = secondsLeft();

        // --- MATCH: what phase of BIOBUZZ we're in (approximate - trust the FIELD timer) ---
        telemetry.addLine("=== MATCH (approx.) ===");
        telemetry.addData("TELEOP Time Left", "%d:%02d", (int) secondsLeft / 60, (int) secondsLeft % 60);
        if (secondsLeft > FLOWER_UNLOCK_SECONDS_LEFT) {
            telemetry.addData("Phase", "Score in CELL to TIP the HIVE. NO NECTAR in FLOWERS yet (G410)!");
        } else if (secondsLeft > ENDGAME_SECONDS_LEFT) {
            telemetry.addData("Phase", "FLOWERS OPEN - place NECTAR on top to own FLOWERS");
        } else {
            telemetry.addData("Phase", "ENDGAME - PARK in LOADING ZONE, then STOP (G404)");
        }

        // --- LAUNCHER: the most important info for the driver goes first ---
        telemetry.addLine("=== LAUNCHER ===");
        telemetry.addData("READY TO SHOOT", launcherReady ? "YES" : "no");
        telemetry.addData("Ball Selected (X to switch)", selectedPiece);
        telemetry.addData("Launch State", "%s - %s", launchState, describeState(launchState));
        telemetry.addData("Velocity (actual / target)", "%.0f / %.0f ticks/s", launcherVelocity, targetVelocity);
        telemetry.addData("Tuned Targets (POLLEN / NECTAR)", "%.0f / %.0f", pollenTargetVelocity, nectarTargetVelocity);
        telemetry.addData("Launcher Motor Power", "%.2f", launcher.getPower());
        telemetry.addData("Feeders (L / R)", "%.1f / %.1f", leftFeeder.getPower(), rightFeeder.getPower());
        telemetry.addData("Shots Fired", shotsFired);
        if (launchState == LaunchState.SPIN_UP && spinUpTimer.seconds() > SPIN_UP_WARNING_SECONDS) {
            telemetry.addData("WARNING", "Launcher slow to spin up! Check encoder cable, battery, or jam. Press B to cancel.");
        }

        // --- INTAKE ---
        telemetry.addLine("=== INTAKE ===");
        if (intake != null) {
            telemetry.addData("Intake Power", "%.2f %s", intakePower,
                    intakePower > 0 ? "(IN)" : intakePower < 0 ? "(OUT)" : "");
        } else {
            telemetry.addData("Intake", "not configured");
        }
        telemetry.addLine("Max 4 balls held (G407). Never pick up opponent NECTAR (G408).");

        // --- DRIVE ---
        telemetry.addLine("=== DRIVE ===");
        telemetry.addData("Sticks (fwd / strafe / turn)", "%.2f / %.2f / %.2f",
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        telemetry.addData("Front (L / R)", "%.2f / %.2f", leftFrontPower, rightFrontPower);
        telemetry.addData("Back  (L / R)", "%.2f / %.2f", leftBackPower, rightBackPower);

        // --- CONTROLS reminder + loop speed ---
        telemetry.addLine("=== CONTROLS ===");
        telemetry.addLine("LT=intake in  LB=intake out  X=POLLEN/NECTAR  Dpad=tune speed");
        telemetry.addLine("Y=spin up  B=stop/cancel  RB=shoot");
        telemetry.addData("Loop Time", "%.0f ms", loopTimer.milliseconds());
        loopTimer.reset();
    }

    /*
     * Human-readable explanation of each LaunchState, so the driver knows what the robot is doing.
     */
    String describeState(LaunchState state) {
        switch (state) {
            case IDLE:      return "waiting for Right Bumper";
            case SPIN_UP:   return "spinning up launcher...";
            case LAUNCH:    return "starting feeders";
            case LAUNCHING: return "feeding ball";
            default:        return "";
        }
    }
}
