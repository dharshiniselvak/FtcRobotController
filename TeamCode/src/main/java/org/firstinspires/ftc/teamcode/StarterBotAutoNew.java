package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

/*
 * StarterBotAutoNew - 28-Point Autonomous Routine for BIOBUZZ (30-second budget)
 * 
 * Strategy (Total Execution Time: ~7.5 seconds):
 * 1. DRIVE_OFF_WALL  : Drive forward ~18 inches off wall (~1.0s)
 * 2. SPIN_UP_LAUNCHER: Spin up flywheel launcher to 0.6 power (~1.2s)
 * 3. SHOOT_4_BALLS   : Feed 4 preloaded POLLEN balls into CELL using intake2 (4 shots x 1.0s = 4.0s)
 * 4. PARK_IN_LOADING : Drive backward to park in LOADING ZONE (~1.2s)
 * 5. COMPLETE        : All motors off
 */
@Autonomous(name="StarterBotAutoNew", group="BIOBUZZ", preselectTeleOp="StarterBotTeleopMecanumsNew")
public class StarterBotAutoNew extends OpMode
{
    // Auto Timing & Speed Parameters (Total execution: ~7.5s out of 30s)
    final double DRIVE_OFF_WALL_TIME = 1.0;   // ~18 inches at 40% power
    final double DRIVE_SPEED = 0.4;
    final double LAUNCHER_POWER = 0.6;        // Matches TeleOp 60% shooter speed
    final double SPIN_UP_TIME = 1.2;          // Seconds to let launcher reach full speed

    final double FEED_PULSE_TIME = 0.25;      // Intake 2 ON duration per ball shot
    final double SHOT_RECOVERY_TIME = 0.75;   // Wait time for flywheel recovery & HIVE tipping
    final int TOTAL_SHOTS_TO_FIRE = 4;        // 4 preloaded POLLEN balls

    final double PARK_DRIVE_TIME = 1.2;       // Drive back to park in LOADING ZONE
    final double AUTO_SAFETY_STOP_SECONDS = 28.5;

    // Timers
    private ElapsedTime stateTimer = new ElapsedTime();
    private ElapsedTime autoTimer = new ElapsedTime();

    // Hardware members
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private CRServo leftFeeder = null;
    private CRServo rightFeeder = null;

    // Intake 2 support (handles both Motor OR Servo named "intake2") - Feeds shooter
    private CRServo intake2Servo = null;
    private DcMotor intake2Motor = null;

    // Primary intake support (handles both Motor OR Servo named "intake")
    private DcMotor intakeMotor = null;
    private CRServo intakeServo = null;

    private int shotsFired = 0;

    private enum AutonomousState {
        DRIVE_OFF_WALL,
        SPIN_UP_LAUNCHER,
        SHOOT_4_BALLS,
        PARK_IN_LOADING,
        COMPLETE;
    }

    private AutonomousState autonomousState;

    @Override
    public void init() {
        autonomousState = AutonomousState.DRIVE_OFF_WALL;
        shotsFired = 0;

        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftFeeder = hardwareMap.get(CRServo.class, "left_feeder");
        rightFeeder = hardwareMap.get(CRServo.class, "right_feeder");

        intake2Servo = hardwareMap.tryGet(CRServo.class, "intake2");
        intake2Motor = hardwareMap.tryGet(DcMotor.class, "intake2");

        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intake");
        intakeServo = hardwareMap.tryGet(CRServo.class, "intake");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        launcher.setZeroPowerBehavior(BRAKE);

        setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        if (intakeMotor != null) {
            intakeMotor.setDirection(DcMotor.Direction.FORWARD);
            intakeMotor.setZeroPowerBehavior(BRAKE);
            intakeMotor.setPower(0);
        }
        if (intakeServo != null) {
            intakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
            intakeServo.setPower(0);
        }
        if (intake2Servo != null) {
            intake2Servo.setPower(0);
        }
        if (intake2Motor != null) {
            intake2Motor.setZeroPowerBehavior(BRAKE);
            intake2Motor.setPower(0);
        }

        leftFeeder.setPower(0);
        rightFeeder.setPower(0);

        leftFeeder.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFeeder.setDirection(DcMotorSimple.Direction.FORWARD);

        telemetry.addData("Status", "Initialized - 28 Point Auto Ready");
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Initialized - waiting for START");
    }

    @Override
    public void start() {
        autoTimer.reset();
        stateTimer.reset();
        shotsFired = 0;
    }

    @Override
    public void loop() {
        // Safety net: stop before 30-second Autonomous period ends
        if (autoTimer.seconds() > AUTO_SAFETY_STOP_SECONDS && autonomousState != AutonomousState.COMPLETE) {
            goToState(AutonomousState.COMPLETE);
        }

        switch (autonomousState) {
            case DRIVE_OFF_WALL:
                // Step 1: Drive forward off perimeter wall (~18 inches)
                if (stateTimer.seconds() < DRIVE_OFF_WALL_TIME) {
                    mecanumDrive(DRIVE_SPEED, 0, 0);
                } else {
                    mecanumDrive(0, 0, 0);
                    goToState(AutonomousState.SPIN_UP_LAUNCHER);
                }
                break;

            case SPIN_UP_LAUNCHER:
                // Step 2: Spin up launcher to target power (0.60)
                launcher.setPower(LAUNCHER_POWER);
                if (stateTimer.seconds() >= SPIN_UP_TIME) {
                    shotsFired = 0;
                    goToState(AutonomousState.SHOOT_4_BALLS);
                }
                break;

            case SHOOT_4_BALLS:
                // Step 3: Keep launcher spinning, cycle intake2 (feeder) 4 times
                launcher.setPower(LAUNCHER_POWER);
                
                double cycleTime = stateTimer.seconds() % (FEED_PULSE_TIME + SHOT_RECOVERY_TIME);
                int currentCompletedShots = (int) (stateTimer.seconds() / (FEED_PULSE_TIME + SHOT_RECOVERY_TIME));

                if (currentCompletedShots >= TOTAL_SHOTS_TO_FIRE) {
                    setIntake2Power(0);
                    launcher.setPower(0);
                    goToState(AutonomousState.PARK_IN_LOADING);
                } else if (cycleTime < FEED_PULSE_TIME) {
                    // Feed ball into shooter using intake2
                    setIntake2Power(1.0);
                } else {
                    // Pause intake2 so flywheel recovers speed & HIVE finishes tipping
                    setIntake2Power(0);
                }
                shotsFired = Math.min(TOTAL_SHOTS_TO_FIRE, currentCompletedShots);
                break;

            case PARK_IN_LOADING:
                // Step 4: Drive backward into LOADING ZONE
                if (stateTimer.seconds() < PARK_DRIVE_TIME) {
                    mecanumDrive(-DRIVE_SPEED, 0, 0);
                } else {
                    mecanumDrive(0, 0, 0);
                    goToState(AutonomousState.COMPLETE);
                }
                break;

            case COMPLETE:
            default:
                mecanumDrive(0, 0, 0);
                launcher.setPower(0);
                leftFeeder.setPower(0);
                rightFeeder.setPower(0);
                setIntake2Power(0);
                break;
        }

        telemetry.addData("Auto State", autonomousState);
        telemetry.addData("Shots Fired", "%d / %d", shotsFired, TOTAL_SHOTS_TO_FIRE);
        telemetry.addData("Auto Timer", "%.1f / 30.0 s", autoTimer.seconds());
    }

    @Override
    public void stop() {
        mecanumDrive(0, 0, 0);
        launcher.setPower(0);
        leftFeeder.setPower(0);
        rightFeeder.setPower(0);
        if (intakeMotor != null) {
            intakeMotor.setPower(0);
        }
        if (intakeServo != null) {
            intakeServo.setPower(0);
        }
        setIntake2Power(0);
    }

    void setIntake2Power(double power) {
        if (intake2Servo != null) {
            intake2Servo.setPower(power);
        }
        if (intake2Motor != null) {
            intake2Motor.setPower(power);
        }
    }

    void goToState(AutonomousState newState) {
        autonomousState = newState;
        stateTimer.reset();
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

        double leftFrontPower = (forward + strafe + rotate) / denominator;
        double rightFrontPower = (forward - strafe - rotate) / denominator;
        double leftBackPower = (forward - strafe + rotate) / denominator;
        double rightBackPower = (forward + strafe - rotate) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    void setDriveMode(DcMotor.RunMode mode) {
        leftFrontDrive.setMode(mode);
        rightFrontDrive.setMode(mode);
        leftBackDrive.setMode(mode);
        rightBackDrive.setMode(mode);
    }
}
