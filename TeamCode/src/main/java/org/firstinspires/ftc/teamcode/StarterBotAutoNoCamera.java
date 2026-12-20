package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

/*
 * StarterBotAutoNoCamera - Timed autonomous for BIOBUZZ, NO camera needed.
 *
 * Uses the SAME hardware config names and settings as StarterBotTeleopMecanumsNew:
 *   left_front_drive, right_front_drive, left_back_drive, right_back_drive  (mecanum)
 *   launcher (motor), gate (Servo / CRServo / motor), arm (Servo / CRServo / motor),
 *   intake (motor or CRServo), intake2 (motor or CRServo)
 * Nothing else (no webcam, no left_feeder/right_feeder) is required.
 *
 * Routine (~8 seconds of the 30):
 *   1. DRIVE_OFF_WALL   - drive forward off the wall
 *   2. SPIN_UP_LAUNCHER - spin the launcher up (same 0.6 power as TeleOp)
 *   3. SHOOT            - open the gate + run intakes in pulses to fire each preloaded ball
 *   4. PARK             - drive back to park
 *   5. COMPLETE         - everything stops
 *
 * TUNING: all times/speeds are the constants right below. Test on the field and adjust.
 */
@Autonomous(name = "StarterBotAutoNoCamera", group = "BIOBUZZ", preselectTeleOp = "StarterBotTeleopMecanumsNew")
public class StarterBotAutoNoCamera extends OpMode {

    final String CODE_VERSION = "v20 gate REST 120 OPEN UP 180";
    // ---------------- AUTO TUNING ----------------
    final double DRIVE_SPEED = 0.4;
    final double DRIVE_OFF_WALL_TIME = 1.0;   // seconds driving forward off the wall
    final double PARK_DRIVE_TIME = 1.2;       // seconds driving back to park
    final double SPIN_UP_TIME = 1.5;          // seconds to let the launcher reach speed

    final int TOTAL_SHOTS = 3;                // number of preloaded balls
    final double FEED_PULSE_TIME = 0.30;      // gate open + intakes on, per ball
    final double SHOT_RECOVERY_TIME = 0.80;   // gate closed, launcher recovers speed

    final double AUTO_SAFETY_STOP_SECONDS = 28.5;

    // ---------------- SAME VALUES AS TELEOP ----------------
    final double LAUNCHER_SPEED = 0.6;
    final double FULL_SPEED = 1.0;
    final double STOP_SPEED = 0.0;

    // Gate (same as TeleOp): rest = 120 degrees (blocking), open (fire) = 180 degrees (swings up)
    final double GATE_DEFAULT_DEGREE = 120.0;   // blocking position, same as TeleOp (smaller = lower)
    final double GATE_DEFAULT_POSITION = GATE_DEFAULT_DEGREE / 180.0;
    final double GATE_OPEN_POSITION = 1.0;      // open = swing UP to 180 (0.0 swung it all the way down)

    // Arm (same as TeleOp): rest position off the floor
    final double ARM_SERVO_MAX_DEGREES = 300.0;   // goBILDA Dual Mode Torque servo
    final double ARM_DEFAULT_DEGREE = 135.0;     // 135 degrees (rest position)
    final double ARM_UP_DEGREE = 90.0;           // UP = 90 degrees
    final int ARM_MOTOR_LIFT_TICKS = 80;
    final double ARM_MOTOR_HOLD_POWER = 0.6;
    final double ARM_CR_HOLD_POWER = 0.15;

    // ---------------- HARDWARE ----------------
    private DcMotor leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive;
    private DcMotorEx launcher;

    private Servo armServo;
    private CRServo armCRServo;
    private DcMotor armMotor;

    private Servo gateServo;
    private CRServo gateCRServo;
    private DcMotor gateMotor;

    private DcMotor intakeMotor;
    private CRServo intakeServo;
    private DcMotor intake2Motor;
    private CRServo intake2Servo;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();
    private int shotsFired = 0;

    private enum AutoState { DRIVE_OFF_WALL, SPIN_UP_LAUNCHER, SHOOT, PARK, COMPLETE }
    private AutoState state = AutoState.DRIVE_OFF_WALL;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");

        armServo = hardwareMap.tryGet(Servo.class, "arm");
        armCRServo = hardwareMap.tryGet(CRServo.class, "arm");
        armMotor = hardwareMap.tryGet(DcMotor.class, "arm");

        gateServo = hardwareMap.tryGet(Servo.class, "gate");
        gateCRServo = hardwareMap.tryGet(CRServo.class, "gate");
        gateMotor = hardwareMap.tryGet(DcMotor.class, "gate");

        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intake");
        intakeServo = hardwareMap.tryGet(CRServo.class, "intake");
        intake2Motor = hardwareMap.tryGet(DcMotor.class, "intake2");
        intake2Servo = hardwareMap.tryGet(CRServo.class, "intake2");

        // Same directions as TeleOp
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setZeroPowerBehavior(BRAKE);

        if (intakeMotor != null) {
            intakeMotor.setDirection(DcMotor.Direction.FORWARD);
            intakeMotor.setZeroPowerBehavior(BRAKE);
        }
        if (intakeServo != null) {
            intakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
        }
        if (intake2Motor != null) {
            intake2Motor.setZeroPowerBehavior(BRAKE);
        }
        if (armMotor != null) {
            armMotor.setZeroPowerBehavior(BRAKE);
            armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // arm resting on ground at INIT
        }

        stopAll();
        // Hold the arm UP from INIT (servo goes limp and falls if nothing is sent until START)
        if (armServo != null) {
            armServo.setPosition(ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES);
        }
        if (armCRServo != null) {
            armCRServo.setPower(ARM_CR_HOLD_POWER);
        }
        if (armMotor != null) {
            armMotor.setTargetPosition(0);
            armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            armMotor.setPower(ARM_MOTOR_HOLD_POWER);
        }
        telemetry.addData("Status", "Initialized - No Camera Auto");
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Waiting for START");
        telemetry.addData("CODE VERSION", CODE_VERSION);
        telemetry.addData("Arm UP position", "%.2f", ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES);
        // Keep sending the arm's rest position during INIT so it never drops to the floor
        if (armServo != null) {
            armServo.setPosition(ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES);
            telemetry.addData("Arm INIT position", "%.2f", armServo.getPosition());
        } else if (armCRServo != null) {
            armCRServo.setPower(ARM_CR_HOLD_POWER);
        }
        telemetry.addData("Arm", (armServo != null || armCRServo != null || armMotor != null) ? "FOUND" : "not found");
        telemetry.addData("Gate", (gateServo != null || gateCRServo != null || gateMotor != null) ? "FOUND" : "not found");
        telemetry.addData("Intake", (intakeMotor != null || intakeServo != null) ? "FOUND" : "not found");
        telemetry.addData("Intake 2", (intake2Motor != null || intake2Servo != null) ? "FOUND" : "not found");
    }

    @Override
    public void start() {
        autoTimer.reset();
        shotsFired = 0;
        setGateOpen(false);   // gate to its rest position
        goToState(AutoState.DRIVE_OFF_WALL);
    }

    @Override
    public void loop() {
        if (autoTimer.seconds() > AUTO_SAFETY_STOP_SECONDS && state != AutoState.COMPLETE) {
            goToState(AutoState.COMPLETE);
        }

        holdArmUp(); // keep the arm lifted a little the whole auto (same as TeleOp)

        switch (state) {
            case DRIVE_OFF_WALL:
                if (stateTimer.seconds() < DRIVE_OFF_WALL_TIME) {
                    mecanumDrive(DRIVE_SPEED, 0, 0);
                } else {
                    mecanumDrive(0, 0, 0);
                    goToState(AutoState.SPIN_UP_LAUNCHER);
                }
                break;

            case SPIN_UP_LAUNCHER:
                launcher.setPower(LAUNCHER_SPEED);
                setGateOpen(false);
                if (stateTimer.seconds() >= SPIN_UP_TIME) {
                    goToState(AutoState.SHOOT);
                }
                break;

            case SHOOT: {
                launcher.setPower(LAUNCHER_SPEED);
                double cycle = FEED_PULSE_TIME + SHOT_RECOVERY_TIME;
                int completed = (int) (stateTimer.seconds() / cycle);
                double inCycle = stateTimer.seconds() % cycle;

                if (completed >= TOTAL_SHOTS) {
                    setGateOpen(false);
                    setIntakes(STOP_SPEED);
                    launcher.setPower(STOP_SPEED);
                    goToState(AutoState.PARK);
                } else if (inCycle < FEED_PULSE_TIME) {
                    setGateOpen(true);          // same as holding right trigger in TeleOp
                    setIntakes(FULL_SPEED);     // push the next ball toward the launcher
                } else {
                    setGateOpen(false);
                    setIntakes(STOP_SPEED);
                }
                shotsFired = Math.min(TOTAL_SHOTS, completed);
                break;
            }

            case PARK:
                if (stateTimer.seconds() < PARK_DRIVE_TIME) {
                    mecanumDrive(-DRIVE_SPEED, 0, 0);
                } else {
                    mecanumDrive(0, 0, 0);
                    goToState(AutoState.COMPLETE);
                }
                break;

            case COMPLETE:
            default:
                mecanumDrive(0, 0, 0);
                launcher.setPower(STOP_SPEED);
                setIntakes(STOP_SPEED);
                setGateOpen(false);
                break;
        }

        telemetry.addData("CODE VERSION", CODE_VERSION);
        telemetry.addData("Arm UP position", "%.2f", ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES);
        telemetry.addData("Auto State", state);
        telemetry.addData("Shots", "%d / %d", shotsFired, TOTAL_SHOTS);
        telemetry.addData("Time", "%.1f / 30.0 s", autoTimer.seconds());
    }

    @Override
    public void stop() {
        stopAll();
        // Send the arm back to its rest position on STOP
        if (armServo != null) armServo.setPosition(ARM_DEFAULT_DEGREE / ARM_SERVO_MAX_DEGREES);
        if (armMotor != null) armMotor.setPower(STOP_SPEED);
        if (armCRServo != null) armCRServo.setPower(STOP_SPEED);
    }

    // ---------------- HELPERS ----------------

    void holdArmUp() {
        if (armServo != null) {
            armServo.setPosition(ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES);
        } else if (armCRServo != null) {
            armCRServo.setPower(ARM_CR_HOLD_POWER);
        } else if (armMotor != null) {
            armMotor.setTargetPosition(ARM_MOTOR_LIFT_TICKS);
            armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            armMotor.setPower(ARM_MOTOR_HOLD_POWER);
        }
    }

    void setGateOpen(boolean open) {
        if (gateServo != null) {
            gateServo.setPosition(open ? GATE_OPEN_POSITION : GATE_DEFAULT_POSITION);
        } else if (gateCRServo != null) {
            gateCRServo.setPower(open ? -FULL_SPEED : STOP_SPEED);
        } else if (gateMotor != null) {
            gateMotor.setPower(open ? -FULL_SPEED : STOP_SPEED);
        }
    }

    void setIntakes(double power) {
        if (intakeMotor != null) intakeMotor.setPower(power);
        if (intakeServo != null) intakeServo.setPower(power);
        if (intake2Motor != null) intake2Motor.setPower(power);
        if (intake2Servo != null) intake2Servo.setPower(power);
    }

    void stopAll() {
        mecanumDrive(0, 0, 0);
        launcher.setPower(STOP_SPEED);
        setIntakes(STOP_SPEED);
        if (gateCRServo != null) gateCRServo.setPower(STOP_SPEED);
        if (gateMotor != null) gateMotor.setPower(STOP_SPEED);
    }

    void goToState(AutoState newState) {
        state = newState;
        stateTimer.reset();
    }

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
}
