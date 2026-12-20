package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

/*
 * StarterBotTeleopMecanumsNew - Mecanum Drive TeleOp for BIOBUZZ
 */
@TeleOp(name = "StarterBotTeleopMecanumsNew", group = "BIOBUZZ")
public class StarterBotTeleopMecanumsNew extends OpMode {
    final double FEED_TIME_SECONDS = 0.20;
    final double STOP_SPEED = 0.0;
    final double FULL_SPEED = 1.0;
    final double INTAKE_SPEED = 1.0;
    final double LAUNCHER_SPEED = 0.6; // Launcher speed set to 0.6 (60% power)

    final double POLLEN_TARGET_VELOCITY = 1125;
    final double NECTAR_TARGET_VELOCITY = 1250;
    final double VELOCITY_TUNE_STEP = 25;
    final double LAUNCHER_READY_TOLERANCE = 50;

    final double TELEOP_SECONDS = 120;
    final double FLOWER_UNLOCK_SECONDS_LEFT = 60;
    final double ENDGAME_SECONDS_LEFT = 20;

    // Hardware members
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;

    // Arm support (handles Servo, CRServo, or DcMotor named "arm")
    private Servo armServo = null;
    private CRServo armCRServo = null;
    private DcMotor armMotor = null;
    final String CODE_VERSION = "v21 gate REST 56 (~35deg) OPEN 0 DpadLeft, arm 115";
    // ---- ARM TUNING ----
    // Assumes the positional goBILDA servo's usable range is 300 degrees.
    final double ARM_SERVO_MAX_DEGREES = 300.0;
    // On this robot a BIGGER number moves the arm DOWN (toward the front floor).
    // 20 deg (servo 0.07) = play position (arm up). 180 deg (servo 0.60) = arm ON THE GROUND.
    final double ARM_DEFAULT_DEGREE = 20.0;   // Play position: INIT, START, STOP
    final double ARM_MIN_DEGREE = 20.0;       // Highest the arm goes (never past play position)
    final double ARM_UP_DEGREE = 20.0;        // D-pad UP -> back to play position
    final double ARM_DOWN_DEGREE = 115.0;     // D-pad DOWN -> down, above the ground (100 too high; 150 and 180 hit the ground). Smaller = stops higher
    double armTargetPosition = ARM_DEFAULT_DEGREE / ARM_SERVO_MAX_DEGREES;

    // Motor: positive ticks = arm UP. Encoder is zeroed at INIT (arm resting on the ground).
    final int ARM_MOTOR_LIFT_TICKS = 80;   // Rest position: lifted a little off the ground
    final int ARM_MOTOR_MIN_TICKS = 40;    // Never go below this (keeps the arm off the ground)
    final int ARM_MOTOR_STEP_TICKS = 5;    // How much DPad Right/Left moves the arm each loop
    final double ARM_MOTOR_HOLD_POWER = 0.6;
    int armMotorTarget = ARM_MOTOR_LIFT_TICKS;

    // CR servo: a small upward power when idle so gravity doesn't pull the arm down
    final double ARM_CR_HOLD_POWER = 0.15;

    // Gate support (handles Servo, CRServo, or DcMotor named "gate")
    private Servo gateServo = null;
    private CRServo gateCRServo = null;
    private DcMotor gateMotor = null;
    // Gate: SMALLER number = gate LOWER. Code 120 measured ~75 deg on the gate, code 0 = gate at 0 (open).
    // Rest = 56 (~35 deg on the gate). D-pad LEFT or right trigger = OPEN (0).
    // Tune: bigger rest number = gate sits higher.
    final double GATE_DEFAULT_DEGREE = 56.0;
    final double GATE_OPEN_DEGREE = 0.0;
    final double GATE_OPEN_POSITION = GATE_OPEN_DEGREE / 180.0;
    final double GATE_DEFAULT_POSITION = GATE_DEFAULT_DEGREE / 180.0;

    // Intake 2 support (handles both Motor OR Servo named "intake2")
    private CRServo intake2Servo = null;
    private DcMotor intake2Motor = null;

    // Primary intake support (handles both Motor OR Servo named "intake")
    private DcMotor intakeMotor = null;
    private CRServo intakeServo = null;

    ElapsedTime feederTimer = new ElapsedTime();
    ElapsedTime spinUpTimer = new ElapsedTime();
    ElapsedTime matchTimer = new ElapsedTime();
    ElapsedTime loopTimer = new ElapsedTime();

    int shotsFired = 0;
    boolean flowerAlertGiven = false;
    boolean endgameAlertGiven = false;
    private boolean isShooterOn = false; // Latching state: stays ON until B is pressed

    private enum GamePiece {
        POLLEN,
        NECTAR,
    }

    private GamePiece selectedPiece = GamePiece.POLLEN;
    double pollenTargetVelocity = POLLEN_TARGET_VELOCITY;
    double nectarTargetVelocity = NECTAR_TARGET_VELOCITY;

    private double leftFrontPower = 0;
    private double rightFrontPower = 0;
    private double leftBackPower = 0;
    private double rightBackPower = 0;
    private double intakePower = 0;
    private double intake2Power = 0;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing...");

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

        // Intake 2: try loading as CRServo OR DcMotor named "intake2"
        intake2Servo = hardwareMap.tryGet(CRServo.class, "intake2");
        intake2Motor = hardwareMap.tryGet(DcMotor.class, "intake2");

        // Primary intake: try loading as DcMotor OR CRServo named "intake"
        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intake");
        intakeServo = hardwareMap.tryGet(CRServo.class, "intake");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        launcher.setZeroPowerBehavior(BRAKE);

        if (intakeMotor != null) {
            intakeMotor.setDirection(DcMotor.Direction.FORWARD);
            intakeMotor.setZeroPowerBehavior(BRAKE);
        }
        if (intakeServo != null) {
            intakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        if (intake2Servo != null) {
            intake2Servo.setPower(STOP_SPEED);
        }
        if (intake2Motor != null) {
            intake2Motor.setZeroPowerBehavior(BRAKE);
            intake2Motor.setPower(STOP_SPEED);
        }

        // Hold the arm at default position from INIT
        if (armServo != null) {
            armTargetPosition = ARM_DEFAULT_DEGREE / ARM_SERVO_MAX_DEGREES;
            armServo.setPosition(armTargetPosition);   // default position right away at INIT
        }
        if (armCRServo != null) {
            armCRServo.setPower(ARM_CR_HOLD_POWER);
        }
        // Arm motor: brake + zero the encoder with the arm resting on the ground, then hold there
        if (armMotor != null) {
            armMotor.setZeroPowerBehavior(BRAKE);
            armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            armMotor.setTargetPosition(0);
            armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            armMotor.setPower(ARM_MOTOR_HOLD_POWER);
        }

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Initialized - waiting for START");
        telemetry.addData("CODE VERSION", CODE_VERSION);
        telemetry.addData("Arm settings", "UP=%.2f  DOWN=%.2f  (servo 0-1)", ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES, ARM_DOWN_DEGREE / ARM_SERVO_MAX_DEGREES);
        boolean primaryFound = (intakeMotor != null || intakeServo != null);
        boolean intake2Found = (intake2Motor != null || intake2Servo != null);
        boolean armFound = (armServo != null || armCRServo != null || armMotor != null);
        boolean gateFound = (gateServo != null || gateCRServo != null || gateMotor != null);
        telemetry.addData("Primary Intake (\"intake\")", primaryFound ? "FOUND" : "NOT FOUND (check config name)");
        telemetry.addData("Intake 2 (\"intake2\")", intake2Found ? "FOUND" : "NOT FOUND (check config name)");
        telemetry.addData("Arm (\"arm\")", armFound ? "FOUND" : "NOT FOUND (check config name)");
        telemetry.addData("Gate (\"gate\")", gateFound ? "FOUND" : "NOT FOUND (check config name)");
        telemetry.addData("Launcher Power Config", "%.2f", LAUNCHER_SPEED);

        // Keep the arm FULLY UP the whole time we're in INIT,
        // so it holds up and never drops to the floor before START
        if (armServo != null) {
            armTargetPosition = ARM_DEFAULT_DEGREE / ARM_SERVO_MAX_DEGREES;

            armServo.setPosition(armTargetPosition);
            telemetry.addData("Arm INIT position", "%.2f (should be %.2f)", armServo.getPosition(), armTargetPosition);
        } else if (armCRServo != null) {
            armCRServo.setPower(ARM_CR_HOLD_POWER);
            telemetry.addData("Arm INIT", "CR servo config - set port to \"Servo\" for position hold");
        }
    }

    @Override
    public void start() {
        matchTimer.reset();
        loopTimer.reset();
        // Set the arm at default position when match starts
        if (armServo != null) {
            armTargetPosition = ARM_DEFAULT_DEGREE / ARM_SERVO_MAX_DEGREES;
            armServo.setPosition(armTargetPosition);
        }
        if (armMotor != null) {
            armMotorTarget = ARM_MOTOR_LIFT_TICKS;
            armMotor.setTargetPosition(armMotorTarget);
            armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            armMotor.setPower(ARM_MOTOR_HOLD_POWER);
        }
    }

    @Override
    public void loop() {
        // Inverted drive: INTAKE is now the FRONT of the robot
        mecanumDrive(gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);

        runIntake();
        runShooter();
        runFeeder();
        runArm();
        runIntake2();

        if (gamepad1.dpadUpWasPressed()) {
            adjustTargetVelocity(VELOCITY_TUNE_STEP);
        } else if (gamepad1.dpadDownWasPressed()) {
            adjustTargetVelocity(-VELOCITY_TUNE_STEP);
        }

        matchTimeAlerts();
        addTelemetry();
    }

    @Override
    public void stop() {
        isShooterOn = false;
        mecanumDrive(0, 0, 0);
        launcher.setPower(STOP_SPEED);
        // Send the arm back to its rest position on STOP
        if (armServo != null) {
            armTargetPosition = ARM_DEFAULT_DEGREE / ARM_SERVO_MAX_DEGREES;
            armServo.setPosition(armTargetPosition);
        }
        if (armCRServo != null) {
            armCRServo.setPower(STOP_SPEED);
        }
        if (armMotor != null) {
            armMotor.setPower(STOP_SPEED);
        }
        if (gateCRServo != null) {
            gateCRServo.setPower(STOP_SPEED);
        }
        if (gateMotor != null) {
            gateMotor.setPower(STOP_SPEED);
        }
        if (intakeMotor != null) {
            intakeMotor.setPower(STOP_SPEED);
        }
        if (intakeServo != null) {
            intakeServo.setPower(STOP_SPEED);
        }
        if (intake2Motor != null) {
            intake2Motor.setPower(STOP_SPEED);
        }
        if (intake2Servo != null) {
            intake2Servo.setPower(STOP_SPEED);
        }
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        final double DEADBAND = 0.05;
        double fwd = forward;
        double str = strafe;
        double rot = rotate;
        if (Math.abs(fwd) < DEADBAND) fwd = 0.0;
        if (Math.abs(str) < DEADBAND) str = 0.0;
        if (Math.abs(rot) < DEADBAND) rot = 0.0;

        double denominator = Math.max(Math.abs(fwd) + Math.abs(str) + Math.abs(rot), 1);

        leftFrontPower = (fwd + str + rot) / denominator;
        rightFrontPower = (fwd - str - rot) / denominator;
        leftBackPower = (fwd - str + rot) / denominator;
        rightBackPower = (fwd + str - rot) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    void runIntake() {
        if (gamepad1.left_trigger > 0.1) {
            intakePower = gamepad1.left_trigger * INTAKE_SPEED;
        } else if (gamepad1.left_bumper) {
            intakePower = -INTAKE_SPEED;
        } else {
            intakePower = STOP_SPEED;
        }

        if (intakeMotor != null) {
            intakeMotor.setPower(intakePower);
        }
        if (intakeServo != null) {
            intakeServo.setPower(intakePower);
        }
    }

    void runShooter() {
        if (gamepad1.right_bumper || gamepad1.y) {
            isShooterOn = true;
        }
        if (gamepad1.b) {
            isShooterOn = false;
        }

        if (isShooterOn) {
            launcher.setPower(LAUNCHER_SPEED);
        } else {
            launcher.setPower(STOP_SPEED);
        }
    }

    void runFeeder() {
        boolean triggerPressed = (gamepad1.right_trigger > 0.1) || gamepad1.dpad_left; // D-pad Left or RT opens the gate
        if (triggerPressed) {
            shotsFired++;
        }

        if (gateServo != null) {
            gateServo.setPosition(triggerPressed ? GATE_OPEN_POSITION : GATE_DEFAULT_POSITION); // open = 0
        } else if (gateCRServo != null) {
            gateCRServo.setPower(triggerPressed ? -FULL_SPEED : STOP_SPEED); // Reversed direction (-180 / -power)
        } else if (gateMotor != null) {
            gateMotor.setPower(triggerPressed ? -FULL_SPEED : STOP_SPEED);
        }
    }

    void runArm() {
        if (armServo != null) {
            // D-pad UP: back up to the play position (20 degrees).
            // D-pad DOWN: down to ARM_DOWN_DEGREE (115), above the ground.
            // With neither pressed, hold the last commanded position.
            if (gamepad1.dpad_up) {
                armTargetPosition = ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES;
            } else if (gamepad1.dpad_down) {
                armTargetPosition = ARM_DOWN_DEGREE / ARM_SERVO_MAX_DEGREES;
            }

            // Clamp: never higher than the play position, never lower than ARM_DOWN_DEGREE (keeps it off the ground)
            double minPosition = ARM_MIN_DEGREE / ARM_SERVO_MAX_DEGREES;
            double maxPosition = ARM_DOWN_DEGREE / ARM_SERVO_MAX_DEGREES;
            armTargetPosition = Math.max(minPosition,
                    Math.min(maxPosition, armTargetPosition));

            armServo.setPosition(armTargetPosition);
        } else if (armCRServo != null) {
            // A CRServo cannot move to or hold an exact angle.
            if (gamepad1.dpad_up) {
                armCRServo.setPower(FULL_SPEED);
            } else if (gamepad1.dpad_down) {
                armCRServo.setPower(-FULL_SPEED);
            } else {
                armCRServo.setPower(ARM_CR_HOLD_POWER);
            }
        } else if (armMotor != null) {
            // Legacy motor fallback; this is not angle-based positioning.
            if (gamepad1.dpad_up) {
                armMotorTarget = ARM_MOTOR_LIFT_TICKS * 2;
            } else if (gamepad1.dpad_down) {
                armMotorTarget = ARM_MOTOR_MIN_TICKS;
            }
            armMotorTarget = Math.max(ARM_MOTOR_MIN_TICKS, armMotorTarget);
            armMotor.setTargetPosition(armMotorTarget);
            armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            armMotor.setPower(ARM_MOTOR_HOLD_POWER);
        }
    }

    void runIntake2() {
        if (gamepad1.x) {
            intake2Power = FULL_SPEED;                             // Forward
        } else if (gamepad1.a) {
            intake2Power = -FULL_SPEED;                            // Reverse
        } else {
            intake2Power = STOP_SPEED;
        }

        if (intake2Servo != null) {
            intake2Servo.setPower(intake2Power);
        }
        if (intake2Motor != null) {
            intake2Motor.setPower(intake2Power);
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

    double secondsLeft() {
        return Math.max(0, TELEOP_SECONDS - matchTimer.seconds());
    }

    void matchTimeAlerts() {
        if (!flowerAlertGiven && secondsLeft() <= FLOWER_UNLOCK_SECONDS_LEFT) {
            gamepad1.rumbleBlips(2);
            flowerAlertGiven = true;
        }
        if (!endgameAlertGiven && secondsLeft() <= ENDGAME_SECONDS_LEFT) {
            gamepad1.rumble(1000);
            endgameAlertGiven = true;
        }
    }

    void addTelemetry() {
        double secondsLeft = secondsLeft();

        telemetry.addLine("=== MATCH (approx.) ===");
        telemetry.addData("TELEOP Time Left", "%d:%02d", (int) secondsLeft / 60, (int) secondsLeft % 60);

        telemetry.addLine("=== LAUNCHER ===");
        telemetry.addData("Shooter Status", isShooterOn ? "RUNNING @ 0.60 (Press B to stop)" : "STOPPED");
        telemetry.addData("Launcher Power", "%.2f", launcher.getPower());
        String armStatus = "NOT CONFIGURED";
        if (armServo != null) {
            armStatus = String.format("%.2f (%.1f°)", armTargetPosition, armTargetPosition * ARM_SERVO_MAX_DEGREES);
        } else if (armCRServo != null) {
            armStatus = String.format("%.1f (CR)", armCRServo.getPower());
        } else if (armMotor != null) {
            armStatus = String.format("%d / %d ticks (Mot)", armMotor.getCurrentPosition(), armMotorTarget);
        }
        String gateStatus = "NOT CONFIGURED";
        if (gateServo != null) {
            gateStatus = "Servo (Rev)";
        } else if (gateCRServo != null) {
            gateStatus = String.format("%.1f (CR Rev)", gateCRServo.getPower());
        } else if (gateMotor != null) {
            gateStatus = String.format("%.1f (Mot Rev)", gateMotor.getPower());
        }
        telemetry.addData("Arm / Gate", "%s / %s", armStatus, gateStatus);

        telemetry.addLine("=== INTAKES ===");
        boolean primaryFound = (intakeMotor != null || intakeServo != null);
        boolean intake2Found = (intake2Motor != null || intake2Servo != null);
        telemetry.addData("Primary Intake (\"intake\")", primaryFound ? String.format("%.2f", intakePower) : "NOT CONFIGURED!");
        telemetry.addData("Intake 2 (\"intake2\")", intake2Found ? String.format("%.2f (X=Fwd, A=Rev)", intake2Power) : "NOT CONFIGURED!");

        telemetry.addData("CODE VERSION", CODE_VERSION);
        telemetry.addData("Arm settings", "UP=%.2f  DOWN=%.2f  (servo 0-1)", ARM_UP_DEGREE / ARM_SERVO_MAX_DEGREES, ARM_DOWN_DEGREE / ARM_SERVO_MAX_DEGREES);
        telemetry.addLine("=== CONTROLS ===");
        telemetry.addLine("LT=intake  LB=intake out  RB/Y=shooter (0.60 speed)  B=stop shooter  RT=feeder");
        telemetry.addLine("X=intake2 fwd  A=intake2 rev  DPad Up=Arm UP  DPad Down=Arm DOWN  DPad Left/RT=Gate OPEN");
        telemetry.addData("Loop Time", "%.0f ms", loopTimer.milliseconds());
        loopTimer.reset();
    }
}

