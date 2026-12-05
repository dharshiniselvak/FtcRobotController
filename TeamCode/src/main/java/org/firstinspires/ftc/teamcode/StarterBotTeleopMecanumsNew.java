package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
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
    private CRServo leftFeeder = null;
    private CRServo rightFeeder = null;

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
        leftFeeder = hardwareMap.get(CRServo.class, "left_feeder");
        rightFeeder = hardwareMap.get(CRServo.class, "right_feeder");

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

        leftFeeder.setPower(STOP_SPEED);
        rightFeeder.setPower(STOP_SPEED);
        if (intake2Servo != null) {
            intake2Servo.setPower(STOP_SPEED);
        }
        if (intake2Motor != null) {
            intake2Motor.setZeroPowerBehavior(BRAKE);
            intake2Motor.setPower(STOP_SPEED);
        }

        leftFeeder.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Initialized - waiting for START");
        boolean primaryFound = (intakeMotor != null || intakeServo != null);
        boolean intake2Found = (intake2Motor != null || intake2Servo != null);
        telemetry.addData("Primary Intake (\"intake\")", primaryFound ? "FOUND" : "NOT FOUND (check config name)");
        telemetry.addData("Intake 2 (\"intake2\")", intake2Found ? "FOUND" : "NOT FOUND (check config name)");
        telemetry.addData("Launcher Power Config", "%.2f", LAUNCHER_SPEED);
    }

    @Override
    public void start() {
        matchTimer.reset();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        runIntake();
        runShooter();
        runFeeder();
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
        leftFeeder.setPower(STOP_SPEED);
        rightFeeder.setPower(STOP_SPEED);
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
        if (Math.abs(forward) < DEADBAND) forward = 0.0;
        if (Math.abs(strafe) < DEADBAND) strafe = 0.0;
        if (Math.abs(rotate) < DEADBAND) rotate = 0.0;

        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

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
        if (gamepad1.right_trigger > 0.1) {
            leftFeeder.setPower(FULL_SPEED);
            rightFeeder.setPower(FULL_SPEED);
            shotsFired++;
        } else {
            leftFeeder.setPower(STOP_SPEED);
            rightFeeder.setPower(STOP_SPEED);
        }
    }

    void runIntake2() {
        if (gamepad1.x) {
            intake2Power = FULL_SPEED;                             // Forward
        } else if (gamepad1.a || gamepad1.dpad_left || gamepad1.dpad_down) {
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
        telemetry.addData("Feeders (L / R)", "%.1f / %.1f", leftFeeder.getPower(), rightFeeder.getPower());

        telemetry.addLine("=== INTAKES ===");
        boolean primaryFound = (intakeMotor != null || intakeServo != null);
        boolean intake2Found = (intake2Motor != null || intake2Servo != null);
        telemetry.addData("Primary Intake (\"intake\")", primaryFound ? String.format("%.2f", intakePower) : "NOT CONFIGURED!");
        telemetry.addData("Intake 2 (\"intake2\")", intake2Found ? String.format("%.2f (X=Fwd, A/DpadLeft=Rev)", intake2Power) : "NOT CONFIGURED!");

        telemetry.addLine("=== CONTROLS ===");
        telemetry.addLine("LT=intake  LB=intake out  RB/Y=shooter (0.60 speed)  B=stop shooter  RT=feeder");
        telemetry.addLine("X=intake2 fwd  A/DpadLeft=intake2 rev");
        telemetry.addData("Loop Time", "%.0f ms", loopTimer.milliseconds());
        loopTimer.reset();
    }
}
