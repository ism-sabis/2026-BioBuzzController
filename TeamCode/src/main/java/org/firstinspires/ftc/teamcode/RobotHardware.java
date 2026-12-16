package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Central hardware map and encoder reference setup for the BioBuzz robot. */
public final class RobotHardware {
    /** Motors whose encoder port is free for an odometry pod (they run without an encoder). */
    private static final List<String> POD_PORT_CHOICES = Arrays.asList(
            "frontLeft", "frontRight", "backLeft", "backRight", "intake", "intakeMain");

    /**
     * Static, so it survives from one OpMode to the next (for example autonomous to TeleOp)
     * and only goes back to false when the Robot Controller app restarts.
     */
    private static boolean mechanismsZeroed;

    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;
    /** Feeds the first three rows of the intake. */
    public final DcMotorEx intakeMain;
    /** Existing intake motor; feeds the last row. */
    public final DcMotorEx intake;
    public final CRServo turretServo;
    public final AnalogInput turretAngle;
    public final DcMotorEx backboardSlide;
    public final DcMotorEx shooterRight;
    public final DcMotorEx shooterLeft;
    public final Servo rampLeft;
    public final Servo rampRight;
    public final Servo launcherGate;
    public final Servo hood;
    public final DigitalChannel odometryLeft;
    public final DigitalChannel odometryRight;
    public final IMU imu;
    public final Limelight3A limelight;

    private final List<LynxModule> hubs;
    private final List<String> missing = new ArrayList<>();
    /** Null until RobotConfig names the motor port each pod is plugged into. */
    private final DcMotorEx forwardPod;
    private final DcMotorEx strafePod;
    private boolean zeroedThisInit;

    public RobotHardware(HardwareMap hardwareMap) {
        frontLeft = find(hardwareMap, DcMotorEx.class, "frontLeft");
        frontRight = find(hardwareMap, DcMotorEx.class, "frontRight");
        backLeft = find(hardwareMap, DcMotorEx.class, "backLeft");
        backRight = find(hardwareMap, DcMotorEx.class, "backRight");
        intakeMain = find(hardwareMap, DcMotorEx.class, "intakeMain");
        intake = find(hardwareMap, DcMotorEx.class, "intake");
        turretServo = find(hardwareMap, CRServo.class, "turretServo");
        turretAngle = find(hardwareMap, AnalogInput.class, "turretAngle");
        backboardSlide = RobotConfig.BACKBOARD_ENABLED
                ? find(hardwareMap, DcMotorEx.class, "backboardSlide") : null;
        shooterRight = find(hardwareMap, DcMotorEx.class, "shooterRight");
        shooterLeft = find(hardwareMap, DcMotorEx.class, "shooterLeft");
        rampLeft = RobotConfig.RAMP_ENABLED ? find(hardwareMap, Servo.class, "rampLeft") : null;
        rampRight = RobotConfig.RAMP_ENABLED ? find(hardwareMap, Servo.class, "rampRight") : null;
        launcherGate = find(hardwareMap, Servo.class, "launcherGate");
        hood = find(hardwareMap, Servo.class, "hood");
        odometryLeft = find(hardwareMap, DigitalChannel.class, "odometryLeft");
        odometryRight = find(hardwareMap, DigitalChannel.class, "odometryRight");
        imu = find(hardwareMap, IMU.class, "imu");
        // The camera is optional during bring-up; other mechanisms remain testable without it.
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (!missing.isEmpty()) {
            throw new IllegalStateException("Robot Configuration is missing (or has the wrong "
                    + "type for): " + missing + ". Names must match exactly.");
        }
        forwardPod = podPort(hardwareMap, RobotConfig.FORWARD_POD_MOTOR_NAME, "FORWARD");
        strafePod = podPort(hardwareMap, RobotConfig.STRAFE_POD_MOTOR_NAME, "STRAFE");
        hubs = hardwareMap.getAll(LynxModule.class);
    }

    private <T> T find(HardwareMap hardwareMap, Class<T> type, String name) {
        T device = hardwareMap.tryGet(type, name);
        if (device == null) missing.add(name);
        return device;
    }

    private static DcMotorEx podPort(HardwareMap hardwareMap, String motorName, String pod) {
        if (motorName == null || motorName.isEmpty()) return null;
        if (!POD_PORT_CHOICES.contains(motorName)) {
            throw new IllegalStateException("RobotConfig." + pod + "_POD_MOTOR_NAME is \""
                    + motorName + "\" but must be one of " + POD_PORT_CHOICES
                    + ": choose one of the listed drive/intake motor ports.");
        }
        return hardwareMap.get(DcMotorEx.class, motorName);
    }

    /**
     * Sets directions, run modes, and positional-servo targets. The slide encoder is zeroed the
     * first time this runs after the app starts. The analog turret angle is zeroed by Turret at
     * each OpMode init, as requested for this bring-up.
     */
    public void initialize() {
        // One bulk read per hub per loop instead of one hub call per encoder read.
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        // Motor Test showed BL was already correct; FL, FR and BR spun backward when
        // commanded to roll forward, so reverse those three mounting directions.
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        // The raised elevator moves downward under positive power with the default direction.
        // Reverse it so positive joystick input and encoder ticks mean upward extension.
        if (backboardSlide != null) backboardSlide.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotorEx motor : new DcMotorEx[] {frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intakeMain.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        if (backboardSlide != null) {
            zeroedThisInit = !mechanismsZeroed;
            if (zeroedThisInit) rezeroMechanisms();
            else backboardSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            backboardSlide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        turretServo.setDirection(DcMotorSimple.Direction.FORWARD);
        turretServo.setPower(0.0);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx motor : new DcMotorEx[] {shooterRight, shooterLeft}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // The flywheels coast when power is cut; braking wastes spin-up energy.
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (RobotConfig.LAUNCHER_CUSTOM_PIDF) {
            for (DcMotorEx motor : new DcMotorEx[] {shooterRight, shooterLeft}) {
                motor.setVelocityPIDFCoefficients(RobotConfig.LAUNCHER_P, RobotConfig.LAUNCHER_I,
                        RobotConfig.LAUNCHER_D, RobotConfig.LAUNCHER_F);
            }
        }

        stopAllMotors();
        // The left positional servo is mounted mirrored relative to the right.
        if (rampLeft != null && rampRight != null) {
            rampLeft.setDirection(Servo.Direction.REVERSE);
            rampLeft.setPosition(Ramp.clamp01(RobotConfig.RAMP_LEFT_STOW));
            rampRight.setPosition(Ramp.clamp01(RobotConfig.RAMP_RIGHT_STOW));
        }
        // Start open during INIT; each OpMode determines its active-start gate behavior.
        launcherGate.setPosition(Ramp.clamp01(RobotConfig.GATE_OPEN));
        RobotConfig.HOOD_POSITION = RobotConfig.clampHoodPosition(RobotConfig.HOOD_POSITION);
        hood.setPosition(RobotConfig.HOOD_POSITION);
        odometryLeft.setMode(DigitalChannel.Mode.INPUT);
        odometryRight.setMode(DigitalChannel.Mode.INPUT);

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
    }

    /** Makes the current slide position the new zero. The turret zero is managed by Turret. */
    public void rezeroMechanisms() {
        if (backboardSlide == null) return;
        resetEncoder(backboardSlide);
        mechanismsZeroed = true;
        zeroedThisInit = true;
        clearBulkCache();
    }

    /** True if the slide encoder was zeroed during this OpMode. */
    public boolean zeroedThisInit() {
        return zeroedThisInit;
    }

    /** Call once at the top of every loop so each encoder is read fresh exactly once. */
    public void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    public boolean hasOdometry() {
        return forwardPod != null && strafePod != null;
    }

    public int forwardPodTicks() {
        return forwardPod == null ? 0 : forwardPod.getCurrentPosition();
    }

    public int strafePodTicks() {
        return strafePod == null ? 0 : strafePod.getCurrentPosition();
    }

    /** Runs both intake stages at the same power during Gamepad 2 feeds and autonomous shots. */
    public void setIntakePower(double power) {
        intakeMain.setPower(power);
        intake.setPower(power);
    }

    /** Lets Gamepad 1 run each intake stage independently. */
    public void setIntakePowers(double mainPower, double lastRowPower) {
        intakeMain.setPower(mainPower);
        intake.setPower(lastRowPower);
    }

    public void stopAllMotors() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        setIntakePower(0.0);
        turretServo.setPower(0.0);
        if (backboardSlide != null) backboardSlide.setPower(0.0);
        shooterRight.setPower(0.0);
        shooterLeft.setPower(0.0);
    }

    private static void resetEncoder(DcMotorEx motor) {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}
