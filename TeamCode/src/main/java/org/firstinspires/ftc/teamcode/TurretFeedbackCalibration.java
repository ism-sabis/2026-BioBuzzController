package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

/** Reads the Axon feedback voltage and permits low-power, manual turret movement only. */
@TeleOp(name = "Turret Feedback Calibration", group = "BioBuzz Calibration")
public final class TurretFeedbackCalibration extends OpMode {
    private static final String SERVO_NAME = "turretServo";
    private static final String FEEDBACK_NAME = "turretAngle";

    private static final double INITIAL_JOG_POWER = 0.10;
    private static final double MIN_JOG_POWER = 0.05;
    private static final double MAX_JOG_POWER = 0.20;
    private static final double JOG_POWER_STEP = 0.01;
    private static final int MAX_SAMPLES = 10;
    private static final double AXON_DRIVE_GEAR_TEETH = 50.0;
    private static final double TURRET_GEAR_TEETH = 128.0;
    private static final double TURRET_MIN_DEGREES = -210.0;
    private static final double TURRET_MAX_DEGREES = 180.0;

    private final double[] sampleAngles = new double[MAX_SAMPLES];
    private final double[] sampleVoltages = new double[MAX_SAMPLES];

    private CRServo turretServo;
    private AnalogInput turretAngle;
    private double jogPower = INITIAL_JOG_POWER;
    private double knownAngleDegrees;
    private double zeroVoltage = Double.NaN;
    private int sampleCount;
    private String lastAction = "No samples captured";
    private boolean previousUp;
    private boolean previousDown;
    private boolean previousLeft;
    private boolean previousRight;
    private boolean previousZero;
    private boolean previousCapture;
    private boolean previousClear;

    @Override
    public void init() {
        turretServo = hardwareMap.get(CRServo.class, SERVO_NAME);
        turretAngle = hardwareMap.get(AnalogInput.class, FEEDBACK_NAME);
        turretServo.setPower(0.0);
        telemetry.addLine("Calibration mode only; no automatic motion or travel limits are active.");
        telemetry.addLine("Confirm the turret and shooter are clear before starting.");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean coarseStep = gamepad1.y;
        if (gamepad1.dpad_up && !previousUp) {
            jogPower = clamp(jogPower + (coarseStep ? 0.05 : JOG_POWER_STEP),
                    MIN_JOG_POWER, MAX_JOG_POWER);
        }
        if (gamepad1.dpad_down && !previousDown) {
            jogPower = clamp(jogPower - (coarseStep ? 0.05 : JOG_POWER_STEP),
                    MIN_JOG_POWER, MAX_JOG_POWER);
        }
        if (gamepad1.dpad_right && !previousRight) {
            knownAngleDegrees = clamp(knownAngleDegrees + (coarseStep ? 10.0 : 1.0),
                    TURRET_MIN_DEGREES, TURRET_MAX_DEGREES);
        }
        if (gamepad1.dpad_left && !previousLeft) {
            knownAngleDegrees = clamp(knownAngleDegrees - (coarseStep ? 10.0 : 1.0),
                    TURRET_MIN_DEGREES, TURRET_MAX_DEGREES);
        }

        double command = gamepad1.right_bumper == gamepad1.left_bumper
                ? 0.0 : (gamepad1.right_bumper ? jogPower : -jogPower);
        double voltage = turretAngle.getVoltage();

        if (gamepad1.x && !previousZero && command == 0.0) {
            zeroVoltage = voltage;
            knownAngleDegrees = 0.0;
            sampleCount = 0;
            lastAction = "Zero reference set at current position; press A to save it";
        }
        if (gamepad1.a && !previousCapture) {
            if (command != 0.0) {
                lastAction = "Stop jogging before capturing a voltage sample";
            } else if (Double.isNaN(zeroVoltage)) {
                lastAction = "Press X while stopped to set the zero reference first";
            } else if (sampleCount >= MAX_SAMPLES) {
                lastAction = "Sample list full; press B to clear it";
            } else {
                sampleAngles[sampleCount] = knownAngleDegrees;
                sampleVoltages[sampleCount] = voltage;
                sampleCount++;
                lastAction = "Captured sample " + sampleCount;
            }
        }
        if (gamepad1.b && !previousClear) {
            sampleCount = 0;
            lastAction = "Sample list cleared";
        }

        turretServo.setPower(command);
        displayTelemetry(command, voltage);

        previousUp = gamepad1.dpad_up;
        previousDown = gamepad1.dpad_down;
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        previousZero = gamepad1.x;
        previousCapture = gamepad1.a;
        previousClear = gamepad1.b;
    }

    @Override
    public void stop() {
        if (turretServo != null) turretServo.setPower(0.0);
    }

    private void displayTelemetry(double command, double voltage) {
        double maxVoltage = turretAngle.getMaxVoltage();
        double servoTurnsPerTurretTurn = TURRET_GEAR_TEETH / AXON_DRIVE_GEAR_TEETH;
        double servoTurnsAcrossLimits = (TURRET_MAX_DEGREES - TURRET_MIN_DEGREES)
                / 360.0 * servoTurnsPerTurretTurn;

        telemetry.addLine("LB = negative jog, RB = positive jog; both/neither stops.");
        telemetry.addLine("D-pad up/down adjusts jog power; hold Y for coarse steps.");
        telemetry.addLine("D-pad left/right sets the known-angle label; X sets current position to 0.");
        telemetry.addLine("A captures voltage at that label; B clears saved samples.");
        telemetry.addData("Jog command", "%.2f (cap %.2f)", command, jogPower);
        telemetry.addData("Feedback", "%.4f V / %.2f V max", voltage, maxVoltage);
        if (Double.isNaN(zeroVoltage)) {
            telemetry.addData("Voltage from zero", "press X while stopped to set zero");
        } else {
            telemetry.addData("Voltage from zero", "%+.4f V", voltage - zeroVoltage);
        }
        telemetry.addData("Known angle label", "%.1f deg", knownAngleDegrees);
        telemetry.addData("Gear estimate", "%.2f Axon turns per turret turn",
                servoTurnsPerTurretTurn);
        telemetry.addData("Travel estimate", "%.2f Axon turns across %.0f to +%.0f deg",
                servoTurnsAcrossLimits, TURRET_MIN_DEGREES, TURRET_MAX_DEGREES);
        telemetry.addData("Last action", lastAction);
        for (int i = 0; i < sampleCount; i++) {
            double delta = Double.isNaN(zeroVoltage) ? Double.NaN
                    : sampleVoltages[i] - zeroVoltage;
            telemetry.addData("Sample " + (i + 1), "%.1f deg | %.4f V | delta %+.4f V",
                    sampleAngles[i], sampleVoltages[i], delta);
        }
        telemetry.update();
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
