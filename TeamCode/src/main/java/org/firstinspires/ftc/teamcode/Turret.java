package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/** Turret: profiled Flower positions, direct Limelight tracking, and direct manual power. */
public final class Turret {
    private static final long VELOCITY_SAMPLE_INTERVAL_NANOS = 10_000_000L;

    private static final class AimTarget {
        final LLResultTypes.FiducialResult representativeTag;
        final LLResultTypes.FiducialResult firstMemoryTag;
        final LLResultTypes.FiducialResult secondMemoryTag;
        final int memoryKey;
        final double tx;
        final double area;
        final String description;

        AimTarget(LLResultTypes.FiducialResult representativeTag,
                LLResultTypes.FiducialResult firstMemoryTag,
                LLResultTypes.FiducialResult secondMemoryTag, int memoryKey, double tx,
                double area, String description) {
            this.representativeTag = representativeTag;
            this.firstMemoryTag = firstMemoryTag;
            this.secondMemoryTag = secondMemoryTag;
            this.memoryKey = memoryKey;
            this.tx = tx;
            this.area = area;
            this.description = description;
        }
    }

    private final RobotHardware robot;
    private double targetDegrees;
    private boolean tagVisible;
    private int lastTagId = -1;
    private double lastRawTx;
    private double lastTx;
    private double lastTargetArea;
    private String lastTargetDescription = "no tag selected";
    private boolean txFilterInitialized;
    private int txFilterTargetKey = Integer.MIN_VALUE;
    private final double[] centerPairTxDelta = new double[4];
    private final long[] centerPairLastSeenNanos = new long[4];
    private final boolean[] centerPairGeometryValid = new boolean[4];
    private String limelightStatus = "not checked yet";
    private double lastPowerRequest;
    private boolean feedbackInitialized;
    private boolean feedbackValid;
    private double previousFeedbackPhase;
    private double accumulatedAxonTurns;
    private double zeroAbsoluteTurretDegrees;
    private double currentTurretDegrees;
    private double feedbackVoltage;
    private double measuredVelocityDegreesPerSecond;
    private double velocitySampleAngle;
    private long velocitySampleNanos;
    /** True after an automatic move pushed without moving long enough to be treated as stalled. */
    private boolean stalled;
    private double stalledTargetDegrees;
    private double stalledErrorDegrees;
    private long stallStartNanos = -1L;
    private boolean profileInitialized;
    private double profilePositionDegrees;
    private double profileVelocityDegreesPerSecond;
    private long lastProfileUpdateNanos;
    private boolean manualPowerActive;
    private boolean limelightPowerActive;
    private boolean fieldPredictionActive;
    private double fieldTargetX;
    private double fieldTargetY;
    private long fieldTargetObservedNanos;
    private int fieldTargetId = -1;
    private int fieldTargetMemoryKey = Integer.MIN_VALUE;
    private boolean fieldTargetValid;
    private boolean headingTargetValid;
    private double seenHeadingRadians;
    private double seenTurretDegrees;
    private long headingTargetObservedNanos;
    private int activeTagMin = Integer.MIN_VALUE;
    private int activeTagMax = Integer.MIN_VALUE;

    public Turret(RobotHardware robot) {
        this.robot = robot;
        refreshFeedback();
        zeroAtCurrentPosition();
        setHoldTarget(degrees());
    }

    private void setHoldTarget(double angleDegrees) {
        targetDegrees = TurretMath.holdTarget(angleDegrees, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
    }

    public double degrees() {
        refreshFeedback();
        return currentTurretDegrees;
    }

    /** Analog-feedback velocity in turret-output degrees per second. */
    public double measuredVelocityDegreesPerSecond() {
        refreshFeedback();
        return measuredVelocityDegreesPerSecond;
    }

    /** Re-zeroes the current physical position and restarts the relative multi-turn tracker. */
    public void zeroAtCurrentPosition() {
        refreshFeedback();
        zeroAbsoluteTurretDegrees = absoluteTurretDegrees();
        currentTurretDegrees = 0.0;
        measuredVelocityDegreesPerSecond = 0.0;
        velocitySampleAngle = 0.0;
        velocitySampleNanos = System.nanoTime();
        targetDegrees = 0.0;
        profilePositionDegrees = 0.0;
        profileVelocityDegreesPerSecond = 0.0;
        profileInitialized = false;
    }

    public double feedbackVoltage() {
        refreshFeedback();
        return feedbackVoltage;
    }

    public double axonTurnsSinceZero() {
        refreshFeedback();
        return (currentTurretDegrees / 360.0)
                * RobotConfig.TURRET_AXON_TURNS_PER_TURRET_TURN;
    }

    public boolean feedbackValid() {
        refreshFeedback();
        return feedbackValid;
    }

    private double absoluteTurretDegrees() {
        return accumulatedAxonTurns * 360.0
                / RobotConfig.TURRET_AXON_TURNS_PER_TURRET_TURN;
    }

    /** Unwraps one-turn analog feedback into relative multi-turn Axon rotation. */
    private void refreshFeedback() {
        double voltsPerRevolution = RobotConfig.TURRET_FEEDBACK_VOLTS_PER_AXON_REVOLUTION;
        feedbackVoltage = robot.turretAngle.getVoltage();
        if (!Double.isFinite(feedbackVoltage) || !Double.isFinite(voltsPerRevolution)
                || voltsPerRevolution <= 0.0) {
            feedbackValid = false;
            robot.turretServo.setPower(0.0);
            return;
        }

        double phase = feedbackVoltage / voltsPerRevolution;
        phase -= Math.floor(phase);
        long now = System.nanoTime();
        if (!feedbackInitialized) {
            feedbackInitialized = true;
            feedbackValid = true;
            previousFeedbackPhase = phase;
            velocitySampleAngle = 0.0;
            velocitySampleNanos = now;
            currentTurretDegrees = 0.0;
            return;
        }

        double turnDelta = phase - previousFeedbackPhase;
        turnDelta -= Math.rint(turnDelta);
        accumulatedAxonTurns += turnDelta * RobotConfig.TURRET_FEEDBACK_DIRECTION;
        previousFeedbackPhase = phase;
        currentTurretDegrees = absoluteTurretDegrees() - zeroAbsoluteTurretDegrees;

        long velocityElapsed = now - velocitySampleNanos;
        if (velocityElapsed >= VELOCITY_SAMPLE_INTERVAL_NANOS) {
            measuredVelocityDegreesPerSecond = (currentTurretDegrees - velocitySampleAngle)
                    * 1.0e9 / velocityElapsed;
            velocitySampleAngle = currentTurretDegrees;
            velocitySampleNanos = now;
        }
    }

    public double target() {
        return targetDegrees;
    }

    public void setTarget(double degrees) {
        limelightPowerActive = false;
        fieldPredictionActive = false;
        targetDegrees = TurretMath.boundTarget(degrees, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
    }

    /** True if the chosen tag was in the latest camera frame. */
    public boolean tagVisible() {
        return tagVisible;
    }

    public int lastTagId() {
        return lastTagId;
    }

    public double lastTx() {
        return lastTx;
    }

    public double lastRawTx() {
        return lastRawTx;
    }

    public double lastTargetArea() {
        return lastTargetArea;
    }

    public String lastTargetDescription() {
        return lastTargetDescription;
    }

    /** Latest frame/filter diagnosis for Driver Station telemetry. */
    public String limelightStatus() {
        return limelightStatus;
    }

    /** Last normalized power sent to the turret motor, for tuning telemetry. */
    public double lastPowerRequest() {
        return lastPowerRequest;
    }

    /** True while automatic holding is switched off because the turret stopped moving under power. */
    public boolean stalled() {
        return stalled;
    }

    public boolean limelightPowerActive() {
        return limelightPowerActive;
    }

    public double profilePositionDegrees() {
        return profilePositionDegrees;
    }

    public double profileVelocityDegreesPerSecond() {
        return profileVelocityDegreesPerSecond;
    }

    /**
     * Drives the turret toward the goal tag using proportional CR-servo power from horizontal
     * camera error. A stale or missing target releases vision power and holds the current angle.
     *
     * @param minTagId lowest AprilTag ID to aim at (inclusive)
     * @param maxTagId highest AprilTag ID to aim at (inclusive)
     */
    public void trackTag(int minTagId, int maxTagId) {
        trackTag(minTagId, maxTagId, null, false);
    }

    /**
     * Tracks live Limelight error, and when enabled predicts the same target's turret angle from
     * drive encoder/IMU pose after the camera loses it.
     */
    public void trackTag(int minTagId, int maxTagId, FieldPoseEstimator fieldPose,
            boolean fieldAimEnabled) {
        updateTagTracking(minTagId, maxTagId, fieldPose, fieldAimEnabled, true);
    }

    /** Reads and filters Limelight targets for chassis aiming without commanding the turret. */
    public void observeTagForChassis(int minTagId, int maxTagId) {
        updateTagTracking(minTagId, maxTagId, null, false, false);
    }

    private void updateTagTracking(int minTagId, int maxTagId, FieldPoseEstimator fieldPose,
            boolean fieldAimEnabled, boolean commandTurret) {
        if (minTagId != activeTagMin || maxTagId != activeTagMax) {
            fieldTargetValid = false;
            headingTargetValid = false;
            fieldTargetId = -1;
            fieldTargetMemoryKey = Integer.MIN_VALUE;
            activeTagMin = minTagId;
            activeTagMax = maxTagId;
        }
        tagVisible = false;
        if (!commandTurret) {
            limelightPowerActive = false;
            fieldPredictionActive = false;
            manualPowerActive = false;
        }
        if (robot.limelight == null) {
            handleMissingTag("Limelight not mapped", fieldPose, fieldAimEnabled,
                    commandTurret);
            return;
        }
        LLResult result = robot.limelight.getLatestResult();
        if (result == null) {
            handleMissingTag("no camera result", fieldPose, fieldAimEnabled, commandTurret);
            return;
        }
        if (!result.isValid()) {
            handleMissingTag("camera result invalid", fieldPose, fieldAimEnabled,
                    commandTurret);
            return;
        }
        double stalenessMs = result.getStaleness();
        if (stalenessMs > RobotConfig.LIMELIGHT_MAX_STALENESS_MS) {
            handleMissingTag("frame stale: " + (int) stalenessMs + " ms", fieldPose,
                    fieldAimEnabled, commandTurret);
            return;
        }

        List<LLResultTypes.FiducialResult> detections = result.getFiducialResults();
        if (detections == null || detections.isEmpty()) {
            handleMissingTag("valid frame; no fiducials detected", fieldPose, fieldAimEnabled,
                    commandTurret);
            return;
        }

        StringBuilder detectedIds = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : detections) {
            int id = tag.getFiducialId();
            if (detectedIds.length() > 0) detectedIds.append(',');
            detectedIds.append(id);
        }
        AimTarget target = selectAimTarget(detections, minTagId, maxTagId);
        if (target == null) {
            handleMissingTag("saw IDs [" + detectedIds + "] outside active range "
                    + minTagId + "-" + maxTagId, fieldPose, fieldAimEnabled, commandTurret);
            return;
        }
        if (fieldAimEnabled && fieldPose != null) {
            if (fieldTargetValid && fieldTargetMemoryKey != target.memoryKey) {
                fieldTargetValid = false;
            }
            if (!rememberFieldTarget(target.firstMemoryTag, target.secondMemoryTag,
                    target.memoryKey, fieldPose)) {
                fieldTargetValid = false;
            }
            double heading = fieldPose.headingRadians();
            double turretAngle = degrees();
            headingTargetValid = Double.isFinite(heading) && Double.isFinite(turretAngle);
            if (headingTargetValid) {
                seenHeadingRadians = heading;
                seenTurretDegrees = turretAngle;
                headingTargetObservedNanos = System.nanoTime();
            }
        }
        tagVisible = true;
        lastTagId = target.representativeTag.getFiducialId();
        lastTargetArea = target.area;
        lastRawTx = target.tx;
        if (!txFilterInitialized || target.memoryKey != txFilterTargetKey) {
            lastTx = lastRawTx;
            txFilterTargetKey = target.memoryKey;
            txFilterInitialized = true;
        } else {
            double configuredAlpha = target.memoryKey < 0
                    ? RobotConfig.LIMELIGHT_CENTER_TX_FILTER_ALPHA
                    : RobotConfig.LIMELIGHT_TX_FILTER_ALPHA;
            double alpha = clamp(configuredAlpha, 0.01, 1.0);
            lastTx += alpha * (lastRawTx - lastTx);
        }
        lastTargetDescription = target.description;
        limelightStatus = "saw IDs [" + detectedIds + "]; " + lastTargetDescription
                + String.format(" ta=%.6f tx=%.1f filtered (raw %.1f)", lastTargetArea,
                        lastTx, lastRawTx);
        if (!commandTurret) {
            limelightPowerActive = false;
            fieldPredictionActive = false;
            return;
        }
        manualPowerActive = false;
        fieldPredictionActive = false;
        limelightPowerActive = true;
        clearStall();
        profileInitialized = false;

        double deadband = Math.max(0.0, RobotConfig.LIMELIGHT_DIRECT_DEADBAND_DEGREES);
        double maxPower = clamp(RobotConfig.LIMELIGHT_DIRECT_MAX_POWER, 0.0, 1.0);
        double requestedPower = lastTx * RobotConfig.LIMELIGHT_DIRECT_POWER_PER_DEGREE;
        double power = 0.0;
        if (Math.abs(lastTx) > deadband) {
            double minPower = Math.min(maxPower,
                    clamp(RobotConfig.LIMELIGHT_DIRECT_MIN_POWER, 0.0, 1.0));
            double magnitude = Math.max(Math.abs(requestedPower), minPower);
            power = Math.copySign(Math.min(magnitude, maxPower), requestedPower);
        }
        applyPowerRequest(TurretMath.limitPower(power, degrees(),
                RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES));
    }

    /** Prefers the inner tags and estimates the same pair midpoint when one tag drops out. */
    private AimTarget selectAimTarget(List<LLResultTypes.FiducialResult> detections,
            int minTagId, int maxTagId) {
        LLResultTypes.FiducialResult bestFallback = null;
        for (LLResultTypes.FiducialResult tag : detections) {
            int id = tag.getFiducialId();
            if (id < minTagId || id > maxTagId) continue;
            if (bestFallback == null || tag.getTargetArea() > bestFallback.getTargetArea()) {
                bestFallback = tag;
            }
        }

        int[][] hiveRanges = hiveTagRanges();
        AimTarget bestCenterTarget = null;
        double bestCenterArea = -1.0;
        for (int rangeIndex = 0; rangeIndex < hiveRanges.length; rangeIndex++) {
            int[] range = hiveRanges[rangeIndex];
            if (range[1] < minTagId || range[0] > maxTagId) continue;
            int firstCenterId = range[0] + 1;
            int secondCenterId = range[1] - 1;
            LLResultTypes.FiducialResult firstCenter = null;
            LLResultTypes.FiducialResult secondCenter = null;
            for (LLResultTypes.FiducialResult tag : detections) {
                int id = tag.getFiducialId();
                if (id < minTagId || id > maxTagId) continue;
                if (id == firstCenterId) firstCenter = tag;
                if (id == secondCenterId) secondCenter = tag;
            }
            if (firstCenter == null && secondCenter == null) continue;

            LLResultTypes.FiducialResult representative;
            if (firstCenter == null) {
                representative = secondCenter;
            } else if (secondCenter == null || firstCenter.getTargetArea()
                    >= secondCenter.getTargetArea()) {
                representative = firstCenter;
            } else {
                representative = secondCenter;
            }
            boolean bothCenterTagsVisible = firstCenter != null && secondCenter != null;
            double candidateArea = bothCenterTagsVisible
                    ? (firstCenter.getTargetArea() + secondCenter.getTargetArea()) * 0.5
                    : representative.getTargetArea();
            if (candidateArea <= bestCenterArea) continue;

            long nowNanos = System.nanoTime();
            double targetTx;
            boolean estimatedPairMidpoint = false;
            if (bothCenterTagsVisible) {
                double observedDelta = secondCenter.getTargetXDegrees()
                        - firstCenter.getTargetXDegrees();
                if (centerPairGeometryValid[rangeIndex]) {
                    centerPairTxDelta[rangeIndex] += 0.25
                            * (observedDelta - centerPairTxDelta[rangeIndex]);
                } else {
                    centerPairTxDelta[rangeIndex] = observedDelta;
                    centerPairGeometryValid[rangeIndex] = true;
                }
                centerPairLastSeenNanos[rangeIndex] = nowNanos;
                targetTx = (firstCenter.getTargetXDegrees()
                        + secondCenter.getTargetXDegrees()) * 0.5;
            } else {
                targetTx = representative.getTargetXDegrees();
                long pairMemoryNanos = (long) (Math.max(0.0,
                        RobotConfig.LIMELIGHT_CENTER_PAIR_MEMORY_SECONDS) * 1.0e9);
                boolean recentPairGeometry = centerPairGeometryValid[rangeIndex]
                        && nowNanos - centerPairLastSeenNanos[rangeIndex] <= pairMemoryNanos;
                if (recentPairGeometry) {
                    if (firstCenter != null) {
                        targetTx += centerPairTxDelta[rangeIndex] * 0.5;
                    } else {
                        targetTx -= centerPairTxDelta[rangeIndex] * 0.5;
                    }
                    estimatedPairMidpoint = true;
                }
            }
            String description = bothCenterTagsVisible
                    ? "center pair " + firstCenterId + "+" + secondCenterId
                    : "center tag " + representative.getFiducialId()
                            + (estimatedPairMidpoint ? " (pair midpoint estimated)" : "");
            bestCenterTarget = new AimTarget(representative, representative,
                    bothCenterTagsVisible ? (representative == firstCenter
                            ? secondCenter : firstCenter) : null,
                    -range[0], targetTx, candidateArea, description);
            bestCenterArea = candidateArea;
        }
        if (bestCenterTarget != null) return bestCenterTarget;
        if (bestFallback == null) return null;
        return new AimTarget(bestFallback, bestFallback, null,
                hiveMemoryKeyForId(bestFallback.getFiducialId()),
                bestFallback.getTargetXDegrees(), bestFallback.getTargetArea(),
                "fallback tag " + bestFallback.getFiducialId());
    }

    private static int hiveMemoryKeyForId(int tagId) {
        for (int[] range : hiveTagRanges()) {
            if (tagId >= range[0] && tagId <= range[1]) return -range[0];
        }
        return tagId;
    }

    private static int[][] hiveTagRanges() {
        return new int[][] {
                {RobotConfig.RED_SCORING_TAG_MIN_ID, RobotConfig.RED_SCORING_TAG_MAX_ID},
                {RobotConfig.RED_AUDIENCE_TAG_MIN_ID, RobotConfig.RED_AUDIENCE_TAG_MAX_ID},
                {RobotConfig.BLUE_AUDIENCE_TAG_MIN_ID, RobotConfig.BLUE_AUDIENCE_TAG_MAX_ID},
                {RobotConfig.BLUE_SCORING_TAG_MIN_ID, RobotConfig.BLUE_SCORING_TAG_MAX_ID}
        };
    }

    private void handleMissingTag(String reason, FieldPoseEstimator fieldPose,
            boolean fieldAimEnabled, boolean commandTurret) {
        if (!commandTurret) {
            limelightStatus = reason + "; no chassis correction without a visible tag";
            return;
        }
        double maxDropoutSeconds = Math.max(0.0, RobotConfig.FIELD_AIM_MAX_DROPOUT_SECONDS);
        boolean targetRecent = fieldTargetValid && (maxDropoutSeconds == 0.0
                || (System.nanoTime() - fieldTargetObservedNanos)
                <= maxDropoutSeconds * 1.0e9);
        if (fieldAimEnabled && fieldPose != null && targetRecent) {
            double predictedTarget = targetAngleToRememberedFieldPoint(fieldPose);
            if (Double.isFinite(predictedTarget)) {
                manualPowerActive = false;
                if (limelightPowerActive) profileInitialized = false;
                limelightPowerActive = false;
                fieldPredictionActive = true;
                targetDegrees = TurretMath.nearestBearingTarget(predictedTarget, degrees(),
                        RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES);
                lastPowerRequest = 0.0;
                limelightStatus = reason + "; predicting tag " + fieldTargetId + " from pose";
                return;
            }
        }
        boolean headingRecent = headingTargetValid && (maxDropoutSeconds == 0.0
                || (System.nanoTime() - headingTargetObservedNanos)
                <= maxDropoutSeconds * 1.0e9);
        if (fieldAimEnabled && fieldPose != null && headingRecent) {
            double headingDelta = fieldPose.headingRadians() - seenHeadingRadians;
            if (Double.isFinite(headingDelta)) {
                double bearing = seenTurretDegrees - Math.toDegrees(
                        Math.atan2(Math.sin(headingDelta), Math.cos(headingDelta)));
                manualPowerActive = false;
                if (limelightPowerActive) profileInitialized = false;
                limelightPowerActive = false;
                fieldPredictionActive = true;
                targetDegrees = TurretMath.nearestBearingTarget(bearing, degrees(),
                        RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES);
                lastPowerRequest = 0.0;
                limelightStatus = reason + "; predicting from heading only";
                return;
            }
        }
        if (fieldTargetValid && !targetRecent) {
            fieldTargetValid = false;
            fieldTargetId = -1;
            fieldTargetMemoryKey = Integer.MIN_VALUE;
            reason += "; pose prediction expired";
        }
        limelightStatus = reason + "; holding current angle";
        releaseLimelightPower();
    }

    /** Converts camera-relative tag position into the start-pose field frame. */
    private boolean rememberFieldTarget(LLResultTypes.FiducialResult firstTag,
            LLResultTypes.FiducialResult secondTag, int memoryKey, FieldPoseEstimator fieldPose) {
        Pose3D targetPose = firstTag.getTargetPoseCameraSpace();
        if (targetPose == null) return false;
        Position cameraTarget = targetPose.getPosition().toUnit(DistanceUnit.INCH);
        double targetCameraX = cameraTarget.x;
        double targetCameraY = cameraTarget.y;
        double targetCameraZ = cameraTarget.z;
        if (secondTag != null) {
            Pose3D secondPose = secondTag.getTargetPoseCameraSpace();
            if (secondPose != null) {
                Position secondTarget = secondPose.getPosition().toUnit(DistanceUnit.INCH);
                targetCameraX = (targetCameraX + secondTarget.x) * 0.5;
                targetCameraY = (targetCameraY + secondTarget.y) * 0.5;
                targetCameraZ = (targetCameraZ + secondTarget.z) * 0.5;
            }
        }
        // Limelight camera coordinates use +X right, +Y down, and +Z forward. Pitching the
        // optical axis up rotates some of camera-space +Y into robot-forward in the ground plane.
        double pitch = Math.toRadians(RobotConfig.LIMELIGHT_CAMERA_PITCH_UP_DEGREES);
        double targetRight = targetCameraX;
        double targetForward = targetCameraZ * Math.cos(pitch) + targetCameraY * Math.sin(pitch);
        double cameraRange = Math.sqrt(targetCameraX * targetCameraX
                + targetCameraY * targetCameraY + targetCameraZ * targetCameraZ);
        if (!Double.isFinite(cameraRange) || targetForward <= 0.0
                || cameraRange < RobotConfig.LIMELIGHT_FIELD_TARGET_MIN_RANGE_INCHES
                || cameraRange > RobotConfig.LIMELIGHT_FIELD_TARGET_MAX_RANGE_INCHES) {
            return false;
        }

        // Turret-angle positive is clockwise; IMU-positive and camera yaw are counterclockwise.
        double turretHeading = fieldPose.headingRadians() - Math.toRadians(degrees());
        double cameraHeading = turretHeading
                + Math.toRadians(RobotConfig.LIMELIGHT_CAMERA_YAW_OFFSET_DEGREES);
        double turretCos = Math.cos(turretHeading);
        double turretSin = Math.sin(turretHeading);
        double cameraX = fieldPose.xForward()
                + RobotConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_INCHES * turretCos
                + RobotConfig.LIMELIGHT_CAMERA_RIGHT_OFFSET_INCHES * turretSin;
        double cameraY = fieldPose.yRight()
                - RobotConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_INCHES * turretSin
                + RobotConfig.LIMELIGHT_CAMERA_RIGHT_OFFSET_INCHES * turretCos;
        double observedX = cameraX + targetForward * Math.cos(cameraHeading)
                + targetRight * Math.sin(cameraHeading);
        double observedY = cameraY - targetForward * Math.sin(cameraHeading)
                + targetRight * Math.cos(cameraHeading);

        if (fieldTargetValid && fieldTargetMemoryKey == memoryKey) {
            // Damp pose noise for one sticker while letting the target move as its HIVE cell tips.
            fieldTargetX += (observedX - fieldTargetX) * 0.30;
            fieldTargetY += (observedY - fieldTargetY) * 0.30;
        } else {
            fieldTargetX = observedX;
            fieldTargetY = observedY;
        }
        fieldTargetId = firstTag.getFiducialId();
        fieldTargetMemoryKey = memoryKey;
        fieldTargetValid = Double.isFinite(fieldTargetX) && Double.isFinite(fieldTargetY);
        fieldTargetObservedNanos = System.nanoTime();
        return fieldTargetValid;
    }

    /** Calculates the turret-relative bearing to the last field target using the current pose. */
    private double targetAngleToRememberedFieldPoint(FieldPoseEstimator fieldPose) {
        double dx = fieldTargetX - fieldPose.xForward();
        double dy = fieldTargetY - fieldPose.yRight();
        double heading = fieldPose.headingRadians();
        double forward = dx * Math.cos(heading) - dy * Math.sin(heading);
        double right = dx * Math.sin(heading) + dy * Math.cos(heading);
        if (!Double.isFinite(forward) || !Double.isFinite(right)
                || Math.hypot(forward, right) < 0.5) {
            return Double.NaN;
        }
        return Math.toDegrees(Math.atan2(right, forward))
                + RobotConfig.LIMELIGHT_CAMERA_YAW_OFFSET_DEGREES;
    }

    private void releaseLimelightPower() {
        if (!limelightPowerActive && !fieldPredictionActive) return;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        double current = degrees();
        setHoldTarget(current);
        profilePositionDegrees = current;
        profileVelocityDegreesPerSecond = 0.0;
        profileInitialized = false;
        applyPowerRequest(0.0);
    }

    /** Applies joystick power to the CR servo while enforcing analog-feedback soft limits. */
    public void manualPower(double stick) {
        clearStall();
        manualPowerActive = true;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        profileInitialized = false;
        double current = degrees();
        setHoldTarget(current);
        double powerCap = clamp(RobotConfig.TURRET_MANUAL_MAX_POWER, 0.0, 1.0);
        double power = clamp(stick, -1.0, 1.0) * powerCap;
        applyPowerRequest(TurretMath.limitPower(power, current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES));
    }

    /** Ends direct control and rebases the automatic hold target to the released position. */
    public void releaseManualPower() {
        if (!manualPowerActive) return;
        manualPowerActive = false;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        double current = degrees();
        setHoldTarget(current);
        profilePositionDegrees = current;
        profileVelocityDegreesPerSecond = 0.0;
        profileInitialized = false;
        applyPowerRequest(0.0);
    }

    /** Drives every automatic target move with the acceleration-limited profile. */
    public void update() {
        if (manualPowerActive || limelightPowerActive) return;
        updateProfiled();
    }

    /**
     * Automatic motion: accelerate, cruise when distance permits, then brake using the remaining
     * stopping distance. Separate acceleration and braking rates let the turret build speed quickly
     * while starting to slow earlier for a precise stop. Position feedback follows the profile.
     */
    public void updateProfiled() {
        double current = degrees();
        long now = System.nanoTime();
        if (!profileInitialized) {
            profilePositionDegrees = current;
            profileVelocityDegreesPerSecond = 0.0;
            lastProfileUpdateNanos = now;
            profileInitialized = true;
        }

        double dt = (now - lastProfileUpdateNanos) / 1.0e9;
        lastProfileUpdateNanos = now;
        dt = Math.max(0.001, Math.min(0.05, dt));

        double maxVelocity = Math.max(1.0, Math.abs(
                RobotConfig.TURRET_PROFILE_MAX_VELOCITY_DEG_PER_SEC));
        double acceleration = Math.max(1.0, Math.abs(
                RobotConfig.TURRET_PROFILE_ACCEL_DEG_PER_SEC_SQ));
        double brakingAcceleration = Math.max(1.0, Math.abs(
                RobotConfig.TURRET_PROFILE_BRAKE_ACCEL_DEG_PER_SEC_SQ));
        double distanceRemaining = targetDegrees - profilePositionDegrees;
        double desiredVelocity = 0.0;
        if (Math.abs(distanceRemaining) > 0.01) {
            double stoppingVelocity = Math.sqrt(
                    2.0 * brakingAcceleration * Math.abs(distanceRemaining));
            desiredVelocity = Math.copySign(Math.min(maxVelocity, stoppingVelocity),
                    distanceRemaining);
        }

        double previousVelocity = profileVelocityDegreesPerSecond;
        boolean reversing = previousVelocity * desiredVelocity < 0.0;
        boolean slowing = Math.abs(desiredVelocity) < Math.abs(previousVelocity);
        double rateLimit = slowing || reversing ? brakingAcceleration : acceleration;
        profileVelocityDegreesPerSecond = moveToward(previousVelocity, desiredVelocity,
                rateLimit * dt);
        double averageVelocity = (previousVelocity + profileVelocityDegreesPerSecond) * 0.5;
        double nextProfilePosition = profilePositionDegrees + averageVelocity * dt;
        if (distanceRemaining == 0.0
                || distanceRemaining * (targetDegrees - nextProfilePosition) <= 0.0) {
            profilePositionDegrees = targetDegrees;
            profileVelocityDegreesPerSecond = 0.0;
        } else {
            profilePositionDegrees = nextProfilePosition;
        }

        double maxPower = Math.max(0.0, Math.min(1.0, RobotConfig.TURRET_MAX_POWER));
        if (fieldPredictionActive) {
            maxPower = Math.min(maxPower, Math.abs(RobotConfig.FIELD_AIM_MAX_POWER));
        }
        double finalError = targetDegrees - current;
        double feedforward = profileVelocityDegreesPerSecond / maxVelocity * maxPower;
        // If inertia carries the turret past its target, the motion profile can still be moving
        // toward the old target. Do not let that stale feedforward cancel the position correction.
        if (feedforward * finalError <= 0.0) feedforward = 0.0;
        double profileError = profilePositionDegrees - current;
        double power = fieldPredictionActive
                ? finalError * RobotConfig.FIELD_AIM_POWER_PER_DEGREE
                : feedforward + profileError * RobotConfig.TURRET_KP;
        power = Math.max(-maxPower, Math.min(maxPower, power));

        boolean homeHoldActive = !fieldPredictionActive && Math.abs(targetDegrees) <= 0.01
                && Math.abs(profileVelocityDegreesPerSecond) <= 1.0
                && Math.abs(finalError) <= RobotConfig.TURRET_HOME_HOLD_RANGE_DEGREES;
        if (homeHoldActive) {
            // A CR servo stops resisting external movement at zero power. Keep a gentle feedback
            // correction around the home target, and do not let the generic stall guard disable it.
            profilePositionDegrees = targetDegrees;
            profileVelocityDegreesPerSecond = 0.0;
            if (Math.abs(finalError)
                    <= Math.abs(RobotConfig.TURRET_HOME_HOLD_DEADBAND_DEGREES)) {
                power = 0.0;
            } else {
                double holdMaxPower = Math.min(maxPower,
                        clamp(RobotConfig.TURRET_HOME_HOLD_MAX_POWER, 0.0, 1.0));
                power = clamp(finalError * RobotConfig.TURRET_HOME_HOLD_KP,
                        -holdMaxPower, holdMaxPower);
            }
            clearStall();
        } else if (Math.abs(finalError) <= Math.abs(RobotConfig.TURRET_TOLERANCE_DEGREES)
                && Math.abs(profileVelocityDegreesPerSecond) <= 1.0) {
            profilePositionDegrees = targetDegrees;
            profileVelocityDegreesPerSecond = 0.0;
            power = 0.0;
        } else if (Math.abs(finalError) > Math.abs(RobotConfig.TURRET_TOLERANCE_DEGREES)) {
            double floor = Math.min(Math.abs(fieldPredictionActive
                    ? RobotConfig.LIMELIGHT_DIRECT_MIN_POWER : RobotConfig.TURRET_MIN_POWER),
                    maxPower);
            if (Math.abs(power) < floor) {
                power = Math.copySign(floor, power == 0.0 ? finalError : power);
            }
        }

        power = TurretMath.limitPower(power, current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        applyPowerRequest(homeHoldActive ? power : applyStallCutoff(power, finalError));
    }

    /**
     * Stops an automatic move from pushing forever against something it cannot move: a hard
     * stop short of the target, backlash, or an error the minimum power keeps kicking at. It only
     * counts once the motion profile has finished, so a normal move is never cut while it starts.
     * Once stalled, power stays off until the target moves or the turret drifts
     * TURRET_STALL_RESUME_DEGREES from where it stalled.
     */
    private double applyStallCutoff(double power, double errorDegrees) {
        double resume = Math.max(0.1, Math.abs(RobotConfig.TURRET_STALL_RESUME_DEGREES));
        if (stalled) {
            boolean targetMoved = Math.abs(targetDegrees - stalledTargetDegrees) > resume;
            boolean drifted = Math.abs(errorDegrees - stalledErrorDegrees) > resume;
            if (!targetMoved && !drifted) return 0.0;
            clearStall();
        }
        boolean profileFinished = Math.abs(profileVelocityDegreesPerSecond) <= 1.0;
        double speed = Math.abs(measuredVelocityDegreesPerSecond());
        if (power == 0.0 || !profileFinished
                || speed >= RobotConfig.TURRET_STALL_VELOCITY_DEG_PER_SEC) {
            stallStartNanos = -1L;
            return power;
        }
        long now = System.nanoTime();
        if (stallStartNanos < 0L) {
            stallStartNanos = now;
            return power;
        }
        if ((now - stallStartNanos) / 1.0e9 < RobotConfig.TURRET_STALL_SECONDS) return power;
        stalled = true;
        stalledTargetDegrees = targetDegrees;
        stalledErrorDegrees = errorDegrees;
        stallStartNanos = -1L;
        return 0.0;
    }

    private void clearStall() {
        stalled = false;
        stallStartNanos = -1L;
    }

    /**
     * Sends a signed speed request to the CR servo. A zero request stops the actuator.
     */
    private void applyPowerRequest(double power) {
        lastPowerRequest = power;
        if (!feedbackValid && Math.abs(power) > 1.0e-6) {
            robot.turretServo.setPower(0.0);
            return;
        }
        double servoCommand = power * RobotConfig.TURRET_SERVO_COMMAND_DIRECTION;
        robot.turretServo.setPower(clamp(servoCommand, -1.0, 1.0));
    }

    private static double moveToward(double current, double target, double maxChange) {
        if (current < target) return Math.min(target, current + maxChange);
        return Math.max(target, current - maxChange);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public void stop() {
        clearStall();
        manualPowerActive = false;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        profileInitialized = false;
        profileVelocityDegreesPerSecond = 0.0;
        applyPowerRequest(0.0);
    }
}
