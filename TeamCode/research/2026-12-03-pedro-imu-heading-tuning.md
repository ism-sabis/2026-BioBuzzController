# PedroPathing IMU heading and turn-scale tuning

## Finding

This project pins PedroPathing FTC 2.1.2 in [`TeamCode/build.gradle`](../build.gradle#L29) and uses its `DriveEncoderLocalizer` in [`PedroLocalizationCheck`](../src/main/java/org/firstinspires/ftc/teamcode/PedroLocalizationCheck.java#L59-L60). That localizer does **not** read or correct heading from the IMU: its heading increment comes from the signed wheel encoder sum and the configured turning multiplier. Its `resetIMU()` is empty and `getIMUHeading()` returns `NaN` ([Pedro 2.1.2 source](https://github.com/Pedro-Pathing/PedroPathing/blob/v2.1.2/ftc/src/main/java/com/pedropathing/ftc/localization/localizers/DriveEncoderLocalizer.java#L213-L221), [IMU methods](https://github.com/Pedro-Pathing/PedroPathing/blob/v2.1.2/ftc/src/main/java/com/pedropathing/ftc/localization/localizers/DriveEncoderLocalizer.java#L268-L277)).

The turn value can still be **calibrated against the IMU** with a custom tuning routine. Pedro computes the encoder-localizer heading step as:

```text
headingRadians = turnTicksToInches * signedTurnTicks / (robotWidth + robotLength)
signedTurnTicks = -FL + FR - BL + BR
```

So for a measured test, the matching parameter is:

```text
turnTicksToInches = unwrappedImuTurnRadians
                    * (robotWidth + robotLength)
                    / signedTurnTicks
```

The field name `TURN_TICKS_TO_INCHES` is misleading: Pedro assigns it to `TURN_TICKS_TO_RADIANS`, then divides by the sum of the robot dimensions. The calibration routine should sample yaw during the turn and accumulate wrapped yaw differences; a final `2.3°` after a full revolution is only the wrapped final orientation, not the total angle needed for the calculation. The check fits each pure-turn loop using least squares, so slow clockwise and counterclockwise passes can combine without canceling. It reports an R-squared fit score; wheel slip and IMU noise can still affect the result.

## Runtime heading and the current tracking path

An IMU-aware Pedro localizer exists in 2.1.2, but it is `ThreeWheelIMULocalizer`: it computes per-update IMU yaw changes and uses those for heading ([Pedro 2.1.2 source](https://github.com/Pedro-Pathing/PedroPathing/blob/v2.1.2/ftc/src/main/java/com/pedropathing/ftc/localization/localizers/ThreeWheelIMULocalizer.java#L208-L215), [heading choice](https://github.com/Pedro-Pathing/PedroPathing/blob/v2.1.2/ftc/src/main/java/com/pedropathing/ftc/localization/localizers/ThreeWheelIMULocalizer.java#L233-L245)). It requires three dedicated odometry encoders, which this robot does not currently decode. Pedro's `Localizer` interface can be supplied to a `Follower`, so a drive-encoder-plus-IMU implementation is possible, but it would be custom localization code ([`Localizer`](https://github.com/Pedro-Pathing/PedroPathing/blob/v2.1.2/core/src/main/java/com/pedropathing/localization/Localizer.java), [`Follower` constructors](https://github.com/Pedro-Pathing/PedroPathing/blob/v2.1.2/core/src/main/java/com/pedropathing/follower/Follower.java)).

The `FieldPoseEstimator` already reads IMU yaw for its heading and uses drive encoders only for translation ([heading integration](../src/main/java/org/firstinspires/ftc/teamcode/FieldPoseEstimator.java#L65-L114), [heading accessor](../src/main/java/org/firstinspires/ftc/teamcode/FieldPoseEstimator.java#L117-L122)). Therefore, its field-tracking heading already avoids Pedro's turn-scale error. The check now displays this IMU-fused pose beside Pedro's wheel-only pose, keeps forward/reverse and left/right strafe tick totals separately, and uses IMU heading hold during translation by default. Mixed motion remains a validation pass, not a scale-calibration sample.

## Tuner version caveat

The Pedro website currently describes AutoTune as a robot-hosted tuning page ([Tuning](https://pedropathing.com/docs/pathing/tuning), [Localization tuning](https://pedropathing.com/docs/pathing/tuning/localization)); those pages advertise Pedro 3, while this project remains on 2.1.2. The project records Pedro 3's separate `com.pedropathing:tuning:1.0.0` artifact and redesigned API in [`ROBOT_SYSTEM.md`](../ROBOT_SYSTEM.md#L759-L762). Do not assume the current AutoTune flow can tune this 2.1.2 project without a deliberate Pedro 3 migration.

## Recommendation

The check now fits `TURN_TICKS_TO_INCHES` by least squares over matching per-loop signed wheel-turn ticks and unwrapped IMU heading deltas. This lets clockwise, counterclockwise, and mixed turn samples combine without canceling. It reports the estimate and fit R-squared; it does not rewrite the source constant. For **Pedro's live pose heading** to follow IMU yaw inside a future `Follower`, implement a custom drive-encoder localizer that substitutes sampled IMU heading deltas; simply enabling the current turn multiplier will not fuse the IMU. The present check instead compares Pedro's wheel-only pose with the existing IMU-fused estimator.
