# BioBuzz TeleOp controls

This is the quick reference for the current `BioBuzz TeleOp` implementation. Gamepad 1 drives the
robot. Gamepad 2 controls the mechanisms. Gamepad 2 has two layers selected by its left trigger.

## Gamepad 1

### During TeleOp

| Control | Action |
| --- | --- |
| Left stick Y | Drive forward/reverse |
| Left stick X | Strafe left/right |
| Right stick X | Manual turn; if centered, Limelight automatically turns the chassis when enabled |
| Right bumper (RB) | Slow drive, 40% scale |
| Left bumper (LB) | Super slow drive, 20% scale (half of slow mode). LB takes priority if both bumpers are held. |
| Right trigger (RT, hold over 50%) | Run intake inward at configured manual intake power |
| Left trigger (LT, hold over 50%) | Run intake outward/reverse at configured manual intake power |
| Y | Toggle robot-centric/field-centric drive |
| Back | Reset the IMU heading reference |
| Start (hold) | Bypass the Flower lockout, if that lockout is enabled in `RobotConfig` |

Gamepad 1 trigger control works during either Gamepad 2 layer, but yields to Gamepad 2 feed controls:
Gamepad 1 triggers are ignored while a Gamepad 2 timed or continuous feed is requested or active.
Gamepad 2's manual intake D-pad also takes priority if both drivers command intake. If both Gamepad 1
triggers are held past the threshold, neither direction is commanded. The D-pad alliance selection
applies during INIT only. Face buttons other than Y have no active drive action.

### During INIT

| Control | Action |
| --- | --- |
| D-pad left | Select Red alliance |
| D-pad right | Select Blue alliance |
| X | Re-zero the slide encoder and set the turret's current position to zero; retract the slide first |

TeleOp starts in robot-centric mode. At start, the IMU heading is reset; if you switch to
field-centric mode with Y, the direction the robot faced at start is field-forward.

## Gamepad 2 base layer

The base layer is active when Gamepad 2's left trigger is at or below 50%.

| Control | Action |
| --- | --- |
| A | Start a one-ball feed |
| B | Start a two-ball feed |
| X | Start a three-ball feed |
| Y (hold) | Run both shooter wheels, then feed while both are at target speed; release to stop and close |
| Left bumper (LB) | Manually turn the turret left when chassis Limelight aiming is disabled |
| Right bumper (RB) | Manually turn the turret right when chassis Limelight aiming is disabled |
| D-pad up | Flower off: run intake inward. Flower on: select and spin at 2000 RPM. |
| D-pad down | Flower off: run intake in reverse. Flower on: select and spin at 1000 RPM. |
| D-pad right | Toggle Flower mode |
| D-pad left | Toggle the ramp between stow and deployed |
| Back | Cancel feeding, stop both shooter wheels and intake, leave the gate where it is, and stop manual slide/turret power |

A/B/X use the currently selected shooter RPM target. In max-power mode, both motors run at full
power for two seconds so the code can measure each wheel; then each motor gets its own velocity
command around a shared target set to 90% of the slower captured RPM. The loop keeps both individual
RPMs near target and corrects their difference. Feeding waits until both measured speeds are ready
and close together. Gamepad 2 D-pad manual intake cancels an active timed feed. Gamepad 1 triggers
are ignored while a Gamepad 2 feed is requested or active. Y uses the same selected mode for
continuous feed. Flower mode
commands the slide and turret to their Flower targets. If the Flower lockout is enabled, hold
Gamepad 1 Start to override it; otherwise Flower mode is available at any time.
While Flower mode is on, D-pad up/down select the 2000/1000 RPM shooter target and start the
flywheels; A/B/X feed the selected target and Y feeds continuously. D-pad up/down no longer run the
intake in Flower mode.

With `LIMELIGHT_CHASSIS_AIM_ENABLED`, the Limelight turns the whole robot only while Gamepad 1's
translation sticks are neutral and the driver is not manually turning. Automatic turn pauses while
the driver commands forward, strafe, or manual turn. The turret holds its OpMode-init zero except
when Flower mode moves it to the Flower target. Turret bumper jog is disabled during this
experiment. Set the config flag to `false` to restore turret-based Limelight aiming and manual
turret jog.

## Gamepad 2 left-trigger layer

This layer activates when Gamepad 2's left trigger is **over 50%**. Base-layer face buttons and
intake/ramp/Flower D-pad actions are ignored while it is active. Back still works. Turret bumpers
are disabled while chassis Limelight aiming is enabled.

| Control | Action |
| --- | --- |
| Left stick Y | Move the slide: push up to extend, pull down to retract. The slide is software-limited; releasing rebases its target to the current position. |
| Right stick Y | Adjust hood position: push up to raise, pull down to lower. The command is clamped to the configured servo limits. |
| D-pad right | Open the gate manually |
| D-pad left | Close the gate manually |
| D-pad up | Measure both wheels at full power for two seconds, then control both around the slower wheel's RPM (gate is not moved) |
| D-pad down | Set both shooter targets to 80% RPM and start/keep them spinning (gate is not moved) |
| Left bumper (LB) | Manually turn the turret left |
| Right bumper (RB) | Manually turn the turret right |
| Back | Cancel feeding, stop both shooter wheels and intake, leave the gate where it is, and stop manual slide/turret power |

Manual gate control does not run the intake. After its full-power capture, max-power mode controls
both individual wheel RPMs at a shared target and never moves the gate: it stays open or closed
exactly as it was. It does not start a feed or run the intake. If a D-pad up/down power command and a left/right gate command are
pressed together, the power command takes priority. If D-pad left and right are both pressed for the
gate, left/close wins. Changing shooter mode cancels any queued feed. D-pad up waits for the
measured max-power speeds to settle and match before feeding; D-pad down selects the 80% RPM target.

Near home, when both slide target and position are within 100 encoder ticks of zero, the slide
position controller outputs zero and the motor uses FLOAT. Manual downward power is blocked in this
band, while upward extension still works. At zero commanded power the motor uses FLOAT through
lower travel; BRAKE is used only near the upper end (1500 ticks on, 1450 ticks off).

## Shared behavior and priorities

- Gamepad 2 Back takes priority in both layers. It shuts down the launcher/feed sequence, leaves
  the gate in its current position, stops manual slide/turret power, and rebases their targets to
  their current readings. It does not retract the slide or stow the ramp; the hood target, ramp
  position, and Flower mode toggle remain as set. If Back interrupts Y, release Y before starting
  continuous feeding again.
- Gamepad 2 left trigger switches layers; right trigger has no TeleOp action.
- Gamepad 2 feed requests and active timed/continuous feeds take priority over Gamepad 1 triggers;
  those triggers do not interrupt feeding. Gamepad 2 manual intake D-pad input also takes priority
  over Gamepad 1 triggers. Gamepad 2 Back stops the intake regardless of Gamepad 1 trigger input.
- Switching to the left-trigger layer or holding Start ends continuous feeding and closes the gate.
- Holding Gamepad 2 Start suppresses A/B/X/Y feed requests so the controller can be paired.
- When turret bumper jog is enabled, holding both Gamepad 2 bumpers commands zero turret power.
- With chassis Limelight aiming enabled, the turret bumper jog is disabled; the whole robot turns
  to the tag unless Gamepad 1 is commanding turn.
- The turret remains within its configured software travel limits during manual and automatic moves.
- On OpMode exit, motors stop and the gate closes.

