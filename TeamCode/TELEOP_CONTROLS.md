# BioBuzz TeleOp controls

Choose `BioBuzz TeleOp - Red` or `BioBuzz TeleOp - Blue` for your alliance. Gamepad 1 drives the
robot. Gamepad 2 controls the mechanisms. Gamepad 2 has two layers selected by its left trigger.

See the [PlayStation diagrams and printable sheets](../docs/README.md). This build has the
slide and ramp disabled. The instructions for those mechanisms apply only when enabled in
`RobotConfig`.

## Quick shot sequence

1. Choose the correct alliance before INIT. On Gamepad 2, hold LT and tap D-pad up for the
   tag preset. Either order works while both buttons overlap. Holding LT first avoids a
   manual intake command in the base layer.
2. Confirm the preset and wheel reference at the top of telemetry. Release LT and D-pad up,
   then tap A for one ball or B for two. A button pressed while LT is held requires a new tap.
3. In `WAIT_READY`, Gamepad 2 Back cancels the queue, stops the wheels and resets trim to
   1.00. Select a preset again before the next A/B request.

## Gamepad 1

### During TeleOp

| Control | Action |
| --- | --- |
| Left stick Y | Drive forward/reverse |
| Left stick X | Strafe left/right |
| Right stick X | Manual turn; if centered, Limelight automatically turns the chassis when enabled |
| Right bumper (RB) | Run the older last-row intake inward; also slow drive to 40% scale |
| Left bumper (LB) | Run the older last-row intake in reverse; also slow drive to 20% scale. LB takes priority for drive if both bumpers are held. |
| Right trigger (RT, hold over 50%) | Run `intakeMain` (first three rows) inward at configured manual intake power |
| Left trigger (LT, hold over 50%) | Run `intakeMain` in reverse at configured manual intake power |
| Y | Toggle robot-centric/field-centric drive |
| Back | Reset the IMU heading reference |
| Start (hold) | Bypass the Flower lockout, if that lockout is enabled in `RobotConfig` |

Gamepad 1 triggers and bumpers can control their intake stages separately. They yield to Gamepad 2
feed controls. While the tag preset holds the gate open, Gamepad 1 forward intake stays off. Use
A/B to feed or Gamepad 2 Back to collect again. Gamepad 2's manual intake D-pad takes priority and
runs both motors. If both triggers are held past the threshold, `intakeMain` stops; if both bumpers
are held, the older intake stops. The bumpers still apply their drive speed limits while controlling
the older intake. Face buttons other than Y have no active drive action.

### During INIT

| Control | Action |
| --- | --- |
| X | Set the current turret position to zero. If the slide is enabled, retract it first to re-zero its encoder. |

TeleOp starts in robot-centric mode. At start, the IMU heading is reset; if you switch to
field-centric mode with Y, the direction the robot faced at start is field-forward.

## Gamepad 2 base layer

The base layer is active when Gamepad 2's left trigger is at or below 50%.

| Control | Action |
| --- | --- |
| A / Cross | Feed one ball using the active preset; both intake motors run during the pulse |
| B / Circle | Feed two balls using the active preset; both intake motors run during each pulse |
| X / Square | Decrease the TA shooter-power multiplier by 0.05 |
| Y / Triangle | Increase the TA shooter-power multiplier by 0.05 |
| Left bumper (LB) | Manually turn the turret left when chassis Limelight aiming is disabled |
| Right bumper (RB) | Manually turn the turret right when chassis Limelight aiming is disabled |
| Left stick button (L3, hold) | Open the gate and run both shooter wheels at full power in reverse; release to stop and close the gate |
| Right stick button (R3) | Select the 5500 RPM reference and start the shooter; works in either layer |
| D-pad up | Flower off: run both intake motors inward. Flower on: select and spin at 2000 RPM. |
| D-pad down | Flower off: run both intake motors in reverse. Flower on: select and spin at 1000 RPM. |
| D-pad right | Toggle Flower mode |
| D-pad left | Toggle the ramp when enabled |
| Back / Share | Stop the shooter and both intake motors, cancel feeding, reset trim and close a tag-held or reversing gate |

L3 reverse also works in the LT layer. It cancels any queued feed and stops the
forward shooter command. Back takes priority and closes the gate if reversing.

A/B require an active preset. At startup, after Back or reverse, or after a failed tag selection,
select a new preset first. R3, LT + D-pad down and the Flower presets remain available when
there is no tag. The wheels use open-loop power. The faster wheel's power is trimmed
to reduce the RPM difference. Max-power mode runs both at full power for two
seconds, then keeps the slower wheel at full power and trims the faster one. Feeding still waits
until both measured speeds meet the readiness threshold and are close together. The other presets
approximate power as the selected RPM divided by the 6000 RPM reference; actual RPM may differ.
Gamepad 2 D-pad manual intake cancels an active timed feed and runs both motors. Gamepad 1 intake
controls are ignored while a Gamepad 2 feed is requested or active. Each A/B feed pulse runs both
intake motors. Flower mode
commands the slide and turret to their Flower targets. If the Flower lockout is enabled, hold
Gamepad 1 Start to override it; otherwise Flower mode is available at any time.
While Flower mode is on, D-pad up/down select the 2000/1000 RPM shooter target and start the
flywheels; A/B feed the selected target. D-pad up/down no longer run the
intake in Flower mode.

By default, the Limelight aims the turret and the bumpers allow manual turret jog. With
`LIMELIGHT_CHASSIS_AIM_ENABLED`, the Limelight turns the whole robot only while Gamepad 1's
translation sticks are neutral and the driver is not manually turning. Automatic turn pauses while
the driver commands forward, strafe, or manual turn. The turret holds its OpMode-init zero except
when Flower mode moves it to the Flower target. Turret bumper jog is disabled during this
experiment. Set the config flag to `false` to restore turret-based Limelight aiming and manual
turret jog.

## Gamepad 2 left-trigger layer

This layer activates when Gamepad 2's left trigger is **over 50%**. Base-layer feed buttons and
intake/ramp/Flower D-pad actions are ignored while it is active. Back still works. Turret bumpers
are disabled while chassis Limelight aiming is enabled.

| Control | Action |
| --- | --- |
| Left stick Y | When the slide is enabled, push up to extend or pull down to retract. Releasing the stick holds the current position. |
| Right stick Y | Adjust hood position: push up to raise, pull down to lower. The command is clamped to the configured servo limits. |
| D-pad right | Open the gate manually |
| D-pad left | Close the gate manually unless the tag preset is holding it open |
| D-pad up | Use current or last-seen alliance-tag TA to set hood and shooter and open the gate |
| D-pad down | Run at full power, then trim the faster wheel to match (gate is not moved) |
| Left bumper (LB) | Manually turn the turret left |
| Right bumper (RB) | Manually turn the turret right |
| X / Square, Y / Triangle | Lower or raise the tag multiplier by 0.05 |
| Back / Share | Stop the shooter and both intake motors, cancel feeding, reset trim and close a tag-held or reversing gate |

Manual gate control does not run the intake. Max-power mode never moves the gate: it stays open or closed
exactly as it was. It does not start a feed or run the intake. If a D-pad up/down power command and a left/right gate command are
pressed together, the power command takes priority. If D-pad left and right are both pressed for the
gate, left/close wins. Changing shooter mode cancels any queued feed. LT + D-pad up uses
the current or last valid alliance tag's TA, starts the shooter, and opens the gate without
running the intake. Shooter and TA-held gate remain on until Back. The preset cannot be selected
if no valid alliance tag has been seen this OpMode. A failed request stops the wheels, cancels
the queue and closes the gate. Telemetry labels last-seen TA and its age. TA outside the
calibrated range uses the nearest endpoint. D-pad down selects max power. The recommendation's RPM
value is an open-loop reference; feeding still waits for the existing measured-RPM readiness check.
After a successful TA preset, the gate stays open through feed sequences and manual gate commands;
Gamepad 2 Back stops the shooter and closes the gate. The preset remains selected if the tag is
lost, and A/B can still request a feed. Square and Triangle adjust the TA multiplier in either
layer; it starts at 1.00, updates a running TA preset immediately, and applies to future selections.
Changing the multiplier does not start a stopped shooter. When a TA preset is active,
the multiplier stops increasing at full power. Lowering it to zero cancels a queued feed.
Back resets it to 1.00. The shot preset row shows the base RPM. Read the adjusted reference
on the wheel RPM row.
Shooter power is capped at full power. When both wheels meet the RPM readiness and matching
checks, the Driver Station shows `READY TO SHOOT (wheels)`; this indicates wheel readiness, not
whether the turret is aimed. Gamepad 1 vibrates each time the gate is commanded open, regardless
of wheel speed. Gamepad 2 vibrates continuously while a valid alliance tag is visible and stops
when the tag is lost or vision tracking is paused.

Near home, when both slide target and position are within 100 encoder ticks of zero, the slide
position controller outputs zero and the motor uses FLOAT. Manual downward power is blocked in this
band, while upward extension still works. At zero commanded power the motor uses FLOAT through
lower travel; BRAKE is used only near the upper end (1500 ticks on, 1450 ticks off).

## Shared behavior and priorities

- Gamepad 2 Back takes priority in both layers. It stops the wheels, intake and manual
  slide/turret power. It cancels queued feeds and resets the multiplier to 1.00. It closes
  a tag-held or reversing gate and otherwise preserves gate position. The hood, ramp and
  Flower mode stay as set. Select a new preset before feeding again.
- Gamepad 2 left trigger switches layers; right trigger has no TeleOp action.
- Gamepad 2 feed requests and active timed or continuous feeds take priority over all Gamepad 1 intake
  controls; those controls do not interrupt feeding. Gamepad 2 manual intake D-pad input also takes
  priority over Gamepad 1 intake controls and runs both motors. Gamepad 2 Back stops both motors
  regardless of Gamepad 1 input.
- Holding Gamepad 2 Start suppresses A/B feeds and X/Y adjustments so the controller can be paired.
- When turret bumper jog is enabled, holding both Gamepad 2 bumpers commands zero turret power.
- With chassis Limelight aiming enabled, the turret bumper jog is disabled; the whole robot turns
  to the tag unless Gamepad 1 is commanding turn.
- The turret remains within its configured software travel limits during manual and automatic moves.
- On OpMode exit, motors stop and the gate closes.

