# Remaining robot bring-up

- [ ] Verify the Flower macro's `180` degree turret target from encoder zero with the turret at home.
- [ ] Confirm both ramp devices are positional, index the horns at zero stow, and verify the paired 1.0 endpoint produces 75 degrees at the 48T arm gear without binding.
- [ ] Verify the slide reaches its `1840` tick maximum and Flower target with mechanical clearance and returns home.
- [ ] Tune Limelight direct-power sign, gain, cap, and deadband; confirm the observed tag IDs and pipelines.
- [ ] Tune the TeleOp launcher power presets and fixed feed spin-up delay; confirm the intake and gate pulse timings with game pieces.
- [ ] Verify the user-accepted Pedro forward/strafe/turn scales and enabled pose tracking on the foam tile; retune if signs or drift require it.
- [ ] Check hood linkage travel at servo commands 0.0 and 1.0; narrow `HOOD_MIN_POSITION` / `HOOD_MAX_POSITION` if either endpoint binds.
- [ ] Verify the CAD-derived Limelight transform, 90-degree upward pitch, and 72-inch start-to-midfield distance against the robot and field; retune pose tracking if needed.
