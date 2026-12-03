# Remaining robot bring-up

- [ ] Verify the Flower macro's `180` degree turret target from encoder zero with the turret at home.
- [ ] Confirm both ramp devices are positional, index the horns at zero stow, and verify the paired 1.0 endpoint produces 75 degrees at the 48T arm gear without binding.
- [ ] Verify the slide reaches its `1840` tick maximum and Flower target with mechanical clearance and returns home.
- [ ] Tune Limelight direct-power sign, gain, cap, and deadband; confirm the observed tag IDs and pipelines.
- [ ] Tune the TeleOp launcher power presets and fixed feed spin-up delay; confirm the intake and gate pulse timings with game pieces.
- [ ] Repeat and confirm provisional Pedro forward/strafe scales; measure effective wheel geometry and turn scale before retuning on the official field.
- [ ] Check hood linkage travel at servo commands 0.0 and 1.0; narrow `HOOD_MIN_POSITION` / `HOOD_MAX_POSITION` if either endpoint binds.
- [ ] Measure the Limelight transform from turret axis, verify pose prediction on the foam tile, and set the start-to-midfield distance before enabling pose-based HIVE switching.
