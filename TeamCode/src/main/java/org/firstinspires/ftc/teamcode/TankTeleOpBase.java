package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import android.content.Context;
import android.content.SharedPreferences;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Tank TeleOp for the goBILDA BIOBUZZ StarterBot / kitbot -- one motor per side.
 *
 * THIS FILE IS NOT AN OPMODE. It holds the logic; {@link TankTeleOpRed} and
 * {@link TankTeleOpBlue} are the OpModes you pick on the Driver Station, and the only
 * thing they decide is which tag cluster is our goal.
 *
 * ---------------------------------------------------------------------------
 * WHY TWO OPMODES AND NOT A SELECTOR BUTTON
 *
 * To aim, the robot must know which goal is ITS goal, and that fact cannot be worked
 * out from the camera. Facing the opponent's goal, "aim at the tag I can see" lines
 * the robot up on THEIR goal and fires. The alliance has to be TOLD, never inferred.
 *
 * Picking "2a. Tank TeleOp (RED)" tells it. That is a choice the driver already makes
 * every match, it is visible on the Driver Station to anyone watching, and it cannot
 * be silently wrong the way a forgotten pre-match toggle can.
 *
 * The two subclasses exist instead of two copies of this file so that a fix here
 * cannot be made in one alliance's TeleOp and forgotten in the other's.
 * ---------------------------------------------------------------------------
 *
 * ONE STICK DRIVES. A skid-steer cannot strafe, so instead of "left stick forward,
 * right stick turn", the LEFT stick does everything: up/down is forward/back, and
 * left/right turns. The right stick also turns, so a driver can steer with whichever
 * thumb is free.
 *
 *   left stick up/down    forward / back
 *   left stick left/right turn
 *   right stick left/right turn (same thing; either thumb works)
 *   RIGHT BUMPER          auto-aim + shoot -- turns toward our goal tag, runs the
 *                         intake, and feeds the windmill
 *   right trigger         auto-aim only -- turns toward our goal tag, no intake or feed
 *   left bumper           intake (roller + servos) forward only, no aim, no fire
 *   square                intake ROLLER reverse + windmill reverse; servos stay still
 *                         (also cancels aim and fire while held)
 *   dpad up / down        manual launcher speed -/+ (used when no tag range is available)
 *
 * THE LAUNCHER IS ALWAYS RUNNING. There is no arm button. When the Limelight sees our
 * HIVE's tag, the launcher speed comes from Shooter.RANGE_VELOCITY_TABLE for that
 * range; when no usable range is in view for a moment, it falls back to the last
 * manual speed so a blink cannot stop the wheel.
 *
 * AIM AND SHOOT ARE ON TWO BUTTONS, AND SHOOTING ALSO AIMS. The right trigger only
 * turns toward our goal tag. The right bumper does the same turn AND shoots -- it runs
 * the intake and feeds the windmill. So the driver can line up with the trigger and
 * fire with the bumper, or use the bumper to do both at once. Shooting is NOT gated on
 * the aim being settled -- the driver decides when the robot is lined up -- but the
 * feed is still gated on the launcher's spin-up measurement, so a cold wheel never
 * gets a ball.
 *
 * WINDMILL WITH THE INTAKE. The windmill is the feed servo that pushes balls into the
 * launcher. It runs forward with the right bumper, but only once the launcher wheel is
 * measured at speed, so a press during spin-up is held, not lost. It runs in reverse
 * with square (clears a jam, always allowed). The left bumper runs the intake WITHOUT
 * aim and without the windmill, so a driver can load without firing.
 */
public abstract class TankTeleOpBase extends LinearOpMode {

    /** Gamepad sticks rarely read exactly zero when you let go. Below this is "not touched". */
    private static final double DEADBAND = 0.05;

    /**
     * How long to sample the sticks in INIT to learn their true rest position. Some
     * pads report a constant OFFSET on an axis (seen: left stick Y ~+0.4 at rest), and
     * a deadband cannot absorb that without eating the usable travel. Subtracting the
     * measured rest value makes "hands off" mean zero regardless of the pad.
     *
     * Keep the sticks centred while the robot sits at INIT.
     */
    private static final long STICK_ZERO_CAL_MS = 500;

    /**
     * How far the right trigger must be pulled to count as "auto-aim". The trigger is
     * analog, so this is the point past which the driver clearly meant to use it rather
     * than accidentally brush it.
     */
    private static final double TRIGGER_THRESHOLD = 0.4;

    /** Top speed as a fraction of full power. 1.0 is full; lower it to slow the robot. */
    private static final double DRIVE_GAIN = 1.0;

    /** Manual launcher speed step for the dpad up/down buttons. */
    private static final double MANUAL_STEP = ShooterControls.MANUAL_STEP;

    /** Must match the Robot Configuration name of the Limelight. */
    private static final String LIMELIGHT_NAME = "limelight";

    /** Where the driver's last shooter tuning is kept between OpMode runs. */
    private static final String PREFS = "shooter-settings";
    private static final String KEY_MANUAL_VELOCITY = "manualVelocity";
    private static final String KEY_AUTO_TRIM = "autoTrim";

    /** The fiducial (AprilTag) pipeline you configured on the camera. */
    private static final int FIDUCIAL_PIPELINE = 1;

    /**
     * How many recent updates the cluster bearing is averaged over (a rolling window).
     * At this loop's rate that spans a few camera frames.
     *
     * Averaging the members WITHIN one frame (see bearingToHive) cannot remove
     * everything: which members the camera reports still changes frame to frame -- now
     * two, now three -- so the frame's group mean still steps between values, and a turn
     * command built from it steps with it. ForwardOneAimAndShootAutoBase hit the same thing
     * and measured the jump at 0..7 deg; the window there is what stops the robot
     * steering at whichever subset happened to be detected that frame. This is that
     * window, for the same reason.
     *
     * SHORTENED 5 -> 3 on 2026-12-08. The loop runs much faster than the camera, so five
     * samples of the same frame span well over 100 ms; up close, where the bearing
     * changes fast, that lag made the robot steer at where the tag USED to be and then
     * hunt. Three still averages the frame-to-frame step without carrying that much lag.
     */
    private static final int AIM_SMOOTH_FRAMES = 3;

    /**
     * Drop the window after this long with none of the cluster in view, so an angle from
     * before the goal left the frame cannot bias the bearing re-acquired after it.
     */
    private static final long AIM_SMOOTH_RESET_MS = 400;

    private static final long RANGE_HOLD_MS = 300;

    /**
     * Which cluster of BIOBUZZ tags is THIS robot's primary goal. Answered by the
     * subclasses. RED_FAR is the "RED SCORING" cluster (ids 30-33); BLUE_FAR is
     * "BLUE SCORING" (ids 42-45). The opposite cluster on the same HIVE is used as
     * a fallback when the scoring side is not in view.
     */
    protected abstract HiveGeometry.Cell scoringCell();

    @Override
    public void runOpMode() {
        TankDrivebase drive = new TankDrivebase(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        ShooterControls shooter = new ShooterControls(new Shooter(hardwareMap));
        // Half-speed feed in TeleOp only; autonomous keeps full power.
        shooter.setForwardFeedPower(ShooterControls.TELEOP_FEED_POWER);
        // Wait until the wheel is near the asked speed before feeding. The Limelight is
        // not required; a saved manual speed that is too low is replaced below.
        shooter.setSpinUpFraction(0.9);
        LimelightHiveTracker tracker =
                new LimelightHiveTracker(hardwareMap, LIMELIGHT_NAME, FIDUCIAL_PIPELINE);
        AutoAim aim = new AutoAim();

        // The camera is optional: a robot without one still has to drive. RB then just
        // runs the intake and fires, exactly as it did before aim existed.
        final boolean aimAvailable = tracker.hasLimelight();

        // The launcher is always on and always manual -- no camera needed for it.
        shooter.setManual(true);
        shooter.setArmed(true);

        // Restore the driver's last saved shooter tuning. A new ShooterControls starts at
        // the code default every run, so without this the dpad tuning is lost when the
        // OpMode ends.
        SharedPreferences prefs = hardwareMap.appContext
                .getSharedPreferences(PREFS, Context.MODE_PRIVATE);
        float savedManual = prefs.getFloat(KEY_MANUAL_VELOCITY,
                (float) shooter.getManualVelocity());
        // A saved value below the clean-launch floor would make the no-tag path never
        // spin up, which looks exactly like "it only shoots when the Limelight sees it".
        if (savedManual < Shooter.MIN_LAUNCH_VELOCITY) {
            savedManual = (float) ShooterControls.DEFAULT_MANUAL_VELOCITY;
        }
        shooter.setManualVelocity(savedManual);
        shooter.setAutoTrim(prefs.getFloat(KEY_AUTO_TRIM,
                (float) shooter.getAutoTrimVelocity()));

        boolean upPrev = false, downPrev = false;
        boolean aimHeldPrev = false;

        telemetry.addLine("Ready. Point the robot downfield before START.");
        telemetry.addData("alliance", "%s", scoringCell().alliance);
        telemetry.addData("aim", "%s (tags %s)",
                scoringCell().clusterName, idList(scoringCell()));
        telemetry.addData("  fallback", "%s (tags %s)",
                scoringCell().opposite().clusterName, idList(scoringCell().opposite()));
        telemetry.addData("limelight", aimAvailable
                ? "in config -- live link after START" : "MISSING -- aim disabled");
        telemetry.addData("launcher", shooter.shooter().hasLauncher() ? "OK" : "MISSING");
        telemetry.addData("windmill", shooter.shooter().hasWindmill() ? "OK" : "MISSING");
        telemetry.addData("gate", shooter.shooter().hasGate() ? "OK" : "MISSING");
        telemetry.addData("shooter base (saved)", "%.0f ticks/s  trim %+.0f",
                shooter.getManualVelocity(), shooter.getAutoTrimVelocity());
        telemetry.update();

        // Learn the sticks' rest position while waiting for START (sticks centred).
        // Seen on the real pad: left stick Y reading ~+0.4 at rest, which drove the
        // robot backwards whenever the driver let go. A deadband cannot fix an offset
        // that large; subtracting it can.
        double zeroLeftY = 0.0, zeroLeftX = 0.0, zeroRightX = 0.0;
        {
            long calStart = System.currentTimeMillis();
            double sumY = 0, sumLX = 0, sumRX = 0;
            int n = 0;
            while (!isStarted() && !isStopRequested()
                    && System.currentTimeMillis() - calStart < STICK_ZERO_CAL_MS) {
                sumY += gamepad1.left_stick_y;
                sumLX += gamepad1.left_stick_x;
                sumRX += gamepad1.right_stick_x;
                n++;
                sleep(10);
            }
            if (n > 0) {
                zeroLeftY = sumY / n;
                zeroLeftX = sumLX / n;
                zeroRightX = sumRX / n;
            }
        }
        telemetry.addData("stick zero", "L.y %+.2f  L.x %+.2f  R.x %+.2f",
                zeroLeftY, zeroLeftX, zeroRightX);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        tracker.start();

        while (opModeIsActive()) {
            long now = System.currentTimeMillis();

            // --- aim: the right trigger OR bumper takes over the TURN axis while held ---
            boolean aimRequested = gamepad1.right_bumper
                    || gamepad1.right_trigger > TRIGGER_THRESHOLD;
            boolean aimHeld = aimAvailable && aimRequested && !gamepad1.square;
            if (aimHeld && !aimHeldPrev) {
                // Rising edge: an old error must not bias the first turn of a new press.
                aim.reset();
                clearAimSmoothing();   // same reason: no angle from before this press
            }
            aimHeldPrev = aimHeld;

            Double bearing = aimHeld ? bearingToHive(tracker, now) : null;
            AutoAim.Aim aimCommand = aimHeld
                    ? aim.update(bearing, now)
                    : new AutoAim.Aim(0.0, false, false, false, Double.NaN);

            // --- drive: arcade, no strafe (a skid-steer cannot slide) ---
            // Subtract the stick's measured rest offset first, then deadband, so a
            // pad that does not centre reads as zero when the driver lets go.
            double forward = square(deadband(clamp(-(gamepad1.left_stick_y - zeroLeftY),
                                                   -1.0, 1.0)));
            double stickTurn = clamp(
                    square(deadband(clamp(gamepad1.left_stick_x - zeroLeftX, -1.0, 1.0)))
                  + square(deadband(clamp(gamepad1.right_stick_x - zeroRightX, -1.0, 1.0))),
                    -1.0, 1.0);

            // The driver keeps the last word on turning: move either stick and the aim
            // lets go for as long as it is moved. A held RB must never be a robot that
            // will not let you steer away from something.
            boolean driverTurning = stickTurn != 0.0;
            boolean aimDriving = aimHeld && !driverTurning;

            double forwardCommand = forward * DRIVE_GAIN;
            double turnCommand = aimDriving ? aimCommand.turn : stickTurn * DRIVE_GAIN;

            drive.driveRobotCentric(forwardCommand, turnCommand);

            // --- shoot: the right bumper runs the intake and the windmill ---
            // The windmill is handled further down, through the spin-up gate -- so it is
            // deliberately NOT in this chain.
            boolean shooting = gamepad1.right_bumper && !gamepad1.square;

            double intakeMotor = 0.0, intakeServos = 0.0;
            if (gamepad1.square) {
                intakeMotor = -1.0;   // reverse the roller to unjam / outake
                // servos stay 0: they would fight the roller if reversed
            } else if (shooting) {
                intakeMotor = 1.0;
                intakeServos = 1.0;
            } else if (gamepad1.left_bumper) {
                intakeMotor = 1.0;
                intakeServos = 1.0;
                // no aim, no windmill: load without firing
            }
            intake.setMotor(intakeMotor);
            intake.setServos(intakeServos);

            // --- feed, through the spin-up gate ---
            // Forward only once the wheel is measured at speed, so a cold wheel never
            // gets a ball. Reverse (square) is always allowed, for jam-clearing. Shooting
            // is NOT gated on the aim: the driver aims with the right bumper and decides
            // when to fire.
            shooter.requestFeed(shooting, gamepad1.square);

            // --- launcher: AUTO from the tag range, MANUAL when there is no range ---
            Double measuredRange = aimAvailable ? rangeToHive(tracker) : null;
            if (measuredRange != null) {
                lastRangeIn = measuredRange;
                lastRangeMs = now;
            }
            Double rangeForShooter = lastRangeIn != null && now - lastRangeMs <= RANGE_HOLD_MS
                    ? lastRangeIn : null;
            boolean useAuto = rangeForShooter != null
                    && shooter.shooter().rangeToVelocity(rangeForShooter) != null;

            // The dpad must ALWAYS change the speed the driver hears, even when a tag is
            // in view and AUTO owns the number. In AUTO it trims the table speed; in
            // MANUAL it nudges the manual speed. Without this the dpad did nothing
            // exactly where you stand to calibrate -- tag in view -- so there was no way
            // to walk the speed until the shots landed.
            double dpadDelta = 0.0;
            if (gamepad1.dpad_up   && !upPrev)   dpadDelta += MANUAL_STEP;
            if (gamepad1.dpad_down && !downPrev) dpadDelta -= MANUAL_STEP;
            upPrev = gamepad1.dpad_up; downPrev = gamepad1.dpad_down;
            if (dpadDelta != 0.0) {
                if (useAuto) shooter.nudgeAutoTrim(dpadDelta);
                else shooter.nudgeManualVelocity(dpadDelta);
                // Remember it for the next run, whichever mode the driver tuned in.
                prefs.edit()
                        .putFloat(KEY_MANUAL_VELOCITY, (float) shooter.getManualVelocity())
                        .putFloat(KEY_AUTO_TRIM, (float) shooter.getAutoTrimVelocity())
                        .apply();
            }

            shooter.setManual(!useAuto);
            shooter.update(rangeForShooter);

            // Square reverses the launcher too, for the whole time it is held. This is
            // set AFTER update() so it wins over the manual speed. The sign matters:
            // setVelocity takes negatives, which is what makes the wheel run backwards.
            if (gamepad1.square) {
                shooter.shooter().setVelocity(-shooter.getManualVelocity());
            }

            // --- telemetry ---
            telemetry.addData("drive", "fwd %+.2f  turn %+.2f%s",
                    forwardCommand, turnCommand, aimDriving ? "  (aim)" : "");
            telemetry.addData("intake", "motor %+.0f  servos %+.0f",
                    intakeMotor, intakeServos);
            telemetry.addData("launcher", "%s  asked %.0f  actual %.0f ticks/s  %s%s  droop %+.0f",
                    shooter.velocitySource(), shooter.getCommandedVelocity(),
                    shooter.getVelocity(), shooter.isFeedReady() ? "READY" : "spinning up",
                    useAuto ? String.format(Locale.US, "  trim %+.0f", shooter.getAutoTrimVelocity()) : "",
                    shooter.shooter().getDroopOffset());
            telemetry.addData("battery", Double.isNaN(shooter.shooter().getBatteryVoltage())
                    ? "no sensor" : String.format(Locale.US, "%.1f V", shooter.shooter().getBatteryVoltage()));
            if (!Double.isNaN(shooter.getLastRangeIn())) {
                telemetry.addData("  range", "%.1f in", shooter.getLastRangeIn());
            }
            telemetry.addData("feed", shooter.feedState());
            telemetry.addData("limelight", tracker.linkText());
            telemetry.addData("aim", aimText(aimAvailable, aimHeld, bearing, aimCommand));
            telemetry.addData("aim cluster", "%s   %d of %d tags   frame %s   smoothed %s%s%s",
                    lastAimCell == null ? "--" : lastAimCell.clusterName,
                    lastClusterMembers, HiveGeometry.CLUSTER_MEMBER_COUNT,
                    deg(lastFrameBearingDeg), deg(bearing),
                    lastAimHigh ? "   [HIGH CELL centre]" : "",
                    aimCommand.coasting ? "   COASTING (no fresh tag)" : "");
            telemetry.addData("shoot", shooting ? "FIRING (intake + feed)" : "off (hold RB)");
            telemetry.addData("gate", shooter.shooter().hasGate()
                    ? (shooter.shooter().isGateOpen() ? "OPEN (1.0)" : "CLOSED (0.75)")
                    : "MISSING");
            telemetry.addLine();
            telemetry.addLine("Left stick drives.  RT = auto-aim only, RB = auto-aim + shoot.");
            telemetry.addLine("LB intake only   square reverse   dpad up/down = speed");
            telemetry.update();
        }

        drive.stop();
        intake.stop();
        shooter.stop();
        tracker.close();
    }

    /**
     * The aim telemetry line: one answer, six cases. Pulled out of the loop because a
     * nested ternary six deep is how a telemetry bug hides.
     *
     * The coasting case is checked BEFORE "no tag", because both of them have a null
     * bearing -- the difference is that one of them still has the wheels turning, and
     * that is the thing worth seeing when the motion stutters.
     */
    private String aimText(boolean aimAvailable, boolean aimHeld, Double bearing,
                           AutoAim.Aim command) {
        if (!aimAvailable) return "no camera";
        if (!aimHeld) return "off (hold RB)";
        if (command.coasting) return "coasting (tag dropped a frame)";
        if (bearing == null) {
            return "NO TAG -- looking for " + scoringCell().clusterName
                    + " or " + scoringCell().opposite().clusterName;
        }
        String side = lastAimCell == scoringCell() ? ""
                : " [" + lastAimCell.clusterName + " fallback]";
        return command.settled ? "AIMED" + side
                : String.format(Locale.US, "turning %+.1f deg%s", bearing, side);
    }

    /**
     * Bearing to the centre of the UP CELL of our HIVE, in degrees, or null when
     * neither of its clusters is in view.
     *
     * The target is whichever end is UP, which may be the SCORING cell or the AUDIENCE
     * side of the same HIVE; the opponent's HIVE is never accepted. If the tilt/height
     * evidence cannot say which end is up, the SCORING cell is preferred, then the
     * AUDIENCE side.
     *
     * The centre comes from {@link HiveAim}: every visible member is corrected by its
     * known offset on the sticker, so ONE tag is enough and two tags agree instead of
     * pulling toward whichever happened to be seen. The corrected bearings then go
     * through a short rolling window, and the window is dropped whenever the target
     * CELL changes.
     *
     * @param now the loop's clock, so a long gap can be timed without a second read.
     */
    private Double bearingToHive(LimelightHiveTracker tracker, long now) {
        HiveGeometry.Cell primary = scoringCell();
        HiveGeometry.Cell fallback = primary.opposite();
        List<LimelightHiveTracker.Tag> tags = tracker.recognize();
        List<LimelightHiveTracker.Tag> primaryTags = new ArrayList<>();
        List<LimelightHiveTracker.Tag> fallbackTags = new ArrayList<>();

        for (LimelightHiveTracker.Tag t : tags) {
            if (t.cell == primary) {
                primaryTags.add(t);
            } else if (t.cell == fallback) {
                fallbackTags.add(t);
            }
        }

        hiveAim.learnSign(tags);

        // Target the UP CELL, whichever end of our HIVE it is. If the tags cannot say,
        // prefer our SCORING cell, then the other end of the same HIVE.
        HiveGeometry.Cell high = hiveAim.highCell(primary, primaryTags, fallbackTags);
        HiveGeometry.Cell chosen;
        List<LimelightHiveTracker.Tag> chosenTags;
        boolean highTarget = false;
        if (high != null) {
            chosen = high;
            chosenTags = (high == primary) ? primaryTags : fallbackTags;
            highTarget = true;
        } else if (!primaryTags.isEmpty()) {
            chosen = primary;
            chosenTags = primaryTags;
        } else if (!fallbackTags.isEmpty()) {
            chosen = fallback;
            chosenTags = fallbackTags;
        } else {
            lastClusterMembers = 0;
            lastFrameBearingDeg = null;
            lastAimHigh = false;
            if (now - lastClusterFrameMs > AIM_SMOOTH_RESET_MS) clearAimSmoothing();
            return null;
        }

        Double frameBearing = hiveAim.centerBearing(chosenTags);
        if (frameBearing == null) {
            lastClusterMembers = 0;
            lastFrameBearingDeg = null;
            lastAimHigh = false;
            if (now - lastClusterFrameMs > AIM_SMOOTH_RESET_MS) clearAimSmoothing();
            return null;
        }

        if (chosen != lastAimCell || highTarget != lastAimHigh) {
            clearAimSmoothing();
            lastAimCell = chosen;
            lastAimHigh = highTarget;
        }
        lastClusterMembers = chosenTags.size();
        lastFrameBearingDeg = frameBearing;
        bearingWin[bearingNext] = lastFrameBearingDeg;
        bearingNext = (bearingNext + 1) % AIM_SMOOTH_FRAMES;
        if (bearingCount < AIM_SMOOTH_FRAMES) bearingCount++;
        lastClusterFrameMs = now;

        double windowed = 0.0;
        for (int i = 0; i < bearingCount; i++) windowed += bearingWin[i];
        return windowed / bearingCount;
    }

    private Double rangeToHive(LimelightHiveTracker tracker) {
        HiveGeometry.Cell primary = scoringCell();
        HiveGeometry.Cell fallback = primary.opposite();
        double primarySum = 0.0, fallbackSum = 0.0;
        int primaryFound = 0, fallbackFound = 0;

        for (LimelightHiveTracker.Tag t : tracker.recognize()) {
            if (Double.isNaN(t.rangeIn)) continue;
            if (t.cell == primary) {
                primarySum += t.rangeIn;
                primaryFound++;
            } else if (t.cell == fallback) {
                fallbackSum += t.rangeIn;
                fallbackFound++;
            }
        }

        if (primaryFound > 0) return primarySum / primaryFound;
        if (fallbackFound > 0) return fallbackSum / fallbackFound;
        return null;
    }

    /**
     * How many members of our cluster the last bearing was averaged from, for telemetry.
     * Zero means none were in view. Worth showing: it says whether "aimed" was decided
     * from the whole goal or from a single tag that happened to be detected.
     */
    private int lastClusterMembers = 0;

    /** Which side of our HIVE supplied the last bearing; null when none was in view. */
    private HiveGeometry.Cell lastAimCell = null;

    /** True when the last bearing targeted the UP CELL rather than the fallback. */
    private boolean lastAimHigh = false;

    /** Cluster-centre geometry shared by both aim paths. */
    private final HiveAim hiveAim = new HiveAim();

    private Double lastRangeIn = null;
    private long lastRangeMs = 0L;

    /**
     * This frame's raw cluster mean, before smoothing -- the value that used to step
     * straight into AutoAim. Null when the last frame saw none of the cluster. Shown
     * only so the window's work is visible: if this jumps and the smoothed value does
     * not, the window is doing its job.
     */
    private Double lastFrameBearingDeg = null;

    /** The rolling window of recent cluster means, and how much of it is filled. */
    private final double[] bearingWin = new double[AIM_SMOOTH_FRAMES];
    private int bearingCount = 0, bearingNext = 0;

    /** When the cluster was last actually seen, so a long gap can drop the window. */
    private long lastClusterFrameMs = 0L;

    /**
     * Forget the rolling window. Called when aim starts, for the same reason AutoAim is
     * reset then: an angle from before this press must not bias the first turn of it.
     */
    private void clearAimSmoothing() {
        bearingCount = 0;
        bearingNext = 0;
        lastFrameBearingDeg = null;
        lastAimCell = null;
        lastAimHigh = false;
        lastClusterMembers = 0;
    }

    /** "30, 31, 32, 33" -- for telemetry, so the pinned cluster is never a mystery. */
    private static String idList(HiveGeometry.Cell cell) {
        int[] ids = cell.memberIds();
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < ids.length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(ids[i]);
        }
        return sb.toString();
    }

    /** "+1.2" / "-3.4", or "--" for a bearing that is missing. Telemetry only. */
    private static String deg(Double v) {
        return (v == null || v.isNaN()) ? "--" : String.format(Locale.US, "%+.1f", v);
    }

    private static double deadband(double value) {
        return Math.abs(value) < DEADBAND ? 0.0 : value;
    }

    private static double square(double value) {
        return Math.copySign(value * value, value);
    }

    private static double clamp(double v, double lo, double hi) {
        if (v > hi) return hi;
        if (v < lo) return lo;
        return v;
    }
}
