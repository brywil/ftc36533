package org.firstinspires.ftc.teamcode;

/**
 * The shooter's state machine, separate from any one OpMode's button layout.
 *
 * Both drive TeleOps need to shoot, and {@link ShooterOpMode} does too. Copying the
 * arm / manual-vs-auto / spin-up-gate / feed logic into each would be three places to
 * fix the same bug -- the same reason the HIVE gate lives in {@link HiveGate}. So the
 * logic is here once, and each OpMode only decides which buttons call these methods.
 *
 * WHAT THIS OWNS
 *   - whether the launcher is armed
 *   - AUTO (velocity from the measured table and the tag range) vs MANUAL (fixed velocity)
 *   - the spin-up guard: a ball is never fed into a wheel that has not reached speed
 *   - the feed request, gated on that guard
 *
 * WHAT IT DOES NOT OWN
 *   - reading the gamepad (the OpMode decides which button means what)
 *   - the camera (the OpMode passes in a range, or null)
 *   - the table itself (that is {@link Shooter})
 *
 * THE SPIN-UP GUARD IS A MEASUREMENT, NOT A TIMER. The launcher has an encoder, so
 * {@link Shooter#isSpunUp()} asks the wheel how fast it is actually going. That is
 * strictly better than the open-loop timer this class used to run: it does not care
 * how the wheel was loaded or what the battery is doing.
 *
 * CAMERA-OPTIONAL. If there is no camera, AUTO can never answer, so MANUAL is the only
 * useful mode; {@link #fallBackToManual()} selects it. A caller that knows the camera
 * is missing should call that once at init.
 */
public class ShooterControls {

    /**
     * Starting manual velocity, and the step the tune buttons move it by. This is the
     * TELEOP's base speed on a first run; after that the teleop loads the driver's last
     * saved value, so an already-saved speed still wins until the saved settings are
     * cleared or retuned with the dpad. Autonomous pins its own LAUNCH_VELOCITY, so this
     * does not change an auto. 1190 is the straight-on speed measured on 2026-11-30.
     * The tune buttons move it in 10-tick steps.
     */
    public static final double DEFAULT_MANUAL_VELOCITY = 1190.0;
    public static final double MANUAL_STEP = 10.0;

    /** Full-power forward feed. Autonomous and anything that does not lower it uses this. */
    public static final double FULL_FEED_POWER = 1.0;

    /**
     * Forward feed duty the TeleOp uses, 0..1. Half speed feeds balls more gently; the
     * autonomous keeps FULL_FEED_POWER because its timing is tuned for full flow. Reverse
     * is never scaled.
     */
    public static final double TELEOP_FEED_POWER = 0.5;

    private final Shooter shooter;

    private boolean armed = false;
    private boolean manual = false;
    private double manualVelocity = DEFAULT_MANUAL_VELOCITY;

    /** Forward power granted by requestFeed(). Autonomous leaves this at full. */
    private double forwardFeedPower = FULL_FEED_POWER;

    /**
     * Fraction of the asked speed the wheel must reach before a feed may START.
     * Default 0.9 (the match autos and TeleOp).
     */
    private double spinUpFraction = 0.9;

    /**
     * Feed recovery: after a ball drops the wheel, stop the windmill until the wheel is
     * back near the asked speed. Feeding the next ball into a recovering heavy wheel is
     * what makes later shots slow/inconsistent.
     */
    private static final double FEED_RECOVER_FRACTION = 0.95;

    /**
     * The feed resumes only when the wheel is back near the asked speed, and not before
     * FEED_RECOVER_MIN_MS has passed.
     *
     * WHY AN UPPER BOUND AT ALL. A ball leaves the wheel dipping, and the velocity loop
     * then OVERSHOOTS above the asked speed before settling. Resuming on ">= 98%" alone
     * fed the next ball during that overshoot, so shots came out long -- and worse on a
     * full battery, which has the voltage headroom to overshoot hard.
     *
     * WHY IT IS NOW 1.06, NOT 1.02. At +-2% the wheel spends real time just OUTSIDE the
     * band (a heavier flywheel does not settle to within 2% of an arbitrary target), so
     * the feed toggles on and off at the loop rate -- the "starts, stops, very jittery"
     * the drivers saw. +6% still rejects the overshoot peak but is not a trap.
     *
     * WHY A MINIMUM PAUSE. Even with a wide band, a wheel sitting on the 95% line and
     * reading noise around it would chatter. FEED_RECOVER_MIN_MS makes every pause at
     * least long enough for the servo to be visibly on or off instead of buzzing.
     */
    private static final double FEED_READY_LOW = 0.98;
    private static final double FEED_READY_HIGH = 1.06;

    /** Shortest recovery pause, ms. Below this the windmill never gets going again. */
    private static final long FEED_RECOVER_MIN_MS = 150;

    /**
     * The wheel must also not be ABOVE this fraction of the asked speed before a feed
     * STARTS (isFeedReady). A fresh pack overshoots on spin-up; feeding at the peak of
     * that overshoot is the same long-shot problem as above. 10% is a wild overshoot,
     * not the normal ring of the loop.
     */
    private static final double FEED_START_MAX_FRACTION = 1.10;

    private static final long FEED_RECOVER_MAX_MS = 1500;
    private boolean recovering = false;
    private long recoverStartMs = 0L;

    /**
     * How long the AUTOS leave the gate open after their feed phase ends, so the blade
     * does not close onto a ball still halfway through the throat. The autos have no
     * driver watching the blade, so they keep the full delay.
     *
     * The TELEOP uses {@link #TELEOP_GATE_CLOSE_DELAY_MS} instead: much shorter, because
     * the driver is watching and a long tail feels like the gate is lagging.
     */
    public static final long GATE_CLOSE_DELAY_MS = 500;

    /**
     * Teleop tail after the shoot button is released, in ms.
     *
     * 100 ms, not 0: an instant close can catch a ball that is still clearing the throat
     * and jam it, which is the problem this delay was introduced for. 100 ms is short
     * enough that the gate still reads as following the button.
     */
    private static final long TELEOP_GATE_CLOSE_DELAY_MS = 100;

    /** The gate stays held open until this time (ms, System.currentTimeMillis). */
    private long gateHoldUntilMs = 0L;

    /**
     * Trim added to the table's AUTO speed, ticks/s. Lets the driver walk the speed up
     * or down WITHOUT leaving AUTO, so it works while a tag is in view -- which is
     * exactly when the table is in charge and the plain manual dpad was being ignored.
     * The effective speed (table + trim) is what telemetry shows, so it can be written
     * back into the table as a measured point.
     */
    private double autoTrimVelocity = 0.0;

    /** The range last seen by update(), for telemetry. NaN when there was none. */
    private double lastRangeIn = Double.NaN;

    /** Feed power sent last, -1..1. */
    private double feedPower = 0.0;

    public ShooterControls(Shooter shooter) {
        this.shooter = shooter;
    }

    public Shooter shooter() { return shooter; }

    // --- arm ----------------------------------------------------------------

    public void toggleArm() { armed = !armed; if (!armed) shooter.stopLauncher(); }
    public void setArmed(boolean on) { armed = on; if (!armed) shooter.stopLauncher(); }
    public boolean isArmed() { return armed; }

    // --- AUTO / MANUAL ------------------------------------------------------

    public void toggleManual() { manual = !manual; }
    public void setManual(boolean on) { manual = on; }
    public boolean isManual() { return manual; }

    /** MANUAL is the only mode that can work with no camera; select it. */
    public void fallBackToManual() { manual = true; }

    public double getManualVelocity() { return manualVelocity; }

    /** Set the MANUAL speed directly -- e.g. Autonomous pinning a known-good value. */
    public void setManualVelocity(double velocity) { manualVelocity = Math.max(0.0, velocity); }

    public void nudgeManualVelocity(double delta) {
        manualVelocity = Math.max(0.0, manualVelocity + delta);
    }



    /**
     * Trim the AUTO (table) speed by delta ticks/s, without leaving AUTO. This is how
     * the dpad keeps working while the Limelight has a tag: the table still sets the
     * range-based speed, and this corrects it from what the driver sees.
     */
    public void nudgeAutoTrim(double delta) { autoTrimVelocity += delta; }

    /** Trim currently applied to the table speed, ticks/s. */
    public double getAutoTrimVelocity() { return autoTrimVelocity; }

    /** Set the AUTO trim directly -- e.g. restoring the driver's saved setting. */
    public void setAutoTrim(double trim) { autoTrimVelocity = trim; }

    /** Drop the trim, e.g. when starting a new calibration or after pasting it in. */
    public void clearAutoTrim() { autoTrimVelocity = 0.0; }

    // --- per-loop update ----------------------------------------------------

    /**
     * Compute and apply the launcher velocity for this loop.
     *
     * @param rangeIn distance to the target tag in inches, or null when there is no
     *                usable reading (no camera, no tag, no 3D pose).
     */
    public void update(Double rangeIn) {
        lastRangeIn = (rangeIn == null) ? Double.NaN : rangeIn;

        double targetVelocity;
        if (!armed) {
            targetVelocity = 0.0;
        } else if (manual) {
            targetVelocity = manualVelocity;
        } else if (rangeIn != null) {
            Double fromTable = shooter.rangeToVelocity(rangeIn);
            // null means the table has too few measured points -- do not guess. The trim
            // cannot invent a speed, so it only applies when the table answered.
            targetVelocity = (fromTable == null)
                    ? 0.0 : Math.max(0.0, fromTable + autoTrimVelocity);
        } else {
            targetVelocity = 0.0;   // AUTO with no range: refuse rather than guess
        }

        shooter.setVelocity(targetVelocity);
    }

    /** The wheel's measured speed, ticks per second. */
    public double getVelocity() { return shooter.getVelocity(); }

    /** What the wheel was asked to hold, ticks per second. */
    public double getCommandedVelocity() { return shooter.getCommandedVelocity(); }

    /** True when the wheel is actually at speed (a measurement, not a timer). */
    public boolean isSpunUp() { return shooter.isSpunUp(); }

    /**
     * True when the wheel is fast enough to START a feed at this mode's threshold, and
     * not ABOVE the overshoot ceiling.
     *
     * The upper bound is deliberate: a fresh pack overshoots past the asked speed on
     * spin-up, and a feed started at the top of that overshoot throws the ball long. A
     * wheel still climbing is below the ceiling and passes as before.
     */
    public boolean isFeedReady() {
        double asked = shooter.getCommandedVelocity();
        if (asked <= 0.0) return false;
        double actual = shooter.getVelocity();
        return actual >= Math.max(Shooter.MIN_LAUNCH_VELOCITY, asked * spinUpFraction)
                && actual <= asked * FEED_START_MAX_FRACTION;
    }

    /** 0.0 = only the clean-launch floor; 0.9 = within 10% of the asked speed. */
    public void setSpinUpFraction(double fraction) {
        spinUpFraction = Math.max(0.0, Math.min(1.0, fraction));
    }

    public double getLastRangeIn() { return lastRangeIn; }

    // --- feed ---------------------------------------------------------------

    /**
     * Set the forward power used when requestFeed() grants a feed. TeleOp lowers this so
     * balls feed gently; autonomous leaves it at {@link #FULL_FEED_POWER}. Reverse is not
     * affected -- it is always full power.
     */
    public void setForwardFeedPower(double power) {
        forwardFeedPower = Math.max(0.0, Math.min(1.0, power));
    }

    /** The forward power requestFeed() will use. */
    public double getForwardFeedPower() { return forwardFeedPower; }

    /**
     * Request a feed. Forward only STARTS on a wheel that is measured near the asked
     * speed, so a cold wheel never gets a ball; reverse (clearing a jam) always works.
     *
     * AFTER EACH BALL, PAUSE AND LET THE WHEEL RECOVER. A ball always drops the wheel;
     * the old "keep feeding until it falls to MIN_LAUNCH_VELOCITY" rule fed the next
     * ball into a wheel that was still recovering, which is what made the later shots
     * slow and inconsistent -- especially with the weighted flywheel. Stop the windmill
     * when the wheel falls below 95% of asked, and resume at 98% (or after 1.5 s, so a
     * genuinely weak pack still feeds rather than stalling forever).
     *
     * THE GATE STAYS OPEN THROUGH THE PAUSE. The pause is a stop of the WINDMILL, not
     * the end of shooting: a ball is usually already in the throat when it starts, and
     * dropping the gate onto it is what jammed the feed. So the gate is held open while
     * the feed is requested (moving forward, paused for recovery, or reversing) and it
     * closes the moment the request goes away -- see the hold below.
     */
    public void requestFeed(boolean feed, boolean reverse) {
        double p = 0.0;
        if (reverse) {
            recovering = false;
            p = -1.0;   // reverse wins over a feed: that is what a jam deserves
        } else if (feed) {
            double asked = shooter.getCommandedVelocity();
            double actual = shooter.getVelocity();
            boolean running = feedPower > 0;

            if (running) {
                long now = System.currentTimeMillis();
                if (actual < asked * FEED_RECOVER_FRACTION && !recovering) {
                    recovering = true;
                    recoverStartMs = now;
                } else if (recovering
                        && now - recoverStartMs >= FEED_RECOVER_MIN_MS
                        && actual >= asked * FEED_READY_LOW
                        && actual <= asked * FEED_READY_HIGH) {
                    // Back near the asked speed, over the minimum pause. The pause is
                    // never shorter than FEED_RECOVER_MIN_MS, so the windmill cannot
                    // chatter on and off at the loop rate.
                    recovering = false;
                }
                if (recovering && now - recoverStartMs >= FEED_RECOVER_MAX_MS) {
                    recovering = false;
                }
                p = recovering ? 0.0 : forwardFeedPower;
            } else if (recovering) {
                if ((actual >= asked * FEED_READY_LOW && actual <= asked * FEED_READY_HIGH)
                        || System.currentTimeMillis() - recoverStartMs >= FEED_RECOVER_MAX_MS) {
                    recovering = false;
                    p = isFeedReady() ? forwardFeedPower : 0.0;
                }
            } else {
                p = isFeedReady() ? forwardFeedPower : 0.0;
            }
        } else {
            recovering = false;
        }
        feedPower = p;

        // SHORT TAIL, NOT NONE. The gate is held open while a feed is REQUESTED -- through
        // the windmill's run, through a recovery pause (the windmill is off but we are
        // still shooting), and while reverse is held -- and for
        // TELEOP_GATE_CLOSE_DELAY_MS after the request goes away. 100 ms is long enough
        // that the blade does not come down on a ball still clearing the throat, and
        // short enough that the gate follows the button. The deadline is set BEFORE
        // setFeed() so the gate never closes for one loop and reopens.
        long now = System.currentTimeMillis();
        if ((feed && (p != 0.0 || recovering)) || reverse) {
            gateHoldUntilMs = now + TELEOP_GATE_CLOSE_DELAY_MS;
        }
        shooter.holdGateOpen(now < gateHoldUntilMs);
        shooter.setFeed(p);
    }

    public double getFeedPower() { return feedPower; }

    /** Everything off. Call when the OpMode ends. */
    public void stop() {
        gateHoldUntilMs = 0L;
        shooter.stop();
    }

    // --- telemetry helpers --------------------------------------------------

    /** "OFF", "MANUAL", "TABLE", "NO RANGE", or "NO TABLE" -- why the speed is what it is. */
    public String velocitySource() {
        if (!armed) return "OFF";
        if (manual) return "MANUAL";
        if (Double.isNaN(lastRangeIn)) return "NO RANGE";
        return shooter.rangeToVelocity(lastRangeIn) == null ? "NO TABLE" : "TABLE";
    }

    /** "RUNNING", "REVERSE", "ready", or "held". */
    public String feedState() {
        if (feedPower > 0) return "RUNNING";
        if (feedPower < 0) return "REVERSE";
        if (recovering) return "recovering";
        return isFeedReady() ? "ready" : "held";
    }
}
