package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * ADRC autonomous: replaces the Pedro follower with a cascaded controller.
 *
 *   path geometry -> carrot point -> desired robot-frame velocity
 *                 -> ADRC (forward, strafe, turn) -> mecanum mix -> motors
 *
 * The ADRC from ControlAlgorithm is first-order, so it controls VELOCITY.
 * Position is handled by the outer "carrot + speed profile" layer.
 *
 * Units: inches, radians, seconds. Your Pedro poses were in degrees, so the
 * Pose2.deg(...) helper converts them.
 */
@Autonomous(name = "ADRC Auto", group = "Auto")
public class AdrcAuto extends LinearOpMode {

    // =====================================================================
    // 1. WAYPOINTS (copied from your Pedro code)
    // =====================================================================
    static final Pose2 START = Pose2.deg(56, 8, 90);
    static final Pose2 PATH1_END = Pose2.deg(56, 20, 90);
    static final Pose2 PEN_STROKE = Pose2.deg(10.3343, 98.891, 106.5276);
    static final Pose2 PEN_STROKE_THROUGH = Pose2.deg(31.5814, 46.039, 0);

    // =====================================================================
    // 2. TUNING (starting guesses - identify b0 on your robot, see notes)
    // =====================================================================
    // Outer layer
    static final double V_MAX = 30.0;                    // in/s cruise speed
    static final double A_DECEL = 40.0;                  // in/s^2 braking profile
    static final double V_MIN = 4.0;                     // in/s floor so it doesn't stall short
    static final double LOOKAHEAD = 6.0;                 // in, how far ahead the carrot is
    static final double K_HEADING = 4.0;                 // rad/s of turn per rad of error
    static final double OMEGA_MAX = 4.0;                 // rad/s turn-rate cap
    static final double VEL_FILTER = 0.7;                // 0 = raw, closer to 1 = smoother

    // Finish conditions
    static final double POS_TOL = 1.0;                   // in
    static final double HEADING_TOL = Math.toRadians(3); // rad
    static final double VEL_TOL = 3.0;                   // in/s
    static final double SEGMENT_TIMEOUT = 8.0;           // s

    // Wall / stall protection
    static final double STALL_POWER = 0.35;              // commanded power that should be moving us
    static final double STALL_SPEED = 2.0;               // in/s: below this while pushing = stuck
    static final double STALL_TURN_POWER = 0.35;         // same idea for turning
    static final double STALL_OMEGA = 0.15;              // rad/s
    static final double STALL_TIME = 0.4;                // s of being stuck before we give up
    static final double STALL_GRACE = 0.4;               // s after segment start to ignore (accelerating)
    static final double MAX_POWER = 0.9;                 // cap on ADRC output
    static final double DISTURBANCE_FRACTION = 0.4;      // |z2| limit as a fraction of b0

    // ADRC: b0 = acceleration (units/s^2) produced by full power
    static final double B0_FWD = 200.0;                  // in/s^2 per 1.0 power
    static final double B0_STRAFE = 150.0;               // strafing is usually weaker
    static final double B0_TURN = 40.0;                  // rad/s^2 per 1.0 power
    static final double WC_TRANS = 12.0;                 // controller bandwidth
    static final double WO_TRANS = 40.0;                 // observer bandwidth (3-5x wc)
    static final double WC_TURN = 12.0;
    static final double WO_TURN = 40.0;

    // =====================================================================
    // 3. HARDWARE + STATE
    // =====================================================================
    private DcMotorEx fl, fr, bl, br;

    private ControlAlgorithm.AdrcController adrcFwd =
            new ControlAlgorithm.AdrcController(B0_FWD, WO_TRANS, WC_TRANS);
    private ControlAlgorithm.AdrcController adrcStrafe =
            new ControlAlgorithm.AdrcController(B0_STRAFE, WO_TRANS, WC_TRANS);
    private ControlAlgorithm.AdrcController adrcTurn =
            new ControlAlgorithm.AdrcController(B0_TURN, WO_TURN, WC_TURN);

    // Velocity estimate (field frame), from differentiating pose
    private double vxField = 0, vyField = 0, omega = 0;
    private Pose2 prevPose = null;
    private double prevTime = 0;

    enum Result { ARRIVED, STALLED, TIMEOUT }

    private void configureAdrc() {
        adrcFwd.setOutputLimit(MAX_POWER);
        adrcStrafe.setOutputLimit(MAX_POWER);
        adrcTurn.setOutputLimit(MAX_POWER);
        adrcFwd.setDisturbanceLimit(DISTURBANCE_FRACTION * B0_FWD);
        adrcStrafe.setDisturbanceLimit(DISTURBANCE_FRACTION * B0_STRAFE);
        adrcTurn.setDisturbanceLimit(DISTURBANCE_FRACTION * B0_TURN);
    }

    @Override
    public void runOpMode() {
        initHardware();
        configureAdrc();

        // Build the paths (see PolylinePath below)
        PolylinePath path1 = PolylinePath.line(START, PATH1_END);
        PolylinePath penStroke = PolylinePath.through(PATH1_END, PEN_STROKE_THROUGH, PEN_STROKE);

        // IMPORTANT: tell your localizer the start pose (56, 8, 90 deg) here.

        waitForStart();

        Result r1 = followPath(path1, "path1");
        if (r1 == Result.STALLED) {
            // Hit something. Decide what you want here: skip ahead (below), or return.
            telemetry.addLine("path1 stalled - continuing");
            telemetry.update();
        }

        Result r2 = followPath(penStroke, "penStroke");
        if (r2 == Result.STALLED) {
            telemetry.addLine("penStroke stalled");
            telemetry.update();
        }

        stopDrive();
    }

    // =====================================================================
    // 4. LOCALIZER HOOK - wire this to whatever you use for odometry
    // =====================================================================
    private Pose2 readPose() {
        // Example if you keep Pedro's localizer (verify names for your version):
        //   follower.updatePose();               // update localizer only, don't follow
        //   Pose p = follower.getPose();
        //   return new Pose2(p.getX(), p.getY(), p.getHeading());
        //
        // Heading must be in RADIANS, field coordinates in inches.
        throw new UnsupportedOperationException("Wire readPose() to your localizer.");
    }

    // =====================================================================
    // 5. THE FOLLOWER
    // =====================================================================
    private Result followPath(PolylinePath path, String name) {
        adrcFwd.reset();
        adrcStrafe.reset();
        adrcTurn.reset();
        path.resetProgress();
        prevPose = null;

        double segStart = getRuntime();
        double stallStart = -1;
        double endX = path.pointX(path.length());
        double endY = path.pointY(path.length());
        double endHeading = path.headingAt(path.length());

        while (opModeIsActive()) {
            double t = getRuntime();
            Pose2 pose = readPose();
            updateVelocityEstimate(pose, t);

            // --- Outer layer: where am I on the path, where is the carrot? ---
            double s = path.project(pose.x, pose.y);
            double remaining = Math.max(0.0, path.length() - s);
            double sCarrot = Math.min(path.length(), s + LOOKAHEAD);
            double cx = path.pointX(sCarrot);
            double cy = path.pointY(sCarrot);

            double dx = cx - pose.x;
            double dy = cy - pose.y;
            double dist = Math.hypot(dx, dy);
            double distEnd = Math.hypot(endX - pose.x, endY - pose.y);

            // Speed profile: cruise, then brake so we arrive near zero speed
            double speed = Math.min(V_MAX, Math.sqrt(2.0 * A_DECEL * remaining));
            speed = Math.max(speed, V_MIN);
            if (distEnd < POS_TOL * 0.5) speed = 0.0;

            double vRefX = 0, vRefY = 0;
            if (dist > 1e-6) {
                vRefX = speed * dx / dist;
                vRefY = speed * dy / dist;
            }

            // --- Rotate reference and measurement into the ROBOT frame ---
            double cosH = Math.cos(pose.heading);
            double sinH = Math.sin(pose.heading);

            double refFwd = cosH * vRefX + sinH * vRefY;
            double refLeft = -sinH * vRefX + cosH * vRefY;
            double measFwd = cosH * vxField + sinH * vyField;
            double measLeft = -sinH * vxField + cosH * vyField;

            // Heading: P on angle gives a turn-rate reference for the turn ADRC
            double headingTarget = path.headingAt(sCarrot);
            double headingErr = wrap(headingTarget - pose.heading);
            double omegaRef = clamp(K_HEADING * headingErr, -OMEGA_MAX, OMEGA_MAX);

            // --- Inner layer: ADRC on each velocity ---
            double uFwd = adrcFwd.update(refFwd, measFwd, t);
            double uLeft = adrcStrafe.update(refLeft, measLeft, t);
            double uTurn = adrcTurn.update(omegaRef, omega, t);

            // --- Wall / stall protection ---
            // Pushing hard but not moving for a while = something is in the way.
            double speedNow = Math.hypot(vxField, vyField);
            boolean transStuck = Math.hypot(uFwd, uLeft) > STALL_POWER && speedNow < STALL_SPEED;
            boolean turnStuck = Math.abs(uTurn) > STALL_TURN_POWER && Math.abs(omega) < STALL_OMEGA;

            if ((t - segStart) > STALL_GRACE && (transStuck || turnStuck)) {
                if (stallStart < 0) stallStart = t;
                if ((t - stallStart) > STALL_TIME) {
                    stopDrive();
                    return Result.STALLED;
                }
            } else {
                stallStart = -1;
            }

            drive(uFwd, uLeft, uTurn);

            telemetry.addData("segment", name);
            telemetry.addData("s / length", "%.1f / %.1f", s, path.length());
            telemetry.addData("dist to end", "%.2f", distEnd);
            telemetry.addData("heading err (deg)", "%.1f", Math.toDegrees(headingErr));
            telemetry.addData("disturbance fwd/strafe/turn", "%.1f / %.1f / %.1f",
                    adrcFwd.getEstimatedDisturbance(),
                    adrcStrafe.getEstimatedDisturbance(),
                    adrcTurn.getEstimatedDisturbance());
            telemetry.update();

            // --- Finished? ---
            boolean arrived = distEnd < POS_TOL
                    && Math.abs(wrap(endHeading - pose.heading)) < HEADING_TOL
                    && speedNow < VEL_TOL;
            if (arrived) {
                stopDrive();
                return Result.ARRIVED;
            }
            if ((t - segStart) > SEGMENT_TIMEOUT) {
                stopDrive();
                return Result.TIMEOUT;
            }
        }

        stopDrive();
        return Result.TIMEOUT; // OpMode was stopped
    }

    private void updateVelocityEstimate(Pose2 pose, double t) {
        if (prevPose != null) {
            double dt = t - prevTime;
            if (dt > 1e-4) {
                double rawVx = (pose.x - prevPose.x) / dt;
                double rawVy = (pose.y - prevPose.y) / dt;
                double rawOmega = wrap(pose.heading - prevPose.heading) / dt;
                vxField = VEL_FILTER * vxField + (1 - VEL_FILTER) * rawVx;
                vyField = VEL_FILTER * vyField + (1 - VEL_FILTER) * rawVy;
                omega = VEL_FILTER * omega + (1 - VEL_FILTER) * rawOmega;
            }
        }
        prevPose = pose;
        prevTime = t;
    }

    // =====================================================================
    // 6. MECANUM DRIVE
    // =====================================================================
    private void initHardware() {
        fl = hardwareMap.get(DcMotorEx.class, "leftFront");
        fr = hardwareMap.get(DcMotorEx.class, "rightFront");
        bl = hardwareMap.get(DcMotorEx.class, "leftBack");
        br = hardwareMap.get(DcMotorEx.class, "rightBack");

        // Adjust to match YOUR robot, then verify on blocks
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** forward +, left +, turn counter-clockwise +. */
    private void drive(double fwd, double left, double turnCcw) {
        double x = -left;      // classic mecanum formula treats +x as strafe RIGHT
        double rx = -turnCcw;  // ...and +rx as clockwise

        double pFl = fwd + x + rx;
        double pBl = fwd - x + rx;
        double pFr = fwd - x - rx;
        double pBr = fwd + x - rx;

        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(pFl), Math.abs(pBl)),
                        Math.max(Math.abs(pFr), Math.abs(pBr))));

        fl.setPower(pFl / max);
        bl.setPower(pBl / max);
        fr.setPower(pFr / max);
        br.setPower(pBr / max);
    }

    private void stopDrive() {
        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
    }

    // =====================================================================
    // 7. HELPERS
    // =====================================================================
    static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    static double wrap(double a) {
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    static class Pose2 {
        final double x, y, heading; // inches, inches, radians

        Pose2(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }

        static Pose2 deg(double x, double y, double headingDegrees) {
            return new Pose2(x, y, Math.toRadians(headingDegrees));
        }
    }

    /**
     * A path stored as a dense polyline so we can project the robot onto it,
     * look ahead by arc length, and ask for the heading at any point.
     */
    static class PolylinePath {
        enum HeadingMode { TANGENT, LINEAR }

        private final double[] x, y, s;
        private final HeadingMode mode;
        private final double h0, h1;
        private int searchIdx = 0;

        PolylinePath(double[] x, double[] y, HeadingMode mode, double h0, double h1) {
            this.x = x;
            this.y = y;
            this.mode = mode;
            this.h0 = h0;
            this.h1 = h1;
            this.s = new double[x.length];
            for (int i = 1; i < x.length; i++) {
                s[i] = s[i - 1] + Math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
            }
        }

        /** Straight line with heading swept from a.heading to b.heading. */
        static PolylinePath line(Pose2 a, Pose2 b) {
            return new PolylinePath(
                    new double[]{a.x, b.x}, new double[]{a.y, b.y},
                    HeadingMode.LINEAR, a.heading, b.heading);
        }

        /**
         * Smooth curve that starts at a, passes through via, ends at b, with the
         * robot facing along the tangent. Built as a quadratic Bezier whose
         * control point is chosen so the curve hits 'via' at its midpoint.
         */
        static PolylinePath through(Pose2 a, Pose2 via, Pose2 b) {
            double cx = 2.0 * via.x - 0.5 * (a.x + b.x);
            double cy = 2.0 * via.y - 0.5 * (a.y + b.y);

            int n = 60;
            double[] px = new double[n + 1];
            double[] py = new double[n + 1];
            for (int i = 0; i <= n; i++) {
                double t = (double) i / n;
                double u = 1.0 - t;
                px[i] = u * u * a.x + 2 * u * t * cx + t * t * b.x;
                py[i] = u * u * a.y + 2 * u * t * cy + t * t * b.y;
            }
            return new PolylinePath(px, py, HeadingMode.TANGENT, 0, 0);
        }

        double length() {
            return s[s.length - 1];
        }

        void resetProgress() {
            searchIdx = 0;
        }

        /** Arc length of the point on the path closest to (px, py), never moving backward. */
        double project(double px, double py) {
            int lastSeg = x.length - 2;
            int hi = Math.min(lastSeg, searchIdx + 15);

            double best = Double.MAX_VALUE;
            double bestS = s[searchIdx];
            int bestI = searchIdx;

            for (int i = searchIdx; i <= hi; i++) {
                double dx = x[i + 1] - x[i];
                double dy = y[i + 1] - y[i];
                double len2 = dx * dx + dy * dy;
                double t = len2 == 0 ? 0 : clamp(((px - x[i]) * dx + (py - y[i]) * dy) / len2, 0, 1);
                double qx = x[i] + t * dx;
                double qy = y[i] + t * dy;
                double d = Math.hypot(px - qx, py - qy);
                if (d < best) {
                    best = d;
                    bestI = i;
                    bestS = s[i] + t * Math.sqrt(len2);
                }
            }
            searchIdx = bestI;
            return bestS;
        }

        private int segmentAt(double sq) {
            double q = clamp(sq, 0, length());
            int i = 0;
            while (i < s.length - 2 && s[i + 1] < q) i++;
            return i;
        }

        double pointX(double sq) {
            return interp(x, sq);
        }

        double pointY(double sq) {
            return interp(y, sq);
        }

        private double interp(double[] v, double sq) {
            double q = clamp(sq, 0, length());
            int i = segmentAt(q);
            double segLen = s[i + 1] - s[i];
            double t = segLen == 0 ? 0 : (q - s[i]) / segLen;
            return v[i] + t * (v[i + 1] - v[i]);
        }

        double headingAt(double sq) {
            if (mode == HeadingMode.LINEAR) {
                double frac = length() == 0 ? 1.0 : clamp(sq / length(), 0, 1);
                return h0 + wrap(h1 - h0) * frac;
            }
            int i = segmentAt(sq);
            return Math.atan2(y[i + 1] - y[i], x[i + 1] - x[i]);
        }
    }
}