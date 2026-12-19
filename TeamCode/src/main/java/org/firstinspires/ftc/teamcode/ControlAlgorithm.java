package org.firstinspires.ftc.teamcode;

/**
 * Collection of simple feedback controllers for FTC mechanisms.
 * All controllers share the same call pattern:
 *
 *     double power = controller.update(reference, measurement, timeSeconds);
 *
 * and return an output in the legal FTC power range [-1.0, 1.0] unless
 * custom output limits are set.
 */
public class ControlAlgorithm {

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    // =====================================================================
    // ADRC: Active Disturbance Rejection Control (first-order plant)
    // =====================================================================
    // Designed for plants of the form  y' = f + b0 * u,  such as motor
    // VELOCITY. For position control you need a second-order ESO instead.
    // b0 must be in (measurement units / second) per unit of output.
    public static class AdrcController {

        // Upper bound on dt so a long loop stall can't blow up the observer
        private static final double MAX_DT = 0.1;

        // --- Tuning Variables ---
        private volatile double b0;      // Control gain parameter
        private volatile double omega_o; // Observer bandwidth
        private volatile double omega_c; // Controller bandwidth

        // --- Gains & States ---
        private double l1, l2;  // First & second observer gains (ESO)
        private double z1 = 0;  // State estimate (velocity)
        private double z2 = 0;  // Total disturbance estimate

        private double lastTime = 0;
        private boolean initialized = false;
        private double lastControlEffort = 0;

        // --- Safety limits ---
        private double outputLimit = 1.0;                    // max |u|
        private double disturbanceLimit = Double.MAX_VALUE;  // max |z2| (same units as b0)

        public AdrcController(double b0, double omega_o, double omega_c) {
            setB0(b0);
            setTuning(omega_o, omega_c);
        }

        public void setB0(double b0) {
            if (b0 == 0.0) {
                throw new IllegalArgumentException("b0 must not be zero.");
            }
            this.b0 = b0;
        }

        /** Caps |output|. Use < 1.0 to limit how hard the controller can push. */
        public void setOutputLimit(double limit) {
            outputLimit = clamp(Math.abs(limit), 0.0, 1.0);
        }

        /**
         * Caps |z2|, the estimated disturbance. Without this, a blocked mechanism (robot
         * against a wall) makes the observer "explain" the missing motion as an ever-growing
         * disturbance, and the controller adds more and more force to cancel it.
         * A good value is about 0.3 to 0.5 times b0.
         */
        public void setDisturbanceLimit(double limit) {
            disturbanceLimit = Math.abs(limit);
            z2 = clamp(z2, -disturbanceLimit, disturbanceLimit);
        }

        public void setTuning(double omega_o, double omega_c) {
            this.omega_o = omega_o;
            this.omega_c = omega_c;
            this.l1 = 2 * omega_o;
            this.l2 = omega_o * omega_o;
        }

        public void reset() {
            z1 = 0;
            z2 = 0;
            initialized = false;
            lastControlEffort = 0;
        }

        public double update(double reference, double measurement, double currentTimeSeconds) {
            if (!initialized) {
                lastTime = currentTimeSeconds;
                z1 = measurement;
                z2 = 0;
                initialized = true;
                return 0.0;
            }

            double dt = currentTimeSeconds - lastTime;
            if (dt <= 0.0) {
                // Bad timestamp: don't integrate the observer with a made-up step
                return lastControlEffort;
            }
            lastTime = currentTimeSeconds;
            if (dt > MAX_DT) dt = MAX_DT;

            // Extended state observer, driven by the actual (clamped) last output
            double error_o = measurement - z1;

            double z1_dot = z2 + b0 * lastControlEffort + l1 * error_o;
            double z2_dot = l2 * error_o;

            z1 += z1_dot * dt;
            z2 += z2_dot * dt;
            z2 = clamp(z2, -disturbanceLimit, disturbanceLimit);

            // Control law: P on the estimated state, then cancel the disturbance
            double e_c = reference - z1;
            double u0 = omega_c * e_c;

            double u = clamp((u0 - z2) / b0, -outputLimit, outputLimit);

            lastControlEffort = u;
            return u;
        }

        public double getEstimatedState() {
            return z1;
        }

        public double getEstimatedDisturbance() {
            return z2;
        }
    }

    // =====================================================================
    // PID: Proportional Integral Derivative
    // =====================================================================
    // - Derivative is taken on the MEASUREMENT (no kick on setpoint changes)
    // - Optional low-pass filter on the derivative (setDerivativeFilter)
    // - Integral limit plus conditional-integration anti-windup
    // - Configurable output limits
    public static class PidController {

        // --- Tuning Variables ---
        private volatile double kp; // Proportional gain
        private volatile double ki; // Integral gain
        private volatile double kd; // Derivative gain

        // --- Limits & filtering ---
        private double integralLimit = 1.0;
        private double outputMin = -1.0;
        private double outputMax = 1.0;
        private double derivativeAlpha = 0.0; // 0 = no filter, closer to 1 = smoother

        // --- Math States ---
        private double integral = 0.0;
        private double lastError = 0.0;
        private double lastMeasurement = 0.0;
        private double filteredDerivative = 0.0;
        private double lastOutput = 0.0;
        private double lastTime = 0.0;
        private boolean initialized = false;

        public PidController(double kp, double ki, double kd) {
            setTuning(kp, ki, kd);
        }

        public void setTuning(double kp, double ki, double kd) {
            this.kp = kp;
            this.ki = ki;
            this.kd = kd;
        }

        public void setIntegralLimit(double limit) {
            integralLimit = Math.abs(limit);
            integral = clamp(integral, -integralLimit, integralLimit);
        }

        public void setOutputLimits(double min, double max) {
            if (min > max) {
                throw new IllegalArgumentException(
                        "Minimum output must not exceed maximum output.");
            }
            outputMin = min;
            outputMax = max;
            lastOutput = clamp(lastOutput, outputMin, outputMax);
        }

        /** alpha in [0, 1). 0 disables filtering; 0.8 is a reasonable starting point. */
        public void setDerivativeFilter(double alpha) {
            if (alpha < 0.0 || alpha >= 1.0) {
                throw new IllegalArgumentException("Filter alpha must be in [0, 1).");
            }
            derivativeAlpha = alpha;
        }

        /** Erases accumulated state, e.g. when switching modes. */
        public void reset() {
            integral = 0.0;
            lastError = 0.0;
            lastMeasurement = 0.0;
            filteredDerivative = 0.0;
            lastOutput = 0.0;
            lastTime = 0.0;
            initialized = false;
        }

        public double update(double reference, double measurement, double currentTimeSeconds) {
            double error = reference - measurement;

            if (!initialized) {
                lastTime = currentTimeSeconds;
                lastMeasurement = measurement;
                lastError = error; // prevents a derivative spike on the next step
                initialized = true;
                return 0.0;
            }

            double dt = currentTimeSeconds - lastTime;
            if (dt <= 0.0) {
                return lastOutput; // bad timestamp: hold previous output
            }
            lastTime = currentTimeSeconds;

            // Derivative on measurement, optionally low-pass filtered
            double rawDerivative = -(measurement - lastMeasurement) / dt;
            filteredDerivative =
                    derivativeAlpha * filteredDerivative + (1.0 - derivativeAlpha) * rawDerivative;
            lastMeasurement = measurement;

            // Conditional integration: skip integrating if it would push further into saturation
            double candidateIntegral =
                    clamp(integral + error * dt, -integralLimit, integralLimit);
            double candidateOutput =
                    kp * error + ki * candidateIntegral + kd * filteredDerivative;

            boolean pushingHigh = candidateOutput > outputMax && error * ki > 0.0;
            boolean pushingLow = candidateOutput < outputMin && error * ki < 0.0;

            if (!pushingHigh && !pushingLow) {
                integral = candidateIntegral;
            }

            double output = kp * error + ki * integral + kd * filteredDerivative;

            lastError = error;
            lastOutput = clamp(output, outputMin, outputMax);
            return lastOutput;
        }

        public double getIntegral() {
            return integral;
        }

        /** Error from the most recent update (0 before the first update). */
        public double getError() {
            return lastError;
        }
    }

    // =====================================================================
    // PI: Proportional Integral
    // =====================================================================
    public static class PiController {

        private volatile double kp; // Proportional gain
        private volatile double ki; // Integral gain

        private double integralLimit = 1.0;
        private double outputMin = -1.0;
        private double outputMax = 1.0;

        private double integral = 0.0;
        private double lastOutput = 0.0;
        private double lastTime = 0.0;
        private boolean initialized = false;

        public PiController(double kp, double ki) {
            setTuning(kp, ki);
        }

        public void setTuning(double kp, double ki) {
            this.kp = kp;
            this.ki = ki;
        }

        public void setIntegralLimit(double limit) {
            integralLimit = Math.abs(limit);
            integral = clamp(integral, -integralLimit, integralLimit);
        }

        public void setOutputLimits(double min, double max) {
            if (min > max) {
                throw new IllegalArgumentException(
                        "Minimum output must not exceed maximum output.");
            }
            outputMin = min;
            outputMax = max;
            lastOutput = clamp(lastOutput, outputMin, outputMax);
        }

        public void reset() {
            integral = 0.0;
            lastOutput = 0.0;
            lastTime = 0.0;
            initialized = false;
        }

        public double update(double reference, double measurement, double currentTimeSeconds) {
            double error = reference - measurement;

            if (!initialized) {
                lastTime = currentTimeSeconds;
                initialized = true;
                return 0.0;
            }

            double dt = currentTimeSeconds - lastTime;
            if (dt <= 0.0) {
                return lastOutput;
            }
            lastTime = currentTimeSeconds;

            double candidateIntegral =
                    clamp(integral + error * dt, -integralLimit, integralLimit);
            double candidateOutput = kp * error + ki * candidateIntegral;

            boolean pushingHigh = candidateOutput > outputMax && error * ki > 0.0;
            boolean pushingLow = candidateOutput < outputMin && error * ki < 0.0;

            if (!pushingHigh && !pushingLow) {
                integral = candidateIntegral;
            }

            lastOutput = clamp(kp * error + ki * integral, outputMin, outputMax);
            return lastOutput;
        }

        public double getIntegral() {
            return integral;
        }
    }

    // =====================================================================
    // DUPID: Dynamically Updated PID
    // =====================================================================
    // Same implementation as PidController (which now has runtime-adjustable
    // tuning, limits, and anti-windup). Kept as its own class so existing
    // code that references it continues to work.
    public static class DupidController extends PidController {
        public DupidController(double kp, double ki, double kd) {
            super(kp, ki, kd);
        }
    }

    // =====================================================================
    // FFDID: Feedforward + Derivative (P + D with feedforward, no integral)
    // =====================================================================
    // output = kf * reference + kp * error + kd * d(error)/dt
    // Derivative is taken on the measurement to avoid kick on setpoint changes.
    public static class FfdidController {

        private volatile double kf; // Feedforward gain
        private volatile double kp; // Proportional gain
        private volatile double kd; // Derivative gain

        private double outputMin = -1.0;
        private double outputMax = 1.0;
        private double derivativeAlpha = 0.0;

        private double lastError = 0.0;
        private double lastMeasurement = 0.0;
        private double filteredDerivative = 0.0;
        private double lastOutput = 0.0;
        private double lastTime = 0.0;
        private boolean initialized = false;

        public FfdidController(double kf, double kp, double kd) {
            setTuning(kf, kp, kd);
        }

        public void setTuning(double kf, double kp, double kd) {
            this.kf = kf;
            this.kp = kp;
            this.kd = kd;
        }

        public void setOutputLimits(double min, double max) {
            if (min > max) {
                throw new IllegalArgumentException(
                        "Minimum output must not exceed maximum output.");
            }
            outputMin = min;
            outputMax = max;
            lastOutput = clamp(lastOutput, outputMin, outputMax);
        }

        /** alpha in [0, 1). 0 disables filtering. */
        public void setDerivativeFilter(double alpha) {
            if (alpha < 0.0 || alpha >= 1.0) {
                throw new IllegalArgumentException("Filter alpha must be in [0, 1).");
            }
            derivativeAlpha = alpha;
        }

        public void reset() {
            lastError = 0.0;
            lastMeasurement = 0.0;
            filteredDerivative = 0.0;
            lastOutput = 0.0;
            lastTime = 0.0;
            initialized = false;
        }

        public double update(double reference, double measurement, double currentTimeSeconds) {
            double error = reference - measurement;

            if (!initialized) {
                lastTime = currentTimeSeconds;
                lastMeasurement = measurement;
                lastError = error;
                initialized = true;

                lastOutput = clamp(kf * reference, outputMin, outputMax);
                return lastOutput;
            }

            double dt = currentTimeSeconds - lastTime;
            if (dt <= 0.0) {
                return lastOutput;
            }
            lastTime = currentTimeSeconds;

            double rawDerivative = -(measurement - lastMeasurement) / dt;
            filteredDerivative =
                    derivativeAlpha * filteredDerivative + (1.0 - derivativeAlpha) * rawDerivative;
            lastMeasurement = measurement;
            lastError = error;

            double output = kf * reference + kp * error + kd * filteredDerivative;

            lastOutput = clamp(output, outputMin, outputMax);
            return lastOutput;
        }

        /** Error from the most recent update (0 before the first update). */
        public double getError() {
            return lastError;
        }
    }
}