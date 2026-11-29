#ifndef TR_PID_H
#define TR_PID_H

#include <compat.h>


class TR_PID
{
public:

    // Constructor
    explicit TR_PID(float kp,
                    float ki,
                    float kd,
                    float max_in,
                    float min_in);

    // Computes dt internally from micros()
    float computePID(float setpoint, float measurment);

    // Platform-independent path: explicit dt in seconds
    float computePID(float setpoint, float measurement, float dt_seconds);

    // Set proportional gain
    void setKp(float Kp);

    // Set integral gain.  The integral state is kept in OUTPUT units, so a new
    // Ki changes only how fast the I term moves from here on, never its present
    // value — the V² gain schedule calls this every tick.  Ki = 0 clears the I
    // term (no integral action means none, not a frozen offset).
    void setKi(float Ki);

    // Set derivative gain
    void setKd(float Kd);

    // Configure a 1-pole low-pass filter on the derivative term. Raw
    // backward-difference derivatives amplify measurement noise (sample-to-
    // sample jitter divided by a small dt); this filter rejects that HF
    // noise while preserving phase lead at the frequencies that matter for
    // closed-loop damping. Set fc_hz > 0 to enable, 0 to disable (default).
    // Typical value: 5-20 Hz for PIDs running at ~500 Hz.
    void setDerivativeFilterCutoffHz(float fc_hz);

    // Set output limits
    void setMinCmd(float min_in);
    void setMaxCmd(float max_in);

    // Integral-separation (conditional-integration) anti-windup: while
    // |error| exceeds this threshold the integral accumulator is frozen, so a
    // large transient (e.g. a launch roll-rate kick) cannot wind up the
    // integrator. It holds its value through the transient and resumes once
    // the error is small enough to reject steady disturbances (e.g. a fin
    // misalignment). threshold <= 0 disables it (default) — original behavior.
    void setIntegralSeparationThreshold(float threshold);

    // Reset internal state (for replay / test sessions)
    void reset();

    // Reset only the integral accumulator (preserves D-term state)
    void resetIntegral();

    // #1786: start the derivative over from this measurement, for a loop that
    // resumes after a gap. The I term (a held fin trim), the gains and the
    // limits stay; the next step's D is taken from this measurement, not from
    // the one before the gap, and the D filter starts from zero. For the
    // explicit-dt overload: the clock overload's own step is not restarted.
    void restartDerivative(float measurement);

protected:

    // Proportional gain
    float Kp;

    // Integral gain
    float Ki;

    // Derivative gain
    float Kd;

    // The I term itself, in output units: accumulates Ki * error * dt and is
    // clamped to [min_cmd, max_cmd].  Holding the product (rather than the
    // bare error integral, multiplied by whatever Ki is current) is what keeps
    // the I term continuous when Ki changes.
    float integral_term;

    uint32_t last_update_time = 0;

    float last_error;
    float last_measurement = 0.0f;

    bool first_call;

    // Min and max allowable controller outputs
    float max_cmd;
    float min_cmd;

    // D-term low-pass filter state. d_filter_fc_hz <= 0 disables filtering
    // (output equals raw backward-difference derivative).
    float d_filter_fc_hz = 0.0f;
    float d_filtered     = 0.0f;

    // Integral-separation threshold (anti-windup). <= 0 disables.
    float integral_sep_threshold = 0.0f;

};

#endif // TR_PID_H
