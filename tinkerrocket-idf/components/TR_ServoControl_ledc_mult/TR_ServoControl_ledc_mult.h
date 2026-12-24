// TR_ServoControl.h
#ifndef TR_SERVO_CONTROL_H
#define TR_SERVO_CONTROL_H

#include <compat.h>
#include <driver/ledc.h>
#include "TR_PID.h"
// #1141 item 3 / #1137 item 2: the bounds and the predicates below now live
// in ServoConfigGate.h so the OUT computer can apply the same policy to the
// config it caches without linking this driver.  See that header for why.
#include <ServoConfigGate.h>

class TR_ServoControl {
public:
    TR_ServoControl(uint8_t servo_pin_1,
                    uint8_t servo_pin_2,
                    uint8_t servo_pin_3,
                    uint8_t servo_pin_4,
                    int bias_us_1,
                    int bias_us_2,
                    int bias_us_3,
                    int bias_us_4,
                    int servo_hz,
                    int min_us,
                    int max_us,
                    float kp,
                    float ki,
                    float kd,
                    float min_cmd_in,
                    float max_cmd_in);

    // Configure timers/channels.  Commands NO motion: the channels are left at
    // 0% duty (no pulse train), exactly the state idle() produces, so the fins
    // stay wherever they are until something deliberately drives them.
    //
    // This used to end with setPulse(0), snapping all four fins simultaneously
    // to the raw pulse mid-point.  On a reboot during flight that is an
    // uncommanded four-fin step at flight dynamic pressure, issued before the
    // firmware has even asked whether the vehicle is airborne — and it was NOT
    // gated on servo_enabled, only on the pins being mapped.  Hardware setup
    // and actuator motion are now separate concerns: the caller decides when
    // motion is safe (see beginWiggle) and nothing here moves a fin.
    void begin();
    // set desired roll‑rate setpoint (deg/s)
    void setSetpoint(float setpoint);
    // update PWM outputs from measured roll-rate (deg/s)
    void control(float roll_rate);

    // ── Boot "servos alive" self-test (non-blocking) ──
    // Sweeps each fin mid->min->max->mid in turn, one servo at a time.  Split
    // into a state machine serviced across caller ticks, in the same shape as
    // the neutral settle below.  It used to be a single blocking call that sat
    // in 12 x 350 ms delay()s: 4.2 s of wall clock that (a) ran inside
    // setup_fc ahead of the in-flight-reboot check, and (b) cannot be moved
    // into the flight loop as a blocking call because that task is subscribed
    // to a 5 s panic watchdog.  Servicing it across ticks fixes both.
    // Call only where the vehicle is known NOT to be airborne.
    void beginWiggle(uint32_t now_ms);
    void serviceWiggle(uint32_t now_ms);
    bool isWiggling() const { return wiggle_active_; }
    // Abandon a sweep in progress without moving anything. Used when launch is
    // detected mid-sweep: the flight control path takes over the outputs on the
    // same tick, so the sweep must simply stop claiming them.
    void cancelWiggle() { wiggle_active_ = false; }
    // Per-step dwell and the total wall-clock duration of the sweep (4 servos
    // x 3 positions x kWiggleStepMs), for callers that report progress.
    // Literals rather than LEDC_CHANNEL_COUNT because that member is declared
    // further down; a static_assert in the .cpp pins them together.
    static constexpr uint32_t kWiggleStepMs     = 350u;
    static constexpr uint32_t kWiggleDurationMs = 4u * 3u * kWiggleStepMs;
    // return servos to centre
    void stowControl();
    // Relax the servos by stopping the PWM pulse train (0% duty -> output held
    // low, no servo pulses).  A digital servo that honours signal loss goes
    // limp and stops drawing holding current; one that latches keeps holding.
    // Idempotent — only touches the hardware on the first call after a drive.
    // Any drive command (control*/setServoAngles/stowControl/the wiggle) resumes
    // PWM automatically, so call wake() implicitly just by commanding a pulse.
    void idle();
    // True while the pulse train is stopped via idle().
    bool isIdle() const { return is_idle_; }
    // #1768: hold the outputs off.  While locked every drive -- control*,
    // setServoAngles, setPulseChannel, stowControl, the neutral settle, the
    // wiggle, a servo-timing change -- writes nothing, so a relaxed channel
    // stays at 0% duty (the signal line low).  The FC locks them with idle()
    // when the eject cuts the servo rail, and unlocks them only after it
    // raises the rail again: no pulse is ever driven into an unpowered servo,
    // whatever command arrives in between.  idle() still works when locked.
    void lockOutputs(bool locked) { outputs_locked_ = locked; }
    bool outputsLocked() const { return outputs_locked_; }
    // set each servo to an individual angle (degrees), bypassing PID
    void setServoAngles(const float angles[4]);

    // ── Anti-backlash neutral settle (#407) ──
    // Park the tabs at neutral repeatably despite mild gear backlash by always
    // approaching from the SAME side: beginNeutralSettle() drives a few degrees
    // past neutral (loading the gear mesh one way), then serviceNeutralSettle(),
    // called each loop tick, drops to neutral once the overshoot has been held
    // long enough to take up the slack.  Non-blocking — no delays; the two-phase
    // move is timed across ticks via the caller's now_ms.  Matches the boot
    // wiggle, which already ends by approaching mid from the max (high) side.
    // Intended only for pad-time "go to neutral and hold" moments (boot settle,
    // trim preview, test stow) — never the flight control path, which repositions
    // every tick and drives through the backlash continuously.
    void beginNeutralSettle(uint32_t now_ms);
    void serviceNeutralSettle(uint32_t now_ms);
    bool isNeutralSettling() const { return neutral_settle_active_; }
    // Degrees past neutral to load the backlash before settling.  Clamped to the
    // fin-cal range by setServoAngles(), so a narrow cal just approaches from its
    // own endpoint.
    static constexpr float    kNeutralSettleOvershootDeg = 6.0f;
    // How long to hold the overshoot before the settle-back command (ms) — long
    // enough for an 8 g servo to physically take up the slack.
    static constexpr uint32_t kNeutralSettleHoldMs       = 200;
    // last computed roll command (deg)
    float getRollCmdDeg();
    // last computed pulse width (µs) of servo1
    int   getRollCmdUs();

    // Runtime configuration setters
    void setBias(int servoIndex, int biasUs);
    // #1141 item 3: VALIDATED, and reports whether it applied.  An unchecked
    // hz of 0 silently relaxes every fin (duty = pulse*hz*max/1e6 == 0, which
    // is exactly what idle() does); a negative one wraps the 32-bit duty
    // product to an arbitrary value.  Both arrived straight off the wire.
    // Returns false and KEEPS the previous timing on rejection, so a caller
    // can decline to persist what the servo layer refused.
    //
    // Never moves a fin.  It used to re-run ledc_timer_config() on all four
    // timers and then setPulse(0), on every call.  In IDF v6 that config call
    // ends in ledc_timer_rst(), which restarts the counter mid-frame: a reset
    // that lands while a pulse is high stretches it to (time already high + a
    // full pulse), so every SERVO_CONFIG from the app -- even one that left hz
    // alone -- could kick an energised fin for one frame toward the high-pulse
    // side.  And the boot restore of a non-default NVS timing runs in setup_fc,
    // where the trailing setPulse(0) powered all four fins to the raw midpoint
    // before the firmware had asked whether it was resuming a flight.
    //
    // Now an unchanged hz touches no hardware at all.  A changed hz goes
    // through ledc_set_freq() (divider only, latched at the period boundary,
    // no counter reset) and re-expresses each pulse a channel is holding in the
    // new period; a relaxed channel stays relaxed.  New min/max apply from the
    // next command -- moving is the caller's decision (the SERVO_CONFIG trim
    // preview makes it with beginNeutralSettle()).  Before begin() only the
    // values are stored; begin() configures the timers from them.
    bool setServoTiming(int hz, int minUs, int maxUs);

    /// Pure predicate, exposed so a caller can decide whether to PERSIST a
    /// timing without applying it first (the OC caches config it never runs).
    static bool servoTimingValid(int hz, int minUs, int maxUs);

    // Bounds for the above.  Deliberately generous — this rejects values that
    // are not servo timings at all, not values that are merely unusual.
    // Defined in ServoConfigGate.h and named here so existing callers and the
    // host tests keep working; there is exactly ONE definition of each.
    static constexpr int kMinServoHz     = SERVO_MIN_HZ;
    static constexpr int kMaxServoHz     = SERVO_MAX_HZ;
    static constexpr int kMinPulseUs     = SERVO_MIN_PULSE_US;
    static constexpr int kMaxPulseUs     = SERVO_MAX_PULSE_US;
    static constexpr int kMinPulseSpanUs = SERVO_MIN_PULSE_SPAN_US;
    void setPIDGains(float kp, float ki, float kd);
    void setPIDLimits(float minCmd, float maxCmd);
    // See TR_PID::setDerivativeFilterCutoffHz — rejects measurement noise
    // on the D term. fc_hz<=0 disables.
    void setPIDDerivativeFilterCutoffHz(float fc_hz);
    // See TR_PID::setIntegralSeparationThreshold — freezes the integrator
    // during large transients (e.g. a roll kick) to prevent windup.
    void setPIDIntegralSeparationThreshold(float threshold);

    // Physical fin-angle <-> servo-pulse calibration (#267): the fin angle (deg)
    // at servo_min_us and at servo_max_us.  Decouples the deg->us scale from the
    // command clamp (min_cmd/max_cmd) so a commanded fin angle maps to the pulse
    // that produces that *physical* deflection.
    //
    // #1137 item 2: VALIDATED here rather than at the call sites.  A degenerate
    // pair (equal, inverted or non-finite) makes usFromFinDeg() take its
    // span == 0 escape hatch and return the raw pulse midpoint for every
    // commanded angle, while setServoAngles() clamps every command to that one
    // value -- four fins frozen at centre for a whole flight.  The wire path
    // guarded against it; the NVS boot restore did not, and the wire path
    // persisted the rejected pair anyway, so a single bad SERVO_CONFIG armed
    // the next flight.  Guarding the setter covers every caller by
    // construction.  Returns false and KEEPS the previous calibration on
    // rejection, so a bad value degrades to the last good one rather than to a
    // dead airframe.
    bool setFinCalibration(float finMinDeg, float finMaxDeg);

    // Smallest fin travel that can be a real airframe.  Below this the deg->us
    // scale is so steep that a 1 deg command saturates the servo, which is
    // indistinguishable from the frozen-fin failure this rejects.
    static constexpr float kMinFinSpanDeg = FIN_MIN_SPAN_DEG;  // ServoConfigGate.h

    /// Pure predicate, exposed so callers can decide whether to PERSIST a pair
    /// without having to apply it first (the SERVO_CONFIG handler needs exactly
    /// this, since it writes to NVS even while INFLIGHT defers the apply).
    static bool finCalibrationValid(float finMinDeg, float finMaxDeg);
    float getFinMinDeg() const { return fin_min_deg_; }
    float getFinMaxDeg() const { return fin_max_deg_; }

    // Per-servo roll direction — the app's "Reverse roll" toggle, wire field
    // FinConfigData::roll_reverse_mask.  Bit i negates servo i's roll-only
    // deflection, exactly as TR_ControlMixer::roll_mix_ does for the mixed
    // (flight stabilization / ground-test) path.  Roll-only control drives all four fins
    // from this class's single PID output, so the mask has to be applied HERE
    // too: before this existed the toggle reached only the mixer, and a rocket
    // whose roll came out backwards in roll-only flight could not be corrected
    // from the app at all.  Set every bit to reverse roll globally (the usual
    // case — a mirrored horn/fin convention flips all four together); set one
    // bit for a single mis-linked servo.  Tilt (reverse_mask, held by the
    // mixer) and roll signs stay independent — see FinConfigData.
    void setRollReverseMask(uint8_t mask) { roll_reverse_mask_ = mask; }
    uint8_t getRollReverseMask() const { return roll_reverse_mask_; }

    // Reset PID internal state (for replay / test sessions)
    void resetPID();

    // Max gain-schedule scale factor. Caps (V_ref/V)² so servos saturate on
    // real ~50 deg/s errors at low speed, not on gyro noise.
    static constexpr float GAIN_SCHEDULE_SCALE_CAP = 3.0f;

    // Gain scheduling configuration
    void enableGainSchedule(float v_ref, float v_min);
    void disableGainSchedule();
    bool isGainScheduleEnabled() const { return gain_schedule_enabled; }

    // Live PID gains / limits — base (pre-gain-schedule) values, i.e. what
    // was loaded from NVS or config and pushed via setPIDGains/setPIDLimits.
    // Used to snapshot the flown settings into the flight log (#165).
    float getKp() const { return kp_base; }
    float getKi() const { return ki_base; }
    float getKd() const { return kd_base; }
    float getMinCmd() const { return min_cmd; }
    float getMaxCmd() const { return max_cmd; }

    // Live servo trim / timing — for the flight settings snapshot (#165).
    int getServoBiasUs(int servoIndex) const {
        return (servoIndex >= 0 && servoIndex < 4) ? servo_bias_us_[servoIndex] : 0;
    }
    int getServoHz() const { return servo_hz; }
    int getServoMinUs() const { return servo_min_us; }
    int getServoMaxUs() const { return servo_max_us; }
    // Last pulse (µs) commanded on a channel — once begin() has run, the one
    // written to its LEDC duty: diagnostic ground truth for "did the command
    // reach the pin", per servo (the legacy getRollCmdUs only reports servo
    // 0).  0 until first driven.
    int getServoPulseUs(int servoIndex) const {
        return (servoIndex >= 0 && servoIndex < 4) ? last_pulse_us_[servoIndex] : 0;
    }
    // Last logical fin command (deg) after the physical fin-calibration clamp,
    // before the per-servo bias.  This is the angle that produced the pulse
    // above; it is set by setServoAngles() on every drive, so it covers the
    // guided mixer, the roll-only path and neutral/stow.
    float getFinCmdDeg(int servoIndex) const {
        return (servoIndex >= 0 && servoIndex < 4) ? last_cmd_deg_[servoIndex] : 0.0f;
    }
    // update PWM outputs with velocity-based gain scaling
    void controlWithGainSchedule(float roll_rate, float velocity_ms);

    // ── Cascaded angle → rate controller ──
    // Outer loop: rate_cmd = clamp(kp_angle * (target - actual), ±rate_cap_dps)
    // Inner loop: PID on (rate_cmd - roll_rate_dps) with gain scheduling.
    // rate_cap_dps caps the outer-loop rate command to prevent a wrapped
    // angle error from demanding rates the actuators can't track (which
    // also causes the controller to whipsaw direction during spin recovery).
    // Pass a large value (e.g. 10000) to effectively disable the cap.
    void controlAngle(float target_roll_deg,
                      float actual_roll_deg,
                      float roll_rate_dps,
                      float velocity_ms,
                      float kp_angle,
                      float rate_cap_dps);
    void setAngleControlKpAngle(float kp) { kp_angle_ = kp; }
    float getAngleControlKpAngle() const { return kp_angle_; }

private:
    // Inner rate loop against an explicit setpoint: PID -> clamp -> fin-cal
    // pulse -> drive.  Shared by control() (persistent pid_setpoint) and
    // controlAngle() (per-tick rate command); does NOT touch pid_setpoint.
    void controlToSetpoint(float setpoint, float roll_rate);
    // Scale the PID gains by (V_ref/V)² (capped) when the gain schedule is
    // enabled; no-op otherwise, and for a non-finite speed.  Split out so
    // controlAngle() can schedule gains without routing through the
    // persistent-setpoint control() path.  The I term is continuous across a
    // scale change (TR_PID holds it in output units), so nothing is reset.
    void applyGainSchedule(float velocity_ms);
    // drive ONE servo channel to a nominal pulse (bias applied); used by the
    // boot wiggle to sequence the servos one at a time
    void setPulseChannel(int channel, int base_pulse_us);
    // Write one channel's LEDC duty for a pulse width (us) at the current
    // servo_hz, and mark the channel driven.  Does nothing before begin().
    // The one place the duty math lives; last_pulse_us_ stays the caller's
    // bookkeeping, kept even before begin() because getRollCmdUs() reads it
    // and the sim never calls begin().
    void writePulseDuty(int channel, int pulse_us);
    int  saturateCommand(int command);
    // Map a physical fin angle (deg) to a servo pulse (us) via the fin
    // calibration (fin_min_deg_->servo_min_us, fin_max_deg_->servo_max_us). #267
    int  usFromFinDeg(float fin_deg) const;

    // arrays for each servo pin, bias and mid positions
    uint8_t servo_pin_[4];
    int     servo_bias_us_[4];
    int     servo_mid_us_[4];
    // last pulse written per channel (diagnostics; see getServoPulseUs)
    int     last_pulse_us_[4] = {0, 0, 0, 0};
    // last logical fin command after physical clamp (diagnostics; see getFinCmdDeg)
    float   last_cmd_deg_[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    // shared config
    int   servo_hz;
    int   servo_min_us;
    int   servo_max_us;

    // PID for roll‑rate control.  pid_setpoint is mutated ONLY by
    // setSetpoint() — controlAngle()'s rate command is passed per-tick via
    // controlToSetpoint() so it can never leak into a rate-null path (#372).
    float pid_setpoint;
    TR_PID pid;
    float roll_cmd_deg;
    int   roll_cmd_us;
    float min_cmd;
    float max_cmd;
    // Fin angle (deg) at servo_min_us / servo_max_us — the physical us<->deg
    // calibration (#267).  Defaults to min_cmd/max_cmd (legacy behaviour) until
    // setFinCalibration() is called with the real airframe values.
    float fin_min_deg_;
    float fin_max_deg_;

    // Per-servo roll sign for the roll-only drive (see setRollReverseMask).
    // 0 = every fin takes the roll command as-is, which is the pre-existing
    // behaviour, so an unconfigured airframe is unaffected.
    uint8_t roll_reverse_mask_ = 0;

    // Base PID gains (used as reference for gain scheduling)
    float kp_base;
    float ki_base;
    float kd_base;

    // Gain scheduling
    bool  gain_schedule_enabled;
    float gain_schedule_v_ref;
    float gain_schedule_v_min;

    // Cascaded angle control
    float kp_angle_;

    // #1141 item 4: whether applyGainSchedule() has scaled the live PID gains
    // away from the base set, so the unscheduled paths can put them back.
    bool  schedule_applied_ = false;
    void  restoreBaseGains();

    // True while idle() has stopped the pulse train.  Cleared by any drive
    // (setServoAngles/setPulseChannel), which re-asserts a real duty and so
    // resumes PWM without an explicit wake step.
    bool is_idle_ = false;
    bool outputs_locked_ = false;   // #1768: lockOutputs()

    // Per channel: a pulse duty is live on the pin (set by writePulseDuty,
    // cleared by idle()).  Not the same as !is_idle_ -- the boot wiggle wakes
    // one channel at a time -- and not last_pulse_us_, which keeps its last
    // value through idle() as a diagnostic.  setServoTiming() re-expresses
    // exactly these channels after a frame-rate change and no others.
    bool channel_driven_[4] = {false, false, false, false};

    // begin() has configured the LEDC timers.  Until then setServoTiming()
    // only records the timing (begin() applies servo_hz when it runs), and
    // writePulseDuty() and idle() touch no LEDC at all.  On a board with no
    // servo pins begin() never runs.
    bool begun_ = false;

    // Anti-backlash neutral settle (#407): true between beginNeutralSettle()
    // (overshoot commanded) and serviceNeutralSettle() dropping to neutral.
    bool     neutral_settle_active_ = false;
    uint32_t neutral_settle_at_ms_  = 0;   // tick at/after which to settle

    // Boot self-test sweep, serviced across ticks.  wiggle_step_ counts
    // 0..(4*3-1) as servo-major, position-minor: step/3 is the servo, step%3
    // selects min/max/centre.  wiggle_at_ms_ is the tick at/after which the
    // NEXT step is commanded.
    bool     wiggle_active_ = false;
    uint8_t  wiggle_step_   = 0;
    uint32_t wiggle_at_ms_  = 0;

    // LEDC channels/timers for four servos
    static constexpr int LEDC_CHANNEL_COUNT = 4;
    static constexpr ledc_channel_t LEDC_CHANNELS[LEDC_CHANNEL_COUNT] = {
        LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3 };
    static constexpr ledc_timer_t   LEDC_TIMERS [LEDC_CHANNEL_COUNT] = {
        LEDC_TIMER_0,   LEDC_TIMER_1,   LEDC_TIMER_2,   LEDC_TIMER_3   };
    static constexpr ledc_mode_t    LEDC_MODE       = LEDC_LOW_SPEED_MODE;
    static constexpr ledc_timer_bit_t LEDC_RESOLUTION = LEDC_TIMER_12_BIT;
};

#endif // TR_SERVO_CONTROL_H