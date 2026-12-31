#include <TR_KinematicChecks.h>
#include "RecoveryArmGate.h"
#include <algorithm>

namespace {
// Impact-detected landing fast path (see issue #113).
// Descent tumbling never exceeds ~12 g; impact on RolyPoly 5/3/26 peaked at
// 218 g. 15 g cleanly separates them with no false positives in descent.
// Gated on apogee + low altitude so launch (~7 g) and ejection (~22 g at
// apogee) cannot trigger.
//
// #1103: the low-altitude gate is BAROMETRIC, and a blocked or taped static
// port pins pressure altitude near zero for the whole flight -- so the
// ejection charge's own shock at apogee satisfied it, impact latched, the FC
// declared LANDED two seconds later at apogee altitude, safed the pyro rail
// and the main never fired: the #834 GNSS main backstop, written for exactly
// that flight, was never reached.  Replayed over the corpus with the baro
// flattened, 13 of the 19 logged flights with a detected apogee carry a >=5
// tick run above 15 g after apogee, and on 12 of those the real roll rate lets
// the LANDED debounce fire 2-35 s later.  So impact also requires that the
// barometer has SEEN the flight: max_altitude above LANDING_IMPACT_MIN_PEAK_M,
// the same "rocket must have flown" bar the baro-stable voter uses.  A sealed
// port never gets there, so the shock cannot latch and LANDED comes from the
// baro-independent quiescence path after touchdown; a leaky port that creeps
// past it then fails the 20 m window during descent and passes at touchdown.
// Every logged flight exceeds 15 m within ~0.2-1.6 s of launch (lowest peak
// 27 m, on a log cut at T+0.45 s), so a healthy baro is unaffected.
constexpr float    LANDING_IMPACT_G       = 15.0f;
constexpr float    LANDING_IMPACT_ALT_M   = 20.0f;
constexpr float    LANDING_IMPACT_MIN_PEAK_M = 15.0f;  // the baro must have seen the flight (#1103)
constexpr uint32_t LANDING_IMPACT_HOLD_MS = 5;       // over the bar this long (PassHold.h)...
constexpr uint32_t LANDING_IMPACT_MIN_PASSES = 2;    // ...and never on a single reading
constexpr float    G_MS2                  = 9.80665f;

// Baro rate-gate (#166): rejects |Δpalt|/dt above any plausible rocket
// dynamic. Self-scales with dt so legitimate large changes after a sensor
// dropout still pass.  Ejection spikes are O(10-100 km/s), max plausible
// rocket dynamic is ~200 m/s, so 300 m/s gives wide headroom both ways.
constexpr float    MAX_BARO_RATE_MS         = 300.0f;
// ...and only a step of more than this from the last accepted sample is a
// spike.  At the BMP585's ~2 ms spacing the rate alone trips on a 0.6 m step,
// and a vented bay's static port passes the airflow's pressure noise: ~0.3 %
// of the dynamic pressure, 10-20 Pa rms (0.9-1.7 m) per sample at 70-100 m/s.
// On BARC 2026-10-24 the rate alone dropped 30-50 % of the 65 mm roll-control
// flight's coast samples and up to 78 % of Rolly Polly V's main bay's, all of
// it real, zero-mean pressure.  5 m is the EKF barometer gate's deadband
// (config::BARO_SPIKE_THRESH_M); the 65 mm flight's largest noise step was
// 3.6 m, and ejection charges step tens to hundreds of metres.
constexpr float    MIN_BARO_SPIKE_STEP_M    = 5.0f;
// After this many consecutive rejects the gate accepts the next sample
// unconditionally and reseeds, preventing a permanently wedged sensor
// from blinding the detector for the rest of the flight.
constexpr uint8_t  MAX_CONSEC_BARO_REJECTS  = 10;
// #1754: how many accepted barometer readings max_altitude follows the
// altitude filter for, both ways, after the filter starts unseeded (a boot,
// or an in-flight reboot restored before apogee). The rate gate takes its
// first reading unchecked, so one bad sample becomes the filter's start and,
// through the max_altitude == 0 bypass, the maximum too; the gate then refuses
// the next MAX_CONSEC_BARO_REJECTS good readings, and the 11th pulls the filter
// ~0.9 of the error in one step. More than 50 m and the spike window below
// refused it, stalling the maximum under the climb (apogee on the descent), or
// a high start left it above the rocket. Following for the filter's settle
// closes both; on the pad it is a few readings at about 0 m.
constexpr uint8_t  MAX_FOLLOW_BARO_SAMPLES  = 25;

// Apogee sub-detector leaky-counter thresholds (#166).
// Each test runs +1 on pass / -1 on miss (clamped) so a single false
// positive can un-vote once conditions reverse, instead of latching for
// the rest of the flight. HI thresholds preserve original first-fire
// timing: ~6 ms at 1 kHz for baro/pitch/vel, ~800 ms at 5 Hz for GPS.
// These stay counts, of flight-loop passes (GPS: of fixes), where the longer
// holds are timed (PassHold.h): 6 passes is 14 ms at 420 a second, no delay
// at apogee, and what they are for is several readings agreeing.
constexpr uint8_t  APOGEE_COUNT_MAX         = 10;
constexpr uint8_t  APOGEE_COUNT_HI          = 6;
constexpr uint8_t  GPS_APOGEE_COUNT_MAX     = 8;
constexpr uint8_t  GPS_APOGEE_COUNT_HI      = 4;
// GPS apogee fires on sustained Doppler descent faster than this (m/s).  GPS
// *velocity* is real-time; GPS *position* lags ~4 s and dives during boost
// (#237/#242), so the old altitude-below-peak test fired wildly off.
constexpr float    GPS_VEL_APOGEE_DESCENT_MPS = 1.0f;
// Max age of the last GPS fix for GPS to count as an apogee voter (#262).
// Deliberately tight — boost-to-apogee is only ~6-8 s and GPS runs ~18 Hz
// (~55 ms/fix, worst observed gap ~136 ms), so a fix older than this is stale
// for an apogee decision (a 5 s-old fix would be from the launch rail).  Much
// tighter than the landing vote's 5 s gate, which is a slower ground event.
// The default of gps_apogee_fresh_ms_; a receiver whose fix comes less often
// gets a longer one from its caller (setGpsApogeeFreshMs: the gnss-sdr-dev
// board's once-a-second fix, 1.5 s).
constexpr uint32_t GPS_APOGEE_FRESH_MS     = 500;
// The vote by sensor: with fewer than two sensors available, the one left may
// call apogee alone once it reads a descent this fast.  It allows for the
// accelerometer's own error at apogee on a high flight (about 10 m/s on a
// 12.8 km, Mach 2 boost: test_inertial_vertical), so its call comes about
// 1.5 s after the apogee it sees; GNSS takes the same bar.  Detection, not a
// prediction: nothing here estimates when apogee will come.
constexpr float    SINGLE_SENSOR_DESCENT_MPS = 15.0f;
static_assert(GPS_APOGEE_FRESH_MS == 500, "TR_KinematicChecks.h's gps_apogee_fresh_ms_ default is 500");
static_assert(GPS_APOGEE_COUNT_HI == 4, "TR_KinematicChecks.h's gps_apogee_count_hi_ default is 4");

// Launch accel-only fallback (#258, ungated in #1102): latch launch on
// sustained high-G alone -- LAUNCH_ACCEL_FALLBACK_HOLD_MS without a break
// above LAUNCH_ACCEL_FALLBACK_MS2.  launch_hold_3g_ is cleared by ANY sample at
// or below that bar, so it takes a
// quarter second of UNINTERRUPTED >3 g.  Deliberately a much higher bar than
// the baro-confirmed path (3 g vs 2 g, 250 vs 50 ms): a missed launch
// means recovery never arms (ballistic), so we over-confirm rather than never
// confirm.
//
// NOT gated on baro health.  #258 originally allowed this branch only while
// !baro_healthy ("accel never decides launch while the baro is valid").
// #1102: a blocked or taped static port keeps the sensor fresh and in range --
// baro_healthy stays TRUE -- while indicated altitude never moves, so the
// primary cannot see a climb and the gated fallback could not fire either.
// The FC sat in PRELAUNCH for the whole flight: no pyro servicing, no drogue,
// no main, and no flight log, because NSF_LAUNCH never rose.  The gate bought
// nothing on a truthful barometer, because the primary of the day (2 g for 50
// samples with a barometric climb) latched long before this hold is up:
// across the 31 logged boosts in the TestFlights corpus
// (2026-03..08, replayed by Data_Analysis/analyze_launch_fallback.py) that
// primary latched a median 60 ms and at most 265 ms after ignition, while this
// fallback would have latched at 262-390 ms on most motors and at 558 and
// 956 ms on the two slowest.  Which path latched, and what the barometer
// claimed on that tick, is recorded in launch_path / launch_baro_healthy for
// the INFLIGHT-entry log.  The 3 g bar leaves low-thrust motors
// (thrust-to-weight under ~3) to the primary.  Since #2157 the primary is the
// accelerometer's own count of speed (LAUNCH_SPEED_MPS, below), which a
// blocked port does not stop: behind one, those motors used to be missed
// altogether, and the fallback is now the second opinion, not the only one.
//
// The hold is wall-clock time (PassHold.h).  It used to be 250 flight-loop
// passes, 250 ms at the loop's design rate of 1 kHz; at the 420-500 a second
// of a Beetle V3 with the navigation filter running that was 500-590 ms.
// Halved from 500 (~500 ms): a short-burn motor's thrust curve tapers, so the
// *continuous* >3 g window is shorter than the burn time, and a 500 ms gate
// could sit out an entire small-motor boost and never latch -- the exact
// ballistic outcome the fallback exists to prevent.  The same corpus replay
// shows the 250 ms window survives boost vibration on every logged
// flight: the shortest clean >3 g run inside a real boost was 376 ms.
// RecoveryArmGate's boost arm shares this window since 2026-09-11 (#1179):
// at its former 1 s hold it carried 2 flights in 27, because these motors
// hold >3 g for only 0.4-1.5 s after ignition -- the hold outlived the
// thrust, not the vibration.
//
// Ground false positives.  A restrained motor burn reads ~1 g (thrust
// balanced by the rail nets out of specific force), a drop is 0 g in free
// fall and milliseconds at impact, and linear hand motion, bumps and
// vibration are oscillatory -- they cross back through the reset floor and
// can never accumulate.  The one non-oscillatory stimulus is sustained
// ROTATION: centripetal acceleration is steady, so swinging the airframe with
// the board ~1 m from the pivot at ~5.5 m/s holds 30 m/s2 for as long as the
// swing lasts, and a quarter second of that clears the bar.  With the baro
// gate gone that swing is a live false positive on every bench, not only a
// dead-baro one.  A pitch/yaw-rate reject was evaluated against the corpus
// and NOT adopted: it passes every real boost only at >= 250 dps, which still
// admits a swing with the board more than ~1.5 m from the pivot, and the
// 2026-05-17 54 mm boost drove the gyro into +/-1500 dps sign-flipping
// vibration garbage from 127 ms after ignition, so a rate reset delayed that
// flight's latch by 240 ms -- inside the very window this fallback serves.
//
// What contains a false INFLIGHT on the ground today: entering INFLIGHT arms
// nothing, both pyro triggers are apogee-gated, and the apogee vote needs
// burnout_detected plus two voters.  Burnout is no bar (the axial specific
// force negative, which a rocket held nose-down is), and until #2157 two of
// the voters were none either: pitch below the horizon and a GNSS descent of
// 1 m/s asked for no height.  They now wait for evidence of flight
// (APOGEE_FLOWN_ALT_M, below), as the velocity test and the barometer's
// always have (15 m), so nothing can fire from a rocket that has not left
// the ground; the false flight ends in LANDED after 30 s of stillness or at
// the 10-minute timeout.  That containment is apogee-shaped.  A future
// staging or air-start trigger fired on launch+time MUST carry its own
// port-independent evidence of flight (integrated velocity, altitude gain)
// rather than trust launch_flag alone.
constexpr float    LAUNCH_ACCEL_FALLBACK_MS2   = 30.0f;  // ~3 g
constexpr uint32_t LAUNCH_ACCEL_FALLBACK_HOLD_MS = 250;  // for longer than this, unbroken

// The primary launch test: speed gained (#2157, finding E1 of the 2026-12-27
// user-experience review).
//
// WHAT IT REPLACES.  The primary used to be 50 consecutive samples above 2 g
// with the barometer's filtered rate above 1 m/s.  A hand supplies both: 2 g
// for 50 ms is a tug, and 1 m/s is any raise.  Reproduced on a bench Beetle
// on 2026-12-27: a brisk lift and the board was INFLIGHT, with no way back to
// the pad short of a reboot and 30 s of stillness.  Replayed on the host, the
// old rule latches on a 2.5 g tug of 80 ms anywhere in a raise of 1.5 m/s or
// just after it, so the barometer has only to be reading a climb already when
// the tug comes; a single clean pull from rest does not do it (the filtered
// rate is some 150 ms behind the hand), and neither does the barometer's
// noise at rest (0.9 m/s at most over the logged pad time).  What the
// barometer did on the bench was not recorded.
//
// THE RULE.  A "push" begins on the first sample above LAUNCH_ACCEL_MS2 and
// lasts while the acceleration stays above LAUNCH_PUSH_MS2, a dip under that
// of LAUNCH_PUSH_GAP_MS or less forgiven.  Over the push the detector adds up
// (|a| - g) dt: the speed the vehicle has gained, whichever way it points.
// Launch latches once that sum passes LAUNCH_SPEED_MPS in a push that has
// also held 2 g for LAUNCH_ACCEL_HOLD_MS without a break (the old
// accelerometer test, kept as it was, and since 2026-12-30 timed rather than
// counted: it was 50 samples at 1 kHz).  A push that ends, or runs
// LAUNCH_PUSH_MAX_MS without getting there, is forgotten.
//
//   * 10 m/s is a fall from 5 m.  A hand lift is 1-3 m/s, a rocket set down
//     hard or dropped from a metre stops 4-5 m/s in a few milliseconds
//     (and never holds 2 g for 50 ms), a shake gains 2 m/s a stroke and
//     its slack half ends the push.  No flight worth recovering gains less:
//     10 m/s straight up coasts to 5 m.
//   * The push bar is below the start bar on purpose.  A black-powder motor
//     on a heavy model spikes above 2 g for about 0.2 s and then burns for
//     seconds near 2 g or under it; a sum taken only above 2 g stops at
//     5-7 m/s on that flight, which the old primary caught and this one must.
//     Above 12 m/s2 the vehicle is still gaining at least 2 m/s every second.
//   * The gap forgives what motor vibration does to |a|: single samples and
//     short runs near zero between samples of several g.  It is too short for
//     a hand: the slow half of a lift, a shake or a step lasts 50 ms or more.
//   * The age limit is for a push that something keeps alive without ever
//     getting anywhere: a vibrating bench or vehicle that crosses the push
//     bar every few milliseconds.  A motor that needs 3 s to give its rocket
//     10 m/s averages 1.34 g, too little to leave a rail; the slowest logged
//     boost took 0.4 s.
//   * Time is the wall clock between passes, never more than
//     LAUNCH_SPEED_DT_MAX_MS for one sample, so a stalled pass cannot credit
//     one reading with a long stretch of thrust.
//
// WHAT IT DOES NOT STOP.  The accelerometer reads the size of the specific
// force, not its direction, so a sustained swing still counts: the airframe
// swung in a circle at 2 g for a second gains "10 m/s" here, and at 3 g for a
// quarter second it has always tripped the fallback above.  So does a hard
// overhand throw.  Entering INFLIGHT arms nothing; what stands between such a
// false flight and a charge is the apogee vote, whose pitch and GNSS tests
// now ask for their own evidence of flight (APOGEE_FLOWN_ALT_M, below).
//
// Corpus (50 logged boosts, 2026-03..12, this detector compiled from this
// tree and replayed tick by tick): latches on all 50, a median 162 ms and at
// most 394 ms after the first sample above 2 g (90 % by 252 ms); the old
// primary's replayed figures were 56 ms and 268 ms, so launch is called a
// median 62 ms and at most 263 ms later than it was.  The slowest is an E24
// on a 72 m flight.  A 3-5 g motor could reach the fallback's 250 ms first;
// none of the 50 did.  With the barometer held flat (a blocked static port)
// every figure is the same: the barometer is no longer in this test.  On the
// 46 flights where the IMU's own vertical estimate was levelled before
// ignition (InertialVertical, which knows up from down) it read 8.4-15.5 m/s
// at the latch, median 9.9: on a real boost the sum is the climb.  The two
// logged ground sessions never latch.  NOT in the corpus: any handling.
// Every flight log starts under 2 s before ignition, so the claims about
// lifts, shakes and drops above are arithmetic and host tests on made-up
// traces, and want a bench check.
constexpr float    LAUNCH_ACCEL_MS2       = 20.0f;   // ~2 g: a push begins, and the 50 ms test's bar
constexpr uint32_t LAUNCH_ACCEL_HOLD_MS   = 50;      // above it for longer than this, unbroken
constexpr float    LAUNCH_SPEED_MPS       = 10.0f;   // speed gained over the push
constexpr float    LAUNCH_PUSH_MS2        = 12.0f;   // ~1.2 g: the push goes on above this
constexpr uint16_t LAUNCH_PUSH_GAP_MS     = 20;      // ...or under it for no longer than this
constexpr uint16_t LAUNCH_PUSH_MAX_MS     = 3000;    // a push older than this is forgotten
constexpr uint32_t LAUNCH_SPEED_DT_MAX_MS = 10;      // the most time one sample is credited with
static_assert(LAUNCH_SPEED_DT_MAX_MS == tr::PassHold::kMaxPassMs,
              "the speed sum and the holds credit one pass with the same time");
// The fallback's bar is above the push's start, so its run is always inside a push.
static_assert(LAUNCH_ACCEL_FALLBACK_MS2 > LAUNCH_ACCEL_MS2 && LAUNCH_ACCEL_MS2 > LAUNCH_PUSH_MS2 &&
              LAUNCH_PUSH_MS2 > G_MS2, "launch bars out of order");

// The recovery interlock's boost arm IS this predicate (#1179, owner's ruling
// 2026-09-11): a restored flight may claim it is under thrust on exactly the
// evidence a normal flight claims launch.  Pinned so neither can drift.
static_assert(RecoveryArmGate::Config{}.boost_ms2 == LAUNCH_ACCEL_FALLBACK_MS2,
              "RecoveryArmGate's boost bar must equal the launch accel fallback");
static_assert(RecoveryArmGate::Config{}.boost_hold_ms == LAUNCH_ACCEL_FALLBACK_HOLD_MS,
              "RecoveryArmGate's boost hold must equal the launch accel fallback's");

// Launch baro-only fallback (#1108): with the IMU stale or absent, latch launch
// on a sustained barometric climb alone.  The mirror image of #258: every
// launch latch above sits inside `acc_mag > 20`, and the call site passes 0
// for a stale IMU (#259), so an IMU that died on the pad -- a loose FPC, a
// sensor-rail brownout, a config loss -- made INFLIGHT unreachable while the
// barometer recorded the whole flight: no pyro servicing, no drogue, no main,
// no flight log.  The dead-IMU recovery chain #556 built (the Layer-2 baro
// apogee backstop, then the baro main gate) was one link short: nothing could
// enter it.
//
// The bar: LAUNCH_BARO_HOLD_MS without a break with the filtered rate above
// LAUNCH_BARO_RATE_MPS AND the filtered altitude above LAUNCH_BARO_ALT_M,
// the hold cleared on any miss, and the altitude must have RISEN by at least
// LAUNCH_BARO_GAIN_M across the run.  Nothing on the ground does that: lifts
// and stairs are 1-3 m/s, a car on a grade ~2 m/s, an aircraft cabin ~2.5 m/s
// equivalent, and pressure steps (a door, HVAC, an ejection-charge ground test
// in the bay) are single-sample spikes the rate gate above rejects -- and if
// one is large enough to be accepted after MAX_CONSEC_BARO_REJECTS, the gain
// term catches it: the filter's rate and altitude both swing while it
// converges, but the raw reading sits flat at the new level, and the gain is
// measured on the raw reading.  Any real
// rocket clears 15 m within ~1.3 s even at 2 g net and is past 10 m/s by then.
//
// GATED on !imu_healthy, unlike the accel fallback, and the asymmetry is
// deliberate.  An accel false launch is contained: the apogee vote needs
// altitude evidence an accelerometer cannot supply.  A barometric false
// launch is NOT, because the barometer is also the apogee evidence.  An
// airframe powered up in a car with a window opened at speed sees ~500 Pa of
// Bernoulli suction -- a 40 m "climb" at tens of m/s -- and the same
// barometer "descends" when the window shuts, which is a Layer-2 apogee.
// With a working IMU saying there was no boost, the barometer must not decide
// launch on its own.  With no IMU there is nothing to consult, and the
// alternative is a ballistic return.  (The freshness test is 100 ms, so an
// IMU that still answers, slowly, keeps this path shut.  Known gap.)
//
// READY / INITIALIZATION re-seed the ground reference every pass, which
// makes pressure_altitude identically 0 there; this path is blind in those
// states unless the datum stops tracking, which is GroundRefFreeze.h's job.
//
// Corpus (Data_Analysis/analyze_launch_fallback.py --baro-only: this detector,
// compiled from this tree, over the 31 logged boosts with the IMU forced
// stale): latches on 28 of 31, a median 830 ms and at most 1991 ms after
// ignition; the three misses are logs that end before the vehicle reaches
// 15 m.  Launched from READY, with the datum re-seeding through
// GroundRefFreeze instead of frozen at PRELAUNCH, it is 848 ms median, the
// datum is held ~125 ms after ignition, and the pad reference it flies with
// is within 1 m of the pre-launch mean.  The two logged no-boost ground
// sessions never latch.
constexpr float    LAUNCH_BARO_RATE_MPS = 10.0f;  // filtered climb rate, every tick of the run
constexpr float    LAUNCH_BARO_ALT_M    = 15.0f;  // filtered altitude, every tick of the run
constexpr float    LAUNCH_BARO_GAIN_M   = 2.0f;   // net rise across the run (rejects a reseed transient)
constexpr uint32_t LAUNCH_BARO_HOLD_MS  = 250;    // for longer than this, unbroken

// Evidence of flight, for the pitch and GNSS apogee tests (#2157, finding E1
// of the 2026-12-27 user-experience review).
//
// Of the apogee tests, the velocity test and the barometer's have always
// asked for 15 m of height.  Pitch (nose below the horizon by 5 degrees) and
// GNSS (a descent of 1 m/s over four fixes) asked for none.  A rocket held
// nose-down passes the first; one lowered, carried down a slope, or sitting
// under a receiver whose velocity wanders passes the second; and by sensor
// the IMU and GNSS are a quorum whatever the barometer says.  With burnout
// satisfied by the same nose-down hold, a false launch on the ground was
// three ordinary motions from the apogee event and its charge.  On the bench
// on 2026-12-27 the apogee call could NOT be produced in several tries, and
// what stopped it was not established, so this shuts a path read from the
// code, not one seen to fire.
//
// The two tests now cast no vote until something other than the launch call
// has shown the rocket flying: flown_flag, latched for the flight by any of
//   * the barometer, healthy, with its filtered altitude above
//     APOGEE_FLOWN_ALT_M for APOGEE_FLOWN_BARO_MS without a break (the 15 m
//     of its own apogee test; the hold is for a pressure transient);
//   * by sensor, the IMU's own estimate above APOGEE_FLOWN_ALT_M AND climbing
//     faster than APOGEE_FLOWN_CLIMB_MPS in the same pass.  Its height alone
//     will not do: on the ground that estimate drifts through 15 m in
//     20-60 s.  A drift that slow reaches 10 m/s only after minutes.  This is
//     the evidence a flight with a blocked static port has;
//   * by filter (callers that predate the vote by sensor), the filter's
//     height above APOGEE_FLOWN_ALT_M, the bar its velocity test has;
//   * a restored flight whose snapshot had been above APOGEE_FLOWN_ALT_M, or
//     past apogee (restoreFlightMaxima).
// Until then each test's counter is held at zero, as GNSS's is before
// GnssAscentGate admits it, so nothing counted on the ground votes later.
//
// WHAT IS NOT CHANGED.  Who counts as a voter: GNSS that cannot pass yet is
// still an available sensor, so the IMU is not "the one sensor left" and the
// single-sensor call opens no sooner.  The single-sensor counters themselves
// (a clear descent of SINGLE_SENSOR_DESCENT_MPS), the velocity and barometer
// tests, and the Layer-2 backstop.
//
// WHAT IT COSTS.  A flight that shows neither kind of evidence gets no pitch
// or GNSS vote: one that tops out under 15 m (before, pitch and GNSS could
// call its apogee; now nothing does, as nothing does on the ground), and one
// with a blocked port that never has 15 m and 10 m/s together, which is a
// coast topping out under about 20 m.
//
// Corpus (50 logged boosts, 2026-03..12, this detector replayed tick by tick
// with InertialVertical beside it): evidence on all 47 whose log runs long
// enough (three end under a second in, 90-230 ms after first reading 15 m),
// a median 0.67 s and at most 1.2 s after the first sample above 2 g.  The
// barometer gave it on 47 (median 0.76 s, at most 2.0 s), the IMU on 44
// (median 0.68 s, at most 0.9 s; the others start too near ignition for the
// replay to level it).  It came before the logged burnout on 44 of the 45
// flights that logged one, so there the two tests never waited at all; on
// the 45th it came 36 ms after burnout and 4.6 s before apogee.  The vote
// itself was not replayed over the corpus: that it is unchanged rests on
// those timings and on the host tests.
constexpr float    APOGEE_FLOWN_ALT_M     = 15.0f;   // height, barometer or IMU
constexpr float    APOGEE_FLOWN_CLIMB_MPS = 10.0f;   // the IMU's climb rate, with its height
constexpr uint32_t APOGEE_FLOWN_BARO_MS   = 250;     // the barometer's height, held this long

// Baro settle window after burnout. Thrust tail-off can snap the bay pressure
// back from its boost-suction offset (7/05 V2 F1: indicated altitude fell 15 m
// in 0.25 s at burnout while climbing at 46 m/s), which satisfies the baro
// apogee test the instant its burnout gate opens — the boost over-read has
// already ratcheted max_altitude high.  Apogee physically cannot be at
// burnout, so the baro voter is ignored for this long after burnout is first
// seen.  The Layer-2 backstop below is NOT gated by this (its 30 m drop
// threshold is far beyond the transient, and it must stay available in the
// degraded case).
constexpr uint32_t BARO_BURNOUT_SETTLE_MS  = 1000;

// Layer-2 apogee backstop (#257). When the primary vote can't reach quorum
// (e.g. an unhealthy EKF leaves < 2 healthy voters), a healthy + mach-unlocked
// baro that has dropped this far below the running peak while still descending
// is unambiguously "past apogee", independent of the EKF/IMU.  Altitude-
// relative (not time-based), so it is rocket-agnostic; ~30 m past apogee is
// ~24 m/s, fine for a drogue.  Reuses the APOGEE_COUNT_HI/MAX debounce.
constexpr float    APOGEE_BACKSTOP_DROP_M     = 30.0f;

// Landing slow-detector hysteresis (#166). Slow detectors evaluate inside
// the 1 Hz landing_check_dt gate, so HI=4 → 4 s to fire (matches the
// original ``landing_checks > 4`` first-fire timing).
constexpr uint8_t  LANDING_SLOW_COUNT_MAX   = 8;
constexpr uint8_t  LANDING_SLOW_COUNT_HI    = 4;

// Landing sub-detector thresholds.
// Lower bound is -50 m, not 0, because ground-pressure drift across a
// 60-90 s flight can leave a settled palt several m below the pre-launch
// reference (Roly Poly GTV 5/9 settled at palt ≈ -8 m). The rate-gate
// upstream filters deep spikes, so this is just a defensive backstop.
constexpr float    BARO_STABLE_PALT_MIN     = -50.0f;
constexpr float    BARO_STABLE_PALT_MAX     = 50.0f;
constexpr float    BARO_STABLE_DELTA_MAX    = 2.0f;     // |Δpalt| over 1 s
constexpr float    BARO_STABLE_MAX_ALT_MIN  = 15.0f;    // rocket must have flown
constexpr float    GYRO_QUIET_DPS           = 20.0f;
constexpr float    GPS_STATIONARY_SPEED_MS  = 1.0f;     // EKF speed proxy
constexpr float    ACCEL_1G_TOLERANCE_MS2   = 2.94f;    // ≈ 0.3 g

// Extended quiescence (#824) — a deliberately baro-independent path to
// LANDED.  The vote below now requires baro_stable, so a dead or
// out-of-band barometer would otherwise leave the flight running until the
// 10-minute flight-time backstop.  This detector answers "the airframe has
// stopped moving" from the IMU alone, with thresholds picked so a descent
// under canopy cannot reach them.  Longest uninterrupted run while
// descending under chute, measured over 15 logged flights (2026-05..08):
//
//     |roll| < 20 dps  (the vote's threshold)   :  1 s
//     |roll| <  5 dps                           :  1 s
//     ||a|-g| < 0.3 g  (the vote's tolerance)   : 37 s   <-- why accel_1g
//                                                            latches aloft
//     ||a|-g| < 0.05 g                          :  8 s
//     both tight gates together                 :  1 s
//
// while a stationary rocket (233 s of pre-launch log) held |roll| < 5 dps
// for 109 s uninterrupted.  HI=30 therefore sits ~30x above anything a
// canopy has produced and well inside what a rocket lying in a field
// sustains.  The accel gate is not redundant: it independently caps the
// exposure at ~8 s for an airframe that descends without rolling, which is
// the one case the roll gate alone would miss.
constexpr float    QUIESCENT_GYRO_DPS       = 5.0f;
constexpr float    QUIESCENT_ACCEL_TOL_MS2  = 0.49f;    // ≈ 0.05 g
constexpr uint8_t  QUIESCENT_COUNT_HI       = 30;       // ~30 s net quiet
constexpr uint8_t  QUIESCENT_COUNT_MAX      = 45;

// #574: the IMU-independent landing path.
//
// Every other route to alt_landed_flag needs the IMU.  impact reads acc_mag;
// quiescent reads acc_mag and roll_rate; gyro_quiet and accel_1g are IMU
// detectors by definition; and gps_stationary, despite its name, is an EKF
// SPEED proxy -- and the EKF is driven by the IMU, so on a dead-IMU flight it
// holds the boost velocity (~260 m/s on the 2026-07-21 HIL bench) and can
// never pass.  That left the 600 s flight timeout as the only way
// a dead-IMU flight reached LANDED, with the servos driving, post_flight_lockout
// unset and the log unfinalised for ten minutes after touchdown.
//
// baro_stable_pass is already a complete statement that the vehicle is on the
// ground: barometer alive, pressure altitude inside +/-50 m of the pad, the
// airframe has actually flown (max_altitude > 15 m), and |dpalt| < 2 m over
// the 1 s slow-detector tick.  A canopy descent cannot satisfy the last of
// those -- terminal velocity is 5-20 m/s, so dpalt is 5-20 m per tick, an
// order of magnitude outside the gate.  What it lacks is permission to decide
// alone, which the vote withholds on the general principle that one detector
// is not a quorum.
//
// So this grants that permission in exactly the case where no quorum is
// reachable: the IMU is not answering, so the other four detectors are
// unavailable rather than merely failing.  The price of deciding on one
// detector is paid in dwell -- 30 net seconds, the same budget the #824
// quiescent path uses, against the vote's 4.
constexpr uint8_t  BARO_LANDED_COUNT_HI     = 30;       // ~30 s net baro-stable
constexpr uint8_t  BARO_LANDED_COUNT_MAX    = 45;
}

TR_KinematicChecks::TR_KinematicChecks()
{
    launch_flag = false;
    launch_path = LaunchPath::None;
    launch_baro_healthy = false;
    alt_landed_flag = false;
    alt_apogee_flag = false;
    vel_u_apogee_flag = false;
    gps_apogee_flag = false;
    pitch_apogee_flag = false;
    apogee_flag = false;
    apogee_backstop_flag = false;
    apogee_single_sensor_flag = false;
    launch_hold_2g_ = {};
    launch_hold_3g_ = {};
    launch_hold_baro_ = {};
    launch_baro_start_alt_ = 0.0f;
    launch_speed = 0.0f;
    launch_run_ = false;
    launch_run_ok_ = false;
    launch_gap_ms_ = 0;
    launch_run_ms_ = 0;
    launch_clock_ok_ = false;
    launch_last_ms_ = 0;
    flown_flag = false;
    flown_baro_above_ = false;
    flown_baro_since_ms_ = 0;
    max_altitude = 0.0f;
    max_altitude_restored_ = 0.0f;
    max_follow_left_ = 0;
    max_speed = 0.0f;
    landing_check_time = 0;
    landing_look_back_alt = 0.0;
    landing_check_dt = 1000;
    apogee_count = 0;
    vel_apogee_count_ = 0;
    pitch_apogee_count_ = 0;
    backstop_descent_count_ = 0;
    single_accel_count_ = 0;
    single_gps_count_ = 0;
    impact_hold_ = {};
    impact_flag = false;
    baro_stable_flag = false;
    gyro_quiet_flag = false;
    gps_stationary_flag = false;
    accel_1g_flag = false;
    quiescent_flag = false;
    baro_landed_flag = false;   // #574
    baro_stable_count_ = 0;
    gyro_quiet_count_ = 0;
    gps_stationary_count_ = 0;
    accel_1g_count_ = 0;
    quiescent_count_ = 0;
    baro_landed_count_ = 0;   // #574
    max_gps_altitude_ = 0.0f;
    gps_apogee_count_ = 0;
    gps_available_ = false;
    last_gps_time_ms_ = 0;
    burnout_seen_ = false;
    burnout_seen_ms_ = 0;
    baro_gate_init_ = false;
    palt_accepted_ = 0.0f;
    last_baro_gate_ms_ = 0;
    consec_baro_rejects_ = 0;

    // KF init
    kf_init_ = false;
    kf_start_ms_ = 0;
    alt_est = 0.0f;
    d_alt_est_ = 0.0f;
    P00_ = 10.0f;  P01_ = 0.0f;
    P10_ = 0.0f;   P11_ = 10.0f;

    // Tunable altitude filter parameters
    // R_ ~ altitude measurement variance; BMP585 noise is ~0.17m, but vibration
    // and barometric formula error add noise, so we use a conservative 1 m^2.
    R_  = 1.0f; // m^2
    // Qz_: slow random drift in altitude (bias/random walk)
    Qz_ = 0.05f; // m^2/s
    // Qv_: allows acceleration to change vertical speed; larger → more responsive rate.
    // Rockets experience high accelerations (>20g), so this needs to be large enough
    // to let the velocity estimate track rapid changes.
    Qv_ = 5.0f; // (m/s)^2
}

void TR_KinematicChecks::reset()
{
    launch_flag = false;
    launch_path = LaunchPath::None;
    launch_baro_healthy = false;
    alt_landed_flag = false;
    alt_apogee_flag = false;
    vel_u_apogee_flag = false;
    gps_apogee_flag = false;
    pitch_apogee_flag = false;
    apogee_flag = false;
    apogee_backstop_flag = false;
    apogee_single_sensor_flag = false;
    launch_hold_2g_ = {};
    launch_hold_3g_ = {};
    launch_hold_baro_ = {};
    launch_baro_start_alt_ = 0.0f;
    launch_speed = 0.0f;
    launch_run_ = false;
    launch_run_ok_ = false;
    launch_gap_ms_ = 0;
    launch_run_ms_ = 0;
    launch_clock_ok_ = false;
    launch_last_ms_ = 0;
    flown_flag = false;
    flown_baro_above_ = false;
    flown_baro_since_ms_ = 0;
    max_altitude = 0.0f;
    max_altitude_restored_ = 0.0f;
    max_follow_left_ = 0;
    max_speed = 0.0f;
    landing_check_time = 0;
    landing_look_back_alt = 0.0;
    apogee_count = 0;
    vel_apogee_count_ = 0;
    pitch_apogee_count_ = 0;
    backstop_descent_count_ = 0;
    single_accel_count_ = 0;
    single_gps_count_ = 0;
    impact_hold_ = {};
    impact_flag = false;
    baro_stable_flag = false;
    gyro_quiet_flag = false;
    gps_stationary_flag = false;
    accel_1g_flag = false;
    quiescent_flag = false;
    baro_landed_flag = false;   // #574
    baro_stable_count_ = 0;
    gyro_quiet_count_ = 0;
    gps_stationary_count_ = 0;
    accel_1g_count_ = 0;
    quiescent_count_ = 0;
    baro_landed_count_ = 0;   // #574
    max_gps_altitude_ = 0.0f;
    gps_apogee_count_ = 0;
    gps_available_ = false;
    last_gps_time_ms_ = 0;
    baro_gate_init_ = false;
    palt_accepted_ = 0.0f;
    last_baro_gate_ms_ = 0;
    consec_baro_rejects_ = 0;
    burnout_seen_ = false;
    burnout_seen_ms_ = 0;
    kf_init_ = false;
    kf_start_ms_ = 0;
    alt_est = 0.0f;
    d_alt_est_ = 0.0f;
    P00_ = 10.0f;  P01_ = 0.0f;
    P10_ = 0.0f;   P11_ = 10.0f;
}

void TR_KinematicChecks::kinematicChecks(float pressure_altitude,
                                         float acc_mag,
                                         float position[3],
                                         float velocity[3],
                                         float roll_rate,
                                         bool  new_baro,
                                         float gps_altitude,
                                         bool  new_gps,
                                         float pitch_rad,
                                         bool  burnout_detected,
                                         bool  baro_locked_out,
                                         float gps_vel_u,
                                         bool  ekf_healthy,
                                         bool  baro_healthy,
                                         bool  imu_healthy,
                                         bool  gnss_may_vote,
                                         bool  baro_reading_fresh,
                                         const InertialVote* inertial,
                                         bool  baro_may_vote)
{
    // Snapshot apogee_flag so the rising-edge reset below sees the
    // state *before* this tick's apogee voting fires (#192).
    const bool apogee_was_set = apogee_flag;

    // ### Baro rate-gate (#166) ###
    // Reject obvious spikes (ejection charges, sensor glitches) before they
    // poison the KF or trip the landing fast path.  The rate test self-scales
    // with dt so a single missed sample doesn't make the next legitimate
    // reading look like a spike, and a step inside MIN_BARO_SPIKE_STEP_M is
    // never one (static-port noise at speed).  After MAX_CONSEC_BARO_REJECTS
    // in a row the next sample is accepted unconditionally so a wedged sensor
    // reseeds.
    if (new_baro)
    {
        if (baro_gate_init_)
        {
            uint32_t dms = millis() - last_baro_gate_ms_;
            float dt = (dms < 1u) ? 0.001f : (dms * 0.001f);
            float step = fabs(pressure_altitude - palt_accepted_);
            float rate = step / dt;
            if (step > MIN_BARO_SPIKE_STEP_M &&
                rate > MAX_BARO_RATE_MS &&
                consec_baro_rejects_ < MAX_CONSEC_BARO_REJECTS)
            {
                consec_baro_rejects_++;
                new_baro = false;
                pressure_altitude = palt_accepted_;
            }
            else
            {
                consec_baro_rejects_ = 0;
                palt_accepted_ = pressure_altitude;
                last_baro_gate_ms_ = millis();
            }
        }
        else
        {
            palt_accepted_ = pressure_altitude;
            last_baro_gate_ms_ = millis();
            baro_gate_init_ = true;
        }
    }
    else if (baro_gate_init_)
    {
        pressure_altitude = palt_accepted_;
    }

    // ### Altitude ###

    // Kalman-filter altitude and altitude rate.
    // Predict step runs every call; update step only when new_baro is true
    // to avoid double-counting stale measurements.
    // Runs before launch check so d_alt_est_ is current for altitude rate confirmation.
    const bool kf_was_init = kf_init_;
    updateAltKF(pressure_altitude, new_baro);
    if (!kf_was_init && kf_init_ && max_altitude == 0.0f)
        max_follow_left_ = MAX_FOLLOW_BARO_SAMPLES;   // #1754: unseeded start

    // ### Check for Launch Conditions ###

    // The primary (#2157): a push that has held 2 g for 50 ms unbroken
    // and gained LAUNCH_SPEED_MPS, by the accelerometer alone -- see
    // LAUNCH_SPEED_MPS for the rule and for why the barometer is no longer in
    // it.  Or, failing that, the accel-only fallback below (#258/#1102).
    if (launch_flag == false)
    {
        // Wall-clock time since the previous pass, for the speed sum.
        const uint32_t launch_now_ms = millis();
        uint32_t launch_dt_ms = launch_clock_ok_ ? (uint32_t)(launch_now_ms - launch_last_ms_) : 0u;
        if (launch_dt_ms > LAUNCH_SPEED_DT_MAX_MS) launch_dt_ms = LAUNCH_SPEED_DT_MAX_MS;
        launch_last_ms_  = launch_now_ms;
        launch_clock_ok_ = true;

        // The push: begins above 2 g, goes on above the push bar, forgives a
        // short dip, and is forgotten when it ends or grows old.
        if (acc_mag > LAUNCH_PUSH_MS2)
            launch_gap_ms_ = 0;
        else if (launch_gap_ms_ <= LAUNCH_PUSH_GAP_MS)
            launch_gap_ms_ = (uint16_t)(launch_gap_ms_ + launch_dt_ms);
        if (launch_run_)
        {
            if (launch_run_ms_ <= LAUNCH_PUSH_MAX_MS)
                launch_run_ms_ = (uint16_t)(launch_run_ms_ + launch_dt_ms);
            if (launch_gap_ms_ > LAUNCH_PUSH_GAP_MS || launch_run_ms_ > LAUNCH_PUSH_MAX_MS)
            {
                launch_run_    = false;
                launch_run_ok_ = false;
                launch_speed   = 0.0f;
            }
        }
        if (!launch_run_ && acc_mag > LAUNCH_ACCEL_MS2)
        {
            launch_run_    = true;
            launch_run_ok_ = false;
            launch_run_ms_ = 0;
            launch_gap_ms_ = 0;
            launch_speed   = 0.0f;
        }
        if (launch_run_)
            launch_speed += (acc_mag - G_MS2) * ((float)launch_dt_ms * 0.001f);

        launch_hold_2g_.step(acc_mag > LAUNCH_ACCEL_MS2, launch_now_ms);
        if (launch_hold_2g_.ms > LAUNCH_ACCEL_HOLD_MS) launch_run_ok_ = true;
        // The accel-only fallback's own hold, over its higher bar.
        launch_hold_3g_.step(acc_mag > LAUNCH_ACCEL_FALLBACK_MS2, launch_now_ms);

        if (launch_run_ && launch_run_ok_ && launch_speed > LAUNCH_SPEED_MPS)
        {
            // Primary: the accelerometer has counted the speed of a launch.
            launch_flag         = true;
            launch_path         = LaunchPath::Speed;
            launch_baro_healthy = baro_healthy;
        }
        else if (launch_hold_3g_.ms > LAUNCH_ACCEL_FALLBACK_HOLD_MS)
        {
            // #258/#1102 accel-only fallback: a quarter second of
            // UNINTERRUPTED >3 g.  Deliberately NOT gated on baro health --
            // see LAUNCH_ACCEL_FALLBACK_MS2.  Since #2157 it decides on a
            // 3-5 g motor, where 250 ms of thrust comes before 10 m/s does,
            // and it is still the launch a restored flight's boost arm
            // mirrors (RecoveryArmGate).  What the barometer claimed on this
            // tick is recorded for the INFLIGHT-entry log.
            launch_flag         = true;
            launch_path         = LaunchPath::AccelOnly;
            launch_baro_healthy = baro_healthy;
        }

        // #1108 baro-only fallback -- ONLY while the IMU is unusable (stale or
        // absent), see LAUNCH_BARO_RATE_MPS for why that gate stays.  A
        // sustained filtered climb, already well off the pad, that keeps
        // rising across the whole run.
        if (!launch_flag)
        {
            const bool climbing = d_alt_est_ > LAUNCH_BARO_RATE_MPS &&
                                  alt_est    > LAUNCH_BARO_ALT_M;
            launch_hold_baro_.step(!imu_healthy && climbing, launch_now_ms);
            // The gain term reads the rate-gated RAW altitude, not the
            // filter: after a pressure step the filter's rate and altitude
            // both move while the raw reading sits flat at the new level.
            if (launch_hold_baro_.passes == 1) launch_baro_start_alt_ = pressure_altitude;
            if (launch_hold_baro_.ms > LAUNCH_BARO_HOLD_MS &&
                pressure_altitude - launch_baro_start_alt_ > LAUNCH_BARO_GAIN_M)
            {
                launch_flag         = true;
                launch_path         = LaunchPath::BaroOnly;
                launch_baro_healthy = baro_healthy;
            }
        }
    }

    // Maximum achieved altitude (KF-smoothed — raw P_alt during boost saw
    // ±15 m sample-to-sample spikes on GTV 67mm 2026-05-09 that the previous
    // 50 m spike-reject window let through, ratcheting max_altitude above the
    // true climb and tripping the baro apogee detector during ascent — #142).
    // First reading always accepted.
    // #1754: for the filter's first MAX_FOLLOW_BARO_SAMPLES accepted readings
    // after an unseeded start the maximum follows it both ways (never below
    // 0), so a bad first reading cannot leave it stalled behind the window.
    if (max_follow_left_ > 0) {
        max_altitude = std::max(0.0f, alt_est);
        if (new_baro) max_follow_left_--;
    } else if (max_altitude == 0.0f || fabs(alt_est - max_altitude) < 50.0f) {
        max_altitude = std::max(max_altitude, alt_est);
    }

    // ### Evidence of flight (#2157; APOGEE_FLOWN_ALT_M) ###
    // Looked for on every pass from launch until it is found, burnout or
    // not: on a real flight it comes during the boost.
    if (launch_flag && !flown_flag)
    {
        if (baro_healthy && alt_est > APOGEE_FLOWN_ALT_M)
        {
            const uint32_t flown_now_ms = millis();
            if (!flown_baro_above_)
            {
                flown_baro_above_    = true;
                flown_baro_since_ms_ = flown_now_ms;
            }
            else if ((uint32_t)(flown_now_ms - flown_baro_since_ms_) >= APOGEE_FLOWN_BARO_MS)
            {
                flown_flag = true;
            }
        }
        else
        {
            flown_baro_above_ = false;
        }

        if (inertial != nullptr && inertial->in_use)
        {
            if (inertial->healthy && inertial->height_m > APOGEE_FLOWN_ALT_M &&
                inertial->vz_up_mps > APOGEE_FLOWN_CLIMB_MPS)
                flown_flag = true;
        }
        else if (ekf_healthy && position[2] > APOGEE_FLOWN_ALT_M)
        {
            flown_flag = true;
        }
    }

    // ================================================================
    // ### Landing Detection: impact + a vote + quiescence (#166, #824) ###
    // Three ways to latch, in the order they are tested below.
    //
    //  1. Fast path (impact): fires master immediately on unambiguous
    //     high-G ground contact, gated on apogee + ground proximity.
    //  2. Slow path: an N-1-of-N vote over four settle-state detectors
    //     (Baro-stable, Gyro-quiet, GPS-stationary, Accel-1g) — independent
    //     signals, so a single noise source cannot drive a false landed.
    //     N is 3 or 4, not always 4: the GPS voter is counted only while
    //     its fix is fresh.  Baro-stable is MANDATORY rather than merely
    //     one of N, because it is the only detector here that carries
    //     altitude information and a quorum reachable without it is
    //     unsound (#824).
    //  3. Extended quiescence: a separate, deliberately baro-independent
    //     path, so that making Baro-stable mandatory cannot strand a
    //     flight whose barometer is dead or whose landing site sits
    //     outside the Baro-stable band.
    //
    // Master ``alt_landed_flag`` latches once true.
    // ================================================================

    // --- Fast path: high-G impact, gated on apogee + ground proximity.
    // The baro rate-gate upstream already filters glitch spikes, but the
    // defensive ``palt > -10`` lower bound mirrors the gate's intent so
    // this path is robust even if the gate is bypassed in future.
    // "Ground proximity" is barometric, so it also demands that the baro has
    // seen the flight (#1103) -- a flat one satisfies the window all flight.
    // One-shot latch — impact_flag stays true once a real impact fires.
    impact_hold_.step(apogee_flag
                          && max_altitude > LANDING_IMPACT_MIN_PEAK_M
                          && pressure_altitude > -10.0f
                          && pressure_altitude < LANDING_IMPACT_ALT_M
                          && acc_mag > LANDING_IMPACT_G * G_MS2,
                      millis());
    if (impact_hold_.passes >= LANDING_IMPACT_MIN_PASSES &&
        impact_hold_.ms >= LANDING_IMPACT_HOLD_MS)
    {
        impact_flag = true;
    }

    // --- Slow detectors: evaluated at 1 Hz inside the existing time gate.
    if (millis() > landing_check_time + landing_check_dt)
    {
        float landing_altitude_change = fabs(pressure_altitude - landing_look_back_alt);
        landing_look_back_alt = pressure_altitude;
        landing_check_time = millis();

        // Sub 1: Baro-stable (was the original slow path; +lower bound)
        //
        // Gated on baro_healthy (#824).  This detector is now mandatory in the
        // vote, on the grounds that it is the only one carrying altitude
        // information — so it must not be satisfiable by a barometer that has
        // stopped telling the truth.  It would be: pressure_altitude retains
        // its last value when the sensor stops responding, which makes
        // landing_altitude_change exactly 0 and looks maximally "stable".  A
        // dead baro frozen at a reading inside the band would then hand the
        // vote its mandatory voter for free, and gyro_quiet + accel_1g could
        // carry the rest at altitude — reopening #824 through the very
        // detector that was supposed to close it.
        const bool baro_stable_pass = (baro_healthy
                                       && pressure_altitude >= BARO_STABLE_PALT_MIN
                                       && pressure_altitude <= BARO_STABLE_PALT_MAX
                                       && landing_altitude_change < BARO_STABLE_DELTA_MAX
                                       && max_altitude > BARO_STABLE_MAX_ALT_MIN);
        if (baro_stable_pass) {
            if (baro_stable_count_ < LANDING_SLOW_COUNT_MAX) baro_stable_count_++;
        } else {
            if (baro_stable_count_ > 0) baro_stable_count_--;
        }
        if (baro_stable_count_ >= LANDING_SLOW_COUNT_HI) baro_stable_flag = true;
        else if (baro_stable_count_ == 0)                baro_stable_flag = false;

        // Sub 2: Gyro-quiet — roll_rate (future: generalize to all axes).
        //
        // #1137: only when the gyro is actually answering.  roll_rate is
        // refreshed under `if (have_ism6_si)`, and have_ism6_si latches on the
        // first successful read and never clears, so a stale IMU leaves the
        // last sample frozen in place indefinitely.  Frozen quiet, that number
        // is a landing vote cast by a sensor that stopped reporting.  The
        // counter is FROZEN rather than decayed: a 100 ms dropout should not
        // erase four seconds of legitimately accumulated quiet, and the vote
        // below stops counting this detector while the IMU is stale anyway.
        if (imu_healthy) {
            const bool gyro_quiet_pass = (fabs(roll_rate) < GYRO_QUIET_DPS);
            if (gyro_quiet_pass) {
                if (gyro_quiet_count_ < LANDING_SLOW_COUNT_MAX) gyro_quiet_count_++;
            } else {
                if (gyro_quiet_count_ > 0) gyro_quiet_count_--;
            }
            if (gyro_quiet_count_ >= LANDING_SLOW_COUNT_HI) gyro_quiet_flag = true;
            else if (gyro_quiet_count_ == 0)                gyro_quiet_flag = false;
        }

        // Sub 3: GPS-stationary — EKF speed proxy; excluded if GPS stale.
        if (gps_available_ && (millis() - last_gps_time_ms_) < 5000)
        {
            const float speed = sqrt(velocity[0]*velocity[0] +
                                     velocity[1]*velocity[1] +
                                     velocity[2]*velocity[2]);
            const bool gps_stationary_pass = (speed < GPS_STATIONARY_SPEED_MS);
            if (gps_stationary_pass) {
                if (gps_stationary_count_ < LANDING_SLOW_COUNT_MAX) gps_stationary_count_++;
            } else {
                if (gps_stationary_count_ > 0) gps_stationary_count_--;
            }
            if (gps_stationary_count_ >= LANDING_SLOW_COUNT_HI) gps_stationary_flag = true;
            else if (gps_stationary_count_ == 0)                gps_stationary_flag = false;
        }

        // Sub 4: Accel-1g floor.  #1137: IMU-derived, so same gate as Sub 2.
        // The caller already substitutes 0.0f for acc_mag while the IMU is
        // stale, which would decay this counter to zero over a dropout the
        // rocket is otherwise flying straight through.
        if (imu_healthy) {
            const bool accel_1g_pass = (fabs(acc_mag - G_MS2) < ACCEL_1G_TOLERANCE_MS2);
            if (accel_1g_pass) {
                if (accel_1g_count_ < LANDING_SLOW_COUNT_MAX) accel_1g_count_++;
            } else {
                if (accel_1g_count_ > 0) accel_1g_count_--;
            }
            if (accel_1g_count_ >= LANDING_SLOW_COUNT_HI) accel_1g_flag = true;
            else if (accel_1g_count_ == 0)                accel_1g_flag = false;
        }

        // Sub 5: Extended quiescence — deliberately NOT one of the votes
        // below; it is an independent path to landed that survives a dead
        // barometer (#824).  Both IMU gates are far tighter than the vote's,
        // and it needs ~30 s of net quiet rather than 4 s.
        //
        // Accumulates only after apogee.  A rocket on the pad is quiescent by
        // definition, and the rising-edge reset further down runs AFTER the
        // vote — so without this gate a full counter carried off the pad would
        // latch LANDED on the first post-apogee tick, before the reset could
        // clear it.  (The four voting detectors escape that ordering only
        // because baro_stable additionally requires max_altitude > 15 m.)
        //
        // When the barometer is healthy the altitude must also be unchanging.
        // The IMU gates alone cannot tell "sitting in a field" from "descending
        // smoothly", so where an altitude reference exists this insists on one;
        // it is dropped only when the baro is unusable, which is the situation
        // this detector exists for.  Note the check is Δpalt only, with no
        // band: that is what lets a rocket that landed hundreds of metres off
        // the pad reference — never able to satisfy baro_stable — still finish
        // its flight.
        //
        // "Unusable" means dead or stale, not out of range (V10 pre-flight
        // review): above about 10.4 km the reading is under the 25 kPa floor
        // and baro_healthy goes false, but the barometer still reads, and a
        // steady drogue descent up there passes both IMU gates.  Without the
        // altitude test the count could reach 30 and call LANDED in the air,
        // making the main safe.  So a fresh reading keeps the test.
        const bool quiescent_alt_ok = (!(baro_healthy || baro_reading_fresh) ||
                                       landing_altitude_change < BARO_STABLE_DELTA_MAX);
        const bool quiescent_pass = (apogee_flag &&
                                     imu_healthy &&   // #1137: both gyro and
                                     quiescent_alt_ok &&
                                     fabs(roll_rate) < QUIESCENT_GYRO_DPS &&
                                     fabs(acc_mag - G_MS2) < QUIESCENT_ACCEL_TOL_MS2);
        if (quiescent_pass) {
            if (quiescent_count_ < QUIESCENT_COUNT_MAX) quiescent_count_++;
        } else {
            if (quiescent_count_ > 0) quiescent_count_--;
        }
        if (quiescent_count_ >= QUIESCENT_COUNT_HI) quiescent_flag = true;
        else if (quiescent_count_ == 0)             quiescent_flag = false;

        // Sub 6: Baro-only landing (#574).  See BARO_LANDED_COUNT_HI above for
        // why one detector is allowed to decide here and nowhere else.
        //
        // Deliberately gated on !imu_healthy.  With a live IMU the ordinary
        // vote reaches quorum in ~4 s and this path must not shorten, lengthen
        // or otherwise perturb it -- a healthy flight takes exactly the code it
        // always did.  This exists only for the flight that would otherwise
        // wait out the 600 s timeout.
        //
        // baro_stable_pass is reused verbatim rather than re-derived, so the
        // barometer-health argument above Sub 1 covers this path too: a dead
        // baro frozen at an in-band reading reads as maximally stable, and
        // baro_healthy is what stops it being handed a landing for free.  With
        // both sensors dead there is no evidence left and the timeout is the
        // correct answer.
        if (!imu_healthy && apogee_flag && baro_stable_pass) {
            if (baro_landed_count_ < BARO_LANDED_COUNT_MAX) baro_landed_count_++;
        } else {
            if (baro_landed_count_ > 0) baro_landed_count_--;
        }
        if (baro_landed_count_ >= BARO_LANDED_COUNT_HI) baro_landed_flag = true;
        else if (baro_landed_count_ == 0)               baro_landed_flag = false;
    }

    // --- Voting: impact alone fires; otherwise N-1 of N over slow flags.
    // Gated on apogee_flag — a static rocket on the pad trips gyro_quiet,
    // gps_stationary, and accel_1g (3 of 4 votes), which would otherwise
    // fire landed pre-flight (caught on bench 2026-05-18).
    if (!alt_landed_flag && apogee_flag)
    {
        if (impact_flag)
        {
            alt_landed_flag = true;
        }
        else if (baro_landed_flag)
        {
            // #574: baro-only, IMU-dead.  Kept out of the vote for the same
            // reason quiescent is -- it works precisely where the vote cannot.
            alt_landed_flag = true;
        }
        else if (quiescent_flag)
        {
            // Baro-independent path (#824).  Kept out of the vote so it still
            // works in exactly the cases the vote cannot: a dead barometer, or
            // a landing site far enough off the pad elevation to fall outside
            // the BARO_STABLE_PALT band.  Costs ~30 s of extra flight time in
            // those cases; the alternative was the 10-minute backstop.
            alt_landed_flag = true;
        }
        else
        {
            uint8_t available = 0;
            uint8_t passed = 0;

            // #1137: an IMU-derived detector with no IMU is UNAVAILABLE, not
            // failing -- exactly how a stale GPS has always been treated.  The
            // distinction matters because the rule below is `passed >=
            // available - 1`: force-failing the two IMU votes would leave
            // baro_stable carrying a 2-of-3 quorum on its own, which is how a
            // frozen gyro used to complete a landing.  Dropping them instead
            // leaves baro_stable + gps_stationary, both of which still have to
            // pass.  With neither an IMU nor a GPS `available` falls to 1 and
            // the >= 2 floor below refuses to call it a landing at all.
            available++; if (baro_stable_flag) passed++;
            if (imu_healthy)
            {
                available++; if (gyro_quiet_flag) passed++;
            }
            if (gps_available_ && (millis() - last_gps_time_ms_) < 5000)
            {
                available++; if (gps_stationary_flag) passed++;
            }
            if (imu_healthy)
            {
                available++; if (accel_1g_flag) passed++;
            }

            // baro_stable is mandatory, not merely one vote among equals
            // (#824).  It is the only altitude-aware detector in the set:
            // gyro_quiet and accel_1g both pass under a canopy at terminal
            // velocity (an accelerometer reads 1 g in steady descent exactly
            // as it does sitting on the ground), so with GPS stale the old
            // 2-of-3 rule could be satisfied entirely by altitude-blind
            // evidence and cut the main deploy.  Requiring baro_stable means
            // every latch has at least one detector that actually knows the
            // rocket is near the ground.
            if (available >= 2 && passed >= 2 && passed >= (available - 1)
                && baro_stable_flag)
            {
                alt_landed_flag = true;
            }
        }
    }

    // ### GPS freshness tracking ###
    // Mark GPS available + stamp the last fix for the voting staleness gate.
    // max_gps_altitude_ is still tracked (cheap, kept for diagnostics) but the
    // GPS apogee test no longer uses it — it fires on Doppler velocity now
    // (#237/#242), which is real-time, unlike the ~4 s-lagging GPS position.
    if (new_gps && launch_flag)
    {
        gps_available_ = true;
        last_gps_time_ms_ = millis();
        max_gps_altitude_ = fmax(max_gps_altitude_, gps_altitude);
    }

    // ================================================================
    // ### Apogee Detection (gated on launch + burnout) ###
    // Four independent tests, each a leaky counter with hysteresis so a
    // single bad sample (EKF wobble, baro glitch, momentary attitude
    // excursion) doesn't latch a vote for the rest of the flight (#166).
    // N-1 of N voting on the sub-flags; master apogee_flag still latches
    // once true.
    // ================================================================
    if (launch_flag && burnout_detected)
    {
        // Stamp the first time burnout is seen — starts the baro settle window.
        if (!burnout_seen_)
        {
            burnout_seen_ = true;
            burnout_seen_ms_ = millis();
        }

        // The vote by sensor (InertialVote): the accelerometer's and the
        // gyro's own estimates stand in for the filter's.
        const bool by_sensor = inertial != nullptr && inertial->in_use;
        const bool inertial_ok = by_sensor && inertial->healthy;

        // --- Test 1: Velocity (EKF vertical velocity negative) ---
        // By sensor: the accelerometer's own vertical velocity.
        const bool vel_pass = by_sensor
            ? (inertial_ok && inertial->height_m > 15.0f && inertial->vz_up_mps < 0.0f)
            : (position[2] > 15.0f && velocity[2] < 0.0f);
        if (vel_pass) {
            if (vel_apogee_count_ < APOGEE_COUNT_MAX) vel_apogee_count_++;
        } else {
            if (vel_apogee_count_ > 0) vel_apogee_count_--;
        }
        if (vel_apogee_count_ >= APOGEE_COUNT_HI)      vel_u_apogee_flag = true;
        else if (vel_apogee_count_ == 0)               vel_u_apogee_flag = false;

        // --- Test 2: Baro altitude (filtered altitude decreasing) ---
        // Uses KF-smoothed alt_est rather than raw pressure_altitude — boost
        // noise on the raw signal was previously tripping this test during
        // ascent (#142). Velocity gate (d_alt_est_ < 20 m/s) is preserved.
        // Ignored during the post-burnout settle window (see
        // BARO_BURNOUT_SETTLE_MS): the bay-pressure snap-back at thrust
        // tail-off reads as a >10 m altitude drop and otherwise casts a false
        // vote the moment this gate opens.
        const bool baro_settled = (millis() - burnout_seen_ms_ >= BARO_BURNOUT_SETTLE_MS);
        const bool baro_pass = (baro_settled &&
                                alt_est > 15.0f &&
                                alt_est < max_altitude - 5.0f &&
                                d_alt_est_ < 20.0f);
        if (baro_pass) {
            if (apogee_count < APOGEE_COUNT_MAX) apogee_count++;
        } else {
            if (apogee_count > 0) apogee_count--;
        }
        if (apogee_count >= APOGEE_COUNT_HI)            alt_apogee_flag = true;
        else if (apogee_count == 0)                     alt_apogee_flag = false;

        // --- Test 3: GPS Doppler vertical velocity (descending) ---
        // Was "GPS altitude below running max", but GPS *position* lags ~4 s
        // and dives during boost (#242) — firing this wildly off (III at
        // T+3.6 s, II at T+9.9 s vs true apogee #237).  GPS *velocity*
        // (Doppler) is real-time, so a sustained descent tracks true apogee.
        // Gated only on a fresh fix — NO gps-altitude gate, since that lag is
        // the bug.  Post-burnout only, so an ascent excursion can't fire it.
        //
        // GnssAscentGate: and only once GNSS has been admitted.  "Post-burnout"
        // was not enough: Rolly Polly III's receiver read -38 m/s while the
        // rocket climbed at 60, 1-2 s after burnout (#242), and the #262
        // quorum is 2-of-4.  Until admission the counter is held at zero, so
        // no pre-admission history can vote the moment it is admitted.
        //
        // #2157: nor before there is evidence of flight (flown_flag).  A
        // descent of 1 m/s needs no flight at all.
        if (!gnss_may_vote || !flown_flag)
        {
            gps_apogee_count_ = 0;
            gps_apogee_flag   = false;
        }
        else if (new_gps && gps_available_)
        {
            const bool gps_pass = (gps_vel_u < -GPS_VEL_APOGEE_DESCENT_MPS);
            if (gps_pass) {
                if (gps_apogee_count_ < GPS_APOGEE_COUNT_MAX) gps_apogee_count_++;
            } else {
                if (gps_apogee_count_ > 0) gps_apogee_count_--;
            }
            if (gps_apogee_count_ >= gps_apogee_count_hi_) gps_apogee_flag = true;
            else if (gps_apogee_count_ == 0)              gps_apogee_flag = false;
        }

        // --- The vote by sensor: each velocity sensor's clear descent ---
        // Counted whatever the quorum, so a sensor left alone mid-descent
        // can call at once; used only when it is alone (below).
        if (by_sensor)
        {
            const bool accel_down = inertial_ok && inertial->height_m > 15.0f &&
                                    inertial->vz_up_mps < -SINGLE_SENSOR_DESCENT_MPS;
            if (accel_down) {
                if (single_accel_count_ < APOGEE_COUNT_MAX) single_accel_count_++;
            } else if (single_accel_count_ > 0) {
                single_accel_count_--;
            }
            if (!gnss_may_vote)
                single_gps_count_ = 0;
            else if (new_gps && gps_available_)
            {
                if (gps_vel_u < -SINGLE_SENSOR_DESCENT_MPS) {
                    if (single_gps_count_ < GPS_APOGEE_COUNT_MAX) single_gps_count_++;
                } else if (single_gps_count_ > 0) {
                    single_gps_count_--;
                }
            }
        }

        // --- Test 4: Pitch below horizontal ---
        // NED convention: +90° = nose up, 0° = horizontal, negative = past horizontal.
        // -5° threshold avoids false trigger from coast oscillation.
        // By sensor: the gyro's own pitch, and only while the rocket is
        // solidly in the atmosphere.  In thin air nothing holds the nose on
        // its path, so pitch says little about apogee; held at zero there,
        // like GPS before admission, so no thin-air history votes later.
        //
        // #2157: and, by sensor or by filter, only once there is evidence of
        // flight (flown_flag): a nose below the horizon needs no flight.
        const bool pitch_may_vote = flown_flag &&
                                    (!by_sensor || (inertial_ok && inertial->pitch_may_vote));
        const bool pitch_pass = pitch_may_vote &&
                                (by_sensor ? inertial->pitch_rad : pitch_rad) < -0.087f;
        if (!pitch_may_vote) {
            pitch_apogee_count_ = 0;
        } else if (pitch_pass) {
            if (pitch_apogee_count_ < APOGEE_COUNT_MAX) pitch_apogee_count_++;
        } else {
            if (pitch_apogee_count_ > 0) pitch_apogee_count_--;
        }
        if (pitch_apogee_count_ >= APOGEE_COUNT_HI)     pitch_apogee_flag = true;
        else if (pitch_apogee_count_ == 0)              pitch_apogee_flag = false;

        // --- Dynamic N-1 of N voting with health-aware quorum (#237/#257) ---
        // Only HEALTHY voters count toward `available`, so a positively-faulted
        // voter (dead baro, diverged EKF) no longer *raises* the bar via
        // `available - 1` — the healthy voters become sufficient.  The
        // `passed >= 2` floor is kept, so we never fire on fewer than two
        // concurring voters during ascent.  Velocity and pitch are both
        // EKF-derived, so an unhealthy EKF excludes BOTH (no double-counting a
        // single sick filter).  With < 2 healthy voters the vote cannot fire —
        // the Layer-2 baro backstop below covers that degraded case.
        //
        // By sensor (InertialVote, owner's design 2026-11-19): the voters are
        // the sensors -- barometer, GNSS and the IMU -- and the filter is none
        // of them.  The floor of two then means two SENSORS.  Above the
        // barometer's range only GNSS and the IMU remain, and both must
        // agree; with one of them gone, the one sensor left calls alone
        // (below the quorum).
        //
        // The IMU is ONE voter (2026-12-18): its accelerometer's velocity and
        // its gyro's pitch both come through the same gyro-integrated
        // attitude (InertialVertical), so one attitude error trips both.
        // Monarch (BARC 2026-12-13): boost vibration put that attitude ~50 deg
        // nose-down; the velocity crossed zero 2.7 s before the top and the
        // pitch went below -5 deg 1.65 s before it; as two voters of four, the
        // two carried the call over a barometer and a GNSS fix both still
        // reading a climb of about 25 m/s.  Counted once,
        // the IMU passes when either estimate does, and needs the barometer or
        // GNSS to agree.  Replayed on the 50 archived logs it added no early
        // or missed call; the price is the slower partner: +0.24-0.53 s after
        // the top where GNSS votes (the pair alone called at -0.1..+0.26 s),
        // about +1 s where the barometer's 5 m drop decides.
        if (!apogee_flag)
        {
            uint8_t available = 0;
            uint8_t passed = 0;

            // Velocity (EKF) — available only when the EKF is healthy.
            // By sensor: the IMU, while InertialVertical is -- one voter,
            // passing on its velocity or on its pitch (the pitch only while it
            // may vote, solidly in the atmosphere).
            const bool vel_available = by_sensor ? inertial_ok : ekf_healthy;
            if (vel_available)
            {
                available++;
                const bool imu_pitch_passes = by_sensor && inertial->pitch_may_vote && pitch_apogee_flag;
                if (vel_u_apogee_flag || imu_pitch_passes) passed++;
            }

            // Baro — excluded during mach lockout or when baro is unhealthy,
            // and once judged stuck this flight (#1764, baro_may_vote): a
            // sealed port's flat reading never passes, so counted it held
            // the vote at one of two with the IMU's voters out.
            if (!baro_locked_out && baro_healthy && baro_may_vote)
            {
                available++;
                if (alt_apogee_flag) passed++;
            }

            // GPS (Doppler) — non-EKF voter, available on a FRESH fix (#262).
            // Re-enabled on the premise that the GNSS dynamic-model change had
            // fixed the boost corruption that forced its exclusion (#237/#242).
            // It had not: Rolly Polly III (06-14) and V (08-29) both flew
            // Airborne <4 g and were corrupted through boost and seconds past
            // burnout.  So it also waits for GnssAscentGate's admission
            // (gnss_may_vote).  The detector is post-burnout only, velocity-
            // based (no laggy-altitude gate), and requires GPS_APOGEE_COUNT_HI
            // sustained descending samples, so a transient can't fire it.  Being non-EKF, it restores
            // voter diversity exactly when the EKF voters and/or baro are at
            // risk — baro mach-locked-out (the #262 common-mode case) or a
            // degraded EKF.  Gated on freshness: gps_apogee_fresh_ms_,
            // GPS_APOGEE_FRESH_MS (500 ms since #262 — this comment used to
            // claim 5 s) unless the caller set the receiver's own.
            const bool gps_fresh = gps_available_ &&
                                   (millis() - last_gps_time_ms_) < gps_apogee_fresh_ms_;
            // Not admitted yet (GnssAscentGate): not a voter at all, so it
            // neither passes nor raises the bar for the others.
            if (gps_fresh && gnss_may_vote)
            {
                available++;
                if (gps_apogee_flag) passed++;
            }

            // Pitch (EKF) — available only when the EKF is healthy.
            // By sensor: part of the IMU's one vote, above.
            if (!by_sensor && ekf_healthy)
            {
                available++;
                if (pitch_apogee_flag) passed++;
            }

            // Quorum: a floor of 2 concurring voters, then N-1 of N — but relax
            // to N-2 once there are > 3 voters (#262).  Adding GPS as a 4th voter
            // under a strict N-1 would turn the nominal 2-of-3 into 3-of-4 and
            // *delay* apogee (observed +0.56 s in flight replay); N-2-when-N>3
            // keeps 4-voter sensitivity at 2-of-4 (== the old 2-of-3) while the
            // 2-concurring floor still bars any single-sensor trigger.  Three or
            // fewer voters (incl. the mach-lockout case: vel+gps+pitch) stay at
            // N-1 → 2-of-3, with GPS supplying the non-EKF diversity.  By
            // sensor there are at most three (barometer, GNSS, IMU): N-1.
            const uint8_t need = (available > 3) ? (uint8_t)(available - 2)
                                                 : (uint8_t)(available - 1);
            if (available >= 2 && passed >= 2 && passed >= need)
            {
                apogee_flag = true;
            }

            // --- The vote by sensor: one sensor left ---
            // With fewer than two sensors available the floor of two can
            // never be met: above the barometer's range with GNSS lost, or
            // with the IMU down and the barometer out.  Rather than wait for
            // a sensor to come back (the barometer, on the way down through
            // 10.4 km at about 210 m/s), the one sensor left may call apogee
            // alone once it reads a clear descent.  The barometer's own
            // single-sensor call is the Layer-2 backstop below; pitch never
            // calls alone, as it does not measure a descent.  The IMU left
            // alone calls on its accelerometer's clear descent, whatever its
            // pitch: the two share one attitude, so the pitch is no second
            // opinion on it.  Two available sensors that disagree still wait:
            // one of them is wrong, and nothing here can tell which.
            if (by_sensor && !apogee_flag && available == 1)
            {
                const bool accel_alone = vel_available && single_accel_count_ >= APOGEE_COUNT_HI;
                const bool gps_alone = gps_fresh && gnss_may_vote && single_gps_count_ >= gps_apogee_count_hi_;
                if (accel_alone || gps_alone)
                {
                    apogee_flag = true;
                    apogee_single_sensor_flag = true;
                }
            }
        }
    } // end burnout gate

    // --- Layer 2: baro-only descent backstop (#257; decoupled from burnout, #556) ---
    // Last-resort net for the degraded case where the primary vote cannot
    // reach quorum (e.g. an unhealthy EKF leaves < 2 healthy voters).  A
    // healthy baro that has fallen >= APOGEE_BACKSTOP_DROP_M below the running
    // peak while still descending is unambiguously past apogee — a condition
    // unreachable during a normal boost, so there is no false-positive
    // exposure.  alt_est / d_alt_est_ / max_altitude all come from the
    // baro-only KF and are updated every call, so this works with a dead EKF
    // *and* a dead IMU.
    //
    // #556: this block is deliberately OUTSIDE the burnout_detected gate above.
    // burnout_detected only ever latches from a fresh-IMU accel sample
    // (main.cpp burnoutDetectStep, gated on ism6_fresh).  If the IMU dies
    // during boost before burnout latches, the gated vote never runs — and
    // while this backstop was still nested inside that gate, apogee was never
    // declared, so drogue/main never fired and the vehicle came in ballistic.
    //
    // #556 (bench-found): the backstop must ALSO ignore baro_locked_out (the
    // transonic mach lockout).  That lockout is driven by the EKF velocity,
    // which a dead IMU freezes/corrupts — so it latches true and never releases
    // (it clears only when speed < BARO_MACH_LOCKOUT_OFF), silently vetoing the
    // very backstop meant to survive a dead IMU.  The vote's baro test (above)
    // still honours the lockout; the backstop does not need it — the
    // 30 m-below-peak + descending + APOGEE_COUNT_HI debounce is self-gating
    // against any ascent / boost / transonic transient (a sustained 30 m drop
    // below the running max cannot occur while climbing), so dropping the
    // lockout gate here removes no real protection and restores the dead-IMU
    // recovery path.  Latches apogee_flag exactly like the vote, enabling the
    // full drogue + main sequence; apogee_backstop_flag records that Layer 2
    // (not the vote) was the path that fired, for post-flight diagnostics.
    //
    // V10 pre-flight review (2026-11-18): "cannot occur while climbing" is not
    // true of the static port.  Its error grows with dynamic pressure through
    // the boost and jumps near Mach 1, and on the project's own port model (5 %
    // of q) the indicated altitude fell 30 m below its peak at T+0.94 s, 294 m/s
    // up, motor burning: apogee, drogue and main under thrust.  So while the
    // IMU is healthy the backstop waits for what the vote waits for -- burnout
    // plus the baro settle window, and no mach lockout (which a live IMU's
    // filter drives correctly).  With a dead IMU neither signal can be trusted
    // (see above), and the backstop stays ungated as #556 made it -- except
    // for the altitude filter's own first second (#1754): after an in-flight
    // reboot a grossly wrong first reading (kilometres high) pulls the filter
    // down through the rocket with its rate far below zero, which reads as a
    // 30 m descent.  The filter starts on the pad, so a normal flight never
    // sees this gate.
    const bool backstop_baro_trusted =
        (!imu_healthy && kf_init_ && millis() - kf_start_ms_ >= BARO_BURNOUT_SETTLE_MS) ||
        (imu_healthy && burnout_seen_ &&
         (millis() - burnout_seen_ms_ >= BARO_BURNOUT_SETTLE_MS) &&
         !baro_locked_out);
    if (launch_flag &&
        backstop_baro_trusted &&
        baro_healthy &&
        alt_est > 15.0f &&
        alt_est <= max_altitude - APOGEE_BACKSTOP_DROP_M &&
        d_alt_est_ < 0.0f)
    {
        if (backstop_descent_count_ < APOGEE_COUNT_MAX) backstop_descent_count_++;
    }
    else if (backstop_descent_count_ > 0)
    {
        backstop_descent_count_--;
    }
    if (backstop_descent_count_ >= APOGEE_COUNT_HI && !apogee_flag)
    {
        apogee_flag = true;
        apogee_backstop_flag = true;
    }

    // ### Apogee rising edge: reset landing sub-flag counters (#192) ###
    // The 1 Hz sub-detectors above accumulate evidence regardless of
    // flight state, so a rocket flying straight pre-apogee (low roll
    // rate, ~0 m/s in EKF frame, ~1g during coast) latches gyro_quiet /
    // gps_stationary / accel_1g before apogee.  The apogee gate on the
    // master vote prevents a false LANDED, but the latched sub-flags
    // would carry pre-apogee history into the post-apogee vote and erode
    // the 3-of-4 margin.  Zero counters + flags at the transition so
    // post-apogee voting reflects only post-apogee evidence.
    if (apogee_flag && !apogee_was_set)
    {
        baro_stable_count_    = 0;
        gyro_quiet_count_     = 0;
        gps_stationary_count_ = 0;
        accel_1g_count_       = 0;
        quiescent_count_      = 0;
        baro_stable_flag    = false;
        gyro_quiet_flag     = false;
        gps_stationary_flag = false;
        accel_1g_flag       = false;
        quiescent_flag      = false;
    }

    // ### Pre-Apogee Max Speed ###
    float speed = sqrt(velocity[0]*velocity[0]+
                       velocity[1]*velocity[1]+
                       velocity[2]*velocity[2]);
    if (!apogee_flag && speed > max_speed)
    {
        max_speed = speed;
    }

}

void TR_KinematicChecks::restoreFlightMaxima(float max_alt_m, float max_speed_mps,
                                             bool past_apogee)
{
    // fmaxf: a NaN from the snapshot is ignored rather than adopted.
    max_altitude_restored_ = fmaxf(max_altitude_restored_, max_alt_m);
    max_speed              = fmaxf(max_speed, max_speed_mps);
    if (past_apogee)
        max_altitude = fmaxf(max_altitude, max_alt_m);
    // #2157: the evidence of flight comes back with the flight.  A snapshot
    // from a false flight on the ground has neither (and a NaN compares false).
    if (past_apogee || max_alt_m > APOGEE_FLOWN_ALT_M)
        flown_flag = true;
}

float TR_KinematicChecks::maxAltitudeReported() const
{
    return fmaxf(max_altitude, max_altitude_restored_);
}

// ======================================================================
// 1D Constant-Velocity Kalman Filter
//
// State: x = [ z, vz ]^T
// Model: z_k+1 = z_k + vz_k*dt + w_z
//        vz_k+1 = vz_k + w_v
// Process noise: Q = [[Qz*dt, 0],[0, Qv*dt]]
// Measurement: y = z + v,  R = R_
//
// The predict step runs every call to propagate the state forward.
// The update step only runs when new_measurement is true, so that
// stale (repeated) baro readings are not double-counted.
//
// Returns filtered altitude; updates d_alt_est_ (altitude rate).
// ======================================================================
float TR_KinematicChecks::updateAltKF(float z_meas, bool new_measurement)
{
    uint32_t now = millis();
    float dt = 0.02f; // default 20 ms if first call
    if (kf_init_) {
        uint32_t dms = now - last_ms_;
        // clamp dt between 0.5 ms and 200 ms to avoid numeric extremes
        dt = constrain(dms * 0.001f, 0.0005f, 0.200f);
    }
    last_ms_ = now;

    if (!kf_init_)
    {
        // Start on the first real barometer reading (#1754). A pass with none
        // has no altitude to start from: on the pad 0 was close enough, but
        // after an in-flight reboot it started the filter 0 m below a rocket
        // high up, and its climb back to the truth outran the 50 m window on
        // max_altitude.
        if (!new_measurement) return alt_est;
        // Initialize state to first measurement
        kf_start_ms_ = now;
        alt_est = z_meas;
        d_alt_est_ = 0.0f;
        // Covariance already set in ctor
        kf_init_ = true;
        return alt_est;
    }

    // ---- Predict ----
    // x = F x
    // F = [[1, dt],
    //      [0, 1]]
    float z_pred  = alt_est + d_alt_est_ * dt;
    float vz_pred = d_alt_est_;

    // P = F P F^T + Q
    const float F00 = 1.0f, F01 = dt;
    const float F10 = 0.0f, F11 = 1.0f;

    float P00p = F00*P00_ + F01*P10_;
    float P01p = F00*P01_ + F01*P11_;
    float P10p = F10*P00_ + F11*P10_;
    float P11p = F10*P01_ + F11*P11_;

    float P00pp = P00p*F00 + P01p*F01;
    float P01pp = P00p*F10 + P01p*F11;
    float P10pp = P10p*F00 + P11p*F01;
    float P11pp = P10p*F10 + P11p*F11;

    // Q (scaled by dt): allow slow drift in z and change in vz
    float Q00 = Qz_ * dt;
    float Q11 = Qv_ * dt;

    P00pp += Q00;
    P11pp += Q11;

    if (new_measurement)
    {
        // ---- Update (measure z) ----
        // y = H x + v, H = [1 0]
        // S = H P H^T + R = P00pp + R
        float S  = P00pp + R_;
        float K0 = P00pp / S;   // gain for z
        float K1 = P10pp / S;   // gain for vz

        float innov = z_meas - z_pred;

        // x = x + K * innov
        alt_est    = z_pred  + K0 * innov;
        d_alt_est_ = vz_pred + K1 * innov;

        // P = (I - K H) P
        // (I - K H) = [[1-K0,   0],
        //              [-K1 ,   1]]
        float P00n = (1.0f - K0) * P00pp;
        float P01n = (1.0f - K0) * P01pp;
        float P10n = P10pp - K1 * P00pp;
        float P11n = P11pp - K1 * P01pp;

        P00_ = P00n;
        P11_ = P11n;
        // Enforce covariance symmetry to prevent float drift over many iterations
        P01_ = 0.5f * (P01n + P10n);
        P10_ = P01_;
    }
    else
    {
        // No new measurement — keep predicted state and covariance
        alt_est    = z_pred;
        d_alt_est_ = vz_pred;

        P00_ = P00pp;
        P11_ = P11pp;
        P01_ = 0.5f * (P01pp + P10pp);
        P10_ = P01_;
    }

    return alt_est;
}

