// rate_tilt_policy.h: the accel-to-fin gain that falls with dynamic pressure,
// rate damping and the boost tilt hold. Checked here: zero gains change
// nothing at all, each sign turns the nose back, a value that is not finite
// adds nothing, and the results match the simulator's own law, whose gains
// are the ones that will be flown.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rate_tilt_policy.h"

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kDeg = 3.14159265f / 180.0f;
constexpr float kSea = RateTilt::RHO_REF_KG_M3;

struct Quat { float q[4]; };

// Nose up and leaning `lean` toward body +z (axis 'z') or +y (axis 'y').
// Straight up is a 90 deg pitch from level; a positive FRD pitch rate takes
// +x toward -z, a positive yaw rate takes +x toward +y.
Quat leaning(char axis, float lean)
{
    const float up = 0.5f * 90.0f * kDeg;
    const float a[4] = {std::cos(up), 0.0f, std::sin(up), 0.0f};
    const float h = 0.5f * lean;
    float b[4] = {std::cos(h), 0.0f, 0.0f, 0.0f};
    if (axis == 'z') b[2] = -std::sin(h);
    else             b[3] = std::sin(h);
    return {{a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3],
             a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2],
             a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1],
             a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0]}};
}

const float kStill[3] = {0.0f, 0.0f, 0.0f};

struct Case
{
    float quat[4];
    float rates[3];
    float speed, rho;
    bool  burning;
    float tilt_gain;
    float accel[2];                     // body down, body right, m/s^2
    float accel_to_fin, pitch, yaw;     // what the simulator's law gives
};

// From the simulator (rate_tilt_fins() and qbar_accel_to_fin_scale()): random
// attitudes, rates, speeds and densities, 45 deg per rad/s of damping, 4 deg
// per m/s^2 and the tilt hold both falling above 80 m/s.
const Case kCases[] = {
    {{-0.126449555f, 0.694373846f, -0.157930985f, -0.69058907f}, {0.492972225f, -2.43522811f, -0.401238352f}, 10.0f, 1.22500002f, false, 15.0f,
     {-0.33517924f, -5.44417715f}, 4.0f, -439.681777f, 50.4461948f},
    {{0.448590904f, 0.396246374f, 0.444430023f, -0.666511059f}, {0.100441098f, -0.416231871f, 0.520791411f}, 25.0f, 1.22500002f, true, 60.0f,
     {3.80540466f, 7.30027628f}, 4.0f, -39.2026792f, -2.38041655f},
    {{0.721888304f, 0.151641086f, 0.672627807f, -0.0587712713f}, {-1.24367547f, -2.99105954f, 2.84076166f}, 35.0f, 1.22500002f, false, 60.0f,
     {-3.22558045f, -2.97622395f}, 4.0f, -147.499999f, -139.739168f},
    {{0.805398822f, -0.211975574f, 0.483377337f, 0.26971373f}, {1.63966203f, -2.81792402f, 1.24179053f}, 60.0f, 1.22500002f, true, 15.0f,
     {-2.01209855f, -6.54635668f}, 4.0f, -58.0790668f, -43.9884848f},
    {{-0.340866864f, -0.479365677f, -0.561471343f, 0.582037985f}, {0.780541182f, -1.21102142f, 1.45054007f}, 80.0f, 1.14859533f, false, 60.0f,
     {-4.50055313f, 5.27819014f}, 4.0f, -29.1269429f, 7.78775498f},
    {{0.631770134f, 0.412355691f, 0.633958161f, -0.170077443f}, {-0.428562582f, 1.55223274f, 2.27088118f}, 81.0f, 0.97813797f, true, 60.0f,
     {5.59629345f, -1.69716263f}, 4.0f, 47.3812637f, -49.3042591f},
    {{-0.0360554084f, 0.650663674f, -0.19253616f, -0.733666539f}, {-1.24812829f, 2.22683501f, -1.34775376f}, 120.0f, 1.10449767f, false, 15.0f,
     {-1.60550046f, 1.80655181f}, 1.97173596f, 6.28902656f, 9.28430793f},
    {{-0.111180425f, 0.682526588f, -0.182054371f, -0.699036896f}, {1.51334047f, 0.401867241f, 2.52647805f}, 200.0f, 1.0065881f, true, 60.0f,
     {5.61441803f, -5.29620314f}, 0.778868734f, 5.02320254f, -9.56499021f},
    {{0.816017747f, 0.0809087679f, 0.551454723f, 0.153187871f}, {2.82335258f, 1.72219634f, 1.73950481f}, 10.4868441f, 1.05155373f, false, 60.0f,
     {-6.64168358f, -4.90355873f}, 4.0f, 283.428607f, -332.725101f},
    {{-0.430487692f, -0.528615177f, -0.509545207f, 0.524985731f}, {-1.21945333f, -0.042918127f, 2.09676242f}, 33.6870842f, 1.14473987f, true, 15.0f,
     {-4.58100462f, 0.719722927f}, 4.0f, -19.3816728f, -104.914997f},
    {{-0.185559675f, 0.542624593f, -0.35850668f, -0.736613274f}, {-0.790309012f, 0.538201749f, 1.01719964f}, 41.0221481f, 1.09383869f, false, 60.0f,
     {0.875798941f, -4.82960463f}, 4.0f, 23.2474038f, -56.6349104f},
    {{0.337729812f, 0.543623567f, 0.277881503f, -0.71637553f}, {0.217469558f, 1.64462888f, -0.638011217f}, 60.176403f, 1.09513128f, true, 60.0f,
     {-4.71627998f, 3.8601203f}, 4.0f, -6.30071828f, 28.1612478f},
    {{-0.019920066f, 0.757283211f, -0.107997969f, -0.643787086f}, {-0.642177343f, -0.906890512f, -0.911881566f}, 84.326889f, 0.975655317f, false, 15.0f,
     {0.747958541f, 6.74283934f}, 4.0f, -5.83512212f, 35.8468926f},
    {{0.503013849f, 0.502526999f, 0.620304048f, -0.331159383f}, {2.05269241f, 1.46403801f, 1.87898242f}, 88.3812485f, 1.01978266f, true, 60.0f,
     {-0.288591236f, -2.51653194f}, 3.93684363f, 27.7031134f, -31.4375544f},
    {{0.538572133f, -0.521018147f, 0.447526276f, 0.488057762f}, {0.711939275f, 0.494499177f, -2.3736062f}, 123.981758f, 1.05721009f, false, 60.0f,
     {3.30643868f, -6.58987427f}, 1.92974167f, 8.43539061f, -2.85358583f},
    {{0.696355283f, -0.243159369f, 0.635924816f, 0.227073759f}, {0.992080092f, -1.00285983f, -1.81668735f}, 208.386612f, 1.01707149f, true, 15.0f,
     {-5.64697123f, -3.52169347f}, 0.710043487f, -5.7373228f, 0.409851189f},
    {{0.439659625f, 0.541223764f, 0.347705007f, -0.626799405f}, {2.62160301f, -2.24388695f, -0.509012341f}, 16.0134163f, 1.19329667f, false, 60.0f,
     {7.99684858f, -5.70180893f}, 4.0f, -371.912256f, 68.8149858f},
    {{-0.503538907f, -0.380186945f, -0.697595417f, 0.339510083f}, {0.52975893f, -1.95653188f, 1.60698152f}, 33.4386787f, 1.09802926f, true, 60.0f,
     {-7.85653639f, -6.97199488f}, 4.0f, -123.109637f, -110.818246f},
    {{-0.165082604f, -0.6409145f, -0.313362032f, 0.681014359f}, {1.01482546f, -0.568152964f, -1.40906882f}, 41.3350029f, 1.03477061f, false, 15.0f,
     {-2.04990482f, 4.24496508f}, 4.0f, -29.9001292f, 70.7990144f},
    {{0.52129811f, -0.448479712f, 0.413935304f, 0.596466064f}, {-2.04016995f, -0.33781305f, 2.23659039f}, 65.084259f, 1.21532428f, true, 60.0f,
     {-7.98162556f, -2.55413651f}, 4.0f, -51.8314381f, -41.1273004f},
    {{0.740828931f, -0.166394502f, 0.539054394f, 0.364562422f}, {0.982458174f, 2.25858545f, 1.1013087f}, 84.9250565f, 1.10467887f, false, 60.0f,
     {2.6620307f, -2.81740499f}, 3.9361199f, 29.6212255f, -20.4240356f},
    {{0.636066675f, 0.473498255f, 0.560545146f, -0.23876293f}, {-0.118649185f, -2.83794808f, 0.221529394f}, 88.7191925f, 1.12600517f, true, 15.0f,
     {2.29555917f, -1.7448194f}, 3.5383477f, -12.4800426f, -12.3898138f},
    {{-0.24909997f, -0.675252199f, -0.354936242f, 0.596660614f}, {2.19863558f, 2.25773954f, 2.77466631f}, 121.2211f, 0.981728792f, false, 60.0f,
     {6.3043499f, -1.58199358f}, 2.17384255f, 24.2730962f, -16.4271606f},
    {{0.50378871f, 0.546157777f, 0.404631615f, -0.533087075f}, {-2.03103805f, -0.0770166516f, 0.960304499f}, 206.486954f, 0.95337218f, true, 60.0f,
     {4.97434282f, -1.05312645f}, 0.771486524f, 2.82970004f, -3.78686071f},
};
}  // namespace

TEST(RateTiltPolicy, ZeroGainsLeaveTheFlownCommandBitForBit)
{
    const RateTilt::Gains off;
    for (const Case& c : kCases)
    {
        EXPECT_EQ(RateTilt::accelToFin(4.0f, off, c.speed, c.rho), 4.0f);
        const RateTilt::Fins in = {4.0f * c.accel[0], 4.0f * c.accel[1]};
        const RateTilt::Fins out = RateTilt::addTerms(in, off, c.quat, c.rates, c.speed, c.rho, c.burning);
        EXPECT_EQ(out.pitch_deg, in.pitch_deg);
        EXPECT_EQ(out.yaw_deg, in.yaw_deg);
    }
}

TEST(RateTiltPolicy, MatchesTheSimulatorsLaw)
{
    for (const Case& c : kCases)
    {
        RateTilt::Gains g;
        g.gain_fall_speed_mps = 80.0f;
        g.rate_deg_per_rps = 45.0f;
        g.boost_tilt_deg_per_rad = c.tilt_gain;
        const float k = RateTilt::accelToFin(4.0f, g, c.speed, c.rho);
        EXPECT_NEAR(k, c.accel_to_fin, 1e-4f) << "at " << c.speed << " m/s";
        const RateTilt::Fins out = RateTilt::addTerms({k * c.accel[0], k * c.accel[1]}, g, c.quat,
                                                      c.rates, c.speed, c.rho, c.burning);
        // 0.01 deg: sine and arcsine in single against double precision.
        EXPECT_NEAR(out.pitch_deg, c.pitch, 0.01f) << "at " << c.speed << " m/s";
        EXPECT_NEAR(out.yaw_deg, c.yaw, 0.01f) << "at " << c.speed << " m/s";
    }
}

TEST(RateTiltPolicy, TheGainFallsWithSpeedSquaredAndIsNeverRaised)
{
    RateTilt::Gains g;
    g.gain_fall_speed_mps = 80.0f;
    EXPECT_FLOAT_EQ(RateTilt::accelToFin(4.0f, g, 0.0f, kSea), 4.0f);
    EXPECT_FLOAT_EQ(RateTilt::accelToFin(4.0f, g, 40.0f, kSea), 4.0f);
    EXPECT_FLOAT_EQ(RateTilt::accelToFin(4.0f, g, 80.0f, kSea), 4.0f);
    EXPECT_FLOAT_EQ(RateTilt::accelToFin(4.0f, g, 160.0f, kSea), 1.0f);
    EXPECT_NEAR(RateTilt::accelToFin(4.0f, g, 200.0f, kSea), 0.64f, 1e-4f);
    // Thin air gives the fins less force, so the gain falls later.
    EXPECT_GT(RateTilt::accelToFin(4.0f, g, 160.0f, 1.0f), 1.0f);
}

TEST(RateTiltPolicy, ABadDensityCountsAsSeaLevelNotAsFullGain)
{
    RateTilt::Gains g;
    g.gain_fall_speed_mps = 80.0f;
    for (float rho : {kNaN, kInf, 0.0f, -1.0f, 50.0f})
        EXPECT_FLOAT_EQ(RateTilt::accelToFin(4.0f, g, 160.0f, rho), 1.0f) << rho;
}

TEST(RateTiltPolicy, RateDampingPushesAgainstTheTurnOnEachAxis)
{
    RateTilt::Gains g;
    g.rate_deg_per_rps = 45.0f;
    const Quat up = leaning('z', 0.0f);
    // Nose turning toward -z (positive q): push it toward +z.
    const float q_rate[3] = {0.0f, 0.1f, 0.0f};
    RateTilt::Fins f = RateTilt::addTerms({0.0f, 0.0f}, g, up.q, q_rate, 35.0f, kSea, false);
    EXPECT_NEAR(f.pitch_deg, 4.5f, 1e-4f);
    EXPECT_NEAR(f.yaw_deg, 0.0f, 1e-6f);
    // Nose turning toward +y (positive r): push it toward -y.
    const float r_rate[3] = {0.0f, 0.0f, 0.1f};
    f = RateTilt::addTerms({0.0f, 0.0f}, g, up.q, r_rate, 35.0f, kSea, false);
    EXPECT_NEAR(f.pitch_deg, 0.0f, 1e-6f);
    EXPECT_NEAR(f.yaw_deg, -4.5f, 1e-4f);
    // Rolling is not its business.
    const float p_rate[3] = {5.0f, 0.0f, 0.0f};
    f = RateTilt::addTerms({0.0f, 0.0f}, g, up.q, p_rate, 35.0f, kSea, false);
    EXPECT_NEAR(f.pitch_deg, 0.0f, 1e-6f);
    EXPECT_NEAR(f.yaw_deg, 0.0f, 1e-6f);
}

TEST(RateTiltPolicy, RateDampingFallsWithSpeedAndIsCappedWhenSlow)
{
    RateTilt::Gains g;
    g.rate_deg_per_rps = 10.0f;
    const Quat up = leaning('z', 0.0f);
    const float r_rate[3] = {0.0f, 0.0f, 1.0f};
    const auto yaw = [&](float v) {
        return RateTilt::addTerms({0.0f, 0.0f}, g, up.q, r_rate, v, kSea, false).yaw_deg;
    };
    EXPECT_NEAR(yaw(35.0f), -10.0f, 1e-4f);
    EXPECT_NEAR(yaw(70.0f), -2.5f, 1e-4f);
    EXPECT_NEAR(yaw(17.5f), -40.0f, 1e-3f);
    EXPECT_NEAR(yaw(5.0f), -40.0f, 1e-3f);
    EXPECT_NEAR(yaw(0.0f), -40.0f, 1e-3f);
}

TEST(RateTiltPolicy, TheTiltHoldPushesTheNoseBackAndOnlyWhileTheMotorBurns)
{
    RateTilt::Gains g;
    g.boost_tilt_deg_per_rad = 60.0f;
    const float lean = 5.0f * kDeg;
    const float want = -60.0f * lean;
    const Quat z = leaning('z', lean), y = leaning('y', lean);

    RateTilt::Fins f = RateTilt::addTerms({0.0f, 0.0f}, g, z.q, kStill, 50.0f, kSea, true);
    EXPECT_NEAR(f.pitch_deg, want, 1e-3f);
    EXPECT_NEAR(f.yaw_deg, 0.0f, 1e-3f);
    f = RateTilt::addTerms({0.0f, 0.0f}, g, y.q, kStill, 50.0f, kSea, true);
    EXPECT_NEAR(f.pitch_deg, 0.0f, 1e-3f);
    EXPECT_NEAR(f.yaw_deg, want, 1e-3f);

    f = RateTilt::addTerms({1.0f, 2.0f}, g, z.q, kStill, 50.0f, kSea, false);
    EXPECT_EQ(f.pitch_deg, 1.0f);
    EXPECT_EQ(f.yaw_deg, 2.0f);
}

TEST(RateTiltPolicy, TheTiltHoldFallsWithTheAccelToFinGain)
{
    RateTilt::Gains g;
    g.boost_tilt_deg_per_rad = 60.0f;
    const Quat z = leaning('z', 5.0f * kDeg);
    const auto pitch = [&](float v, float rho) {
        return RateTilt::addTerms({0.0f, 0.0f}, g, z.q, kStill, v, rho, true).pitch_deg;
    };
    const float set = pitch(50.0f, kSea);
    // Without a set speed it is the same at every speed, as Accel->Fin is.
    EXPECT_EQ(pitch(200.0f, kSea), set);
    EXPECT_EQ(pitch(200.0f, kNaN), set);

    g.gain_fall_speed_mps = 80.0f;
    EXPECT_EQ(pitch(50.0f, kSea), set);
    EXPECT_EQ(pitch(80.0f, kSea), set);
    EXPECT_NEAR(pitch(160.0f, kSea), set / 4.0f, 1e-4f);
    EXPECT_NEAR(pitch(160.0f, kNaN), set / 4.0f, 1e-4f);   // no density: sea level
    for (float v : {0.0f, 60.0f, 90.0f, 130.0f, 208.0f})
        EXPECT_NEAR(pitch(v, 1.0f) / set, RateTilt::accelToFin(1.0f, g, v, 1.0f), 1e-5f) << v;
}

// The lean correction of the fin ground test is the flown command for an
// acceleration back toward vertical, projected on the body axes. The tilt
// hold must push the same way, or the ground test and the flight disagree.
TEST(RateTiltPolicy, TheTiltHoldAndTheGroundTestsLeanCorrectionAgree)
{
    RateTilt::Gains g;
    g.boost_tilt_deg_per_rad = 60.0f;
    for (const Case& c : kCases)
    {
        const float q0 = c.quat[0], q1 = c.quat[1], q2 = c.quat[2], q3 = c.quat[3];
        const float north = -(1.0f - 2.0f * (q2 * q2 + q3 * q3));
        const float east  = -(2.0f * (q1 * q2 + q0 * q3));
        const float right = 2.0f * (q1 * q2 - q0 * q3) * north + (1.0f - 2.0f * (q1 * q1 + q3 * q3)) * east;
        const float down  = 2.0f * (q1 * q3 + q0 * q2) * north + 2.0f * (q2 * q3 - q0 * q1) * east;
        const RateTilt::Fins f = RateTilt::addTerms({0.0f, 0.0f}, g, c.quat, kStill, 50.0f, kSea, true);
        EXPECT_GE(f.pitch_deg * down + f.yaw_deg * right, 0.0f);
        const float a = std::hypot(f.pitch_deg, f.yaw_deg), b = std::hypot(down, right);
        if (a > 1.0f && b > 0.01f)
            EXPECT_GT((f.pitch_deg * down + f.yaw_deg * right) / (a * b), 0.999f);
    }
}

TEST(RateTiltPolicy, ATermWithoutAFiniteInputAddsNothingAndTheOtherStays)
{
    RateTilt::Gains g;
    g.rate_deg_per_rps = 45.0f;
    g.boost_tilt_deg_per_rad = 60.0f;
    const Quat z = leaning('z', 5.0f * kDeg);
    for (float bad : {kNaN, kInf, -kInf})
    {
        const float rates[3] = {0.0f, bad, 0.1f};
        const RateTilt::Fins f = RateTilt::addTerms({1.0f, 2.0f}, g, z.q, rates, 35.0f, kSea, true);
        EXPECT_NEAR(f.pitch_deg, 1.0f - 60.0f * 5.0f * kDeg, 1e-3f);
        EXPECT_NEAR(f.yaw_deg, 2.0f, 1e-3f);
    }
    const float bad_quat[4] = {kNaN, 0.0f, 0.0f, 0.0f};
    const float rates[3] = {0.0f, 0.0f, 0.1f};
    const RateTilt::Fins f = RateTilt::addTerms({1.0f, 2.0f}, g, bad_quat, rates, 35.0f, kSea, true);
    EXPECT_NEAR(f.pitch_deg, 1.0f, 1e-4f);
    EXPECT_NEAR(f.yaw_deg, 2.0f - 4.5f, 1e-4f);
}
