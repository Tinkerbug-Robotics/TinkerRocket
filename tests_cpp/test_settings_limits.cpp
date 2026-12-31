// The settings the apps do not send because the flight computer would refuse
// them (fixtures/app_behavior/settings_limits.json;
// docs/plans/rockets-and-devices.md, "What a rocket would refuse"). Each app
// has its own copy of these limits, tested against that table. Here the
// firmware's own checks are asked about every value in it, so a limit changed
// on one side only fails.
//
// The checks are the ones the frames go through: ServoConfigGate.h,
// PidConfigGate.h, RollProfileGate.h, roll_tuning_bounds.h and
// antennaOffsetValid. Four are written out in the flight computer's main.cpp,
// which is not built here (the activation speed, the tilt limits, the aim
// point, the target altitude): those use its config.h numbers, the same way.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "PidConfigGate.h"
#include "RocketComputerTypes.h"
#include "RollProfileGate.h"
#include "ServoConfigGate.h"
#include "config.h"   // flight_computer/main/config.h
#include "roll_tuning_bounds.h"

namespace
{

// A case's fields: name -> its numbers in order (true is 1, a list is
// flattened). Reading one marks it, so a field no check knows is noticed.
class Fields
{
public:
    explicit Fields(const std::string& json)
    {
        std::string name;
        for (size_t i = 0; i < json.size();)
        {
            const char c = json[i];
            if (c == '"')
            {
                const size_t end = json.find('"', i + 1);
                name = json.substr(i + 1, end - i - 1);
                values_[name];
                i = end + 1;
            }
            else if (c == '-' || (c >= '0' && c <= '9'))
            {
                char* end = nullptr;
                values_[name].push_back(std::strtod(json.c_str() + i, &end));
                i = static_cast<size_t>(end - json.c_str());
            }
            else if (json.compare(i, 4, "true") == 0)  { values_[name].push_back(1.0); i += 4; }
            else if (json.compare(i, 5, "false") == 0) { values_[name].push_back(0.0); i += 5; }
            else ++i;
        }
    }

    // The field's value, or `other` where the case does not set it.
    float get(const char* name, float other)
    {
        const std::vector<double>& v = list(name);
        return v.empty() ? other : static_cast<float>(v[0]);
    }

    const std::vector<double>& list(const char* name)
    {
        static const std::vector<double> kNone;
        read_.insert(name);
        const auto it = values_.find(name);
        return it == values_.end() ? kNone : it->second;
    }

    std::string unread() const
    {
        for (const auto& v : values_) if (!read_.count(v.first)) return v.first;
        return "";
    }

private:
    std::map<std::string, std::vector<double>> values_;
    std::set<std::string> read_;
};

// Would the flight computer take the group as the case has it? The fields a
// case leaves out are at the apps' factory defaults, which it takes.
bool taken(const std::string& group, Fields& f)
{
    if (group == "SERVO")
    {
        const float travel = f.get("finTravelDeg", 120.0f);
        for (const char* bias : {"servoBias1", "servoBias2", "servoBias3", "servoBias4"}) f.get(bias, 0.0f);
        const bool timing = servoTimingSane(static_cast<int>(f.get("servoHz", 333.0f)),
                                            static_cast<int>(f.get("servoMinUs", 1000.0f)),
                                            static_cast<int>(f.get("servoMaxUs", 2000.0f)));
        return finCalSane(-travel / 2.0f, travel / 2.0f) && timing;
    }
    if (group == "PID")
    {
        return pidConfigSane(f.get("pidKp", 0.12f), f.get("pidKi", 0.01f), f.get("pidKd", 0.0f),
                             f.get("pidMinCmd", -20.0f), f.get("pidMaxCmd", 20.0f));
    }
    if (group == "ROLL_CONTROL")
    {
        f.get("useAngleControl", 0.0f);
        f.get("rollDelayMs", 0.0f);
        const float speed = f.get("rollMinSpeedMps", 0.0f);
        const bool cap = roll_tuning::rateCapOk(f.get("rateCapDps", 60.0f));
        const bool gain = roll_tuning::kpAngleOk(f.get("kpAngle", 2.0f));
        const bool separation = roll_tuning::integralSepOk(f.get("integralSepThreshold", 200.0f));
        return cap && gain && separation && speed >= 0.0f && speed <= config::ROLL_CONTROL_MIN_SPEED_MAX_MPS;
    }
    if (group == "ROLL_PROFILE")
    {
        const std::vector<double>& w = f.list("rollWaypoints");
        RollProfileData p = {};
        p.num_waypoints = static_cast<uint8_t>(w.size() / 2);
        for (size_t i = 0; i < w.size() / 2 && i < MAX_ROLL_WAYPOINTS; ++i)
        {
            p.waypoints[i].time_s = static_cast<float>(w[2 * i]);
            p.waypoints[i].angle_deg = static_cast<float>(w[2 * i + 1]);
        }
        return rollProfileSane(p);
    }
    if (group == "GUIDANCE")
    {
        const auto tilt_ok = [](float deg) { return deg > 0.0f && deg <= config::FLIGHT_STABILIZATION_TILT_LIMIT_MAX_DEG; };
        const float mode = f.get("pnTargetMode", 0.0f);
        const float east = f.get("pnTargetE", 0.0f), north = f.get("pnTargetN", 0.0f);
        f.get("guidanceEnabled", 0.0f);
        const bool ok[] = {
            roll_tuning::navGainOk(f.get("pnNavGain", 5.0f)),
            roll_tuning::maxAccelOk(f.get("pnMaxAccel", 20.0f)),
            roll_tuning::accelToFinOk(f.get("pnAccelToFin", 4.0f)),
            roll_tuning::maxFinOk(f.get("pnMaxFinDeg", 15.0f)),
            roll_tuning::minSpeedOk(f.get("pnMinSpeed", 15.0f)),
            roll_tuning::kpPosOk(f.get("pnKpPos", 0.8f)),
            roll_tuning::kdVelOk(f.get("pnKdVel", 1.5f)),
            f.get("pnTargetAltM", 600.0f) > 0.0f,
            f.get("pnGuidanceLaw", 0.0f) <= GUIDE_LAW_MAX,
            tilt_ok(f.get("pnTiltLimitBoostDeg", 15.0f)),
            tilt_ok(f.get("pnTiltLimitCoastDeg", 20.0f)),
            roll_tuning::gainFallSpeedOk(f.get("pnGainFallSpeed", 0.0f)),
            roll_tuning::rateDampOk(f.get("pnRateDamp", 0.0f)),
            roll_tuning::boostTiltOk(f.get("pnBoostTilt", 0.0f)),
            roll_tuning::finPulseOk(f.get("pnFinPulseDeg", 0.0f)),
            mode == GUIDE_TARGET_OVERHEAD ||
                (mode == GUIDE_TARGET_POINT && std::hypot(east, north) <= config::FLIGHT_STABILIZATION_MAX_AIM_RADIUS_M),
        };
        for (bool each : ok) if (!each) return false;
        return true;
    }
    if (group == "ANTENNA_OFFSET")
    {
        AntennaOffsetConfigData a = {};
        a.known = static_cast<uint8_t>(f.get("antennaOffsetKnown", 0.0f));
        a.x_mm = static_cast<int16_t>(f.get("antennaXMm", 0.0f));
        a.y_mm = static_cast<int16_t>(f.get("antennaYMm", 0.0f));
        a.z_mm = static_cast<int16_t>(f.get("antennaZMm", 0.0f));
        return antennaOffsetValid(a);
    }
    return true;   // a switch or a choice from a list: the apps offer nothing else
}

}  // namespace

TEST(SettingsLimits, TheAppsRefuseWhatTheFlightComputerRefuses)
{
    std::ifstream in(TR_SETTINGS_LIMITS_FIXTURE);
    ASSERT_TRUE(in) << TR_SETTINGS_LIMITS_FIXTURE;
    const std::string kGroup = "{\"group\": \"", kSet = "\", \"set\": ", kReason = ", \"reason\": ";
    int refused = 0, sent = 0;
    std::set<std::string> groups;
    for (std::string line; std::getline(in, line);)
    {
        const size_t g = line.find(kGroup);
        if (g == std::string::npos) continue;
        const size_t s = line.find(kSet, g), r = line.rfind(kReason);
        ASSERT_NE(s, std::string::npos) << line;
        ASSERT_NE(r, std::string::npos) << line;
        const std::string group = line.substr(g + kGroup.size(), s - g - kGroup.size());
        Fields fields(line.substr(s + kSet.size(), r - s - kSet.size()));
        const bool held_back = line.compare(r + kReason.size(), 4, "null") != 0;
        EXPECT_EQ(taken(group, fields), !held_back) << line;
        EXPECT_EQ(fields.unread(), "") << "no check reads this field: " << line;
        groups.insert(group);
        ++(held_back ? refused : sent);
    }
    // The table is there and was read: a format change must not empty the test.
    EXPECT_GE(refused, 60);
    EXPECT_GE(sent, 60);
    EXPECT_EQ(groups.size(), 14u);
}
