// The owner's mark on a command sent by radio (LoraUplinkMark.h, #2157), from
// the base station's queue to the rocket's check.
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "LoraUplinkMark.h"
#include "bs_uplink_queue.h"

using lora_uplink_mark::Verdict;
using lora_uplink_mark::check;
using Bin = std::vector<uint8_t>;

namespace
{

constexpr uint32_t kOurs   = 0xD4C3B2A1u;
constexpr uint32_t kTheirs = 0x44332211u;

Bin fixture(const std::string& name)
{
    std::ifstream in(TR_OWNER_CODE_FIXTURE);
    std::stringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str(), head = "\"" + name + "\": \"";
    const size_t at = text.find(head);
    EXPECT_NE(at, std::string::npos) << name;
    if (at == std::string::npos) return {};
    const size_t from = at + head.size();
    const std::string s = text.substr(from, text.find('"', from) - from);
    Bin out;
    for (size_t i = 0; i + 1 < s.size(); i += 2)
        out.push_back((uint8_t)std::stoi(s.substr(i, 2), nullptr, 16));
    return out;
}

Bin packet(uint8_t cmd, size_t payload_len, uint32_t mark)
{
    bs_uplink_queue::Queue q;
    Bin payload(payload_len, 0x77);
    EXPECT_EQ(q.push(0xCA, 7, 0xFF, 0xFF, cmd, payload.data(), payload_len, 8, 0, mark),
              bs_uplink_queue::PushResult::Queued);
    return Bin(q.head()->buf, q.head()->buf + q.head()->len);
}

Verdict heard(const Bin& p, uint32_t mark) { return check(p.data(), p.size(), mark); }

}  // namespace

TEST(LoraUplinkMark, TheTwoEndsAgreeOnTheSizes)
{
    EXPECT_EQ(bs_uplink_queue::kMarkBytes, LORA_UPLINK_MARK_BYTES);
    EXPECT_EQ(bs_uplink_queue::kMaxPacket, LORA_UPLINK_MAX_PACKET);
    EXPECT_EQ(bs_uplink_queue::kHeaderBytes, lora_uplink_mark::kHeaderBytes);
}

TEST(LoraUplinkMark, WhatABaseStationSendsIsTakenByARocketWithTheSameMarkOnly)
{
    for (size_t len = 0; len <= bs_uplink_queue::kMaxPayload; ++len)
    {
        const Bin p = packet(36, len, kOurs);
        EXPECT_EQ(heard(p, kOurs), Verdict::Ok) << len;
        EXPECT_EQ(heard(p, kTheirs), Verdict::OtherOwner) << len;
        EXPECT_EQ(heard(p, 0), Verdict::Ok) << len << ": a rocket without a mark takes them all";
    }
}

TEST(LoraUplinkMark, ABaseStationWithoutAnOwnerReachesOnlyRocketsWithoutAMark)
{
    for (size_t len = 0; len <= bs_uplink_queue::kMaxPayload; ++len)
    {
        const Bin p = packet(10, len, 0);
        EXPECT_EQ(heard(p, 0), Verdict::Ok) << len;
        EXPECT_EQ(heard(p, kOurs), Verdict::OtherOwner) << len;
    }
}

TEST(LoraUplinkMark, EveryByteOfTheMarkCounts)
{
    const Bin good = packet(35, 1, kOurs);
    for (size_t i = good.size() - 4; i < good.size(); ++i)
    {
        Bin p = good;
        p[i] ^= 0x01;
        EXPECT_EQ(heard(p, kOurs), Verdict::OtherOwner) << i;
        EXPECT_EQ(heard(Bin(good.begin(), good.begin() + (long)i), kOurs), Verdict::OtherOwner) << i;
    }
}

// The mark has to be behind the payload, not in it: the longest payload of a
// base station without an owner must not pass because it holds the right bytes.
TEST(LoraUplinkMark, TheRightBytesInsideThePayloadAreNoMark)
{
    Bin p = packet(50, 8, 0);
    for (int i = 0; i < 4; ++i) p[p.size() - 4 + (size_t)i] = (uint8_t)(kOurs >> (8 * i));
    EXPECT_EQ(heard(p, kOurs), Verdict::OtherOwner);
}

TEST(LoraUplinkMark, AFrameShorterThanItSaysIsBrokenWithOrWithoutAMark)
{
    const Bin p = packet(10, 11, 0);
    const Bin cut(p.begin(), p.end() - 1), header(p.begin(), p.begin() + 5);
    for (uint32_t mark : {0u, kOurs})
    {
        EXPECT_EQ(heard(cut, mark), Verdict::Short);
        EXPECT_EQ(heard(header, mark), Verdict::Short);
        EXPECT_EQ(check(nullptr, 0, mark), Verdict::Short);
    }
}

TEST(LoraUplinkMark, TheBytesMatchTheSharedVectors)
{
    const Bin m = fixture("radio_mark"), marked = fixture("uplink_marked");
    ASSERT_EQ(m.size(), 4u);
    const uint32_t mark = m[0] | (uint32_t)m[1] << 8 | (uint32_t)m[2] << 16 | (uint32_t)m[3] << 24;

    const uint8_t channel = 2;
    bs_uplink_queue::Queue q;
    ASSERT_EQ(q.push(0xCA, 153, 80, LORA_NEXT_CH_NO_HOP, 36, &channel, 1, 8, 0, mark),
              bs_uplink_queue::PushResult::Queued);
    EXPECT_EQ(Bin(q.head()->buf, q.head()->buf + q.head()->len), marked);
    EXPECT_EQ(heard(marked, mark), Verdict::Ok);
    EXPECT_EQ(heard(fixture("uplink_no_mark"), mark), Verdict::OtherOwner);
}
