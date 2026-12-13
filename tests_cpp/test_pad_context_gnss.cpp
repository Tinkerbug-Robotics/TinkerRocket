// Receiver-identity pad-context record (PCX_GNSS): which GNSS receiver and
// firmware the flight flew, read once at bring-up (console-only before) and
// now emitted once by the flight computer's sendPadContextCal() and forwarded
// log-only by the out computer inside PAD_CONTEXT_MSG.
//
// This pins the wire layout and that {gnss_type, version} round-trips through
// the shared SOF + type + len + CRC16 codec that all three transports
// (I2C / I2S / UART) speak byte-for-byte (TR_MsgCodec). The firmware side's
// static_asserts pin the struct's size/packing; the Python reading of the
// record is pinned in tests/unit/test_pad_context_record.py.

#include <gtest/gtest.h>

#include <cstdio>
#include <cstring>

#include <CRC.h>

#include <TR_MsgCodec.h>
#include <RocketComputerTypes.h>

namespace
{

// One PAD_CONTEXT_MSG frame carrying a PCX_GNSS record, packed with the codec
// then recovered through the deframer; fills the decoded header + body.
bool roundTrip(uint8_t gnss_type, const char* version,
               PadContextHeader& hdr_out, PadContextGnss& gnss_out)
{
    struct __attribute__((packed))
    {
        PadContextHeader h;
        PadContextGnss   g;
    } rec = {};
    rec.h.time_us   = 7000000u;
    rec.h.kind      = PCX_GNSS;
    rec.h.part      = 0;
    rec.h.parts     = 1;
    rec.g.gnss_type = gnss_type;
    std::snprintf(rec.g.version, sizeof(rec.g.version), "%s", version);

    uint8_t frame[tr_msg::MAX_FRAME];
    size_t  frame_len = 0;
    if (!tr_msg::pack(PAD_CONTEXT_MSG, reinterpret_cast<const uint8_t*>(&rec), sizeof(rec),
                      frame, sizeof(frame), frame_len))
        return false;

    tr_msg::MsgDeframer d;
    bool got = false;
    for (size_t i = 0; i < frame_len; ++i) got = d.feed(frame[i]);
    if (!got || d.type() != PAD_CONTEXT_MSG || d.payloadLen() != sizeof(rec)) return false;
    std::memcpy(&hdr_out, d.payload(), sizeof(PadContextHeader));
    std::memcpy(&gnss_out, d.payload() + sizeof(PadContextHeader), sizeof(PadContextGnss));
    return true;
}

}  // namespace

// The wire layout: the header the out computer logs, and the body the flight
// computer fills. Sized to SkyTraqLink::version_[40], so no version truncates.
TEST(PadContextGnss, WireLayout)
{
    EXPECT_EQ(sizeof(PadContextHeader), 7u);
    EXPECT_EQ(sizeof(PadContextGnss), 41u);   // uint8 gnss_type + char[40] version
    EXPECT_EQ(PCX_GNSS, 10);
}

TEST(PadContextGnss, RoundTripsThroughCodec)
{
    PadContextHeader h = {};
    PadContextGnss   g = {};
    ASSERT_TRUE(roundTrip(GNSS_TYPE_PX1105R, "3.6.0 1.7.33 230831", h, g));
    EXPECT_EQ(h.kind, PCX_GNSS);
    EXPECT_EQ(h.part, 0u);
    EXPECT_EQ(h.parts, 1u);
    EXPECT_EQ(g.gnss_type, GNSS_TYPE_PX1105R);
    EXPECT_STREQ(g.version, "3.6.0 1.7.33 230831");   // the SkyTraq kernel/ODM/build-date string
    EXPECT_STREQ(gnssTypeName(g.gnss_type), "PX1105R");  // model name stays in step with the enum
}

// No receiver came up: GNSS_TYPE_NONE and an empty version, itself a useful
// record (the flight carried no GNSS). The empty string survives the codec.
TEST(PadContextGnss, NoReceiverIsAnEmptyVersion)
{
    PadContextHeader h = {};
    PadContextGnss   g = {};
    ASSERT_TRUE(roundTrip(GNSS_TYPE_NONE, "", h, g));
    EXPECT_EQ(g.gnss_type, GNSS_TYPE_NONE);
    EXPECT_STREQ(g.version, "");
}

// A version exactly as long as the field still arrives NUL-terminated (the
// field is one byte longer than the longest SkyTraq version prints to).
TEST(PadContextGnss, LongVersionIsNulTerminated)
{
    PadContextHeader h = {};
    PadContextGnss   g = {};
    char longish[40];
    std::memset(longish, 'v', sizeof(longish) - 1);
    longish[sizeof(longish) - 1] = '\0';
    ASSERT_TRUE(roundTrip(GNSS_TYPE_PX1105R, longish, h, g));
    EXPECT_STREQ(g.version, longish);
    EXPECT_EQ(std::strlen(g.version), sizeof(g.version) - 1);
}
