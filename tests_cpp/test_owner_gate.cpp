// The owner code's rules (OwnerGate.h, docs/plans/2157-owner-code.md): who gets
// in, what a closed link may do, and what happens when something is broken.
// The bytes come from the fixture the two apps read too.
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "OwnerGate.h"
#include "OwnerHash.h"
#include "OwnerTakeBack.h"

using namespace tr_owner;
using Bin = std::vector<uint8_t>;

extern "C" int psa_shim_fail_update_after;

namespace
{

std::string fixture(const std::string& name)
{
    static const std::string text = [] {
        std::ifstream in(TR_OWNER_CODE_FIXTURE);
        std::stringstream ss;
        ss << in.rdbuf();
        return ss.str();
    }();
    const std::string head = "\"" + name + "\": \"";
    const size_t at = text.find(head);
    EXPECT_NE(at, std::string::npos) << name;
    if (at == std::string::npos) return "";
    const size_t from = at + head.size();
    return text.substr(from, text.find('"', from) - from);
}

Bin hex(const std::string& name)
{
    const std::string s = fixture(name);
    Bin out;
    for (size_t i = 0; i + 1 < s.size(); i += 2)
        out.push_back((uint8_t)std::stoi(s.substr(i, 2), nullptr, 16));
    return out;
}

Bin helloOf(const Gate& g, uint8_t take_back_s = 0)
{
    Bin out(kHelloBytes);
    g.hello(out.data(), take_back_s);
    return out;
}

Bin advOf(const Gate& g, bool take_back = false)
{
    Bin out(kAdvFieldBytes);
    g.advField(out.data(), take_back);
    return out;
}

Gate ownedGate()
{
    const Bin rec = hex("record");
    Gate g;
    g.load(psaSha256, rec.data(), rec.size());
    return g;
}

Gate freeGate()
{
    Gate g;
    g.load(psaSha256, nullptr, 0);
    return g;
}

void connect(Gate& g) { g.connect(hex("nonce").data()); }

Gate::Proof prove(Gate& g, const Bin& proof) { return g.onProof(proof.data(), proof.size()); }

bool mayName(const Gate& g, const Bin& key, bool take_back = false)
{
    Owner o;
    return g.newOwner(key.data(), key.size(), take_back, o);
}

// As the firmware does it: checked, stored, then in force.
void nameOwner(Gate& g, const Bin& key, bool take_back = false, bool same_link = true)
{
    Owner o;
    ASSERT_TRUE(g.newOwner(key.data(), key.size(), take_back, o));
    g.setOwner(o, same_link);
}

bool mayMark(const Gate& g, const Bin& payload)
{
    Owner o;
    return g.newMark(payload.data(), payload.size(), o);
}

void setMark(Gate& g, const Bin& payload)
{
    Owner o;
    ASSERT_TRUE(g.newMark(payload.data(), payload.size(), o));
    g.setOwner(o, true);
}

Bin payloadOf(const std::string& write)
{
    const Bin w = hex(write);
    return Bin(w.begin() + 1, w.end());
}

uint32_t markOf(const std::string& name) { return readLe32(hex(name).data()); }

struct OwnerGate : ::testing::Test
{
    void TearDown() override { psa_shim_fail_update_after = -1; }
};

}  // namespace

// ---- The shared bytes ----

TEST_F(OwnerGate, ProofLabelAndRecordMatchTheSharedVectors)
{
    const Bin key = hex("key");
    ASSERT_EQ(key.size(), kKeyBytes);

    Bin proof(kProofBytes), label(kLabelBytes), rec(kRecordBytes), mark(kMarkBytes);
    ASSERT_TRUE(proofFor(psaSha256, key.data(), hex("nonce").data(), proof.data()));
    ASSERT_TRUE(scanLabel(psaSha256, key.data(), label.data()));
    Owner owner;
    memcpy(owner.key, key.data(), kKeyBytes);
    owner.mark = radioMark(psaSha256, key.data());
    writeLe32(mark.data(), owner.mark);
    encodeRecord(owner, rec.data());
    EXPECT_EQ(proof, hex("proof"));
    EXPECT_EQ(label, hex("scan_label"));
    EXPECT_EQ(mark, hex("radio_mark"));
    EXPECT_EQ(rec, hex("record"));
}

TEST_F(OwnerGate, TheWritesStartWithTheCommandNumbers)
{
    EXPECT_EQ(hex("write_proof")[0], kCmdProof);
    EXPECT_EQ(hex("write_set_owner")[0], kCmdSetOwner);
    EXPECT_EQ(hex("write_remove_owner")[0], kCmdRemoveOwner);
    EXPECT_EQ(hex("write_set_radio_mark")[0], kCmdSetRadioMark);
    EXPECT_EQ(hex("write_no_radio_mark")[0], kCmdSetRadioMark);
    for (int cmd = 0; cmd <= 255; ++cmd)
        EXPECT_EQ(isOwnerCommand((uint8_t)cmd), cmd >= 89 && cmd <= 92) << cmd;
}

TEST_F(OwnerGate, FramesFitALinkWhoseSizeIsNotAgreedYet)
{
    EXPECT_LE(kHelloBytes, 20u);
    EXPECT_LE(1 + kProofBytes, 20u);
    EXPECT_LE(1 + kKeyBytes, 20u);
}

TEST_F(OwnerGate, TheBroadcastStillFitsWithItsField)
{
    const size_t flags = 3, service_uuid = 18, field = 2 + kAdvFieldBytes;
    EXPECT_LE(flags + service_uuid + field, 31u);
}

// ---- A board without an owner ----

TEST_F(OwnerGate, WithoutAnOwnerEveryPhoneGetsInAndEveryCommandPasses)
{
    Gate g = freeGate();
    EXPECT_FALSE(g.open());   // nobody is connected
    connect(g);
    EXPECT_TRUE(g.open());
    EXPECT_FALSE(g.waitsForProof());
    for (int cmd = 0; cmd <= 255; ++cmd)
    {
        if (isOwnerCommand((uint8_t)cmd)) continue;
        EXPECT_EQ(g.admit((uint8_t)cmd), Gate::Write::Pass) << cmd;
    }
    EXPECT_EQ(helloOf(g), hex("hello_no_owner"));
    EXPECT_EQ(advOf(g), hex("adv_no_owner"));
}

TEST_F(OwnerGate, AProofToABoardWithoutAnOwnerGetsTheHello)
{
    Gate g = freeGate();
    connect(g);
    EXPECT_EQ(prove(g, hex("proof")), Gate::Proof::SendHello);
    EXPECT_TRUE(g.open());
}

// ---- A board with one ----

TEST_F(OwnerGate, WithAnOwnerNothingPassesBeforeTheProof)
{
    Gate g = ownedGate();
    connect(g);
    EXPECT_FALSE(g.open());
    EXPECT_TRUE(g.waitsForProof());
    // Power Off (8), pyro tests (35, 36), updates (70 to 72), the relay (50):
    // all of them, whatever the number.
    for (int cmd = 0; cmd <= 255; ++cmd)
    {
        if (isOwnerCommand((uint8_t)cmd)) continue;
        EXPECT_EQ(g.admit((uint8_t)cmd), Gate::Write::Refuse) << cmd;
    }
    EXPECT_EQ(helloOf(g), hex("hello_closed"));
    EXPECT_EQ(advOf(g), hex("adv_owner"));
}

TEST_F(OwnerGate, TheRightProofOpensTheLink)
{
    Gate g = ownedGate();
    connect(g);
    EXPECT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    EXPECT_TRUE(g.open());
    EXPECT_EQ(g.admit(8), Gate::Write::Pass);
    EXPECT_EQ(helloOf(g), hex("hello_open"));
    // A repeat is harmless.
    EXPECT_EQ(prove(g, hex("proof")), Gate::Proof::SendHello);
    EXPECT_TRUE(g.open());
}

TEST_F(OwnerGate, AWrongProofDoesNot)
{
    const Bin right = hex("proof");
    std::vector<Bin> wrong = {Bin(kProofBytes, 0), Bin(right.begin(), right.end() - 1), Bin(1, 0)};
    for (size_t i = 0; i < kProofBytes; ++i)
    {
        Bin p = right;
        p[i] ^= 0x01;
        wrong.push_back(p);
    }
    Bin longer = right;
    longer.push_back(0);
    wrong.push_back(longer);
    for (const Bin& p : wrong)
    {
        Gate g = ownedGate();
        connect(g);
        EXPECT_EQ(prove(g, p), Gate::Proof::Wrong);
        EXPECT_FALSE(g.open());
    }
}

TEST_F(OwnerGate, AProofHoldsForItsOwnConnectionOnly)
{
    Gate g = ownedGate();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    g.disconnect();
    EXPECT_FALSE(g.open());

    Bin nonce = hex("nonce");
    nonce[0] ^= 0xFF;
    g.connect(nonce.data());
    EXPECT_FALSE(g.open());                                     // not carried over
    EXPECT_EQ(prove(g, hex("proof")), Gate::Proof::Wrong);      // nor replayed
}

TEST_F(OwnerGate, AnEmptyProofAsksForTheHelloAgain)
{
    Gate g = ownedGate();
    connect(g);
    EXPECT_EQ(g.onProof(nullptr, 0), Gate::Proof::SendHello);
    EXPECT_TRUE(g.waitsForProof());
}

// ---- Setting and removing ----

TEST_F(OwnerGate, AFreeBoardTakesAnOwnerAndTheLinkThatSetItStaysOpen)
{
    Gate g = freeGate();
    connect(g);
    const Bin key = hex("key");
    nameOwner(g, key);
    EXPECT_TRUE(g.open());
    EXPECT_EQ(helloOf(g), hex("hello_open"));
    EXPECT_EQ(advOf(g), hex("adv_owner"));

    g.disconnect();
    connect(g);
    EXPECT_FALSE(g.open());
    EXPECT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
}

TEST_F(OwnerGate, AClosedLinkCannotNameAnOwnerOrRemoveOne)
{
    Gate g = ownedGate();
    connect(g);
    const Bin key(kKeyBytes, 0x11);
    EXPECT_FALSE(mayName(g, key));
    EXPECT_FALSE(g.mayRemoveOwner());
}

TEST_F(OwnerGate, TheOwnerCanChangeTheCodeAndTheOldOneStopsWorking)
{
    Gate g = ownedGate();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    const Bin key(kKeyBytes, 0x11);
    nameOwner(g, key);
    EXPECT_TRUE(g.open());

    g.disconnect();
    connect(g);
    EXPECT_EQ(prove(g, hex("proof")), Gate::Proof::Wrong);
}

TEST_F(OwnerGate, RemovingTheOwnerMakesTheBoardFreeAgain)
{
    Gate g = ownedGate();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    ASSERT_TRUE(g.mayRemoveOwner());
    g.removeOwner();
    EXPECT_TRUE(g.open());
    EXPECT_EQ(helloOf(g), hex("hello_no_owner"));
    EXPECT_EQ(advOf(g), hex("adv_no_owner"));
    g.disconnect();
    connect(g);
    EXPECT_TRUE(g.open());
}

TEST_F(OwnerGate, AKeyOfTheWrongSizeOrAllZeroIsNoOwner)
{
    Gate g = freeGate();
    connect(g);
    const Bin zero(kKeyBytes, 0), tooShort(kKeyBytes - 1, 1), tooLong(kKeyBytes + 1, 1);
    for (bool take_back : {false, true})
    {
        EXPECT_FALSE(mayName(g, zero, take_back));
        EXPECT_FALSE(mayName(g, tooShort, take_back));
        EXPECT_FALSE(mayName(g, tooLong, take_back));
        EXPECT_FALSE(mayName(g, Bin(), take_back));
    }
}

TEST_F(OwnerGate, NobodyConnectedMeansNobodyMayChangeTheOwner)
{
    Gate g = freeGate();
    const Bin key = hex("key");
    EXPECT_FALSE(mayName(g, key));
    EXPECT_FALSE(mayName(g, key, /*take_back=*/true));
    EXPECT_FALSE(g.mayRemoveOwner());
}

// ---- The radio mark ----

TEST_F(OwnerGate, AnOwnerBringsItsOwnMarkAndNoOwnerMeansNone)
{
    EXPECT_EQ(freeGate().mark(), 0u);
    EXPECT_EQ(ownedGate().mark(), markOf("radio_mark"));

    Gate g = freeGate();
    connect(g);
    nameOwner(g, hex("key"));
    EXPECT_EQ(g.mark(), markOf("radio_mark"));
    g.removeOwner();
    EXPECT_EQ(g.mark(), 0u);
}

TEST_F(OwnerGate, ARocketOnAnotherNetworkTakesThatNetworksMarkAndKeepsItsOwner)
{
    Gate g = ownedGate();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    setMark(g, payloadOf("write_set_radio_mark"));
    EXPECT_EQ(g.mark(), readLe32(payloadOf("write_set_radio_mark").data()));
    EXPECT_TRUE(g.open());
    EXPECT_EQ(helloOf(g), hex("hello_other_mark"));
    EXPECT_EQ(advOf(g), hex("adv_owner"));

    // Its owner's code still opens it, and brings it back to its own mark.
    g.disconnect();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    setMark(g, hex("radio_mark"));
    EXPECT_EQ(helloOf(g), hex("hello_open"));
}

TEST_F(OwnerGate, TheMarkComesBackAfterARestart)
{
    const Bin rec = hex("record_other_mark");
    Gate g;
    g.load(psaSha256, rec.data(), rec.size());
    EXPECT_TRUE(g.hasOwner());
    EXPECT_EQ(g.mark(), readLe32(payloadOf("write_set_radio_mark").data()));
}

TEST_F(OwnerGate, FourZerosMeanANetworkWithoutAnOwner)
{
    Gate g = ownedGate();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    setMark(g, payloadOf("write_no_radio_mark"));
    EXPECT_EQ(g.mark(), 0u);        // takes every command on its network again
    EXPECT_TRUE(g.hasOwner());      // the phone still needs the code
    EXPECT_EQ(helloOf(g)[2] & kHelloOtherMark, kHelloOtherMark);
}

TEST_F(OwnerGate, OnlyAPhoneThatGotInSetsTheMarkAndOnlyOnABoardWithAnOwner)
{
    const Bin mark = payloadOf("write_set_radio_mark");
    Gate closed = ownedGate();
    connect(closed);
    EXPECT_FALSE(mayMark(closed, mark));

    Gate none = freeGate();
    connect(none);
    ASSERT_TRUE(none.open());
    EXPECT_FALSE(mayMark(none, mark));

    Gate g = ownedGate();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    EXPECT_TRUE(mayMark(g, mark));
    EXPECT_FALSE(mayMark(g, Bin()));
    EXPECT_FALSE(mayMark(g, Bin(3, 1)));
    EXPECT_FALSE(mayMark(g, Bin(5, 1)));
}

TEST_F(OwnerGate, ANewOwnerResetsTheMark)
{
    const Bin rec = hex("record_other_mark");
    Gate g;
    g.load(psaSha256, rec.data(), rec.size());
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    nameOwner(g, hex("key"));
    EXPECT_EQ(g.mark(), markOf("radio_mark"));
    EXPECT_EQ(helloOf(g), hex("hello_open"));
}

// ---- Taking a board back ----

TEST_F(OwnerGate, TheHelloAndTheBroadcastSayWhenItCanBeTakenBack)
{
    Gate g = ownedGate();
    connect(g);
    EXPECT_EQ(helloOf(g, 120), hex("hello_take_back"));
    EXPECT_EQ(advOf(g, true), hex("adv_take_back"));

    // A board without an owner has nothing to take back.
    Gate none = freeGate();
    connect(none);
    EXPECT_EQ(helloOf(none, 120), hex("hello_no_owner"));
    EXPECT_EQ(advOf(none, true), hex("adv_no_owner"));
}

TEST_F(OwnerGate, WhileItCanBeTakenBackAPhoneWithoutTheCodeMayNameAnOwnerAndNothingElse)
{
    Gate g = ownedGate();
    connect(g);
    const Bin key(kKeyBytes, 0x11);
    EXPECT_FALSE(mayName(g, key, /*take_back=*/false));
    EXPECT_TRUE(mayName(g, key, /*take_back=*/true));
    EXPECT_FALSE(g.mayRemoveOwner());
    EXPECT_FALSE(mayMark(g, payloadOf("write_set_radio_mark")));
    EXPECT_EQ(g.admit(8), Gate::Write::Refuse);
    EXPECT_FALSE(g.open());
}

TEST_F(OwnerGate, ThePhoneThatTookItBackGetsInAndTheOldCodeStopsWorking)
{
    Gate g = ownedGate();
    connect(g);
    nameOwner(g, Bin(kKeyBytes, 0x11), /*take_back=*/true);
    EXPECT_TRUE(g.open());
    EXPECT_NE(g.mark(), markOf("radio_mark"));
    g.disconnect();
    connect(g);
    EXPECT_FALSE(g.open());
    EXPECT_EQ(prove(g, hex("proof")), Gate::Proof::Wrong);
}

TEST_F(OwnerGate, APhoneThatCameWhileTheNewOwnerWasBeingStoredGetsNothing)
{
    Gate g = ownedGate();
    connect(g);
    nameOwner(g, Bin(kKeyBytes, 0x11), /*take_back=*/true, /*same_link=*/false);
    EXPECT_FALSE(g.open());
    EXPECT_TRUE(g.waitsForProof());

    // The same on a board that had no owner: that one was open, and stays so
    // for this connection.
    Gate none = freeGate();
    connect(none);
    nameOwner(none, hex("key"), false, /*same_link=*/false);
    EXPECT_TRUE(none.open());
}

TEST(OwnerTakeBack, OpensForTwoMinutesAndCountsDown)
{
    TakeBackWindow w;
    EXPECT_EQ(w.secondsLeft(5000), 0);
    w.open(5000);
    EXPECT_EQ(w.secondsLeft(5000), 120);
    EXPECT_EQ(w.secondsLeft(5000 + 60000), 61);   // rounded up: never 0 while it is open
    EXPECT_EQ(w.secondsLeft(5000 + 119999), 1);
    EXPECT_EQ(w.secondsLeft(5000 + 120001), 0);
    w.open(5000);
    w.close();
    EXPECT_FALSE(w.isOpen(5001));
}

TEST(OwnerTakeBack, HoldsWhereTheClockWrapsAndDoesNotComeBack)
{
    TakeBackWindow w;
    const uint32_t t0 = 0xFFFFFFFFu - 60000u;
    w.open(t0);
    EXPECT_TRUE(w.isOpen(t0 + 119000u));
    EXPECT_FALSE(w.isOpen(t0 + 121000u));

    // Serviced once it is over, it stays closed when the clock comes round.
    w.service(t0 + 100000u);
    EXPECT_TRUE(w.isOpen(t0 + 100000u));
    w.service(t0 + 121000u);
    for (uint32_t days = 1; days < 50; ++days)
        EXPECT_FALSE(w.isOpen(t0 + days * 86400000u)) << days;

    // The moment that would be stored as "closed" is not lost.
    w.open(0u - kTakeBackMs);
    EXPECT_TRUE(w.isOpen(0u - kTakeBackMs));
}

// ---- Faults open the board, they never shut it ----

TEST_F(OwnerGate, ADamagedRecordIsNoOwnerAndTheHelloSaysSo)
{
    const Bin good = hex("record");
    for (size_t i = 0; i < good.size(); ++i)
    {
        if (i == 3) continue;   // checked below: it is under the checksum too
        Bin bad = good;
        bad[i] ^= 0x40;
        Gate g;
        g.load(psaSha256, bad.data(), bad.size());
        connect(g);
        EXPECT_TRUE(g.open()) << i;
        EXPECT_EQ(helloOf(g)[2], kHelloOpen | kHelloDamaged) << i;
    }
    Bin reserved = good;
    reserved[3] = 1;
    Gate g;
    g.load(psaSha256, reserved.data(), reserved.size());
    EXPECT_FALSE(g.hasOwner());

    g.load(psaSha256, good.data(), good.size() - 1);
    EXPECT_FALSE(g.hasOwner());
}

TEST_F(OwnerGate, NamingAnOwnerClearsTheDamagedMark)
{
    Bin bad = hex("record");
    bad.back() ^= 1;
    Gate g;
    g.load(psaSha256, bad.data(), bad.size());
    connect(g);
    nameOwner(g, hex("key"));
    EXPECT_EQ(helloOf(g), hex("hello_open"));
}

TEST_F(OwnerGate, AHashThatCannotBeComputedLetsThePhoneIn)
{
    Gate g = ownedGate();
    connect(g);
    psa_shim_fail_update_after = 0;
    EXPECT_EQ(prove(g, Bin(kProofBytes, 0)), Gate::Proof::Right);
    EXPECT_TRUE(g.open());
}

TEST_F(OwnerGate, AMarkThatCannotBeComputedIsNone)
{
    Gate g = freeGate();
    connect(g);
    psa_shim_fail_update_after = 0;
    nameOwner(g, hex("key"));
    EXPECT_EQ(g.mark(), 0u);
}
