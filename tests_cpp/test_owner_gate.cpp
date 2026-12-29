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

Bin helloOf(const Gate& g)
{
    Bin out(kHelloBytes);
    g.hello(out.data());
    return out;
}

Bin advOf(const Gate& g)
{
    Bin out(kAdvFieldBytes);
    g.advField(out.data());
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

    Bin proof(kProofBytes), label(kLabelBytes), rec(kRecordBytes);
    ASSERT_TRUE(proofFor(psaSha256, key.data(), hex("nonce").data(), proof.data()));
    ASSERT_TRUE(scanLabel(psaSha256, key.data(), label.data()));
    encodeRecord(key.data(), rec.data());
    EXPECT_EQ(proof, hex("proof"));
    EXPECT_EQ(label, hex("scan_label"));
    EXPECT_EQ(rec, hex("record"));
}

TEST_F(OwnerGate, TheWritesStartWithTheCommandNumbers)
{
    EXPECT_EQ(hex("write_proof")[0], kCmdProof);
    EXPECT_EQ(hex("write_set_owner")[0], kCmdSetOwner);
    EXPECT_EQ(hex("write_remove_owner")[0], kCmdRemoveOwner);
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
    ASSERT_TRUE(g.maySetOwner(key.data(), key.size()));
    g.setOwner(key.data());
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
    EXPECT_FALSE(g.maySetOwner(key.data(), key.size()));
    EXPECT_FALSE(g.mayRemoveOwner());
}

TEST_F(OwnerGate, TheOwnerCanChangeTheCodeAndTheOldOneStopsWorking)
{
    Gate g = ownedGate();
    connect(g);
    ASSERT_EQ(prove(g, hex("proof")), Gate::Proof::Right);
    const Bin key(kKeyBytes, 0x11);
    ASSERT_TRUE(g.maySetOwner(key.data(), key.size()));
    g.setOwner(key.data());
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
    EXPECT_FALSE(g.maySetOwner(zero.data(), zero.size()));
    EXPECT_FALSE(g.maySetOwner(tooShort.data(), tooShort.size()));
    EXPECT_FALSE(g.maySetOwner(tooLong.data(), tooLong.size()));
    EXPECT_FALSE(g.maySetOwner(nullptr, 0));
}

TEST_F(OwnerGate, NobodyConnectedMeansNobodyMayChangeTheOwner)
{
    Gate g = freeGate();
    const Bin key = hex("key");
    EXPECT_FALSE(g.maySetOwner(key.data(), key.size()));
    EXPECT_FALSE(g.mayRemoveOwner());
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
    g.setOwner(hex("key").data());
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
