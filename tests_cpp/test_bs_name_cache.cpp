#include <gtest/gtest.h>

#include <cstring>

#include "bs_name_cache.h"

using namespace bs_name_cache;

// Hop bench 2026-12-11: after a base station restart both hopping rockets were
// followed again within a minute, but the app showed "Rocket 1" and "Rocket 7":
// a hopping rocket sends no beacon (#150), and the names lived in RAM only.

TEST(BsNameCache, RemembersAndLooksUpByNetworkAndRocket) {
    Table t;
    EXPECT_EQ(lookup(t, 240, 1), nullptr);
    EXPECT_TRUE(remember(t, 240, 1, "RC V9"));
    EXPECT_TRUE(remember(t, 240, 7, "Mantis V10.2"));
    ASSERT_NE(lookup(t, 240, 1), nullptr);
    EXPECT_STREQ(lookup(t, 240, 1), "RC V9");
    EXPECT_STREQ(lookup(t, 240, 7), "Mantis V10.2");
    EXPECT_EQ(lookup(t, 241, 1), nullptr);   // another network's rocket 1 is another rocket
    EXPECT_EQ(lookup(t, 240, 2), nullptr);
}

TEST(BsNameCache, TheSameNameAgainWritesNothing) {
    // A rocket at READY beacons every 2 s: none of those may write NVS.
    Table t;
    ASSERT_TRUE(remember(t, 240, 1, "RC V9"));
    ASSERT_TRUE(remember(t, 240, 7, "Mantis V10.2"));
    for (int i = 0; i < 50; i++)
    {
        EXPECT_FALSE(remember(t, 240, 1, "RC V9")) << i;
        EXPECT_FALSE(remember(t, 240, 7, "Mantis V10.2")) << i;
    }
    EXPECT_EQ(t.n, 2);
}

TEST(BsNameCache, ARenameReplacesTheOldName) {
    Table t;
    ASSERT_TRUE(remember(t, 240, 1, "RC V9"));
    EXPECT_TRUE(remember(t, 240, 1, "Goblin"));
    EXPECT_STREQ(lookup(t, 240, 1), "Goblin");
    EXPECT_EQ(t.n, 1);
}

TEST(BsNameCache, IgnoresEmptyNamesAndIdsThatAreNotRockets) {
    Table t;
    EXPECT_FALSE(remember(t, 240, 1, ""));
    EXPECT_FALSE(remember(t, 240, 1, nullptr));
    EXPECT_FALSE(remember(t, 240, 0, "unset"));
    EXPECT_FALSE(remember(t, 240, 0xFF, "broadcast"));
    EXPECT_EQ(t.n, 0);
}

TEST(BsNameCache, ALongNameIsCutToTheTrackersLength) {
    Table t;
    const char* longest = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    ASSERT_TRUE(remember(t, 240, 3, longest));
    const char* got = lookup(t, 240, 3);
    ASSERT_NE(got, nullptr);
    EXPECT_EQ(strlen(got), kNameLen - 1);
    EXPECT_EQ(strncmp(got, longest, kNameLen - 1), 0);
    EXPECT_FALSE(remember(t, 240, 3, longest));   // the same name once cut
}

TEST(BsNameCache, WhenFullTheOldestRocketDrops) {
    Table t;
    char name[8];
    for (uint8_t rid = 1; rid <= kEntries; rid++)
    {
        snprintf(name, sizeof(name), "R%u", (unsigned)rid);
        ASSERT_TRUE(remember(t, 240, rid, name));
    }
    ASSERT_EQ(t.n, kEntries);
    EXPECT_TRUE(remember(t, 240, 50, "New"));
    EXPECT_EQ(t.n, kEntries);
    EXPECT_EQ(lookup(t, 240, 1), nullptr);          // the first one learned went
    EXPECT_STREQ(lookup(t, 240, 2), "R2");
    EXPECT_STREQ(lookup(t, 240, 50), "New");
    EXPECT_STREQ(t.e[0].name, "New");                // the newest goes first
}

TEST(BsNameCache, ARenameMovesThatRocketFirst) {
    Table t;
    ASSERT_TRUE(remember(t, 240, 1, "A"));
    ASSERT_TRUE(remember(t, 240, 2, "B"));
    ASSERT_TRUE(remember(t, 240, 3, "C"));
    ASSERT_TRUE(remember(t, 240, 1, "A2"));
    EXPECT_EQ(t.e[0].rid, 1);
    EXPECT_EQ(t.e[1].rid, 3);
    EXPECT_EQ(t.e[2].rid, 2);
    EXPECT_EQ(t.n, 3);
}

TEST(BsNameCache, ABlobReadBackIsCheckedBeforeUse) {
    Table t;
    EXPECT_TRUE(valid(t));                           // empty is fine
    ASSERT_TRUE(remember(t, 240, 1, "RC V9"));
    EXPECT_TRUE(valid(t));

    Table bad = t;
    bad.version = kVersion + 1;
    EXPECT_FALSE(valid(bad));

    bad = t;
    bad.n = kEntries + 1;
    EXPECT_FALSE(valid(bad));

    bad = t;
    memset(bad.e[0].name, 'x', kNameLen);            // no NUL
    EXPECT_FALSE(valid(bad));

    bad = t;
    bad.e[0].name[0] = '\0';
    EXPECT_FALSE(valid(bad));

    bad = t;
    bad.e[0].rid = 0;
    EXPECT_FALSE(valid(bad));
}

TEST(BsNameCache, TheTableRoundTripsAsBytes) {
    Table t;
    ASSERT_TRUE(remember(t, 240, 1, "RC V9"));
    ASSERT_TRUE(remember(t, 240, 7, "Mantis V10.2"));
    uint8_t blob[sizeof(Table)];
    memcpy(blob, &t, sizeof(t));
    Table back;
    memcpy(&back, blob, sizeof(back));
    ASSERT_TRUE(valid(back));
    EXPECT_STREQ(lookup(back, 240, 7), "Mantis V10.2");
    EXPECT_STREQ(lookup(back, 240, 1), "RC V9");
}
