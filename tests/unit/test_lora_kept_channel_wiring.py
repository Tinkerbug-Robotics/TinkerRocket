"""IREC's assigned channel is saved on both ends (LoraKeptChannel.h): where main.cpp calls the rules.

The rules are host-tested in tests_cpp/test_lora_kept_channel.cpp. Neither main.cpp is host-built, so this reads
the sources for the calls that would strand a rocket if they moved:
- the rocket judges an uplink before its command runs (a cmd 10 changes the session channel it was heard on) and
  stops its rendezvous visits only through rocketStaysOnKeptChannel;
- the base station saves on the commit, never on the relay or the rollback;
- both forget it when the user picks another region, and both load it before they choose the starting channel.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..", "tinkerrocket-idf", "projects")


def code(project):
    with open(os.path.join(ROOT, project, "main", "main.cpp"), encoding="utf-8") as fh:
        text = re.sub(r"/\*.*?\*/", " ", fh.read(), flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    return re.sub(r"\s+", " ", text)


def body(src, signature):
    i = src.index(signature + " {")
    j = src.index("{", i)
    depth, k = 1, j + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(src[k], 0)
        k += 1
    return src[j + 1:k - 1]


OC, BS = code("out_computer"), code("base_station")


def test_the_rocket_judges_the_uplink_before_its_command():
    assert OC.count("loraKeptOnUplink(heard_on_visit);") == 1
    assert OC.index("loraKeptOnUplink(heard_on_visit);") < OC.index("processUplinkCommand(cmd, &rx_buf[6]")
    b = body(OC, "static void loraKeptOnUplink(bool heard_on_visit)")
    assert b.index("rocketUplinkConfirmsChannel(") < b.index("loraKeepSession(") < b.index("loraKeptWrite()")


def test_the_rocket_visits_unless_it_is_on_the_saved_channel():
    b = body(OC, "static void serviceRocketRendezvous()")
    assert b.index("rocketStaysOnKeptChannel(") < b.index("switch (rendezvous_state)")


def test_the_base_station_saves_on_the_commit_only():
    b = body(BS, "static void serviceLoRaTransaction()")
    assert b.count("bsKeepSession();") == 1
    assert b.index("reconfigureMayCommit(") < b.index("lora_freq_mhz = txn_new_freq;") < b.index("bsKeepSession();")
    assert b.index("bsKeepSession();") < b.index("case LoRaTxnState::ROLLING_BACK:")


def test_the_silent_base_station_goes_by_the_saved_channel_rule():
    b = body(BS, "static void serviceRecovery()")
    assert "bsRecoveryMayStart(bsOnKeptChannel()," in b
    assert "recoveryPhaseADwellMs()" in b
    assert "recovery_end_ms = millis();" in body(BS, "static void recoveryEnd(const char* why)")


def test_another_region_forgets_it():
    assert "loraKeptOnUserRegion(lora_kept, code)" in body(OC, "static bool applyLoraRegionOverride(uint8_t code, const char* src)")
    assert "loraKeptOnUserRegion(bs_kept, code)" in body(BS, "static void bsRegionOverrideCommit(uint8_t code)")


def test_it_is_loaded_before_the_starting_channel_is_chosen():
    assert BS.index('getBytes("kept", &k') < BS.index("loraStartPreset(bs_kept); lora_freq_mhz = start.mhz;")
    assert 'getBytes("kept", &k' in body(OC, "static void loraRegionBootLoad()")
