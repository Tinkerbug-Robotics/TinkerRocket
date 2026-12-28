"""#1718: an out computer restore boot resumes the LoRa session channel on either restore, not on the token alone.

#1147 item 7 keeps the channel the base station set with cmd 10 in RTC memory (lora_session_rtc), so a boot that
resumes a flight comes back where the base station is listening. Before #1718 only the #1176 flight-token restore
used it. An OC panic, watchdog or software reset in flight takes the #825 tier-1 rail restore instead (tier 2 runs
only where tier 1 declined), so that boot came back on the rendezvous preset, and the flight lock then refused the
cmd 10 that would move it. The OC's main.cpp is not host-built, so this reads the source:
- both places that choose between the session channel and the rendezvous preset (the early NVS load in setup_oc
  and initPeripherals) take the session channel on either restore, and only when the record is usable;
- both restore flags are set in setup_oc before the early load, and initPeripherals runs after setup_oc;
- a boot that is neither restore wipes the record before the early load, so a restore can only resume a channel
  from the same power session;
- nothing else writes boot_rail_restored, so the choice cannot change within a boot.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
OC_MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer", "main", "main.cpp")

RESUME = "if ((boot_token_restore || boot_rail_restored) && loraSessionRtcUsable())"


def code(path=OC_MAIN):
    """The source without comments, whitespace runs collapsed to one space."""
    with open(path) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


OC = code()


def function_body(src, signature):
    i = src.index(signature)
    j = src.index("{", i)
    depth, k = 1, j + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(src[k], 0)
        k += 1
    return src[j + 1:k - 1]


SETUP = function_body(OC, "static void setup_oc()")
INIT = function_body(OC, "void initPeripherals(bool restore_boot = false)")


def choice(body):
    """The session-or-rendezvous choice in body: its condition and the two branches."""
    m = re.search(r"if \(([^{]*loraSessionRtcUsable\(\))\) \{(.*?)\} else \{(.*?)\}", body)
    assert m, "no session-channel choice"
    return m


def test_both_sites_resume_on_either_restore():
    assert OC.count(RESUME) == 2, OC.count(RESUME)
    for body in (SETUP, INIT):
        m = choice(body)
        assert "if (" + m.group(1) + ")" == RESUME, m.group(1)


def test_nothing_else_reads_the_record_for_a_choice():
    # the two sites and the definition; no third place picks a channel on the token alone
    assert len(re.findall(r"loraSessionRtcUsable\(\)", OC)) == 3
    assert "boot_token_restore && loraSessionRtcUsable()" not in OC


def test_the_session_branch_takes_the_record_and_the_other_takes_rendezvous():
    for body in (SETUP, INIT):
        m = choice(body)
        session, rendezvous = m.group(2), m.group(3)
        for field, rtc in (("lora_freq_mhz", "freq_mhz"), ("lora_sf", "sf"), ("lora_bw_khz", "bw_khz"),
                           ("lora_cr", "cr"), ("lora_tx_power", "tx_dbm")):
            assert re.search(field + r" = lora_session_rtc\." + rtc + ";", session), (field, session)
        # The LoRa region's rendezvous preset, or in IREC the saved channel:
        # loraStartPreset decides (LoraKeptChannel.h, host-tested in
        # test_lora_kept_channel); the region is loaded before the choice.
        assert "LoraStartPreset start = loraStartPreset(lora_kept);" in rendezvous, rendezvous
        for field, preset in (("lora_freq_mhz", "mhz"), ("lora_sf", "sf"), ("lora_bw_khz", "bw_khz"),
                              ("lora_cr", "cr"), ("lora_tx_power", "tx_dbm")):
            assert re.search(field + r" = start\." + preset + ";", rendezvous), (field, rendezvous)
        assert body.index("loraRegionBootLoad();") < m.start(), "region loaded before the rendezvous choice"


def test_both_flags_are_set_before_the_early_load():
    load = SETUP.index(RESUME)
    rail = SETUP.index("boot_rail_restored = RailRestorePolicy::shouldRestore(")
    token = SETUP.index("boot_token_restore = true;")
    assert rail < token < load
    # tier 2 runs only where tier 1 declined: the two flags never both hold
    tier2 = SETUP.index("if (!boot_rail_restored) { boot_token_valid =")
    assert tier2 < token


def test_only_the_tier_1_decision_writes_the_rail_flag():
    writes = re.findall(r"boot_rail_restored\s*=[^=]", OC)
    assert len(writes) == 2, writes   # the declaration's false and the tier-1 decision


def test_a_normal_boot_wipes_the_record_before_the_early_load():
    m = re.search(r"if \(!boot_rail_restored && !boot_token_restore\) \{ lora_session_rtc\.magic = 0;", SETUP)
    assert m, "the normal boot's wipe"
    assert m.start() < SETUP.index(RESUME)
    assert m.start() > SETUP.index("boot_token_restore = true;")
    # the wipe is the only write of the magic other than the stamp
    assert len(re.findall(r"lora_session_rtc\.magic\s*=[^=]", OC)) == 2


def test_the_record_is_usable_only_off_rendezvous():
    body = function_body(OC, "static inline bool loraSessionRtcUsable()")
    assert "lora_session_rtc.magic == kLoraSessionRtcMagic" in body
    assert "lora_session_rtc.freq_mhz != loraRendezvousMHz()" in body


def test_init_peripherals_runs_after_setup():
    # setup_oc never calls it; either restore arms loop_oc's deferred call, after the early load
    assert "initPeripherals(" not in SETUP
    m = re.search(r"if \(boot_rail_restored \|\| boot_token_restore\) \{[^}]*?"
                  r"boot_rail_restore_init_pending = true;", SETUP)
    assert m, "either restore arms the deferred init"
    assert SETUP.index(RESUME) < m.start()
    loop = function_body(OC, "static void loop_oc()")
    assert "if (boot_rail_restore_init_pending) { boot_rail_restore_init_pending = false;" in loop
    assert "initPeripherals(true);" in loop
