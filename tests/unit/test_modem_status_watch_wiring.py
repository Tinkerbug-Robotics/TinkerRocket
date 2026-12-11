"""#1709: UartModemBackend hands every STATUS reply, poll, hop and new link to modem_status_watch.h.

The verdicts are host-tested in tests_cpp/test_modem_status_watch.cpp. The backend needs ESP-IDF's UART, so this pins
where it calls them: a reply judged where it is parsed and not as pushConfig()'s ack, a poll counted before
GET_STATUS goes out, a hop noted after it goes out, and the watch reset on every new link and on a BOOT.
"""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
CPP = ROOT / "tinkerrocket-idf" / "components" / "TR_RadioLink" / "UartModemBackend.cpp"
HDR = ROOT / "tinkerrocket-idf" / "components" / "TR_RadioLink" / "UartModemBackend.h"


def code(path):
    return "\n".join(line.split("//", 1)[0] for line in path.read_text().splitlines())


def body(src, signature):
    """The text of one function, from its signature to its closing brace at column 0."""
    i = src.index(signature)
    j = src.index("\n}\n", i)
    return src[i:j]


def case(src, label):
    """One `case X:` block of onFrame's switch, up to the next case or default."""
    i = src.index(label)
    m = re.compile(r"\n        (case |default:)").search(src, i + len(label))
    return src[i:m.start()]


def test_the_header_holds_the_watch():
    h = code(HDR)
    assert '#include "modem_status_watch.h"' in h
    assert re.search(r"modem_status_watch::State\s+status_watch_", h)
    assert re.search(r"bool\s+in_push_\s*=\s*false;", h)


def test_every_status_reply_is_judged_but_not_as_the_push_ack():
    src = code(CPP)
    st = case(body(src, "void UartModemBackend::onFrame("), "case MSG_STATUS:")
    assert "modem_status_watch::onStatus(" in st
    assert re.search(r"began_\s*&&\s*!in_push_\s*&&\s*!scan_active_\s*&&\s*!config_repush_pending_", st)
    assert re.search(r"Action::Rebooted\)\s*\{[^}]*onModemRebooted\(\);", st)
    assert re.search(r"Action::Repush\)\s*\{[^}]*config_repush_pending_\s*=\s*true;", st)


def test_the_push_marks_its_ack_wait_and_a_success_clears_the_run():
    push = body(code(CPP), "bool UartModemBackend::pushConfig(")
    guard = push.index("in_push(in_push_)")
    assert guard < push.index("MSG_SET_CONFIG"), "set before the frame goes out"
    ok = push.index("config_repush_pending_ = false;")
    assert "modem_status_watch::onConfigApplied(status_watch_);" in push[ok:ok + 200]


def test_a_poll_is_counted_before_get_status_and_a_silent_modem_is_cycled():
    svc = body(code(CPP), "void UartModemBackend::service()")
    counted = svc.index("modem_status_watch::onPoll(status_watch_)")
    assert counted < svc.index("MSG_GET_STATUS")
    assert re.search(r"Action::PowerCycle\)\s*\{\s*powerCycleSilentModem\(millis\(\)\);\s*return;", svc)


def test_a_power_cycle_drops_the_rail_and_hands_over_to_the_reattach():
    pc = body(code(CPP), "void UartModemBackend::powerCycleSilentModem(")
    assert re.search(r"if \(cfg_\.act_pin < 0\)", pc), "no power pin: no cycle"
    assert "began_                 = false;" in pc and "modem_alive_           = false;" in pc
    assert pc.index("railDown(cfg_.act_pin);") < pc.index("armReattach(now_ms);")


def test_a_hop_is_noted_once_it_went_out():
    hop = body(code(CPP), "bool UartModemBackend::hopToFrequencyMHz(")
    assert hop.index("MSG_HOP_FREQ") < hop.index("modem_status_watch::onHop(status_watch_);")


def test_the_watch_starts_over_on_every_new_link_and_on_a_boot():
    src = code(CPP)
    assert "modem_status_watch::reset(status_watch_);" in body(src, "bool UartModemBackend::begin(")
    reattach = body(src, "void UartModemBackend::serviceReattach(")
    assert re.search(r"began_\s*=\s*true;[^}]*modem_status_watch::reset\(status_watch_\);", reattach)
    boot = case(body(src, "void UartModemBackend::onFrame("), "case MSG_BOOT:")
    assert boot.index("onModemRebooted();") < boot.index("modem_status_watch::reset(status_watch_);")
