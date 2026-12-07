"""#1781: the OC's wiring of the flight-token clear for a sim that ends without LANDED.

A sim's launch writes the #1176 token INFLIGHT (W2, written by the flush task). A sim stopped from the app, or given
up by the 90 s landing hold, drops the FC to READY, so W4's LANDED clear never ran and a pack pulled then made the
next connect power the FC on. SimTokenRetire (host-tested in tests_cpp/test_sim_token_retire_policy.cpp) decides when
the clear is owed and waits for W2. main.cpp has to feed it the FC's state and the arm-consent latch on loop_oc, keep
W2 for sims, and tell it truly whether W2 is staged or still being written. main.cpp is not host-built, so these tests
read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer", "main", "main.cpp")


def code():
    """main.cpp without its comments, each whitespace run collapsed to one space."""
    with open(MAIN_CPP) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block_at(src, j):
    """The balanced {...} block opening at src[j]."""
    depth, k = 0, j
    while True:
        c = src[k]
        depth += (c == "{") - (c == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def function_body(src, head):
    i = src.index(head)
    return block_at(src, src.index("{", i + len(head) - 1))


def token_block(src):
    """loop_oc's block of #1176 token writes, W1 to the split-brain guard."""
    i = src.index("if (latest_rocket_state == PRELAUNCH && prev_rs_lockout != PRELAUNCH && token_nvs_ok)")
    return block_at(src, src.rindex("{", 0, i))


def test_the_sim_is_fed_on_loop_oc_and_serviced_with_the_true_settle_and_a_clear():
    block = token_block(code())
    head = "static SimTokenRetire::State sim_token_retire; if (token_nvs_ok) { SimTokenRetire::step("
    assert block.count(head) == 1, "stepped on every pass, under nothing but the partition gate"
    guard = block.index(head)
    depth = block[:guard].count("{") - block[:guard].count("}")
    assert depth == 1, "at the top of the token block, not inside another write's branch"
    guard = block.index("if (token_nvs_ok) { SimTokenRetire::step(")
    body = block_at(block, block.index("{", guard))
    assert "SimTokenRetire::step(sim_token_retire, latest_rocket_state, arm_consent_inflight_is_sim);" in body
    assert ("SimTokenRetire::service( sim_token_retire, [] { return tokenInflightWriteSettled(); }, "
            "[] { FlightToken t = {}; t.state = FlightTokenPolicy::kTokNone; t.attempts = 0; "
            "return tokenWrite(t); });") in body
    assert body.index("SimTokenRetire::step(") < body.index("SimTokenRetire::service(")
    assert code().count("SimTokenRetire::step(") == 1
    assert code().count("SimTokenRetire::service(") == 1


def test_the_launch_edge_write_is_still_staged_for_a_sim():
    """The #1215 bench check cuts the pack during a sim and needs the INFLIGHT token."""
    block = token_block(code())
    # #1714: W2 runs on every launch edge now; PRELAUNCH -> INFLIGHT, a sim's, is one of them
    w2 = "if (w2_stamp != TokenLaunchEdge::Stamp::None && token_nvs_ok)"
    assert w2 in block
    staged = block_at(block, block.index("{", block.index(w2)))
    assert "token_inflight_write_pending = true;" in staged
    assert "NSF_SIM_ACTIVE" not in staged and "is_sim" not in staged


def test_the_flush_task_marks_the_write_busy_before_the_staged_flag_drops():
    body = function_body(code(), "static void tokenServiceInflightWrite() {")
    first = body.index("portENTER_CRITICAL(&token_pending_mux);")
    exit_ = body.index("portEXIT_CRITICAL(&token_pending_mux);", first)
    handoff = body[first:exit_]
    assert "token_inflight_write_busy = true;" in handoff
    assert handoff.index("token_inflight_write_busy = true;") < handoff.index("token_inflight_write_pending = false;")
    assert body.count("token_inflight_write_pending = false;") == 1, "dropped only inside the hand-off"


def test_the_flush_task_clears_busy_only_after_the_write_on_every_path():
    body = function_body(code(), "static void tokenServiceInflightWrite() {")
    tail = ("portENTER_CRITICAL(&token_pending_mux); token_inflight_write_busy = false; "
            "portEXIT_CRITICAL(&token_pending_mux); }")
    assert body.endswith(tail), "the last thing it does"
    assert body.index("tokenWrite(t)") < body.index("token_inflight_write_busy = false;")
    assert body.count("return") == 1 and body.index("return") < body.index("token_inflight_write_busy = true;"), \
        "no way out between busy and its clear"


def test_settled_reads_both_flags_under_the_mux():
    body = function_body(code(), "static bool tokenInflightWriteSettled()")
    assert body.strip() == ("{ portENTER_CRITICAL(&token_pending_mux); const bool settled = "
                            "!token_inflight_write_pending && !token_inflight_write_busy; "
                            "portEXIT_CRITICAL(&token_pending_mux); return settled; }")


def test_busy_is_set_only_by_the_flush_task():
    src = code()
    writes = re.findall(r"token_inflight_write_busy\s*=\s*(\w+);", src)
    assert writes == ["false", "true", "false"], writes   # the declaration, the hand-off, the end
