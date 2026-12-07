"""#1714: every launch writes the OC's flight token INFLIGHT, not only one from PRELAUNCH.

The #1176 token's W2 write used to be staged on the PRELAUNCH -> INFLIGHT edge alone, so the FC's launches from READY
(#382), INITIALIZATION (a dead barometer) and MAG_CALIBRATION left it ARMED or NONE, and an OC reset that read as a
power-on booted the OC idle for the rest of the flight. token_launch_edge_policy.h (host-tested in
tests_cpp/test_token_launch_edge_policy.cpp) has the table. main.cpp is not host-built, so these tests read its
source:
- loop_oc stages W2 on the policy's verdict for the (previous, current) FC state pair and whether the token powered
  this boot, and stages which edge it was;
- the flush task reads the stored token for an edge that can be a restore, and writes nothing over an INFLIGHT one,
  so a restored flight never refills its restore budget; a launch edge writes without the read, as before.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
OC_MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer", "main")
MAIN_CPP = os.path.join(OC_MAIN, "main.cpp")


def code():
    """main.cpp without its comments, each whitespace run collapsed to one space."""
    with open(MAIN_CPP) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block_at(src, j):
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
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


def test_w2_is_staged_on_the_policys_verdict_for_every_edge():
    src = code()
    assert '#include "token_launch_edge_policy.h"' in open(MAIN_CPP).read()
    block = token_block(src)
    verdict = ("const TokenLaunchEdge::Stamp w2_stamp = "
               "TokenLaunchEdge::onEdge(prev_rs_lockout, latest_rocket_state, boot_token_powered);")
    assert verdict in block
    gate = "if (w2_stamp != TokenLaunchEdge::Stamp::None && token_nvs_ok)"
    assert block.index(verdict) < block.index(gate)
    staged = block_at(block, block.index("{", block.index(gate)))
    take = staged[staged.index("portENTER_CRITICAL(&token_pending_mux);"):
                  staged.index("portEXIT_CRITICAL(&token_pending_mux);")]
    assert "token_pending_stamp = w2_stamp;" in take, "staged under the mux with the frame"
    assert staged.index("portEXIT_CRITICAL(&token_pending_mux);") < staged.index("token_inflight_write_pending = true;")
    # the PRELAUNCH-only edge is gone, and nothing else stages the write
    assert "prev_rs_lockout == PRELAUNCH" not in block
    assert src.count("token_inflight_write_pending = true;") == 1


def test_the_flush_task_takes_the_edge_with_the_frame():
    body = function_body(code(), "static void tokenServiceInflightWrite() {")
    first = body.index("portENTER_CRITICAL(&token_pending_mux);")
    handoff = body[first:body.index("portEXIT_CRITICAL(&token_pending_mux);", first)]
    assert "stamp = token_pending_stamp;" in handoff


def test_an_edge_that_can_be_a_restore_reads_the_token_first_and_leaves_an_inflight_one():
    body = function_body(code(), "static void tokenServiceInflightWrite() {")
    read = ("const bool cur_valid = stamp == TokenLaunchEdge::Stamp::UnlessInflight && tokenRead(cur);")
    assert read in body, "a launch edge writes without the read"
    verdict = "if (!TokenLaunchEdge::shouldWrite(stamp, cur_valid, cur.state)) {"
    assert body.index(read) < body.index(verdict)
    open_ = body.index("{", body.index(verdict))
    skip = block_at(body, open_)
    assert "tokenWrite(" not in skip
    rest = body[open_ + len(skip):]
    assert rest.startswith(" else {"), rest[:20]
    write = block_at(rest, rest.index("{"))
    assert "t.state = FlightTokenPolicy::kTokInflight;" in write
    assert "t.attempts = 0;" in write
    assert "if (tokenWrite(t))" in write
    assert body.count("tokenWrite(") == 1


def test_the_default_staged_edge_is_a_launch():
    # nothing stages the write without setting the edge, but a stray stage must not skip a launch's write
    assert ("static TokenLaunchEdge::Stamp token_pending_stamp = TokenLaunchEdge::Stamp::Always;" in code())
