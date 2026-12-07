"""#1720: the RunCam start machine in flight (flight_computer/main.cpp serviceCameraStart).

A start still booting or in its power-cycle retry at launch used to drop the readiness probe and send START_RECORDING
blind at once (#568), as little as 0 s (after a retry) or 2 s into a boot that can take 8 s, and then end the
sequence. The probe no longer waits on the camera, so it now runs in flight too: a camera that answers starts at once, a
silent one gets the blind START at the boot deadline, and a silent window in flight never power-cycles
(runcam_probe_policy.h silentAction, host-tested in tests_cpp/test_runcam_probe_policy.cpp). main.cpp is not
host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def read():
    with open(MAIN_CPP) as fh:
        return fh.read()


def body(src, signature):
    # the definition, not a forward declaration: the line that starts with the
    # signature and is followed by its opening brace
    i = src.index(signature)
    while True:
        eol = src.index("\n", i)
        if src.startswith("\n{\n", eol):
            j = eol + 3
            return src[j:src.index("\n}\n", j)]
        i = src.index(signature, eol)


def code(text):
    return "\n".join(line.split("//", 1)[0] for line in text.splitlines())


def service():
    return code(body(read(), "static inline void serviceCameraStart(uint32_t now_ms)"))


def phase_block(fn, phase):
    start = fn.index("if (camera_start_phase == CameraStartPhase::%s)" % phase)
    nxt = fn.index("if (camera_start_phase == CameraStartPhase::", start + 10)
    return fn[start:nxt]


def test_a_power_cycle_retry_ending_in_flight_waits_for_the_boot():
    retry = phase_block(service(), "RetryOff")
    assert "sendRunCamStartRecording" not in retry
    assert "ResendRecord" not in retry
    assert not re.search(r"if \(rocket_state == INFLIGHT\)", retry)
    assert re.search(r"camera_start_phase = CameraStartPhase::WaitingForBoot;", retry)
    assert re.search(r"camera_probe_deadline_ms = now_ms \+ config::RUNCAM_BOOT_MAX_MS;", retry)


def test_the_probe_runs_in_flight():
    fn = service()
    probing = fn[fn.index("if (camera_start_phase == CameraStartPhase::Probing)"):]
    # no branch skips the probe in flight
    assert not re.search(r"if \(in_flight\)\s*\{\s*runcam_probe_out = false;", probing)
    first_decision = probing.index("RunCamProbePolicy::step(")
    assert "in_flight" not in probing[probing.index("bool alive = false;"):first_decision]
    assert "runCamProbePoll()" in probing and "runCamProbeSend(now_ms);" in probing


def test_a_silent_window_asks_the_policy_with_the_flight_flag():
    fn = service()
    assert re.search(r"if \(!alive &&\s*RunCamProbePolicy::silentAction\(in_flight,\s*camera_power_retries_left,"
                     r"\s*cam_fresh,\s*oc_cam_monitored,\s*oc_cam_drawing\)\s*"
                     r"== RunCamProbePolicy::SilentAction::PowerCycle\)", fn)
    assert "!in_flight &&" not in fn


def test_start_recording_goes_out_only_after_the_probe_decides():
    fn = service()
    # the probe phase sends START once, after the silent/alive decision, then
    # ResendRecord repeats it; RetryOff and WaitingForBoot send none
    sends = [m.start() for m in re.finditer(r"sendRunCamStartRecording\(\);", fn)]
    assert len(sends) == 2
    decided = fn.index("alive = (step == Step::Alive);")
    assert all(s > decided for s in sends)
