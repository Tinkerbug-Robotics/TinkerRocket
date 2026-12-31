"""#2157: which charges fired, over the radio. The rules are host-tested
(test_lora_pyro_report, test_fired_first_policy); what those tests cannot see is
whether both boards' main.cpp follow them, so these read the source.
"""

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PROJECTS = REPO / 'tinkerrocket-idf' / 'projects'
COMPONENTS = REPO / 'tinkerrocket-idf' / 'components'


def _code(path):
    """The file without its comments, runs of blanks as one."""
    text = path.read_text()
    text = re.sub(r'/\*.*?\*/', ' ', text, flags=re.S)
    text = re.sub(r'//[^\n]*', ' ', text)
    return re.sub(r'\s+', ' ', text)


OC = _code(PROJECTS / 'out_computer' / 'main' / 'main.cpp')
BS = _code(PROJECTS / 'base_station' / 'main' / 'main.cpp')
BLE = _code(COMPONENTS / 'TR_BLE_To_APP' / 'TR_BLE_To_APP.cpp')


def _body(code, head):
    """The braces that follow head."""
    start = code.index(head)
    i = code.index('{', start)
    depth = 0
    for j in range(i, len(code)):
        depth += {'{': 1, '}': -1}.get(code[j], 0)
        if depth == 0:
            return code[i:j + 1]
    raise AssertionError(head)


# ---- the rocket ----

def test_a_silent_flight_computers_word_is_not_current():
    body = _body(OC, 'static bool fcWordCurrent()')
    assert 'latest_non_sensor_valid' in body
    assert '!FcRebootDisplay::groundReboot(' in body
    assert '<= config::FC_FRAME_STALE_MS' in body
    # the stamp is read before the clock, or a frame between the two reads as
    # 49 days old and the charges as not reported
    assert body.index('rx_ms = latest_non_sensor_rx_ms') < body.index('millis()')


def test_the_byte_comes_from_the_flight_computers_word_and_the_trip_count():
    body = _body(OC, 'static uint8_t loraPyroNow(const NonSensorData& ns)')
    assert 'lora_pyro::pack(ns.pyro_status, fcWordCurrent(), fault_trip)' in body
    lock = body.index('portENTER_CRITICAL(&pyro_fault_mux)')
    assert lock < body.index('pyro_fault.trips != 0') < body.index('portEXIT_CRITICAL(&pyro_fault_mux)')


def test_every_frame_built_has_it():
    body = _body(OC, 'static bool buildLoRaPayload(')
    assert body.index('lora.pyro = loraPyroNow(ns);') < body.index('packLoRaSlowBytes(lora, out_payload)')


def test_a_firing_goes_first_and_only_a_sent_frame_counts():
    peek = 'lora_tx_order.typeFor(loraFrameTypeForSlot(lora_tx_seq))'
    assert OC.count('loraFrameTypeForSlot(') == 1 and OC.count(peek) == 1
    at = OC.index(peek)
    report = OC.rindex('lora_tx_order.onReport(loraPyroNow(snapshotNonSensor()));', 0, at)
    assert at - report < 200
    assert OC.count('lora_tx_order.onSent(') == 1
    sent = OC.index('lora_tx_order.onSent(frame_type);')
    send = OC.rindex('if (lora_comms.send(payload, payload_len))', 0, sent)
    assert OC[send:sent].count('}') == 0        # inside the branch of a frame that went


# ---- the base station ----

def test_the_receiver_takes_every_length_some_version_sends():
    assert 'else if (loraIsTelemetryLen(rx_len))' in BS
    assert 'if (loraSlowLenForVersion(frame_ver) == 0)' in BS
    assert 'if (rx_len == SIZE_OF_LORA_SLOW_V7) sensor_converter.unpackLoRaSlowV7Bytes(rx_buf, decoded);' in BS


def test_only_a_v8_slow_frame_is_a_report():
    state = BS.index('pyro.onFrame(decoded.rocket_state, gap.restart);')
    tail = BS[state:state + 400]
    assert re.search(r'if \(frame_type == LORA_FRAME_SLOW\) \{ '
                     r'if \(rx_len == SIZE_OF_LORA_SLOW\) pyro\.onReport\(decoded\.pyro, decoded\.rocket_state\); '
                     r'else pyro\.onNoReport\(\); \}', tail)
    assert BS.count('pyro.onReport(') == 1


def test_every_message_that_names_a_rocket_carries_its_report():
    # the push on a frame, and the periodic one
    boards = re.findall(r'ble_telem\.source_unit_id = bs_board_id::relayed\((.+?)\.board\);', BS)
    assert len(boards) == 2
    for who in boards:
        assert f'ble_telem.pyro_reported = {who}.pyro.reported();' in BS
        assert f'ble_telem.pyro_report = {who}.pyro.appValue();' in BS


# ---- the phone's key ----

def test_the_key_is_sent_when_reported_whatever_its_value():
    assert BLE.count('"pr"') == 1
    assert 'if (data.pyro_reported) { addUint("pr", data.pyro_report); }' in BLE
    # Tier 1: before its floor
    assert BLE.index('addUint("pr"') < BLE.index('endTier1')


def test_the_rocket_itself_never_sends_it():
    # a direct link has "ps", with continuity, and "pft"
    assert 'pyro_reported' not in OC
