"""#2210: the flight ID a rocket sends over the radio. Where the number comes
from, how it is stored and listed, and the phone's key are host-tested
(test_tr_flightlog_core's TRFlightLogRadioId, test_tr_flightlog_wire_format,
test_lora_roundtrip, test_telemetry_json_packer); what those tests cannot see
is whether both boards' main.cpp use them, so these read the source.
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
FLIGHTLOG = _code(COMPONENTS / 'TR_FlightLog' / 'TR_FlightLog.cpp')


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

def test_every_slow_frame_built_has_the_flight_logs_id():
    body = _body(OC, 'static bool buildLoRaPayload(')
    assert body.index('lora.flight_id = flightlog.radioFlightId();') \
        < body.index('packLoRaSlowBytes(lora, out_payload)')
    assert OC.count('radioFlightId()') == 1


def test_the_id_is_taken_after_the_evictions_and_kept_with_the_flight():
    prepare = _body(FLIGHTLOG, 'Status TR_FlightLog::prepareFlightLocked(uint32_t& flight_id_out)')
    assert prepare.index('evictOldestToTargetLocked();') \
        < prepare.index('radio_flight_id_ = radioFlightIdFor(index_.sequence() + 1u);')
    finalize = _body(FLIGHTLOG, 'Status TR_FlightLog::finalizeFlight(const char* filename, uint32_t final_bytes)')
    assert finalize.index('entry.radio_flight_id = radio_flight_id_;') < finalize.index('index_.append(entry)')
    # set in one place, and not cleared by a landing: the rocket goes on
    # sending it until the next flight is prepared
    assert FLIGHTLOG.count('radio_flight_id_ =') == 1


def test_a_flight_written_from_recovered_data_takes_none():
    # the MRAM ring after a dirty start: an earlier session's bytes, never on
    # the radio under the ID their prepare took
    assert OC.count('flightlog.prepareFlight(') == 1
    assert OC.count('flightlog.clearRadioFlightId();') == 1
    prepare = OC.index('if (flightlog.prepareFlight(fid) == tr_flightlog::Status::Ok)')
    clear = OC.index('flightlog.clearRadioFlightId();')
    assert prepare < clear < OC.index('logger.drainMramToSink()') < OC.index('flightlog.finalizeFlight(name, bytes)')


def test_the_rockets_file_list_is_sized_for_the_key():
    body = _body(OC, 'static std::string flightlogBuildFileListJson(')
    assert ('clampFileListPerPage( per_page, max_notify_bytes, '
            'tr_flightlog::wire_format::kFileListEntryWithIdMaxBytes)') in body
    assert '(tr_flightlog::wire_format::kFileListEntryWithIdMaxBytes + 1)' in body
    assert 'kFileListEntryMaxBytes' not in body


def test_the_rocket_itself_never_sends_the_phones_key():
    # a direct link has the file list, and its frames have no room to spare
    assert 'ble_telem.flight_id' not in OC


# ---- the base station ----

def test_a_restart_forgets_the_id_until_the_next_slow_frame():
    assert 'if (gap.restart && frame_type != LORA_FRAME_SLOW) decoded.flight_id = 0;' in BS
    forget = BS.index('decoded.flight_id = 0;')
    assert BS.index('sensor_converter.unpackLoRaSlowBytes(rx_buf, decoded);') < forget \
        < BS.index('tracked_rockets[slot].last_data = decoded;')


def test_the_phone_gets_it_on_some_frames_only():
    assert _body(BS, 'static void bsRelayFlightId(') == '{ out.flight_id = its_turn ? lora.flight_id : 0; }'
    calls = re.findall(r'bsRelayFlightId\(([^()]+), ble_telem\);', BS)
    assert calls == ['decoded, frame_type == LORA_FRAME_SLOW', 'tr.last_data, ++fid_push % 3 == 0']
    # nowhere else: the frame builder leaves it alone
    assert BS.count('.flight_id =') == 2     # bsRelayFlightId's, and the restart's


# ---- the phone's key ----

def test_the_key_leads_tier_2_and_is_left_out_when_none():
    assert BLE.count('"fid"') == 1
    assert 'if (data.flight_id != 0) { addUint("fid", data.flight_id); }' in BLE
    assert BLE.index('pk.endTier1();') < BLE.index('addUint("fid"') < BLE.index('addFloat("rcmd"')
