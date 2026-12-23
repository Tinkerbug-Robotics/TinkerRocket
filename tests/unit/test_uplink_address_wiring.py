"""#1724: a pyro continuity test or test fire is never run on, or relayed to, every rocket.

UplinkAddressPolicy.h is host-tested in tests_cpp/test_uplink_address_policy.cpp. The out computer's and base station's
main.cpp are not host-built, so this reads them: the OC's uplink dispatcher refuses before any command branch runs,
and the BS's relay (BLE cmd 50) refuses before it builds the packet.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
OC_MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer", "main", "main.cpp")
BS_MAIN = os.path.join(ROOT, "tinkerrocket-idf", "projects", "base_station", "main", "main.cpp")


def code(path):
    with open(path) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


OC = code(OC_MAIN)
BS = code(BS_MAIN)


def test_the_rocket_refuses_a_pyro_test_not_addressed_to_it():
    start = OC.index("static void processUplinkCommand(uint8_t cmd, const uint8_t* payload, size_t payload_len, "
                     "uint8_t target_rid, uint32_t age_ms) {")
    body = OC[start:]
    gate = body.index("if (UplinkAddressPolicy::refuseOnRocket(cmd, target_rid, rocket_id)) {")
    assert body[gate:].split("}", 1)[0].rstrip().endswith("return;")
    assert gate < body.index("if (cmd == 1)")
    assert gate < body.index("else if (cmd == 35 && payload_len >= 1)")
    assert "processUplinkCommand(cmd, &rx_buf[6], payload_len, pkt_rid, uplink_age_ms);" in OC


def test_the_base_station_never_relays_a_pyro_test_to_every_rocket():
    start = BS.index("else if (ble_cmd == BLE_BS_CMD_RELAY_TO_ROCKET) {")
    body = BS[start:BS.index("else if (ble_cmd == BLE_BS_CMD_FREQ_SCAN)", start)]
    refuse = body.index("if (UplinkAddressPolicy::refuseRelay(inner_cmd, target_rid)) {")
    assert refuse < body.index("buildUplinkPacket(inner_cmd, inner_payload, inner_len, target_rid, "
                               "config::UPLINK_RETRIES, age_ms);")
    assert body.count("buildUplinkPacket(") == 1
