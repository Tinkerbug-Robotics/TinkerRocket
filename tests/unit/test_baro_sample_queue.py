"""Every barometer sample reaches the flight log, however long a flight-loop pass takes.

The poll task used to leave the latest BMP585 sample in one slot, and a pass longer than the part's ~2 ms lost one: a
Beetle V3 logged 445-450 of ~490 a second. The collector and main.cpp are not host-built (ESP-IDF), so these tests read
their source:
- the poll task queues every sample, and a full queue loses its oldest and counts it;
- the flight loop empties the queue every pass and logs each sample, a bad one too;
- the estimators still get the freshest good sample;
- the queue outlasts the usual ~65 ms stall of the loop at the part's fastest rate.
"""
import importlib.util
import os
import re

HERE = os.path.dirname(__file__)
spec = importlib.util.spec_from_file_location("mag_wiring", os.path.join(HERE, "test_mag_bringup_wiring.py"))
wiring = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wiring)
read, code, braced = wiring.read, wiring.code, wiring.braced


def test_the_poll_task_queues_every_sample_and_counts_what_a_full_queue_loses():
    src = code(read(wiring.COLLECTOR))
    blk = braced(src, src.index("{", src.index("if (self->bmp585.readCompFrame(f))")))
    for field in ("sample.time_us = f.t_us;", "sample.temp_q16 = f.temp_q16;", "sample.press_q6 = f.press_q6;"):
        assert field in blk, field
    full = braced(blk, blk.index("{", blk.index("if (xQueueSend(self->bmp585Queue, &sample, 0) != pdTRUE)")))
    drop = full.index("xQueueReceive(self->bmp585Queue, &discard, 0);")
    assert drop < full.index("self->bmp585_queue_drops++;") < full.index("xQueueSend(self->bmp585Queue, &sample, 0);")


def test_the_getter_takes_from_the_queue_and_no_single_slot_is_left():
    src = code(read(wiring.COLLECTOR))
    getter = braced(src, src.index("{", src.index("bool SensorCollector::getBMP585Data(")))
    assert "xQueueReceive(bmp585Queue, &bmp585_out, 0) == pdTRUE" in getter
    for text in (src, code(read(wiring.HEADER))):
        assert "bmp585_data_ready" not in text and "bmp585DataSemaphore" not in text


def test_the_loop_logs_every_sample_and_the_estimators_get_the_freshest_good_one():
    src = code(read(wiring.MAIN))
    assert src.count("getBMP585Data(") == 1
    loop = braced(src, src.index("{", src.index("while (sensor_collector.getBMP585Data(bmp585_data))")))
    in_band = braced(loop, loop.index("{", loop.index("if (bmp_candidate.pressure >= BMP_PRESSURE_MIN_PA &&")))
    assert "bmp_latest_si = bmp_candidate;" in in_band and "bmp_new_for_kf = true;" in in_band
    # logged outside the in-band block: a bad sample is recorded too
    assert "enqueueI2STx(BMP585_MSG" in loop and "enqueueI2STx(BMP585_MSG" not in in_band
    assert not re.search(r"\b(break|continue|return)\b", loop)


def test_a_lost_sample_is_reported_and_only_from_when_the_loop_runs():
    src = code(read(wiring.MAIN))
    assert "sensor_collector_hw.resetBmp585QueueDrops();" in src
    assert "bmp_q_drops=%lu (cumulative)" in src and "sensor_collector_hw.getBmp585QueueDrops()" in src


def test_the_queue_outlasts_the_loops_usual_stall():
    depth = int(re.search(r"BMP585_QUEUE_DEPTH = (\d+);", code(read(wiring.HEADER))).group(1))
    config = read(os.path.join(os.path.dirname(wiring.MAIN), "config.h"))
    rate = int(re.search(r"BMP585_UPDATE_RATE\s*=\s*(\d+)", config).group(1))
    assert depth / rate > 0.065
