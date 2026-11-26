"""Concurrency and freshness tests for read-only 3-D scene preprocessing."""
import struct
import threading
import time
from types import SimpleNamespace
import numpy as np
from r1_neupan_integration.arm_obstacle_scenes import LatestArmObstacleScenes


def cloud(sec,x):
    field=lambda name,offset:SimpleNamespace(name=name,offset=offset,datatype=7,count=1)
    return SimpleNamespace(fields=[field("x",0),field("y",4),field("z",8)],
        width=1,height=1,point_step=12,row_step=12,data=struct.pack("<fff",x,0.,.5),
        is_bigendian=False,header=SimpleNamespace(frame_id="lidar",stamp=SimpleNamespace(sec=sec,nanosec=0)))


def test_source_timestamps_are_not_refreshed_and_invalid_updates_are_ignored():
    worker=LatestArmObstacleScenes(lambda frame,stamp:np.eye(4))
    try:
        assert worker.submit("front",cloud(100,1.),received_monotonic=10.)
        end=time.monotonic()+2
        while "front" not in worker.snapshot() and time.monotonic()<end:time.sleep(.01)
        first=worker.snapshot()["front"]
        assert first["stamp_ns"]==100_000_000_000 and first["received_monotonic"]==10.
        assert worker.submit("front",cloud(99,4.),received_monotonic=20.)
        time.sleep(.1)
        assert worker.snapshot()["front"]["stamp_ns"]==100_000_000_000
        np.testing.assert_array_equal(worker.snapshot()["front"]["points"],[[1.],[0.],[.5]])
    finally:
        assert worker.close()


def test_late_transform_recovers_the_exact_frame_without_refreshing_it():
    first_attempt = threading.Event()
    tf_available = threading.Event()
    result_ready = threading.Event()

    def lookup(frame, stamp):
        if 101_000_000_000 <= stamp < 102_000_000_000 and not tf_available.is_set():
            first_attempt.set()
            raise LookupError("transform has not arrived")
        return np.eye(4)

    worker = LatestArmObstacleScenes(lookup, on_ready=result_ready.set)
    try:
        assert worker.submit("front", cloud(100, 1.), received_monotonic=10.)
        assert result_ready.wait(1.)
        result_ready.clear()
        assert worker.submit("front", cloud(101, 2.), received_monotonic=11.)
        assert first_attempt.wait(1.)
        assert worker.snapshot((101_000_000_000, 0), exact=True) == {}
        tf_available.set()
        assert result_ready.wait(1.)
        first = worker.snapshot((100_000_000_000, 0), exact=True)["front"]
        second = worker.snapshot((101_000_000_000, 0), exact=True)["front"]
        assert first["received_monotonic"] == 10.
        assert second["received_monotonic"] == 11.
        np.testing.assert_array_equal(second["points"], [[2.], [0.], [.5]])
    finally:
        assert worker.close()


def test_fused_scan_waits_for_matching_sources_before_binding(monkeypatch):
    from r1_neupan_integration import n1_16_node

    clock = [10.02]
    sources = {}
    monkeypatch.setattr(n1_16_node.time, "monotonic", lambda: clock[0])
    scan_stamp = 100_000_000_000
    source_stamps = (scan_stamp, scan_stamp + 5_000_000)
    ranges = np.array([1.], dtype=np.float32)
    encoded = (int(ranges.view(np.uint32)[0]) << 32) | 2
    bridge = SimpleNamespace(
        _uses_fused_origins=True,
        _bound_fused_origins=(-1, None),
        _last_accepted_scan_stamp_ns=scan_stamp,
        _fused_origins={scan_stamp: [scan_stamp, *source_stamps, encoded]},
        _arm_obstacle_scenes=SimpleNamespace(snapshot=lambda stamps, *, exact, share_points: dict(sources)),
        latest_scan_ranges=ranges,
        latest_scan_beam_indices=np.array([0]),
        latest_scan_receive_monotonic=10.,
    )
    bind = n1_16_node.N116Node._origins_for_processed_scan
    assert bind(bridge, 3) is n1_16_node._FUSED_SCENE_PENDING
    assert bridge._bound_fused_origins == (-1, None)
    assert bridge._scene_waiting_scan == 3
    sources.update(front={"stamp_ns": source_stamps[0]}, rear={"stamp_ns": source_stamps[1]})
    clock[0] = 10.04
    bound = bind(bridge, 3)
    assert bound[0][0] == source_stamps
    assert bound[1] == sources
    assert bridge._scene_waiting_scan is None
    sources.clear()
    assert bind(bridge, 3) is bound
