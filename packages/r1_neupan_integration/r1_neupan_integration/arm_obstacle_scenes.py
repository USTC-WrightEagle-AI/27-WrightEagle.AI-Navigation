"""One latest-only background transformer for auxiliary arm obstacle sensors."""
from __future__ import annotations

from collections import deque
import threading
import time
import numpy as np
from .obstacle_cloud import decode_xyz_timestamps, project_cloud_to_world, project_scan_to_world


class LatestArmObstacleScenes:
    """Read-only sensor processing. Never publishes or commands motion."""
    def __init__(self, lookup, bin_ns=5_000_000, max_span_ns=200_000_000, on_ready=None):
        self.lookup=lookup
        self.bin_ns=int(bin_ns)
        self.max_span_ns=int(max_span_ns)
        self._lock=threading.Lock()
        self._wake=threading.Event()
        self._stopped=False
        self._pending = {kind: deque(maxlen=3) for kind in ("front", "rear")}
        self._on_ready = on_ready
        self._preferred_stamps = None
        self._results={}
        self._history = {kind: deque(maxlen=8) for kind in ("front", "rear")}
        self._errors={}
        self._sequence=0
        self._thread=threading.Thread(target=self._run,name="arm-obstacle-scenes",daemon=True)
        self._thread.start()

    def submit(self, kind, message, received_monotonic=None):
        if kind not in ("front","rear"):
            raise ValueError("unknown obstacle sensor")
        received=time.monotonic() if received_monotonic is None else float(received_monotonic)
        with self._lock:
            if self._stopped:
                return False
            self._sequence+=1
            self._pending[kind].append((self._sequence,message,received,time.monotonic()))
        self._wake.set()
        return True

    def prioritize(self, source_stamps):
        stamps = tuple(int(stamp) for stamp in source_stamps)
        with self._lock:
            if self._stopped or (self._preferred_stamps is not None and
                    min(stamps) < min(self._preferred_stamps)):
                return
            if stamps == self._preferred_stamps:
                return
            self._preferred_stamps = stamps
        self._wake.set()

    def snapshot(self, source_stamps=None, *, exact=False, share_points=False):
        with self._lock:
            selected = {} if exact else dict(self._results)
            if source_stamps is not None:
                for kind, stamp in zip(("front", "rear"), source_stamps):
                    for item in reversed(self._history[kind]):
                        if item["stamp_ns"] == stamp:
                            selected[kind] = item
                            break
            return {kind: {**item, "points": item["points"] if share_points else item["points"].copy()}
                    for kind, item in selected.items()}

    def close(self):
        with self._lock:
            self._stopped = True
        self._wake.set()
        self._thread.join(timeout=1.)
        return not self._thread.is_alive()

    def _project(self, kind, sequence, message, received):
        frame = str(message.header.frame_id)
        if not frame:
            raise ValueError("missing sensor frame")
        lookup = lambda stamp: self.lookup(frame, stamp)
        header = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
        if kind == "front":
            xyz, stamps, _, source_indices = decode_xyz_timestamps(message, with_source_indices=True)
            world = project_cloud_to_world(xyz, stamps, header, self.bin_ns, self.max_span_ns, lookup)
        else:
            world, source_indices = project_scan_to_world(
                message, self.bin_ns, self.max_span_ns, lookup, with_source_indices=True)
        world.setflags(write=False)
        source_indices.setflags(write=False)
        return dict(sequence=sequence, stamp_ns=header, received_monotonic=received,
                    processed_monotonic=time.monotonic(), points=world, source_indices=source_indices)

    def _run(self):
        retries = {kind: [] for kind in self._pending}
        while True:
            self._wake.wait(timeout=.015 if any(retries.values()) else None)
            self._wake.clear()
            with self._lock:
                if self._stopped:
                    return
                pending = {}
                for kind, queue in self._pending.items():
                    pending[kind] = (retries[kind] + list(queue))[-queue.maxlen:]
                    queue.clear()
                    retries[kind].clear()
                preferred = dict(zip(self._pending, self._preferred_stamps or ()))
            work = [(kind, sample) for kind, queue in pending.items() for sample in queue]
            def priority(item):
                kind, sample = item
                stamp = sample[1].header.stamp
                ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
                return ns != preferred.get(kind), -sample[0]

            for kind, sample in sorted(work, key=priority):
                sequence, message, received, queued = sample
                try:
                    item = self._project(kind, sequence, message, received)
                except Exception as exc:
                    with self._lock:
                        self._errors[kind] = type(exc).__name__ + ":" + str(exc)
                    # A lookup can miss the last point's TF temporarily.
                    # Keep the original reception time and bound the work.
                    if not isinstance(exc, (ValueError, TypeError, OverflowError)) and time.monotonic() - queued < .10:
                        retries[kind].append(sample)
                    continue
                with self._lock:
                    old = self._results.get(kind)
                    if any(record["stamp_ns"] == item["stamp_ns"] for record in self._history[kind]):
                        continue
                    self._history[kind].append(item)
                    if old is None or item["stamp_ns"] > old["stamp_ns"]:
                        self._results[kind] = item
                if self._on_ready is not None:
                    self._on_ready()
