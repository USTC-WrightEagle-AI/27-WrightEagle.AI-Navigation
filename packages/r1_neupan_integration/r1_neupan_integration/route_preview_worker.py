"""Latest-only route trial in a low-priority process. It cannot issue commands."""
from __future__ import annotations

import multiprocessing as mp
import os
import threading
import time


def _run(conn, config_path, checkpoint_path, pan, receding):
    try:
        os.nice(8)
        import torch
        torch.set_num_threads(1)
        torch.set_num_interop_threads(1)
        from .arm_geometry_snapshot import ArmGeometrySnapshot
        from .n1_15_whole_core import _build_planner, _probe_route

        planner = _build_planner(config_path, checkpoint_path, pan, receding)
        planner.ipath.loop = False
        conn.send(True)
        while True:
            job = conn.recv()
            if job is None:
                return
            context, preview_id, received, timeout, inputs = job
            valid = False
            if time.monotonic() - received < timeout:
                path, state, points, measured, heights, scope, geometry = inputs
                try:
                    if geometry is None:
                        planner.clear_dynamic_geometry()
                    else:
                        now = time.monotonic()
                        snapshot = ArmGeometrySnapshot.decode(
                            geometry["snapshot"], geometry["received_monotonic"])
                        previous = geometry.get("previous_snapshot")
                        previous = None if previous is None else ArmGeometrySnapshot.decode(
                            previous, geometry["received_monotonic"])
                        age = geometry["source_age_sec"] + max(0., now - geometry["created_monotonic"])
                        planner.set_dynamic_geometry(snapshot.planner_components(previous),
                            source_age_sec=age, chassis_height=geometry["chassis_height"])
                    valid = _probe_route(planner, path, state, points, measured, heights, scope)
                except (ValueError, RuntimeError, KeyError):
                    pass
            finished = time.monotonic()
            conn.send((context, preview_id, received, finished) if valid and finished - received < timeout else None)
    except (EOFError, OSError):
        pass
    finally:
        conn.close()


class RoutePreviewWorker:
    """Isolate planner state and coalesce requests without delaying active results."""

    def __init__(self, config_path, checkpoint_path, pan, receding, on_ready, on_error):
        ctx = mp.get_context("spawn")
        self._pipe, child = ctx.Pipe()
        self._process = ctx.Process(target=_run, name="r1-neupan-route-preview",
            args=(child, config_path, checkpoint_path, pan, receding), daemon=True)
        self._process.start()
        child.close()
        self._on_ready = on_ready
        self._on_error = on_error
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._closed = threading.Event()
        self._pending = None
        self._thread = threading.Thread(target=self._io, name="r1-neupan-route-preview-io", daemon=True)
        self._thread.start()

    def submit(self, context, preview_id, received, timeout, inputs):
        with self._lock:
            if self._closed.is_set():
                return
            self._pending = (context, preview_id, received, timeout, inputs)
        self._wake.set()

    def _receive(self):
        while not self._closed.is_set():
            if self._pipe.poll(.05):
                return self._pipe.recv()
            if not self._process.is_alive():
                raise RuntimeError("route_preview_worker_exited")
        return None

    def _io(self):
        try:
            if self._receive() is not True:
                return
            while not self._closed.is_set():
                self._wake.wait()
                self._wake.clear()
                with self._lock:
                    job, self._pending = self._pending, None
                if self._closed.is_set():
                    return
                if job is None or time.monotonic() - job[2] >= job[3]:
                    continue
                self._pipe.send(job)
                result = self._receive()
                if result is not None and not self._closed.is_set():
                    self._on_ready(*result)
        except (OSError, EOFError, RuntimeError) as exc:
            if not self._closed.is_set():
                self._on_error(exc)

    def close(self):
        self._closed.set()
        self._wake.set()
        self._thread.join(timeout=.3)
        if self._thread.is_alive():
            self._process.terminate()
            self._thread.join(timeout=1.)
        elif self._process.is_alive():
            try:
                self._pipe.send(None)
            except (EOFError, OSError):
                pass
        self._process.join(timeout=.5)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=1.)
        self._pipe.close()
