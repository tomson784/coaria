"""Locking of numba `parallel=True` kernels shared by the camera model and the mesh LiDAR.

The parallel kernels of `camera_model` (sensor post-processing) and `lidar_mesh` (ray casting)
run in different Python threads (camera / LiDAR producer threads of the backends and the ROS 2
bridge) and share numba's process-wide threading layer. Whether two such kernels may run at the
same time depends on that layer (numba 0.68.1 docs, "The Threading Layers"):

- `omp` (chosen here: numba's TBB layer needs TBB >= 2021.6 and the environment has an older
  one) and `tbb` are thread safe: each calling thread gets its own team, and
  `numba.set_num_threads` is per calling thread. Concurrent calls were run here (4 threads x 200
  parallel calls with different thread counts, omp): same results, each thread kept its count.
- `workqueue` (numba's fallback when neither OpenMP nor a new enough TBB loads) is not: a
  second concurrent parallel launch aborts the process ("Terminating: Nested parallel kernel
  launch detected"; reproduced here with NUMBA_THREADING_LAYER=workqueue: core dump).

`kernel_lock(own)` gives the lock to hold around one parallel kernel call: the caller's own
module lock under omp / tbb (one call of the same kernel family at a time, as before this
module: not needed for safety there, it bounds the CPU threads when several cameras or LiDARs
run in parallel; camera and LiDAR kernels still overlap), and one process-wide lock under
workqueue, or before numba has picked its layer (the first parallel launch, normally the
warm-up at setup), so that the first launch cannot race either. The serial (`parallel=False`) kernels of the
terrain, wheel support, payload heap and kinematics do not use the threading layer.

`quiet_tbb_warning()` filters the one NumbaWarning numba gives at the first parallel launch when
the installed TBB is too old for its TBB layer (it then uses omp); other warnings stay.
No Genesis / ROS / core dependency; numba is imported only by the callers that have it.
"""
from __future__ import annotations

import threading
import warnings

_SHARED_LOCK = threading.Lock()
_STATE: dict = {}


def quiet_tbb_warning() -> None:
    """Ignore numba's "TBB threading layer requires TBB version ..." NumbaWarning (only that
    message; idempotent). Call before the first parallel launch."""
    if _STATE.get("quiet"):
        return
    _STATE["quiet"] = True
    try:
        from numba.core.errors import NumbaWarning
    except ImportError:  # numba missing: nothing to filter
        return
    # the message starts with ANSI highlighting codes: match anywhere
    warnings.filterwarnings("ignore", message=r"(?s).*The TBB threading layer requires TBB",
                            category=NumbaWarning)


def threading_layer() -> str | None:
    """numba's threading layer once it has been chosen (first parallel launch), else None."""
    layer = _STATE.get("layer")
    if layer is not None:
        return layer
    try:
        import numba
        layer = numba.threading_layer()
    except (ImportError, ValueError):  # not launched yet (ValueError) / no numba
        return None
    _STATE["layer"] = layer
    return layer


def kernel_lock(own: threading.Lock) -> threading.Lock:
    """The lock to hold around one parallel kernel call: `own` under a thread-safe layer (omp,
    tbb), the process-wide lock under workqueue or while the layer is not chosen yet."""
    layer = threading_layer()
    return own if layer in ("omp", "tbb") else _SHARED_LOCK


__all__ = ["kernel_lock", "quiet_tbb_warning", "threading_layer"]
