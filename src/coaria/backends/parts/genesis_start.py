"""Start of Genesis, which has one device per process."""
from __future__ import annotations


def start_genesis(device: str, seed: int) -> None:
    """`gs.init` on `device` ("cpu" | "gpu") unless this process has done it. ValueError for
    another name, RuntimeError when "gpu" is asked for and Genesis runs on the CPU: without a GPU, or started there before."""
    if device not in ("cpu", "gpu"):
        raise ValueError(f"device must be 'cpu' or 'gpu', got {device!r}")
    import genesis as gs
    if not getattr(gs, "_initialized", False):
        gs.init(backend=gs.gpu if device == "gpu" else gs.cpu, logging_level="warning", seed=seed)
    if device == "gpu" and gs.backend == gs.cpu:
        raise RuntimeError("device='gpu': Genesis runs on the CPU in this process (no usable GPU, or "
                           "a scene on the CPU was made first)")


__all__ = ["start_genesis"]
