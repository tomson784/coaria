"""Deprecated module: the reference INTENT -> RAW controllers live in
`coaria.machine_io.controllers`. Importing this module warns; the old names
(`TrackerCalibratedEncoder`, `RatePassthroughEncoder`, `EncoderState`, `make_encoder`, ...)
resolve to the new ones."""
from __future__ import annotations

import warnings

from coaria.machine_io import controllers as _controllers
from coaria.machine_io.controllers import (  # noqa: F401  (re-exported)
    ControllerState,
    FeedbackView,
    RatePassthroughController,
    TrackerCalibratedController,
    make_controller,
)

warnings.warn("coaria.machine_io.encoders is deprecated, use coaria.machine_io.controllers",
              DeprecationWarning, stacklevel=2)

__all__ = list(_controllers.LEGACY_NAMES) + ["FeedbackView"]


def __getattr__(name: str):
    if name in _controllers.LEGACY_NAMES:
        return getattr(_controllers, name)  # warns with the new name
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
