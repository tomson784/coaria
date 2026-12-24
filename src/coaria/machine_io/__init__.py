"""Machine I/O profiles (docs/machine_io.md): fix the exchange between algorithms
and a machine as a RAW command schema + a sensor suite per machine.

Pure Python; no simulator, ROS or Torch imports. PyYAML is imported lazily by the file loader
only (optional extra `machine-io`). Every shipped profile / suite value is PROVISIONAL.
"""
from coaria.core.machine_io import (
    ActuationProfile,
    ActuatorSpec,
    ChannelCalibration,
    CommandController,
    ControllerSpec,
    Curve,
    EncodeInfo,
    IntentTiming,
    PlantView,
    ProfileKind,
    RawCommandSink,
)
from coaria.core.naming import module_aliases
from coaria.core.sensors import Datum, MountPose, Noise, SensorSpec, SensorSuite

from .actuators import make_actuator
from .backend import MachineIoBackend
from .calibration import canonical_to_raw, raw_to_canonical
from .controllers import FeedbackView, make_controller
from .files import (
    bind,
    canonical_sha256,
    find_profile,
    find_suite,
    load_bound,
    load_profile,
    load_suite,
    profile_from_mapping,
    suite_from_mapping,
)
from .suite_backend import SensorSuiteBackend

__all__ = ["ActuationProfile", "ActuatorSpec", "ChannelCalibration", "CommandController",
           "ControllerSpec", "Curve", "Datum", "EncodeInfo", "FeedbackView", "IntentTiming", "MachineIoBackend",
           "MountPose", "Noise", "PlantView", "ProfileKind", "RawCommandSink", "SensorSpec",
           "SensorSuite", "SensorSuiteBackend", "bind", "canonical_sha256", "canonical_to_raw", "find_profile",
           "find_suite", "load_bound", "load_profile", "load_suite", "make_actuator",
           "make_controller", "profile_from_mapping", "raw_to_canonical", "suite_from_mapping"]

# Deprecated names (the INTENT -> RAW "encoder" is the controller).
__getattr__ = module_aliases(globals(), {"EncoderSpec": "ControllerSpec",
                                         "make_encoder": "make_controller"})
