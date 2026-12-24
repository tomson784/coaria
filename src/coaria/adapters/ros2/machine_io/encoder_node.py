"""Deprecated module: the INTENT -> RAW node is
`coaria.adapters.ros2.machine_io.controller_node` (`ControllerNode`, ROS node
`coaria_controller_<machine>`, status `<ns>/controller_status`).

`python -m coaria.adapters.ros2.machine_io.encoder_node ...` still works: it prints one
deprecation line and runs `controller_node.main` with the same arguments. `EncoderNode` is an
alias of `ControllerNode`. Removed in the next contract revision.
"""
from __future__ import annotations

import sys
import warnings

from .controller_node import ControllerNode, main

if __name__ != "__main__":
    warnings.warn("coaria.adapters.ros2.machine_io.encoder_node is deprecated, use "
                  "coaria.adapters.ros2.machine_io.controller_node", DeprecationWarning,
                  stacklevel=2)

EncoderNode = ControllerNode  # deprecated alias

if __name__ == "__main__":
    print("warning: coaria.adapters.ros2.machine_io.encoder_node is deprecated, use "
          "coaria.adapters.ros2.machine_io.controller_node", file=sys.stderr, flush=True)
    sys.exit(main(sys.argv[1:]))
