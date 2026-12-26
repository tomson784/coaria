r"""Start the simulator from a configuration file (TOML).

  PYTHONPATH=src .venv/bin/python scripts/simulate.py configs/sim/wheel_loader.toml
  PYTHONPATH=src .venv/bin/python scripts/simulate.py configs/sim/wheel_loader.toml \
      --material coarse_rock --cameras side,ego       # typed arguments win over the file

The file names the layout, the machines, the field, the material and the method. This command
picks the run script (run_dig.py, run_site.py, run_truck_loading.py, run_fleet.py or
run_scene.py) and hands over to it. All arguments after the file are arguments of that script;
`simulate.py FILE --help` lists them. Keys of the file: docs/manual.md; reader: coaria.sim_config.
"""
import os
import sys
from pathlib import Path

from coaria.sim_config import ConfigError, fail, script_for

USAGE = "usage: simulate.py FILE [arguments of the started script]"


def main() -> None:
    argv = sys.argv[1:]
    if argv[:1] in (["-h"], ["--help"]):
        print(f"{USAGE}\n\n{__doc__.strip()}")
        return
    if not argv or argv[0].startswith("-"):
        fail(f"{USAGE}\nsimulate.py: error: the configuration file comes first")
    env = dict(os.environ)  # the script registers the machine packages itself
    try:
        script, args = script_for(argv[0], argv[1:])
    except ConfigError as e:
        fail(e)
    sys.stdout.flush()
    path = str(Path(__file__).resolve().with_name(script))
    os.execve(sys.executable, [sys.executable, path, *args], env)


if __name__ == "__main__":
    main()
