"""COARIA starter CLI. Hardware and third-party adapters are not implemented."""
import argparse
import json
from dataclasses import asdict

from . import __version__
from .backends.mock import MockBackend
from .core.config import RunConfig, load_config
from .core.runtime import run_episode
from .policies.scripted import ScriptedPolicy


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="coaria")
    parser.add_argument("--version", action="version", version=__version__)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("run", "benchmark"):
        p = sub.add_parser(name)
        p.add_argument("--config", default=None)
    sub.add_parser("backends")
    args = parser.parse_args(argv)
    if args.command == "backends":
        print("mock: available (toy model; `coaria run`)\n"
              "genesis: available through scripts/run_*.py and the ROS 2 SIM bridge "
              "(not `coaria run`)\n"
              "real machine: not implemented (no real-machine connection)")
        return 0
    try:
        cfg = load_config(args.config) if args.config else RunConfig()
        result = run_episode(MockBackend(cfg.tick_ns),
                             ScriptedPolicy(cfg.control_ticks * cfg.tick_ns), cfg)
    except (OSError, ValueError, TypeError, RuntimeError) as exc:
        parser.exit(2, f"coaria: {exc}\n")
    print(json.dumps({"backend": "mock", "physical_model": False,
                      "steps": result.steps, "sim_seconds": result.sim_ns / 1e9,
                      "wall_seconds": result.elapsed_ns / 1e9, "rtf": result.rtf,
                      "final_state": asdict(result.final.state),
                      "note": "Toy loop timing only; not Genesis, ROS 2 or real-time validation."},
                     indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
