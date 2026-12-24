"""Opt-in for the non-public local wheel-loader descriptions (docs/machine_io.md §11).

Every model of the local manifest (`coaria.local_models`) comes from a description that is not
part of the repository, and every one is private: manifest names must start with `local_`
(`local_models.PREFIX`), and any name with that prefix is private, whether or not a manifest
lists it. The bridges refuse these models unless the user opts in explicitly on a machine that
has a local copy: environment `COARIA_ALLOW_PRIVATE_MODELS=1` AND the manifest lists the model
with an existing directory. Images never contain it (Docker mounts it read-only through
docker/compose.local-models.yaml).

Nothing here reads the description files. Pure Python, no simulator / ROS imports.
"""
from __future__ import annotations

import os
from collections.abc import Mapping

from coaria import local_models

PREFIX = local_models.PREFIX
ENV_VAR = "COARIA_ALLOW_PRIVATE_MODELS"
HINT = (f"set {ENV_VAR}=1 on a machine whose local manifest ({local_models.ENV_VAR} or "
        "configs/local/local_models.toml) lists the model (local only; docs/machine_io.md §11)")


def is_private(model: str, env: Mapping[str, str] | None = None) -> bool:
    """True for every name with the `local_` prefix (case-insensitive). The manifest only
    accepts such names (`local_models.is_local_name`), so every manifest entry is private, and
    no manifest is needed to refuse one (it is not read; `env` is kept for the API)."""
    del env
    return model.casefold().startswith(PREFIX)


def private_models_allowed(env: Mapping[str, str] | None = None,
                           model: str | None = None) -> bool:
    """True only with `COARIA_ALLOW_PRIVATE_MODELS=1` and a local copy: of `model` if given,
    else of any manifest entry."""
    env = os.environ if env is None else env
    if env.get(ENV_VAR) != "1":
        return False
    if model is not None:
        return local_models.available(model, env)
    return any(m.available() for m in local_models.load_manifest(env=env, strict=False).values())


def check_private_model(model: str, who: str = "the bridge",
                        env: Mapping[str, str] | None = None) -> None:
    """Raise ValueError if `model` is private and the opt-in is not in force."""
    if is_private(model, env) and not private_models_allowed(env, model):
        raise ValueError(f"model {model!r} is a non-public local description; {who} does not "
                         f"host it without the opt-in: {HINT}")


__all__ = ["ENV_VAR", "PREFIX", "check_private_model", "is_private",
           "private_models_allowed"]
