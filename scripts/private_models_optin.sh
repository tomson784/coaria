# Sourced by scripts/ros2_machine_io.sh, ros2_docker.sh and ros2_ext_topics.sh (not executable).
# private_models_optin: for --private-models, checks that the local machine descriptions (not
# distributed; COARIA_LOCAL_ASSETS, a folder assets/<name> of this checkout, default
# assets/local) and the local manifest (coaria.local_models) exist on this host and exports
# COARIA_LOCAL_ASSETS, COARIA_LOCAL_MODELS_FILE and COARIA_LOCAL_PROFILES_DIR (local machine
# I/O profiles, created if missing) for the read-only mounts in the
# docker/compose.local-models*.yaml overrides (a missing host path would make Docker create an
# empty directory there). The descriptions are mounted at the same path inside the container,
# so the manifest's paths relative to the repository root resolve there too. Runs in the calling shell (no command substitution)
# so the exports reach docker compose. docs/machine_io.md §11. Local use only; images never
# contain these files.
private_models_optin() {
  local dir="${COARIA_LOCAL_ASSETS:-assets/local}"
  local manifest="${COARIA_LOCAL_MODELS_FILE:-configs/local/local_models.toml}"
  local ok
  dir="${dir%/}"
  case "$dir" in
    assets/models|assets/models/*|*/*/*|*..*|*[!A-Za-z0-9_./-]*|assets/) ok=0 ;;
    assets/?*) ok=1 ;;
    *) ok=0 ;;
  esac
  if [ "$ok" != 1 ]; then
    echo "--private-models: COARIA_LOCAL_ASSETS must be a folder assets/<name> of this checkout (not assets/models): $dir" >&2
    return 2
  fi
  if [ ! -d "$dir" ] || [ -z "$(ls -A "$dir")" ]; then
    echo "--private-models: $dir (local machine descriptions) not found on this host" >&2
    return 2
  fi
  if [ ! -f "$manifest" ]; then
    echo "--private-models: local manifest $manifest not found (configs/local_models.example.toml)" >&2
    return 2
  fi
  COARIA_LOCAL_ASSETS="$dir"
  COARIA_LOCAL_MODELS_FILE="$(cd "$(dirname "$manifest")" && pwd)/$(basename "$manifest")"
  local profiles="${COARIA_LOCAL_PROFILES_DIR:-configs/local/machine_io}"
  mkdir -p "$profiles"  # mounted read-only over the configs/local tmpfs; Docker must not create it
  COARIA_LOCAL_PROFILES_DIR="$(cd "$profiles" && pwd)"
  export COARIA_LOCAL_ASSETS COARIA_LOCAL_MODELS_FILE COARIA_LOCAL_PROFILES_DIR
}
