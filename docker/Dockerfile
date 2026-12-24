# COARIA runtime environment (docs/manual.md §2.5).
# The image holds the Python environment only. The repository (source, scripts, tests) is
# bind-mounted at /workspace at run time, so nothing under assets/ or outputs/ enters the image:
# local-only / non-public machine descriptions and large meshes stay out (assets/README.md).
# No NVIDIA driver libraries are installed here; the NVIDIA container runtime provides them.
FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
# Python 3.12 (Ubuntu 24.04 default), headless OpenGL (Mesa EGL + OSMesa) for the rasterizer.
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-venv python3-dev build-essential git ca-certificates \
        libegl1 libgl1 libgles2 libosmesa6 libglu1-mesa libgl1-mesa-dri \
        libglib2.0-0 libsm6 libxext6 libxrender1 libx11-6 \
    && rm -rf /var/lib/apt/lists/*

ENV VIRTUAL_ENV=/opt/venv PATH=/opt/venv/bin:$PATH PIP_NO_CACHE_DIR=1
RUN python3 -m venv $VIRTUAL_ENV && pip install --upgrade pip

# torch first, from the CUDA 12.8 index (same as the verified host environment).
RUN pip install torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128

# The pinned extras of pyproject.toml ([sim] and [dev]); only pyproject is copied so that this
# layer is rebuilt only when the dependency pins change.
COPY pyproject.toml /tmp/coaria/pyproject.toml
RUN python3 - <<'PY' > /tmp/reqs.txt
import tomllib
extras = tomllib.load(open("/tmp/coaria/pyproject.toml", "rb"))["project"]["optional-dependencies"]
print("\n".join(r for r in extras["sim"] + extras["dev"] if not r.startswith("torch")))
PY
RUN pip install -r /tmp/reqs.txt && rm -rf /tmp/coaria /tmp/reqs.txt

# Source comes from the bind mount; caches go to a writable HOME for any --user.
ENV PYTHONPATH=/workspace/src HOME=/home/coaria PYTHONDONTWRITEBYTECODE=1 \
    NUMBA_CACHE_DIR=/home/coaria/.cache/numba \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics
RUN mkdir -p /home/coaria/.cache /workspace && chmod 1777 /home/coaria /home/coaria/.cache
WORKDIR /workspace
CMD ["python", "-m", "pytest", "-q"]
