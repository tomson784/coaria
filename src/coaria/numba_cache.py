"""Whether numba's on-disk cache (`njit(cache=True)`) can be used for a module's kernels.

numba picks a cache directory when a `cache=True` function is decorated (NUMBA_CACHE_DIR, the
source file's `__pycache__`, the user-wide cache dir, ...) and raises RuntimeError ("no locator
available") when none of them is writable, e.g. a read-only install without NUMBA_CACHE_DIR or
a writable home. The optional numba kernels then compile in every process (`cache=False`) with
one RuntimeWarning, instead of making the module unusable. numba is imported only by the caller
(which has already imported it); no Genesis / ROS / core dependency.
"""
from __future__ import annotations

import warnings

_CHECKED: dict[str, bool] = {}


def cache_ok(probe, owner: str) -> bool:
    """True if `njit(cache=True)` works for functions of `probe`'s source file (`probe`: any
    plain Python function defined there; it is only decorated, never compiled). `owner`: module
    name for the warning. The result is remembered per source file."""
    from numba import njit

    src = probe.__code__.co_filename
    ok = _CHECKED.get(src)
    if ok is None:
        try:
            njit(cache=True)(probe)
            ok = True
        except RuntimeError:
            ok = False
            warnings.warn(f"{owner}: numba has no writable cache directory (set "
                          "NUMBA_CACHE_DIR); its kernels are compiled in every process",
                          RuntimeWarning, stacklevel=3)
        _CHECKED[src] = ok
    return ok


__all__ = ["cache_ok"]
