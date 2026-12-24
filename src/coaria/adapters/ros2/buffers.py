"""Hand-over buffers between the ROS executor thread(s) and the physics thread (ROS-free).

- `LatestSlot`: realtime mode. Bounded to one item, latest wins; the writer never blocks on
  the reader and overwritten items are counted (not silently lost).
- `CommandFifo`: lockstep mode. Bounded FIFO; when full, `put` refuses the item (the caller
  counts it as rejected) instead of dropping an older one. Readers can wait for a sequence.
  Optionally bound to an epoch (`set_epoch`): items of another epoch are refused as stale and
  their sequences are NOT seen, so a late command of the previous epoch cannot satisfy a wait
  for a sequence of the new one (sequences restart at a reset).
"""
from __future__ import annotations

import threading
from collections import deque
from typing import Generic, TypeVar

T = TypeVar("T")


class LatestSlot(Generic[T]):
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._item: T | None = None
        self.overwritten = 0

    def put(self, item: T) -> None:
        with self._lock:
            if self._item is not None:
                self.overwritten += 1
            self._item = item

    def take(self) -> T | None:
        """Remove and return the latest item (None if empty). Never blocks on a writer for
        longer than the swap under the lock."""
        with self._lock:
            item, self._item = self._item, None
            return item


class StaleEpochError(ValueError):
    """A command of another epoch than the FIFO's (refused, its sequence not seen)."""


# `set_epoch(CLOSED)`: no epoch is current (a reset is in progress); every item is stale
CLOSED = -1


class CommandFifo(Generic[T]):
    def __init__(self, maxlen: int) -> None:
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self.maxlen = maxlen
        self._q: deque[tuple[int, T]] = deque()
        self._cond = threading.Condition()
        self.max_sequence = -1  # highest sequence seen (queued, refused or rejected)
        self.epoch: int | None = None  # None: any epoch is accepted (not bound)
        self.stale = 0  # items refused because of their epoch

    def _check_epoch(self, sequence: int, epoch: int | None) -> None:
        if epoch is None or self.epoch is None or epoch == self.epoch:
            return
        self.stale += 1
        cur = "a reset is in progress" if self.epoch == CLOSED else f"current {self.epoch}"
        raise StaleEpochError(f"seq {sequence}: epoch {epoch} is not the bridge's epoch ({cur})")

    def put(self, sequence: int, item: T, epoch: int | None = None) -> bool:
        """Append; False (refused) when full. The sequence counts as seen either way. With an
        `epoch` that is not the FIFO's: StaleEpochError, nothing queued or seen."""
        with self._cond:
            self._check_epoch(sequence, epoch)
            self._see(sequence)
            if len(self._q) >= self.maxlen:
                return False
            self._q.append((sequence, item))
            return True

    def mark_seen(self, sequence: int, epoch: int | None = None) -> None:
        """Record a sequence that arrived but was rejected before queueing (wakes waiters).
        With an `epoch` that is not the FIFO's: StaleEpochError, not seen."""
        with self._cond:
            self._check_epoch(sequence, epoch)
            self._see(sequence)

    def set_epoch(self, epoch: int | None) -> None:
        """Bind to `epoch` (CLOSED: refuse everything, e.g. during a reset)."""
        with self._cond:
            self.epoch = epoch

    def _see(self, sequence: int) -> None:
        self.max_sequence = max(self.max_sequence, sequence)
        self._cond.notify_all()

    def wait_for(self, sequence: int, timeout_s: float) -> bool:
        """Wait until a sequence >= `sequence` has been seen (True) or timeout."""
        with self._cond:
            return self._cond.wait_for(lambda: self.max_sequence >= sequence,
                                       timeout=max(0.0, timeout_s))

    def drain(self) -> list[T]:
        with self._cond:
            items = [it for _, it in self._q]
            self._q.clear()
            return items

    def clear(self, epoch: int | None = None) -> int:
        """Reset (new epoch): drop the queued items, forget the sequences seen (they restart
        in the new epoch) and bind to `epoch` (CLOSED while the reset runs; None keeps the
        binding). Atomic: no item of the old epoch can slip in between. Returns the number of
        items dropped."""
        with self._cond:
            n = len(self._q)
            self._q.clear()
            self.max_sequence = -1
            if epoch is not None:
                self.epoch = epoch
            return n

    def __len__(self) -> int:
        with self._cond:
            return len(self._q)
