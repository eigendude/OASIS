# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Keep the first exception and independently attempt each cleanup action."""

from __future__ import annotations

import sys
from collections.abc import Iterator
from contextlib import contextmanager


class Cleanup:
    """Create inside finally. Call finish after all independent actions."""

    def __init__(self) -> None:
        self.original: BaseException | None = sys.exception()
        self.errors: list[tuple[str, BaseException]] = []

    @contextmanager
    def attempt(self, label: str) -> Iterator[None]:
        try:
            yield
        except BaseException as exc:
            self.errors.append((label, exc))

    def finish(self) -> None:
        if not self.errors:
            return
        first: BaseException = (
            self.original if self.original is not None else self.errors[0][1]
        )
        for label, exc in self.errors:
            if exc is not first:
                first.add_note(f"{label}: {exc!r}")
        if self.original is None:
            raise first
