################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Qualification-side synchronous barrier. No dynamic storage or transport."""

from __future__ import annotations

from collections.abc import Callable
from copy import deepcopy
from typing import Any

from .codec import Record
from .codec import digest
from .geometry import check
from .review import names


FORMAT: str = "station.invalidation/1"
KEYS: set[str] = {
    "world",
    "association",
    "camera",
    "registration",
    "generation",
    "epoch",
    "source_clock",
    "review_clock",
}
SCOPES: set[str] = {"endpoint", "camera", "history"}


def event(
    binding: Record,
    sequence: int,
    decision_id: str,
    dependency: str,
    scope: str,
    evidence: list[str],
    review_ns: int,
) -> Record:
    """Canonical event. Identity and clock fields are exact, never approximate."""
    body: Record = {
        "schema": FORMAT,
        "binding": binding,
        "sequence": sequence,
        "decision": decision_id,
        "dependency": dependency,
        "scope": scope,
        "evidence": evidence,
        "review_ns": review_ns,
    }
    return {"event": digest(body), "body": deepcopy(body)}


def _time(t: Any) -> bool:
    return type(t) is int and t > 0


class Barrier:
    """One serialized association owner and binding, initially unconfirmed.

    Create only from a reviewed decision outside the query path. Delivery,
    apply and queries must run in order on one owner. Discard on restart.
    """

    def __init__(
        self,
        binding: Record,
        review: Record,
        dependencies: dict[str, tuple[str, list[str]]],
    ) -> None:
        ids: Record = review["dependencies"]
        check(
            set(binding) == KEYS
            and all(
                (isinstance(v, str) and v.strip()) or (k == "generation" and _time(v))
                for k, v in binding.items()
            ),
            "Unbound invalidation owner",
        )
        check(
            review["action"] in ("automatic", "railway", "camera", "combined")
            and review["registration"] == binding["registration"]
            and review["clock"] == binding["review_clock"]
            and all(
                ids[key] == binding[key] for key in ("generation", "epoch", "world")
            )
            and _time(review["decision_ns"])
            and _time(review["until_ns"])
            and review["decision_ns"] < review["until_ns"],
            "No current verification",
        )
        self._binding: Record = deepcopy(binding)
        self._basis: dict[str, tuple[str, set[str]]] = {}
        for key, (scope, refs) in dependencies.items():
            check(key and scope in SCOPES, "Unscoped dependency")
            self._basis[key] = (scope, names(refs))
        check(self._basis, "No dependency map")
        self._last: int = review["decision_ns"]
        self._deadline: int = review["until_ns"]
        self._closed: bool = False
        self._pending: bool = False
        self._acks: dict[int, Record] = {}

    def eligible(self, now_ns: int, clock: str, registration: str) -> bool:
        """Constant-time local predicate. No JSON, database, replay or fusion."""
        if (
            not _time(now_ns)
            or clock != self._binding["review_clock"]
            or registration != self._binding["registration"]
            or not self._last <= now_ns < self._deadline
        ):
            self._closed = True
        else:
            self._last = now_ns
        return not (self._closed or self._pending)

    def consume(
        self, message: Record, now_ns: int, apply: Callable[[Record], bool]
    ) -> Record:
        """Require successful synchronous owner application before acknowledging.

        The callback retracts all indicated endpoints or retires the binding.
        Its positive return includes removal of incident state. A conflict,
        missing receipt, sequence gap or exception closes this barrier.
        """
        try:
            body: Record = message["body"]
            key: str = digest(body)
            check(
                message["event"] == key and body["schema"] == FORMAT, "Invalid envelope"
            )
            target: Record = body["binding"]
            if target != self._binding:
                check(
                    set(target) == KEYS
                    and (
                        target["epoch"] != self._binding["epoch"]
                        or target["generation"] != self._binding["generation"]
                    ),
                    "Binding conflict",
                )
                return {"status": "stale", "event": key}
            n: int = body["sequence"]
            check(_time(n), "Invalid sequence")
            if n in self._acks:
                check(self._acks[n]["event"] == key, "Conflicting decision")
                return deepcopy(self._acks[n])
            check(
                not self._pending and n == len(self._acks) + 1,
                "Gap or concurrent event",
            )
            check(
                _time(now_ns)
                and self._last <= now_ns
                and _time(body["review_ns"])
                and body["review_ns"] <= now_ns,
                "Invalid decision clock",
            )
            scope, refs = self._basis[body["dependency"]]
            check(
                scope == body["scope"]
                and names(body["evidence"]) == refs
                and isinstance(body["decision"], str)
                and body["decision"].strip(),
                "Unknown or partial withdrawal",
            )
            self._pending = True
            check(apply(deepcopy(body)) is True, "No owner acknowledgement")
            self._last = now_ns
            if scope != "endpoint" or now_ns >= self._deadline:
                self._closed = True
            self._acks[n] = {
                "status": "applied",
                "event": key,
                "sequence": n,
                "binding": deepcopy(self._binding),
                "applied_ns": now_ns,
            }
            self._pending = False
            return deepcopy(self._acks[n])
        except Exception:
            self._closed = True
            raise
