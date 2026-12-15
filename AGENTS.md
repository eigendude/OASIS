# Agent Guidelines

- Put feature implementations in domain-specific subdirectories. In C++, use
  `src/<domain>/`. In Python, put `<domain>/` directly under the import
  package, alongside `nodes/`
- Avoid simply appending large amounts of code into existing files (often node
  files); prefer organizing new functionality into appropriately named
  subdirectories
- Using ROS dependencies outside of the `nodes/` folder is barely acceptable
  but should be minimized when possible
- **Keep new classes generic and reusable**: put algorithm/processing code in
  domain subdirectories with **no ROS types/logging**. Expose a small,
  ROS-agnostic API (e.g., `Update(sample, dt)`, `GetBias()`, `Reset()`). Only
  the ROS `nodes/` layer should translate to/from messages, manage
  parameters/QoS, and do `RCLCPP_*` logging. If ROS-specific support code is
  needed outside `nodes/`, then `ros/` is appropriate
- **Keep new classes generic**: prefer small, domain-agnostic utility classes
  (math/filters/estimators/parsers) that can be reused across drivers and
  nodes; keep ROS glue thin and localized
- **Separate “core” from “integration”**: put algorithms/state
  machines/data transforms in domain subdirectories. Keep ROS dependencies
  in `nodes/` where possible and use nodes to adapt parameters, topics, and
  timers to the core API
- **Stable, message-driven APIs**: design core classes around plain
  inputs/outputs (structs, spans, arrays) that map cleanly to messages; avoid
  parameter-heavy constructors or ROS parameter lookups inside the core
- **Document public structs/interfaces**: any public `struct`/`enum` must have
  brief field docs (meaning + units + expected range + how it’s computed/used),
  so downstream users can treat it as a contract
- **Minimize hidden coupling**: avoid implicit dependencies on global
  state/time/ROS clocks; pass time stamps and configuration explicitly
- **Document mathematical parameters**: any constant/denominator/derived factor
  in algorithms must be documented with its meaning or derivation. Math
  explanations can be dense, so use comment style and whitespace to optimize
  readability
- Wrap comments at 80 chars
- **Math params**: comment on the line above (units + meaning and derivation);
  no end-of-line comments; blank line between blocks
- Comments: if only one sentence, don't use a trailing period. Two or more
  sentences can use periods in comments
- **Copyright/SPDX headers in new files**: every new source file must start
  with the project’s standard copyright + SPDX header, using the correct year
  range for when the file is created/modified (e.g., `2026` or `2025-2026`)
- **Python typing required**: all new/modified Python must have full type
  annotations (functions/methods + return types + all variables), no untyped
  defs; use `typing`/`collections.abc` types and keep mypy clean
- Keep `__init__.py` files **empty** (no imports, exports, side effects, or
  runtime code). They should exist only to mark the directory as a package;
  expose symbols via explicit module imports instead
- For changes to Python packages, run `black` first and `isort` second; they
  conflict here, and `isort` wins
- For changes to Python packages, pass `black --check`, `flake8`,
  `isort --check-only`, `mypy`, and `pytest` before finishing
- For changes to C++ packages, pass `clang-format` checks before finishing
- For `oasis_drivers_cpp` / `oasis_perception_cpp` C++ changes, use the
  repo-managed ROS environment, not a bare `colcon` shell. Prefer the CI
  wrapper from the repo root:
  `./oasis_tooling/scripts/build_oasis.sh`
- For targeted local C++ package builds/tests, first load the same environment
  as the wrapper:
  `source oasis_tooling/scripts/env_oasis.sh && source
  "${OASIS_DEPENDS_INSTALL_DIRECTORY}/setup.bash" && cd "${OASIS_DIRECTORY}"`
  Then run:
  `colcon build --merge-install --packages-select oasis_drivers_cpp
  oasis_perception_cpp --cmake-args -DBUILD_TESTING=ON`
  followed by:
  `colcon test --merge-install --packages-select oasis_drivers_cpp oasis_perception_cpp &&
  colcon test-result --verbose`
- If `ament_cmake` is not found, the ROS/OASIS dependency environment is not
  loaded or has not been built/restored; do not interpret that as a C++ compile
  failure
- Do not treat ad-hoc direct `g++`/`clang++` test binaries as a substitute for
  the package's `colcon` build and test flow. They are only useful as a quick
  local sanity check when the ROS environment is unavailable, and must be
  reported as such
- In deliverables, never include diffs or patch-style output; summarize file changes in prose instead

## Authorized train experiments

- Resolve permissions, runtime configuration, client compatibility, recorder
  capacity and physical feasibility during preflight. Schedule builds and
  rollouts separately from powered trials. Never interrupt an active trial
  for administrative questions or routine approval.
- Bind the grant to explicit completion criteria and fresh identities.
  Admission deadlines end at admission. Never put a wall-clock lifetime
  on an active campaign, including in wrappers, capture jobs or services.
  Keep technical progress deadlines, 250 ms watchdogs, application-specific
  tighter limits, independent supervision, ownership, neutral interlock,
  manual takeover, electrical and anomaly stops and the latched E-stop.
  Stop on a technical safety condition. Never automatically clear E-stop.
- Retain every attempt. Count interruptions as failures and record the
  original reason and root cause (technical, safety, operator or
  administrative). Start any retry with a new identity and its own record.
  Keep standing circuits, equivalent moving intervals and docked cycles
  separate. A failed attempt never erases earlier results.
