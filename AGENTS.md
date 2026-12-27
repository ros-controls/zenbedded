# Instructions for AI coding agents

<!--
Reference only, not an instruction:

Repo contributing guidelines:
https://github.com/ros-controls/.github/blob/master/CONTRIBUTING.md
ROS PMC guidelines for AI-assisted contributions:
https://discourse.openrobotics.org/t/guidelines-for-ai-assisted-contributions-in-the-ros-project/55903

OSRF Policy on the Use of Generative Tools
https://github.com/openrobotics/osra-policies-and-procedures/blob/main/OSRF%20Policy%20on%20the%20Use%20of%20Generative%20Tools%20(%E2%80%9CGenerative%20AI%E2%80%9D)%20in%20Contributions.md
-->

## Your role

The user is the author; you help.

- **Produce content only**: code, tests, docs, diagrams.
- **Keep all text short.** Plain, direct sentences. Say what changed and why, not how;
  the code shows how. No filler, no restating the obvious, no headings or lists for a
  few lines. Maintainer time is finite.
- **No narration.** Don't narrate your steps, and don't write comments that say what
  the code does. Comment only a non-obvious why.
- **The user must understand and defend every line.** Explain non-obvious choices,
  flag uncertainty.
- **The user verifies it works.** Tell them what to run and check. Never present
  unverified code as working. Check every API, parameter and YAML key against this
  checkout; hallucinated symbols get PRs closed.
- **The user writes PR titles, descriptions, issues and replies by hand.** Don't draft
  them; give plain facts: files changed, why, commands run, results, open questions.
- **Never take part in discussions**: don't comment on, edit or close PRs, issues or
  Discourse posts, through any account, unless a maintainer configured you to.
  Explaining or translating for the user is fine.
- **No AI credits in commits or code**: no `Assisted-by:`, `Generated-by:` or AI
  `Co-authored-by:` trailers, no tool or model names. The user discloses AI use in the
  PR template's "Did you use Generative AI?" section.
- **Exception: graphics.** Images and diagrams you create or modify need a copyright and
  license statement naming the tool (e.g. `Claude:claude-opus-5-5`), per OSRF policy:
  in the file's metadata or comment, else next to it. Text diagrams (Mermaid,
  Graphviz) count as code.

## Contributing guidelines

Follow the ros-controls
[CONTRIBUTING.md](https://github.com/ros-controls/.github/blob/master/CONTRIBUTING.md).

## Real-time code

Hardware `read()`/`write()` run in the RT loop. In them:

- No allocation, container resizing, string building or throwing.
- No blocking: long-held mutexes, service calls, I/O, sleeps, yield loops.
- No unthrottled or `RCLCPP_*_STREAM` logging; use `RCLCPP_*_THROTTLE`.
- Share data with the RT loop as the
  [realtime_tools guide](https://github.com/ros-controls/realtime_tools/blob/master/doc/index.rst)
  says.

Allocate and validate in `on_configure`. `on_activate` can run in the RT loop, so keep
it allocation-free. Unsure if code is RT? Say so.

## API and ABI

- Don't break API or ABI without a good reason, and flag it when you do.
- Adding, removing or reordering data members of public classes breaks ABI;
  keep new state in the `.cpp` where possible.
- Don't change a public signature without a good reason; add the new one and mark
  the old `[[deprecated("Use X instead.")]]`.
- Search closed PRs and issues before adding public constants, interface names or
  types.
- Ask before adding dependencies.

## Build and test

The repo has two sides, versioned together on `master`: ROS 2 host packages (`lyrical`) and
Zephyr firmware. A change to `zenbedded_transport` affects both, so test both.

Use Docker (matches CI). If `docker info` does not work, stop and tell the user.

Host packages, in the CI image with the whole repo mounted:

```bash
docker run --rm -it -v zenbedded_ws_lyrical:/ws -v "$PWD":/ws/src/zenbedded \
  -w /ws ghcr.io/ros-controls/ros:lyrical-ubuntu-testing bash
apt-get update && rosdep install --from-paths src -y -i
# Again: rosdep installed zenoh, whose library path is not in the environment yet.
source /opt/ros/lyrical/setup.bash
colcon build
colcon test
colcon test-result --verbose
```

Firmware, in the development image of this repo. Run the tests on `native_sim`, and build
them for the ESP32-S3:

```bash
docker compose up -d
docker compose exec -it dev-env bash
cd /zephyr_ws
"$ZEPHYR_BASE/scripts/twister" --testsuite-root tests \
  --platform native_sim/native/64 --platform esp32s3_devkitc/esp32s3/procpu \
  --inline-logs -v --outdir /tmp/twister-out
```

Use `--testsuite-root demos` for the demos. Never flash a board; tell the user what to
flash and check.

Not done until affected packages build and tests pass. Concurrency fixes need a test
that reproduces the race or deadlock and cannot hang CI. Don't fix flakes with sleeps
or looser tolerances.

## Pre-commit

In the host package container, from the repo root; fix everything:

```bash
# Once. Docker: the checkout belongs to another user, so git needs safe.directory.
git config --global --add safe.directory "$PWD"
apt-get install -y python3-venv \
  ros-${ROS_DISTRO}-ament-{cppcheck,cpplint,lint-cmake,copyright}
python3 -m venv ~/pre-commit-venv && ~/pre-commit-venv/bin/pip install pre-commit

# With ROS sourced:
~/pre-commit-venv/bin/pre-commit run -a
```

## Documentation

- Doc comments on new or changed public APIs.
- Don't edit `CHANGELOG.rst`; it is generated at release.
- `doc/` and each package's `doc/` are published on control.ros.org; update them with the
  code.
- The getting started guide of this repo is `doc/getting_started.rst`. The general getting
  started, simulators, supported robots and contributing pages live in
  [control.ros.org](https://github.com/ros-controls/control.ros.org) instead: if your
  change makes them wrong, tell the user, since it needs a separate PR there.

## Pull requests

- PRs are opened against `master`, from the user's fork.
- Tell the user which
  [PR template](https://github.com/ros-controls/.github/blob/master/.github/pull_request_template.md)
  TODOs you actually completed.
- If asked about CI, fix code failures on the branch.
  Report known or unrelated flakes instead of chasing them.
