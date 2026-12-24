# Development Workflow (CI and Backporting)

## MoveIt 2 Continuous Integration

Here we outline the continuous integration setup in `moveit2`, including Docker images and GitHub Actions (`industrial_ci`).

### Docker

For supported ROS 2 distributions (`lyrical` and `rolling` on `main`), `.github/workflows/docker.yaml` builds container images from `.docker/`:

#### CI Container (`ci` / `ci-testing`)

Built on top of `ros:${ROS_DISTRO}-ros-base`, the `ci` image imports upstream source dependencies from `moveit2.repos` (and `moveit2_${ROS_DISTRO}.repos` if present) and installs all MoveIt 2 dependencies with `rosdep`, then removes the temporary `src/` checkout so CI runs only need to check out and build the target PR. The `ci-testing` image builds on `ci` and enables `ros2-testing-apt-source`.

#### Source Container (`source`)

Builds on top of the `ci-testing` image and contains a full MoveIt 2 workspace downloaded and built in `/root/ws_moveit`. This container is useful for developers wanting to test or develop in a sandbox.

#### Release Container (`release`)

Built on top of `ros:${ROS_DISTRO}-ros-base`, contains the binary Debian install of MoveIt 2 (`ros-${ROS_DISTRO}-moveit-*`) via `apt`.

#### Tutorial Source Container (`tutorial-source`)

Built on top of the `source` image, adding dependencies for running MoveIt 2 tutorials from source.

### GitHub Actions and industrial_ci

MoveIt 2 uses [industrial_ci](https://github.com/ros-industrial/industrial_ci) in [`.github/workflows/ci.yaml`](../.github/workflows/ci.yaml) to build and test across the supported ROS 2 distribution matrix.

### Running industrial_ci jobs locally

To set up your environment for running the CI workflows locally, follow [these instructions from industrial_ci's documentation](https://github.com/ros-industrial/industrial_ci/blob/master/doc/index.rst#run-industrial-ci-on-local-host).

`industrial_ci` is configured using environment variables. These can be found by expanding the top of the `industrial_ci` step in the CI job you'd like to replicate. If you use [one of the CI jobs](https://github.com/moveit/moveit2/actions/workflows/ci.yaml) as an example, you'll see something like this at the top of the `industrial_ci` step dropdown:

```text
Run ros-industrial/industrial_ci@master
  with:
  env:
    CXXFLAGS: -Wall -Wextra -Wwrite-strings -Wunreachable-code -Wpointer-arith -Wredundant-decls
    DOCKER_IMAGE: moveit/moveit2:humble-ci
    UPSTREAM_WORKSPACE: moveit2.repos $(f="moveit2_$(sed 's/-.*$//' <<< "humble-ci").repos"; test -r $f && echo $f)

    AFTER_SETUP_UPSTREAM_WORKSPACE: vcs pull $BASEDIR/upstream_ws/src
    AFTER_SETUP_DOWNSTREAM_WORKSPACE: vcs pull $BASEDIR/downstream_ws/src
    AFTER_SETUP_CCACHE: ccache --zero-stats --max-size=10.0G
    BEFORE_BUILD_UPSTREAM_WORKSPACE: ccache -z
    AFTER_BUILD_TARGET_WORKSPACE: ccache -s
    TARGET_CMAKE_ARGS: -DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_MODULE_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-Werror $CXXFLAGS"

    UPSTREAM_CMAKE_ARGS: -DCMAKE_CXX_FLAGS=''
    DOWNSTREAM_CMAKE_ARGS: -DCMAKE_CXX_FLAGS="-Wall -Wextra"
    CCACHE_DIR: /home/runner/work/moveit2/moveit2/.ccache
    BASEDIR: /home/runner/work/moveit2/moveit2/.work
    CLANG_TIDY_BASE_REF: main
    BEFORE_CLANG_TIDY_CHECKS: # Show list of applied checks
  (cd $TARGET_REPO_PATH; clang-tidy --list-checks)
  # Disable clang-tidy for ikfast plugins as we cannot fix the generated code
  find $BASEDIR/target_ws/build -iwholename "*_ikfast_plugin/compile_commands.json" -exec rm {} \;

    CC:
    CXX:
    ADDITIONAL_DEBS: lld
    IMAGE: humble-ci
    ROS_DISTRO: humble
Running test 'source_tests'
```

To re-create this job locally, you'll need a checkout of `moveit2` at the commit you want to test (for example at `~/ws_moveit/src/moveit2`). Below is an example command:

```sh
# Optional (only for jobs with IKFAST_TEST=true): generate IKFast packages on the host first,
# matching .github/workflows/ci.yaml. Fail fast if /tmp/resources or either plugin directory
# already exists so unrelated files are never deleted or overwritten.
(
  cd ~/ws_moveit/src/moveit2 &&
  test ! -e /tmp/resources &&
  test ! -e fanuc_ikfast_plugin &&
  test ! -e panda_ikfast_plugin &&
  env -u PYTHONPATH moveit_kinematics/test/test_ikfast_plugins.sh
) && \
ros2 run industrial_ci rerun_ci ~/ws_moveit/src/moveit2 \
  DOCKER_IMAGE='moveit/moveit2:lyrical-ci-testing' \
  UPSTREAM_WORKSPACE='moveit2.repos' \
  ADDITIONAL_DEBS='lld' \
  CC='clang' \
  CXX='clang++' \
  AFTER_SETUP_UPSTREAM_WORKSPACE='vcs pull ~/upstream_ws/src/' \
  BEFORE_CLANG_TIDY_CHECKS='find "$BASEDIR/target_ws/build" -iwholename "*_ikfast*_plugin/compile_commands.json" -exec rm {} \;' \
  TARGET_CMAKE_ARGS='-DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_MODULE_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-Werror -Wno-error=deprecated-declarations -Wall -Wextra -Wwrite-strings -Wunreachable-code -Wpointer-arith -Wredundant-decls -Wno-unknown-warning-option"' \
  CCACHE_DIR="$HOME/.ccache" \
  CLANG_TIDY='pedantic' \
  CLANG_TIDY_BASE_REF='main'
```

Notice a couple of things:
- For jobs with `IKFAST_TEST=true`, run `env -u PYTHONPATH moveit_kinematics/test/test_ikfast_plugins.sh` on the host **before** invoking `industrial_ci` (matching `.github/workflows/ci.yaml`), because the generator invokes `docker build`/`docker run` and `industrial_ci` does not forward the host Docker socket into the CI container by default. Unsetting `PYTHONPATH` matches the unsourced GitHub Actions host runner so `create_ikfast_moveit_plugin.py` falls back to treating `--pkg $PWD/...` as a filesystem path instead of `ament_index_python` raising `ValueError` on an absolute path when a ROS 2 environment is sourced. Use a clean/separate checkout (the `test ! -e ...` guards abort before overwriting pre-existing `fanuc_ikfast_plugin` or `panda_ikfast_plugin` directories or running `rerun_ci` without IKFast coverage, and do not delete unverified `/tmp/resources` files). On retries, verify `/tmp/resources` is the earlier `moveit_resources` clone before removing it, and remove only the newly generated `fanuc_ikfast_plugin` and `panda_ikfast_plugin` directories created by the rerun when finished. `BEFORE_CLANG_TIDY_CHECKS` excludes the generated plugins from `clang-tidy`.
- `CCACHE_DIR` uses `"$HOME/.ccache"` (double-quoted so your shell expands `$HOME` rather than passing a literal `~`).
- `AFTER_SETUP_UPSTREAM_WORKSPACE` uses the default `~/upstream_ws/src/` path from `industrial_ci` instead of the GitHub Actions `$BASEDIR` path.
- `CLANG_TIDY_BASE_REF='main'` (or your PR's base branch) limits `clang-tidy` to files changed relative to that ref, matching PR jobs in CI (omit it or set it to `''` to check all files).
- `CC`, `CXX`, `CLANG_TIDY`, and `TARGET_CMAKE_ARGS` match the `lyrical-ci-testing + ikfast + clang-tidy` job in `.github/workflows/ci.yaml`.

After this finishes (pass or fail), it will output a Docker commit tag that it creates, similar to:

```text
Committing container to tag: 'industrial-ci/rerun_ci/moveit2:df7d8ce97aeb'
```

You can then use that tag to open a terminal in that container to debug the CI run:

```sh
docker run -it industrial-ci/rerun_ci/moveit2:df7d8ce97aeb /bin/bash
```

## Backporting

In order to make bug fixes available across active ROS 2 distribution branches, we backport fixes from `main` to stable release branches (`humble`, `jazzy`).

Backporting is the act of migrating isolated pull requests or commits from `main` to a target release branch using a cherry-pick while preserving the original author and commit message.

### Automated Backporting (Mergify)

We use [Mergify](https://mergify.com/) (configured in [`.github/mergify.yml`](../.github/mergify.yml)) to generate backport PRs automatically when a maintainer applies a label such as `backport-humble` or `backport-jazzy` to a pull request targeting `main`.

Do not open manual backport PRs unless Mergify's automated backport has merge conflicts.

### Manual Cherry-picking (When Conflicts Occur)

Depending on the situation, you can cherry-pick isolated commits:

```sh
git cherry-pick <commit-hash>
```

..., or an inclusive range of commits (note the `^` on `<first-commit>` so the first commit itself is included):

```sh
git cherry-pick <first-commit>^..<last-commit>
```

### Backport Pull Requests

When opening or updating a manual backport pull request, reference the source PR in the title and commit message, for example: `"<Original Title> (backport #<source-pr-id>)"`.

Don't squash-merge multi-commit backports when preserving individual backported commits is desired; target the appropriate stable release branch (e.g. `humble` or `jazzy`).
