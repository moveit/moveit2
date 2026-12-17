# MoveIt Code Style Guidelines

We follow the [ROS 2 Code Style and Language Versions](https://docs.ros.org/en/rolling/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html) guide for C++ and Python development.

To ease your development, we use the automated code formatter `clang-format` with MoveIt's `.clang-format` configuration—see below (and [.claude/rules/cpp-style.md](../.claude/rules/cpp-style.md) for C++20/naming rules enforced by CI).

In addition, MoveIt 2 has the following style preferences:

## C++

- Write C++17 that also builds without warnings as C++20 (`lyrical` and `rolling` build as C++20; see [DISTRO_COMPAT_POLICY.md](DISTRO_COMPAT_POLICY.md)).
- Use the C++ standard library (`std::`) whenever possible.
- Avoid C-style macros such as `FLT_EPSILON` - instead use `std::numeric_limits<double>::epsilon()`.
- Use `#pragma once` in headers instead of include guards.
- New headers use the `.hpp` extension; `.h` headers are deprecated shims.

## Inline Documentation

- We use Doxygen-style comments.
- To document future work, use the format `TODO(username): description`.
- Add extensive comments to explain complex sections of code.
- Prefer full, descriptive variable names over short acronyms - e.g. `robot_state_` over `rs_`.
- Avoid `auto`, if the variable type doesn't become clear immediately from the context (e.g. from `make_shared<...>`). Do not use `auto` for Eigen expression results.

## Deprecation

- Deprecate functions using C++14 [`[[deprecated]]`](https://en.cppreference.com/w/cpp/language/attributes/deprecated) attribute.
- Add a useful message describing how to handle the situation:

  ```cpp
  [[deprecated("use bar instead")]] void foo() {}
  ```

  Which will result in:

  ```text
  warning: 'foo' is deprecated: use bar instead [-Wdeprecated-declarations] foo();
  ```

- Add an associated TODO describing when to remove the feature (date and/or ROS 2 distribution).

## Exceptions

- Catch known exceptions and log them in detail. Avoid using `catch (...)` as it hides information about a possible fault. We want to know if something goes wrong.
- We don't catch exceptions that don't derive from `std::exception` in MoveIt. It is the responsibility of the plugin provider to handle non-`std::exception`-derived exceptions locally.

## Logging

- Use `moveit::getLogger("moveit.<area>.<component>")` from `<moveit/utils/logger.hpp>` instead of `rclcpp::get_logger`:

  ```cpp
  namespace
  {
  rclcpp::Logger getLogger()
  {
    return moveit::getLogger("moveit.core.robot_state");
  }
  }  // namespace
  ```

  - This makes it easier to understand where output is coming from and allows fine-grained filtering of terminal output.

## Shared Ptrs

- For creating `std::shared_ptr` typedefs (`<ClassName>Ptr` and `<ClassName>ConstPtr`), use MoveIt's standard [macro](https://github.com/moveit/moveit2/blob/main/moveit_core/macros/include/moveit/macros/class_forward.hpp) `MOVEIT_CLASS_FORWARD(ClassName)` before the class declaration, and add `#include <moveit/macros/class_forward.hpp>`.

## CMakeLists.txt

Packages call `moveit_package()` after `find_package(moveit_common REQUIRED)` and install headers into a per-package include directory so isolated/merged `colcon` installs do not collide:

```cmake
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
```

## pre-commit Formatting Checks

MoveIt 2 runs [pre-commit](https://pre-commit.com/) checks in CI (see [.pre-commit-config.yaml](../.pre-commit-config.yaml)).
You can set this up locally to run automatically before you commit something.
To install, use pip:

```sh
pip3 install pre-commit
```

To run over all the files in the repo manually:

```sh
pre-commit run -a
```

To run pre-commit automatically before committing in a local repo, install git hooks:

```sh
pre-commit install
```

## clang-format Auto Code Formatting

If you use `pre-commit` as described above, `clang-format` is applied automatically before each commit. This section describes how to use it manually.

You can run **clang-format** on Ubuntu after installing it with:

```sh
sudo apt install clang-format
```

`clang-format` uses the [`.clang-format`](https://github.com/moveit/moveit2/blob/main/.clang-format) configuration file in the root of the `moveit2` repository.

### Command Line

Format a single file:

```sh
clang-format -i -style=file MY_ROS_NODE.cpp
```

Format an entire directory recursively including subfolders:

```sh
find . -name '*.hpp' -or -name '*.cpp' | xargs clang-format -i -style=file
```

### Exceptions to clang-format

Occasionally the auto formatting used by `clang-format` might not make sense, e.g. for lists of items that are easier to read on separate lines. It can be disabled locally with:

```cpp
// clang-format off
... some untouched code
// clang-format on
```

Use this sparingly though.

### Emacs Editor Configuration

In your `~/.emacs` config file, add the following (adjusting the directory regex to match your workspace, e.g. `ws_moveit`):

```elisp
(defun run-ros-clang-format ()
"Runs clang-format on cpp,hpp,h files in ws_moveit/ and reverts buffer."
(interactive)
(and
(string-match "/ws_moveit/.*\\.\\(h\\|hpp\\|cpp\\)$" buffer-file-name)
(save-some-buffers 'no-confirm)
(shell-command (concat "clang-format -style=file -i " buffer-file-name))
(message (concat "Saved and ran clang-format on " buffer-file-name))
(revert-buffer t t t)
))
```

Set a keyboard shortcut to run, such as F12:

```elisp
(global-set-key [f12] 'run-ros-clang-format)
```

### QtCreator Editor Configuration

Navigate to `Tools` > `Options` > `Beautifier`.
On the `General` tab, enable auto format on file save, using `ClangFormat`.
On the `Clang Format` tab, configure `clang-format` as your executable and choose `Use predefined style` from `File`.

## clang-tidy Linting

**clang-tidy** is a linting tool for C++. Where **clang-format** fixes formatting (indentation, line length, etc.), **clang-tidy** catches and fixes bug-prone patterns and modernizes C++.

You can install clang-tidy and other clang-related tools with:

```sh
sudo apt install clang-tidy clang-tools
```

Similarly to `clang-format`, `clang-tidy` uses the [`.clang-tidy`](https://github.com/moveit/moveit2/blob/main/.clang-tidy) configuration file found when traversing upward from the source file.

Unlike `clang-format`, `clang-tidy` needs to know the exact compiler options used to build your project. `moveit_package()` exports `compile_commands.json` automatically via `CMAKE_EXPORT_COMPILE_COMMANDS=ON` in each package's build directory. *After* building, define `COLCON_WS` as your colcon workspace root and run `clang-tidy` to analyze your code and **fix** issues automatically as follows:

```sh
export COLCON_WS=~/ws_moveit  # Path to your colcon workspace root
for file in $(find "$COLCON_WS/build" -name compile_commands.json) ; do
  run-clang-tidy -fix -header-filter="$COLCON_WS/.*" -p "$(dirname "$file")"
done
```

You can also run it on selected folders or files of a package by specifying regular expressions to match the file names:

```sh
export COLCON_WS=~/ws_moveit  # Path to your colcon workspace root
run-clang-tidy -fix -header-filter="$COLCON_WS/.*" -p "$COLCON_WS/build/moveit_core" collision
```

Note that if you have multiple layers of nested `for` loops that need to be converted, `clang-tidy` will only fix one at a time. So be sure to run the above command a few times to convert all code.

If you are only interested in the warnings, `clang-tidy` can also run directly during your build:

```sh
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_CXX_CLANG_TIDY=clang-tidy
```

### Exceptions to clang-tidy

It is possible to suppress undesired `clang-tidy` checks by using **NOLINT** or **NOLINTNEXTLINE** comments. Please specify the check names explicitly in parentheses following the comments:

```cpp
const IKCallbackFn solution_callback = nullptr;  // NOLINT(modernize-use-nullptr)

// NOLINTNEXTLINE(performance-unnecessary-copy-initialization)
moveit::core::RobotState robot_state(default_state);
```

Note that the `modernize-loop-convert` check may convert `for (...; ...; ...)` loops to `for (auto & ... : ...)`.
However, `auto` is not always readable.
Please explicitly specify the variable type if it doesn't become clear immediately from the context:

```cpp
for (const int& item : container)
  std::cout << item;
```
