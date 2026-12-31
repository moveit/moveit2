# Release Process

While the latest code is always available in source format, we also make releases available in binary formats. Releases are made on a periodic basis into all of the currently supported [ROS 2 distributions](https://docs.ros.org/en/rolling/Releases.html). The decision to make a new release is usually made during the monthly maintainer meeting.

New features and API or ABI breaking changes can be merged at any time into the `main` branch. For this reason, stable ROS 2 releases have a branch named after the ROS 2 distribution, for instance `humble` and `jazzy`. These release-specific branches aim to maintain API and ABI compatibility for the life of the ROS 2 distribution.

Since it usually takes some time for users to migrate to a new ROS 2 distribution, these release-specific branches are usually forked from `main` just before the first breaking API or ABI change lands after a release (see [DISTRO_COMPAT_POLICY.md](DISTRO_COMPAT_POLICY.md)).

## Permissions

The maintainer handling the release must have write access to both the devel repo ([github.com/moveit/moveit2](https://github.com/moveit/moveit2)) as well as the release repo ([github.com/ros2-gbp/moveit2-release](https://github.com/ros2-gbp/moveit2-release)).

## Steps

1. Create an issue to track the status of the upcoming release. This issue should include a list of the changes since the last release:
   - To list the commits included since the previous release tag on the target branch (e.g., `humble`, `jazzy`, or `main`), run `git log --oneline <previous-release-tag>..<release-branch>`.
   - Separately, when preparing a release from a stable release branch (e.g., `humble`, `jazzy`), run `git cherry -v <release-branch> main | grep '^+'` (or compare against `reviewed-for-backport` if used) to list candidate commits on `main` not yet in `<release-branch>`. Because this output also includes `main`-only features and API/ABI-breaking changes, review the list and select only applicable, API/ABI-compatible bug fixes for `<release-branch>` (see [DISTRO_COMPAT_POLICY.md](DISTRO_COMPAT_POLICY.md)). Backports should be pull requests and reviewed separately (or via Mergify labels on `main`).

2. Run ROS buildfarm prerelease tests for the target release branch and ROS distribution:

   ```sh
   git checkout <release-branch>           # e.g. main, jazzy, or humble
   ros2 run industrial_ci run_ci . ROS_DISTRO=<ros_distro> PRERELEASE=true
   ```

   You can also follow [`ros_buildfarm`'s prerelease test instructions](https://github.com/ros-infrastructure/ros_buildfarm/blob/master/doc/jobs/prerelease_jobs.rst) to run buildfarm prerelease jobs locally. (Note that [`.github/workflows/prerelease.yaml`](../.github/workflows/prerelease.yaml) only tests `rolling`, so it does not validate `humble`, `jazzy`, or `lyrical` releases.)

3. Update changelogs (from the root of your `moveit2` checkout). Take advantage of `catkin_generate_changelog` to populate new logs, then edit them as needed to clean up and organize entries by type of change (e.g. bugfix, feature, maintenance, documentation) and commit them before preparing the release (so `catkin_prepare_release` does not abort on uncommitted changes). Have a look at previous `CHANGELOG.rst` files to match the formatting:

   ```sh
   git checkout <release-branch>           # e.g. main, jazzy, or humble
   git log                                 # Make sure HEAD is what you want to release.
   catkin_generate_changelog
   # Review and edit CHANGELOG.rst files as needed
   git add $(find . -iname CHANGELOG.rst)
   git commit -m "Update changelogs"
   ```

4. Determine the next version number (see the versioning policy below and [DISTRO_COMPAT_POLICY.md](DISTRO_COMPAT_POLICY.md)) and run `catkin_prepare_release`, which updates `package.xml` and `CHANGELOG.rst` versions, creates a tag, and pushes to the remote repo (check [github.com/moveit/moveit2/releases](https://github.com/moveit/moveit2/releases)):

   ```sh
   catkin_prepare_release --version x.x.x    # Replace x.x.x with the correct version number
   ```

   Remember that the first release from `main` after forking a new distro branch must bump the minor version (`catkin_prepare_release --bump minor`).

5. Run `bloom-release`. Open a pull request against [ros/rosdistro](https://github.com/ros/rosdistro) as `bloom-release` suggests at the end of its run:

   ```sh
   bloom-release --rosdistro <ros_distro> moveit2
   ```

6. Post release notes on [Discourse MoveIt category](https://discourse.openrobotics.org/tag/moveit).

### Release Versioning Policy

- **Major version number**: MoveIt 2 uses major version `2.x.x`.
- **Minor version number**: differentiates different ROS 2 distributions:
  - Humble `2.5.x` (`humble`)
  - Jazzy `2.12.x` (`jazzy`)
  - Kilted `2.14.x` (`kilted`, EOL)
  - Lyrical `2.15.x` (released from `main`)
- See also: [discussion for the best practice for versioning](https://discourse.ros.org/t/maintainer-best-practices-handling-changes-through-ros-releases/771) on Discourse and [DISTRO_COMPAT_POLICY.md](DISTRO_COMPAT_POLICY.md).

### Release Issue Template

```markdown
# MoveIt 2 <ROS_VERSION_NAME> Release (<VERSION>)

[_Release documentation_](https://github.com/moveit/moveit2/blob/main/doc/release.md)

### Backports

- [ ] .
- [ ] .

### Checklist
- [ ] Merge backports
- [ ] Run ROS buildfarm prerelease test
- [ ] Update changelogs
- [ ] Bloom
- [ ] Write Discourse post
```
