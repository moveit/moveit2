# Handling Pull Requests

MoveIt is a huge project with multiple maintainers and many contributing users.
Thus, sometimes it becomes quite hard to keep track of all open requests and their current state.
To ease the process of getting your contribution merged into the project, the following provides a guideline for contributors.

## Contributor/User Side

Your pull requests should target the `main` branch of `moveit2` for development (bug fixes are backported to active [supported ROS 2 distributions](https://docs.ros.org/en/rolling/Releases.html) such as `humble` and `jazzy` after merge; see [README.md](../README.md) and [DISTRO_COMPAT_POLICY.md](DISTRO_COMPAT_POLICY.md)).
The most important point about your request is that you verified it is working. Obviously, the best way to do that is with the setup/distribution you use.

### Keep Requests Clean and Independent

Different commits in a request should correspond to logical units that build up on each other. Feel free to rebase and force-push your feature branch to address feedback.
If your request consists of multiple commits with titles like "cleanup braces" or "address xyz's feedback", the maintainer who merges the request will squash-merge and your changes will end up as a single commit in the project.

Logically independent changes should be separated into multiple pull requests. E.g. don't create a pull request that changes plan execution and planning scene updates at the same time if there is no direct connection between the two changesets. If there *is* a connection that is not immediately obvious, please explain it in your request. "I had to change it to get my setup to work" is no connection. You might experience separate independent issues.
This makes it much more likely to get your changes merged soon, because if maintainers are unsure about one change, they can still merge the other one after review.

### Addressing Automated Review Comments

Contributors who open pull requests are expected to review automated/AI review comments (such as CodeRabbit findings) and ensure **no unresolved review comments remain** before expecting a maintainer merge. For each finding, either apply the suggested change or reply in the review thread explaining why the comment is declined, and mark the thread as resolved once addressed (do not post `@coderabbitai resolve`, as that closes every thread regardless of whether each finding was addressed).

The repository's [`.coderabbit.yaml`](../.coderabbit.yaml) configures CodeRabbit to request changes for blocking findings and automatically approve on GitHub once all required review threads are resolved and the latest commit has been reviewed (note that if auto-review pauses after repeated commits, comment `@coderabbitai review` to trigger a review).

### Maintainer Edits to PR Branches

Keep GitHub's "Allow edits by maintainers" setting enabled on your pull request.

Reviewers with write access (maintainers) will leave review feedback when a change in approach is needed, but may push directly to the PR branch—particularly when:

- The PR author is unresponsive.
- Tests are missing or need expanding. Given limited maintenance team bandwidth and how effective AI agents have become at writing tests, MoveIt maintainers are open to relying on AI agents to help add missing tests.
- Merge conflicts need to be resolved.
- Minor nits or automated review (e.g., CodeRabbit) comments need to be addressed.

Unit tests added by a reviewing maintainer do not necessarily require an additional round of review before merging.

### Ping

If you feel everyone forgot about your request, add a short note saying "ping" or "Could someone please review/merge this?" to the request. It might be that the item dropped off everyone's TODO list for no reason.

### Reviewing and Approving Requests

All feedback on existing pull requests is welcome and appreciated. If you are familiar with the code someone requests to change, please step up and review their requests. The maintainer's time is often quite limited. This usually boils down to answering the following questions and providing feedback in the request:

- Does the patch do what the author claims it does?
- Is it general enough to work with everyone's use case and not only the requester's setup?
- Does it address all edge cases you are aware of?
- If a new interface is introduced: Is this interface general enough for likely future modifications? Otherwise we might have to break API later on if we wish to add more useful features to the same module.
- If the request targets a stable release: Is the change [ABI compatible](https://en.wikipedia.org/wiki/Application_binary_interface) or is there a good reason (e.g. safety) to break it?
- Does the patch respect the [MoveIt Code Style](code.md)?

If (and only if) you answer all these questions with "yes", use GitHub's [pull request review](https://docs.github.com/en/pull-requests/collaborating-with-pull-requests/reviewing-changes-in-pull-requests/about-pull-request-reviews) feature to approve the PR. This entails pressing the "Review changes" button, giving a review summary, and choosing "Approve" if it is ready to be merged in. If you are unsure about some part of the request, feel free to add a note and ask the author for details and explanations of individual changes.

### Bug-Fix Backport PRs

Clean bug-fix backport pull requests targeting stable release branches do not require a new human review when CI passes and CodeRabbit approves (assuming no merge conflicts and no API/ABI breakage).
