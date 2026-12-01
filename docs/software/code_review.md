# Code Review

Code is reviewed by the reviewer teams: `rover-reviewers`, `manipulator-reviewers` and `maintainers-reviewers`. Not every developer reviews.

Branch naming and the git workflow are in [CONTRIBUTING](https://github.com/UCUSpaceRobotics/.github/blob/main/.github/CONTRIBUTING.md).


## Who reviews

Owners of each folder are set in [`.github/CODEOWNERS`](../../.github/CODEOWNERS) as reviewer teams:

| Area | Folders | Reviewer team | Auto-assigned per PR |
|------|---------|---------------|----------------------|
| Rover | `src/rover/`, `scripts/navigation/` | `rover-reviewers` | 2 |
| Arm | `src/arm/`, `scripts/arm/`, `docs/arm/` | `manipulator-reviewers` | 2 |
| Shared | `src/indomitus/`, `docker/`, `.github/`, `system/`, `scripts/`, everything else | `maintainers-reviewers` | 1 |
| CI | `.github/workflows/` | `solo-devops` or `maintainers-reviewers` | 1 |

When a PR touches an area, GitHub **assigns reviewers from that area's team** (team auto-assignment, round robin: team members take turns). The author is never assigned to their own PR. Only the assigned people are notified, not the whole team.

A PR can be merged when it has:

* **at least 2 approvals**, and
* **at least 1 approval from the reviewer team of every area it touches** (any member of the team, not only the assigned one).

| PR touches | Needed |
|------------|--------|
| rover only | 2 approvals, at least 1 from `rover-reviewers` |
| rover and arm | 2 approvals: 1 from `rover-reviewers` and 1 from `manipulator-reviewers` |
| rover and shared code | 2 approvals: 1 from `rover-reviewers` and 1 from `maintainers-reviewers` |

GitHub checks this. It does not check that both approvals of a one-area PR come from the reviewer team, so by agreement both assigned reviewers review it.

* **The assigned reviewers are responsible for the review.** Each of them reviews, not only the first one to answer. Ping them in the team chat if the PR waits.
* **Nobody merges their own PR without a review**, reviewers included.
* If an assigned reviewer cannot review within 2 working days (absent, overloaded), they say so in the PR and **another member of the same reviewer team** takes over. Someone who is away for a longer time is excluded from auto-assignment in the team settings until they are back.


## Before opening a PR

* Keep it small: **up to ~400 changed lines**. Split bigger work into several PRs (e.g. interface first, then the node, then the launch files).
* Fill in the PR template: what changed, how it was tested, what can break.
* CI must pass (build and `colcon test`).
* Open a draft PR early if you want feedback on the approach.


## Reviewing

* Review within **2 working days**. If you cannot, say so in the PR (see above: another reviewer from the team takes over).
* Check: does it do what the PR says, how was it tested, what happens on failure (lost CAN message, missing topic, wrong parameter), is it readable for the next person.
* Use **Request changes** only for things that must be fixed. Mark optional remarks as `nit:`.
* The author resolves the threads and asks for a re-review after pushing fixes.


The mentor periodically reviews the overall quality of the code.


## GitHub setup

Done once by an org admin; listed here so it can be checked or restored.

* Reviewer teams are child teams: `rover-reviewers` of `rover`, `manipulator-reviewers` of `manipulator`, `maintainers-reviewers` of `maintainers`. A child team inherits the parent's repository access, so a reviewer from another team gets that team's access too.
* All three reviewer teams and `solo-devops` have **Write** access to this repository (without it GitHub ignores them in `CODEOWNERS`).
* Auto assignment (*team Settings → Code review*), routing **Round robin**, *Only notify requested team members* on: **2 reviewers** in `rover-reviewers` and `manipulator-reviewers`, **1 reviewer** in `maintainers-reviewers`.
* Ruleset `Develop`: require a pull request, **2 required approvals**, *Require review from Code Owners*, required CI status checks.
