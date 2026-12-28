---
name: pr-description
description: Create a GitHub PR, or write / update its description, by filling the team's PR template from the current branch's changes. Use when the user asks to create or open a PR, or to write or update a PR description ("створи PR", "напиши опис PR", "онови опис PR").
---

# PR description

Needs the GitHub CLI (`gh`), logged in with `gh auth login`. If it is missing, tell the user; don't invent a template.

## 1. Template

Read it every time, it may change. GitHub finds it itself, also when it lives in the organization's `.github` repo:

```bash
gh api graphql -F owner=':owner' -F name=':repo' -f query='
  query($owner:String!,$name:String!){
    repository(owner:$owner,name:$name){ pullRequestTemplates{ body } }
  }' --jq '.data.repository.pullRequestTemplates[0].body'
```

Keep the template's headings, order and `<!-- -->` comments. Don't add sections.

## 2. What changed

- Base is `develop`, unless the user or the existing PR says otherwise.
- `git fetch origin`, `git log --oneline origin/<base>..HEAD`, `git diff origin/<base>...HEAD --stat`, then read the diff.
- Uncommitted changes don't count: tell the user about them.
- Existing PR: `gh pr view --json number,title,body,baseRefName`. Keep what was written by hand (screenshots, links).

## 3. Fill it

- English, short bullet points, no prose. Files, packages and commands in backticks.
- Description: 1-3 bullets, what and why.
- Task: first bullet of Description, `- Task: [OP#138](https://indomitus-ucu.space/work_packages/138)`.
  - Take the OpenProject number from the user, the commits (`OP#138`) or the branch name. If there is none, ask; never guess. No task: leave the bullet out.
  - Always write `OP#138`, not `#138`: GitHub turns `#138` into a link to its own issue or PR.
- Type of Change: tick only what applies. Removed launch arguments or renamed topics, nodes, controllers = breaking change.
- Changes Made: grouped by package or area.
- Testing: tick only what was really done in this conversation or confirmed by the user. Never guess.
- How to Test: 1-3 steps with the main commands.
- Additional Notes: what users must do after a breaking change, what was not tested, known open issues. Drop the section if empty.

## 4. Output

- Write the filled template to a temporary file outside the repo.
- Create the PR only if the user asked for a PR: `gh pr create --base <base> --title "..." --body-file <file>`. If the branch is not pushed, ask before pushing.
- Update an existing description only if the user asked for it: `gh pr edit <number> --body-file <file>`.
- Otherwise print the markdown in the reply.
