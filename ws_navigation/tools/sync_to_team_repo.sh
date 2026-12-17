#!/usr/bin/env bash
# Copy this repository into the team repository (folder ws_navigation).
#
#   tools/sync_to_team_repo.sh <team-repo clone> [branch]
#   TEAM_BASE=integration tools/sync_to_team_repo.sh <team-repo clone> [branch]
#
# TEAM_BASE is the team repository's branch to start from (default main). The folder is found
# on it: ws_navigation (integration layout), navigation_and_tasks at the root (older main) or
# ws_main/src/navigation_and_tasks (oldest layout). Set PREFIX=<path> to choose another folder.
#
# Creates <branch> (default navigation-sync-<date>) from the team repository's origin/TEAM_BASE,
# installs the navigation CI workflows (tools/team_workflows -> .github/workflows/navigation-*.yml
# with the folder filled in), replaces that folder with this repository's committed files (without
# .git, .github and build output) and commits. Nothing is pushed: check the commit, then
#   cd <team-repo> && git push -u origin <branch>
# and open a pull request. Edit the code here, not in the team copy: the copy is replaced.
set -euo pipefail

usage() { echo "usage: $0 <team-repo clone> [branch]" >&2; exit 2; }
[ $# -ge 1 ] || usage

SRC=$(cd "$(dirname "$0")/.." && pwd)
TEAM=$(cd "$1" && pwd)
BRANCH=${2:-navigation-sync-$(date +%Y%m%d-%H%M)}
TEAM_BASE=${TEAM_BASE:-main}

git -C "$TEAM" rev-parse --git-dir >/dev/null 2>&1 || { echo "$TEAM is not a git clone" >&2; exit 1; }

# Only committed and pushed code goes to the team: anything else is not reproducible.
if [ -n "$(git -C "$SRC" status --porcelain)" ]; then
  echo "This repository has uncommitted changes; commit (and push) them first:" >&2
  git -C "$SRC" status --short >&2
  exit 1
fi
git -C "$SRC" fetch -q origin
SHA=$(git -C "$SRC" rev-parse HEAD)
if [ "$SHA" != "$(git -C "$SRC" rev-parse origin/main)" ]; then
  echo "HEAD ($SHA) is not origin/main: push or pull first, so the team gets a pushed commit." >&2
  exit 1
fi
if [ -n "$(git -C "$TEAM" status --porcelain)" ]; then
  echo "The team repository clone has uncommitted changes; commit or stash them first." >&2
  exit 1
fi

git -C "$TEAM" fetch -q origin
if [ -z "${PREFIX:-}" ]; then
  for candidate in ws_navigation navigation_and_tasks ws_main/src/navigation_and_tasks; do
    if [ -n "$(git -C "$TEAM" ls-tree -d "origin/$TEAM_BASE" "$candidate")" ]; then
      PREFIX=$candidate
      break
    fi
  done
fi
if [ -z "${PREFIX:-}" ] || [ -z "$(git -C "$TEAM" ls-tree -d "origin/$TEAM_BASE" "$PREFIX")" ]; then
  echo "No navigation folder found on origin/$TEAM_BASE of $TEAM: is it the team repository (and TEAM_BASE right)?" >&2
  echo "Set PREFIX=<folder in the team repository> to choose the folder." >&2
  exit 1
fi
DEST="$TEAM/$PREFIX"
echo "Team repository: branch $TEAM_BASE, folder $PREFIX"
git -C "$TEAM" checkout -q -b "$BRANCH" "origin/$TEAM_BASE"

# Replace the team copy with exactly the files committed here (git archive: no build/,
# install/, log/ or caches), without .github. Files deleted here disappear there too.
git -C "$TEAM" rm -r -q --ignore-unmatch "$PREFIX"
mkdir -p "$DEST"
git -C "$SRC" archive --format=tar "$SHA" | tar -x -C "$DEST" --exclude='.github'

# The team repository's navigation CI (.github/workflows/navigation-*.yml at its root, since
# GitHub runs workflows only from there): tools/team_workflows with the folder filled in.
WF="$TEAM/.github/workflows"
git -C "$TEAM" rm -q --ignore-unmatch '.github/workflows/navigation-*.yml'
mkdir -p "$WF"   # after git rm, which deletes the folder once it is empty
for f in "$SRC"/tools/team_workflows/navigation-*.yml; do
  [ -e "$f" ] || continue
  git -C "$SRC" show "$SHA:tools/team_workflows/$(basename "$f")" \
    | sed "s|__NAV__|$PREFIX|g" > "$WF/$(basename "$f")"
done

git -C "$TEAM" add -A "$PREFIX" .github/workflows
if git -C "$TEAM" diff --cached --quiet; then
  echo "Nothing to sync: $PREFIX already matches $SHA."
  git -C "$TEAM" checkout -q -
  git -C "$TEAM" branch -q -D "$BRANCH"
  exit 0
fi
git -C "$TEAM" commit -q -m "Navigation: sync from Shine574269/leo-rover-navigation ${SHA:0:7}

Copy of https://github.com/Shine574269/leo-rover-navigation/commit/$SHA
made with tools/sync_to_team_repo.sh (all files except .github)."
git -C "$TEAM" --no-pager show --stat --format='%h %s' HEAD | tail -n 25
echo
echo "Committed on branch $BRANCH (not pushed). Next:"
echo "  cd $TEAM && git push -u origin $BRANCH"
echo "then open a pull request into $TEAM_BASE on GitHub."
