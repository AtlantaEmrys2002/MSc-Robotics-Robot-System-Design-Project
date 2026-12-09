#!/usr/bin/env bash
# Copy this repository into the team repository as ws_main/src/navigation_and_tasks.
#
#   tools/sync_to_team_repo.sh <team-repo clone> [branch]
#
# Creates <branch> (default navigation-sync-<date>) from the team repository's origin/main,
# replaces ws_main/src/navigation_and_tasks with this repository's committed files (without
# .git, .github and build output) and commits. Nothing is pushed: check the commit, then
#   cd <team-repo> && git push -u origin <branch>
# and open a pull request. Edit the code here, not in the team copy: the copy is replaced.
set -euo pipefail

usage() { echo "usage: $0 <team-repo clone> [branch]" >&2; exit 2; }
[ $# -ge 1 ] || usage

SRC=$(cd "$(dirname "$0")/.." && pwd)
TEAM=$(cd "$1" && pwd)
BRANCH=${2:-navigation-sync-$(date +%Y%m%d-%H%M)}
PREFIX=ws_main/src/navigation_and_tasks
DEST="$TEAM/$PREFIX"

git -C "$TEAM" rev-parse --git-dir >/dev/null 2>&1 || { echo "$TEAM is not a git clone" >&2; exit 1; }
[ -d "$DEST" ] || { echo "$DEST not found: is $TEAM the team repository?" >&2; exit 1; }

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
git -C "$TEAM" checkout -q -b "$BRANCH" origin/main

# Replace the team copy with exactly the files committed here (git archive: no build/,
# install/, log/ or caches), without .github. Files deleted here disappear there too.
git -C "$TEAM" rm -r -q --ignore-unmatch "$PREFIX"
mkdir -p "$DEST"
git -C "$SRC" archive --format=tar "$SHA" | tar -x -C "$DEST" --exclude='.github'

git -C "$TEAM" add -A "$PREFIX"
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
echo "then open a pull request on GitHub."
