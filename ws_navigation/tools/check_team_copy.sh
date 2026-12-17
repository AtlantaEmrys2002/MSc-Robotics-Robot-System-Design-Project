#!/usr/bin/env bash
# Check that the team repository's copy of this repository is complete and up to date.
#
#   tools/check_team_copy.sh <team-repo clone> [--build]
#   TEAM_BASE=integration tools/check_team_copy.sh <team-repo clone>
#
# Compares origin/TEAM_BASE (default main) of the team repository with origin/main here (both
# fetched first):
#   1. where the navigation folder is (ws_navigation or navigation_and_tasks) and which commit
#      of this repository it matches
#   2. files that differ, are missing or are extra in the team copy
#   3. the navigation CI workflows (.github/workflows/navigation-*.yml) against
#      tools/team_workflows with the folder filled in
#   4. key files that must exist (test scripts, docs, launch files)
#   5. the offline tests on the team copy (Python only, about two minutes)
#   6. with --build: colcon build of the team copy in a temporary folder
# Changes nothing in either repository. Exit code 1 if something is wrong.
set -uo pipefail

[ $# -ge 1 ] || { echo "usage: $0 <team-repo clone> [--build]" >&2; exit 2; }
SRC=$(cd "$(dirname "$0")/.." && pwd)
TEAM=$(cd "$1" && pwd)
BUILD=${2:-}
TEAM_BASE=${TEAM_BASE:-main}
PROBLEMS=0
ok()   { printf '\033[32m[ OK ]\033[0m %s\n' "$*"; }
bad()  { printf '\033[31m[FAIL]\033[0m %s\n' "$*"; PROBLEMS=$((PROBLEMS + 1)); }
note() { printf '\033[33m[NOTE]\033[0m %s\n' "$*"; }

git -C "$SRC" fetch -q origin || bad "cannot fetch this repository"
git -C "$TEAM" fetch -q origin || bad "cannot fetch the team repository"
OURS=$(git -C "$SRC" rev-parse origin/main)
echo "This repository:  origin/main $(git -C "$SRC" log -1 --format='%h %s' origin/main)"
echo "Team repository:  origin/$TEAM_BASE $(git -C "$TEAM" log -1 --format='%h %s (%an, %ar)' "origin/$TEAM_BASE")"
echo

# 1. Folder and matching commit
PREFIX=""
for candidate in ws_navigation navigation_and_tasks ws_main/src/navigation_and_tasks; do
  if [ -n "$(git -C "$TEAM" ls-tree -d "origin/$TEAM_BASE" "$candidate")" ]; then PREFIX=$candidate; break; fi
done
if [ -z "$PREFIX" ]; then
  bad "no navigation folder found on the team repository's $TEAM_BASE"; exit 1
fi
ok "team copy is at $PREFIX"
[ -n "$(git -C "$TEAM" ls-tree -d "origin/$TEAM_BASE" ws_main/src/navigation_and_tasks)" ] && \
  [ "$PREFIX" != ws_main/src/navigation_and_tasks ] && \
  bad "an old copy is still at ws_main/src/navigation_and_tasks as well (two copies of the same packages)"
SYNCED=$(git -C "$TEAM" log -1 --format=%B "origin/$TEAM_BASE" -- "$PREFIX" | grep -o 'leo-rover-navigation/commit/[0-9a-f]*' | head -1 | sed 's|.*/||')
if [ -n "$SYNCED" ]; then
  echo "     last sync was from commit ${SYNCED:0:7} of this repository"
fi

# 2. File-by-file comparison (this repository without .github vs the team copy)
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
mkdir -p "$WORK/ours" "$WORK/team"
git -C "$SRC" archive origin/main | tar -x -C "$WORK/ours" --exclude='.github'
git -C "$TEAM" archive "origin/$TEAM_BASE" "$PREFIX" | tar -x -C "$WORK/team"
DIFF=$(diff -rq "$WORK/ours" "$WORK/team/$PREFIX" | sed "s|$WORK/ours|this repo|; s|$WORK/team/$PREFIX|team copy|")
if [ -z "$DIFF" ]; then
  ok "team copy is identical to this repository's main (${OURS:0:7})"
else
  bad "team copy differs from this repository's main (${OURS:0:7}); run tools/sync_to_team_repo.sh:"
  echo "$DIFF" | head -40 | sed 's/^/       /'
  [ "$(echo "$DIFF" | wc -l)" -gt 40 ] && echo "       ... ($(echo "$DIFF" | wc -l) lines)"
fi

# 3. CI workflows
for f in "$SRC"/tools/team_workflows/navigation-*.yml; do
  name=$(basename "$f")
  want=$(git -C "$SRC" show "origin/main:tools/team_workflows/$name" 2>/dev/null | sed "s|__NAV__|$PREFIX|g")
  have=$(git -C "$TEAM" show "origin/$TEAM_BASE:.github/workflows/$name" 2>/dev/null)
  if [ -z "$have" ]; then bad "workflow .github/workflows/$name missing"
  elif [ "$want" = "$have" ]; then ok "workflow $name up to date"
  else bad "workflow $name differs (edited in the team repository, or not synced)"; fi
done

# 4. Key files
for f in src/leo_nav_tests/setup.py src/leo_task_scheduler/launch/exploration_test.launch.py \
         src/leo_task_scheduler/launch/mission.launch.py src/leo_rover_navigation/launch/navigation.launch.py \
         src/leo_mission_sim/launch/sim_mission.launch.py docs/test-quickstart.md docs/test-procedure.md \
         docs/testing-and-usage.md; do
  if git -C "$TEAM" cat-file -e "origin/$TEAM_BASE:$PREFIX/$f" 2>/dev/null; then ok "$f"
  else bad "$f missing in the team copy"; fi
done

# 5. Offline tests on the team copy
echo
echo "Offline tests on the team copy (about two minutes) ..."
if (cd "$WORK/team/$PREFIX" && PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests > "$WORK/tests.log" 2>&1); then
  ok "offline tests: $(grep -E '^Ran ' "$WORK/tests.log")"
else
  bad "offline tests failed:"; tail -20 "$WORK/tests.log" | sed 's/^/       /'
fi

# 6. Optional build
if [ "$BUILD" = "--build" ]; then
  echo "colcon build of the team copy ..."
  if (cd "$WORK/team" && source /opt/ros/jazzy/setup.bash && \
      colcon build --base-paths "$PREFIX" > "$WORK/build.log" 2>&1); then
    ok "colcon build: $(grep -E 'packages finished' "$WORK/build.log")"
  else
    bad "colcon build failed:"; grep -E 'Failed|failed|Error' "$WORK/build.log" | head -15 | sed 's/^/       /'
  fi
else
  note "build not checked (add --build)"
fi

echo
if [ "$PROBLEMS" -eq 0 ]; then ok "everything checked is fine"; else bad "$PROBLEMS problem(s)"; fi
exit $(( PROBLEMS > 0 ))
