# m-explore-ros2 (vendored)

`explore` (package `explore_lite`) and `explore_lite_msgs` are copied from
[robo-friends/m-explore-ros2](https://github.com/robo-friends/m-explore-ros2),
commit `326cf8a` (2026-06-01), BSD licence (see `LICENSE`). `map_merge` and the docs
folder are not included.

Upstream builds on ROS 2 Humble and Jazzy (its CI). The copy is kept in this repository
so that a single `git pull` + `colcon build` gets everything.

## Changes (search the code for `LEO PATCH`)

| File | Change | Why |
| --- | --- | --- |
| `explore/src/explore.cpp`, `explore/include/explore/explore.h` | New parameter `face_frontier` (default `false` = upstream behaviour). When `true`, the goal orientation points from the robot towards the frontier instead of yaw 0. | Our camera looks forward only; arriving with yaw 0 would make it look in a fixed direction. |
| `explore/src/frontier_search.cpp` | Bug fix: the frontier's first cell is now counted in its centroid, `min_distance` and points. Upstream divides a sum without that cell by a size that includes it, so every centroid is pulled towards the map origin by size/(size+1), e.g. about 0.4 m for a 15-cell frontier 6 m from the start. | Goals were placed off the frontier, sometimes inside walls. |
| `explore/src/explore.cpp` (`visualizeFrontiers`, `stop`) | RViz markers: each frontier gets a rank number (`#1 GOAL` = where explore_lite is driving, then `#2`, `#3`… with the cost), equal-size spheres (goal green, others grey, blacklisted red with `X`); all markers are cleared at every update and when exploration pauses or finishes. | Upstream sized spheres by \|min_cost·0.4/cost\|, which is not monotonic when costs change sign (a low-priority frontier with cost near 0 got the biggest sphere), and stale frontiers stayed on screen while paused. |
| `explore/CMakeLists.txt` | Unit tests only built with `-DEXPLORE_LITE_TESTS=ON`. | They need ament_lint / gtest packages that lab PCs often lack. |

Everything else (wavefront frontier search, cost = potential_scale × distance −
gain_scale × size, blacklist, progress timeout, `explore/resume` pause/resume) is upstream
code, unchanged.

## Updating

Copy the two folders from a newer upstream commit, then re-apply the `LEO PATCH`
changes above and update the commit hash here.
