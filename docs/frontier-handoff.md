# Tracing a frontier handoff

Early tests exposed a recurring problem. Goals near obstacles sometimes led to oscillation and repeated replanning. A useful first check is whether the robot is retrying one target or repeatedly switching targets.

## Who built each part

This was a two-person project. The repository author implemented frontier detection, connected-component clustering and goal ranking. The other contributor implemented map preprocessing for A*, candidate selection, route search and smoothing. Both worked on reactive avoidance, integration, tuning and testing.

## Follow a single goal in Gazebo

Start with the [simulation setup](setup.md#simulation). Record the selected goal, route, recovery signals and map context in a fresh directory.

```bash
ros2 bag record /frontier_goal /planned_path /replan /frontier_next \
  /map /map_updates /odom /tf /tf_static /scan /cmd_vel /rosout
```

Keep the node logs alongside the bag. Both the planner and the follower publish the same Boolean message on `/frontier_next`. The log identifies which one asked to move on.

| Observation | What to inspect |
| --- | --- |
| A new path appears without a change of goal | Check the planner trigger. A map update and an explicit `/replan` request can each cause a new path. |
| The path ends near the goal but misses its exact coordinates | Compare the selected goal with the candidate shift in the planner log. The planner searches nearby free cells. Also check for a partial route. |
| A `[FAIL]` message precedes `/frontier_next` | Inspect the planner’s failed-attempt count and whether a free start or goal cell was available. |
| A `[FRONTIER_NEXT]` message follows repeated `[REPLAN]` messages | Inspect the follower’s recovery reason and the preceding scans. The follower can abandon a target after repeated requests without progress. |

Match events by timestamp and goal coordinates. Map updates can change cluster membership and rank, so a cluster index alone cannot identify the same target across updates. Check the [frame assumptions](implementation-notes.md#coordinate-frames) before comparing odometry with map coordinates.

## Source references

- [Selector ranking and published goal](../src/frontier_explorer/frontier_explorer/frontier_explorer_node.py#L430-L550)
- [Planner failure handling](../src/astar_planner/astar_planner/frontier_astar_planner.py#L398-L416) and [candidate selection](../src/astar_planner/astar_planner/frontier_astar_planner.py#L574-L644)
- [Follower recovery signals](../src/pathfollower_new555.py#L449-L467)
- [Project report, sections 5 and 6](report/mobile-robotics-report.pdf)
