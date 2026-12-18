# P8x · Extension: a patrol supervised by a behaviour tree

**Book code:** `br2_bt_patrolling` (`patrolling.xml`, `BatteryChecker`, `GetWaypoint`, `Move`,
`Recharge`, `Patrol`, `TrackObjects`) on TIAGo with Nav2.

*This was the original capstone; the capstone is now [P8 · visual servo](P8_visual_servo_capstone.md). Its nodes (`GetWaypoint`, `FollowPath`, `SkipWaypoint`, `LookAround`) live in `dashgo_nav/bt_nodes.hpp` and are reused by the capstone's search.*

**You will:** run the whole stack: a behaviour tree decides **what** to do; the path follower of
P7 with the safety layer of P5 decides **how**; the battery is a differential equation the tree
watches every tick.

## 1. Supervisory control

The tree does not compute commands. It ticks at 10 Hz and changes the **reference** of the
controllers below it: which path to follow, when to stop, when to dock. The controllers run at
their own rate (20 Hz path follower) and report through an action (`FollowPath`).

```xml
<KeepRunningUntilFailure>
  <ReactiveSequence>
    <Fallback>
      <BatteryOK min_level="25.0"/>
      <Sequence>  GetWaypoint(recharge) -> FollowPath -> Recharge  </Sequence>
    </Fallback>
    <Sequence>
      <GetWaypoint wp_id="next"/>
      <Fallback> <FollowPath/> <SkipWaypoint/> </Fallback>
      <LookAround duration="2.0"/>
    </Sequence>
  </ReactiveSequence>
</KeepRunningUntilFailure>
```

`ReactiveSequence` ticks `BatteryOK` again on **every** tick, before the running branch. When it
fails, the running `FollowPath` is **halted**: its `onHalted()` cancels the action goal, the path
follower stops, and the `Fallback` takes the robot to the dock.

## 2. The battery is an integrator

  dL/dt = −(k_move |v| + k_idle)

with k_move = 3 %/m and k_idle = 0.4 %/s: at 0.3 m/s it drains 1.3 %/s, from 100 % to the 25 %
threshold in 58 s of driving. `BatteryOK` integrates it with the measured dt between ticks (the
book's `BatteryChecker` does the same with a decay constant).

## 3. The standard

* BehaviorTree.CPP v4: node types `ConditionNode`, `SyncActionNode`, `StatefulActionNode`
  (`onStart`/`onRunning`/`onHalted`), ports (`InputPort`/`OutputPort`) and the blackboard.
* `FollowPath` is an **action client** of `nav2_msgs/action/FollowPath`, the same interface
  Nav2's BT uses with its `controller_server`. Halting must cancel the goal.
* Failure handling is part of the design: the path follower aborts with
  `FAILED_TO_MAKE_PROGRESS`, the tree skips the waypoint instead of ending the mission.
* The tree is not ticked until its dependencies exist (action server, `odom → base_link`).

## 4. Tasks

1. Write the battery model in `BatteryOK::tick()` (`dashgo_nav/include/dashgo_nav/bt_nodes.hpp`).
2. Run three minutes and watch the battery:
   ```bash
   ros2 launch dashgo_projects nav.launch.py project:=patrol world:=patrol record:=true duration:=180
   ros2 topic echo /battery_level
   ```
3. Put a post exactly on a waypoint line (edit `worlds/patrol.yaml`) and check that the mission
   survives (progress checker → `SkipWaypoint`).
4. Add the head (P1-P3) to the patrol: a `TrackBall` node in `Parallel` with `FollowPath`, as
   the book's `TrackObjects`.
5. Plot the battery level and the robot's path from the CSV.

## 5. Expected response

| 180 s patrol | Value |
|---|---|
| waypoints visited | 4–5 (two runs) |
| recharges | 1 (the running `FollowPath` halted and cancelled once) |
| minimum battery | 24.9 % (threshold 25 %) |
| distance | 29 m, no collisions, closest obstacle 0.31–0.34 m |

## 6. Questions

1. What is the difference between `Sequence` and `ReactiveSequence` here? What would go wrong
   with a plain `Sequence`?
2. Integrate the battery model for a lap of the square: how many laps between recharges?
3. Why must `onHalted()` cancel the action goal?
4. Which decisions belong in the tree and which in a controller? Give two examples of each from
   this project.
5. Draw the full graph: nodes, topics, the action, tf2 frames, and the rate of each loop.
