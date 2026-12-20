# ros2dss_planner

A multi-robot task planner and executor for ROS 2, in the spirit of PlanSys2, built on the modular Petri nets of
[ros2dss](https://github.com/chihebabid/ros2dss). Each robot is a module; the robots cooperate through synchronised
transitions (handovers, rendezvous, shared resources).

| PlanSys2 | Here |
|---|---|
| Domain and problem (PDDL) | One Petri net per robot (`.pn`, format of ros2dss), its current marking, and a goal per robot: final condition, patrol or LTL formula |
| Planner (POPF...) | `coordinator_node` with one `robot_node` per robot: search distributed over the modules |
| Executor (behaviour tree) | `coordinator_node`: partially ordered plan, replanning after a failure |
| `ActionExecutorClient` | `ros2dss_planner::ActionPerformer` |
| Terminal | `mission` |

## Build and try

```bash
colcon build --packages-up-to ros2dss_planner ros2dss_planner_nav2 && source install/setup.bash
ros2 launch ros2dss_planner planner.launch.py time_scale:=0.2 \
    system:=$(ros2 pkg prefix --share ros2dss_planner)/examples/warehouse/system.yaml
```

In another terminal:

```bash
ros2 run ros2dss_planner mission "courier: delivered" "carrier: at_base"             # plan only
ros2 run ros2dss_planner mission "courier: delivered" "carrier: at_base" --execute   # Ctrl-C cancels the mission
ros2 topic echo /courier/state ros2dss_planner_msgs/msg/RobotState
```

A goal is a condition on the final marking of a robot: places (`p` means `p >= 1`) and comparisons (`p == 2`), combined
with `!`, `&&`, `||` and parentheses. The goals of all the robots must hold together at the end; a robot without goal may
end anywhere.

### Patrols and LTL goals

They require [Spot](https://spot.lre.epita.fr), as the model checking of ros2dss; without it, only final conditions are
available. With `examples/patrol/system.yaml` (two guards sharing a narrow corridor):

```bash
ros2 run ros2dss_planner mission --patrol "guard_1: lobby, archive" --patrol "guard_2: lab, storage" --execute
ros2 run ros2dss_planner mission --patrol 'guard_1: lobby, archive' --ltl 'guard_1: G !outside_to_archive' --execute --laps 3
```

- `--patrol "robot: c1, c2"`: fulfil each condition again and again, without ever stopping.
- `--ltl "robot: formula"`: LTL formula without `X`, in the syntax of Spot (`G F a`, `[]<>a`, `F (a && F b)`, `!a U b`...).
  Its propositions are conditions on places, and transitions (true when the robot fires them). A name that is also an
  operator (`F`, `G`, `U`...) must be double-quoted.
- `--laps n`: stop after n laps of the loop; otherwise the mission runs until Ctrl-C.

The goals of all the robots are fulfilled together, and several goals can be given for a robot. A formula alone allows a
robot to stop: standing at `a` forever satisfies `G F a`. A patrol does not (`keep_moving` in `RobotGoal`).

A plan then has a loop. The robots only wait for each other in their common steps, so independent robots loop at their own
pace. After a failure, what the robots have already done counts: with `F a && F b`, a place already visited is not visited
again. The replanning count is reset once a lap has been completed.

### Assembly cell

`examples/assembly_cell/system.yaml` has five modules: a `supplier` brings parts to an `arm`, a `shipper` takes the products away,
and the arm has a station on each side (`station_a`, `station_b`), for one mobile robot at a time:

```bash
ros2 run ros2dss_planner mission --ltl "shipper: F unload" "supplier: at_store" --execute       # one product, 27 s
ros2 run ros2dss_planner mission --patrol "shipper: unload" --execute --laps 3                  # one product every 15 s
ros2 run ros2dss_planner mission --ltl "station_a: F (used_by_supplier && used_by_shipper)"     # impossible: no plan
```

The supplier prefers station B, which is closer. With `system_performer.yaml`, its way to this station can be blocked: the mission is
replanned, and the shipper, which was waiting at station A, leaves it to the supplier:

```bash
ros2 launch ros2dss_planner planner.launch.py time_scale:=0.2 \
    system:=$(ros2 pkg prefix --share ros2dss_planner)/examples/assembly_cell/system_performer.yaml
ros2 run ros2dss_planner example_performer --ros-args -r __ns:=/supplier -p "failing_transitions:=[supplier_enter_b]"
ros2 run ros2dss_planner mission --ltl "shipper: F unload" "supplier: at_store" --execute
```

### Replanning

To see a replanning, launch `system_performer.yaml` instead and make the handover at point A fail (point B is then used):

```bash
ros2 run ros2dss_planner example_performer --ros-args -r __ns:=/carrier -p "failing_transitions:=[handover_a]"
```

Without ROS nodes (the name of a robot is the name of its file):

```bash
ros2 run ros2dss_planner dss_plan carrier.pn courier.pn inspector.pn --goal "courier: delivered"
```

## Describing a system

`system.yaml` gives, for each robot, its model and the `duration` and `action` of its transitions; see
`examples/warehouse`. A transition without `action` is simulated. Transitions of the `Sync` section are fused by name: all
the robots declaring one perform it together. A resource or a set of tasks can be modelled by an additional module, whose
`robot_node` simulates its transitions. The `Total` and `Module` headers are accepted but not used.

To drive a real robot, derive from `ActionPerformer`, implement `perform()` (send a Nav2 goal, move a gripper...) and poll
`context.cancelled()`; `src/example_performer.cpp` is a starting point. Run it in the namespace of the robot.

## How it works

1. **Search.** A local state of a robot is an SCC of markings linked by its local transitions, as in the names of the
   metastates of ros2dss. Each `robot_node` expands its local states on demand: is its goal reachable locally, and which
   synchronisations can it offer? The coordinator explores the products of local states breadth-first, on the fly, and
   stops at the first one where every robot can reach its goal. Each local state is requested once, however many products
   contain it. The coordinator never sees the nets.
   With LTL goals, a robot combines its net with the Büchi automaton of its own formula, and also says which
   synchronisations let it progress towards its goal. The coordinator then also looks for a loop of products in which every
   robot progresses, or takes no part while it can fulfil its goal alone. It never sees the formulas either.
2. **Local plans.** The order of the synchronisations being fixed, each robot computes on its own its shortest local plan
   (Dijkstra on the durations). The local plans are merged into a partially ordered plan.
3. **Durations.** From this first plan, the coordinator minimises the period of the loop, then the duration. The robots
   give the shortest times between their synchronisations (from exact markings, no longer from SCCs):
   - the duration is minimised by an A* search on the times at which the robots become available. A robot never has an
     interest in being late, so the search is exact if it ends in time;
   - the period is the one of the shortest lap found from every configuration reached, refined with the steady state of the
     robots, since laps may overlap. It is compared with a lower bound: how fast each robot would loop if the others were
     always ready. The period is proven minimal only when it equals this bound.

   The best plan found within `optimization_time` is kept; `mission` and `dss_plan` tell when it is proven minimal.
4. **Execution.** A step starts when its predecessors are completed, and changes the markings once all its robots have
   performed it. After a failure, the running steps are finished, then the mission is replanned from the current markings
   without the failed transition (or with it, if there is no other way), at most `max_replans` times.

`core/dss` (markings, local graphs, SCCs) is copied from ros2dss. The rest is new: the metastates, the synchronisation
arcs and the reduction of ros2dss are not needed to find a plan.

Parameters of the coordinator (section `coordinator` of the system file): `optimization_time` (5 s; 0 gives the plan with
the fewest synchronisations. The robots wait meanwhile), `replan_optimization_time` (1 s: the same when replanning during a mission), `planning_timeout` (60 s), `service_timeout`
(10 s), `max_states` (1000000), `max_replans` (3); a step fails after `step_timeout_margin + step_timeout_factor *
duration` (30 s and 10).
With `use_sim_time`, the timeouts of the steps and of the recoveries follow the simulator: they stop when it is paused.

## Moving with Nav2

The package `ros2dss_planner_nav2` performs transitions with the action `NavigateToPose`. It is only built if `nav2_msgs` is
installed (`sudo apt install ros-jazzy-nav2-msgs`, then build again with `--cmake-force-configure`). In the system file, give
the poses of the robot and the one each transition leads to (see `examples/warehouse/system_nav2.yaml`):

```yaml
robots:
  carrier:
    model: carrier.pn
    navigation:
      frame_id: map                  # optional, as base_frame (base_link), behavior_tree, nav2_action (navigate_to_pose)
      poses: {base: [0.0, 0.0, 0.0], shelf: [3.0, 0.0, 0.0]}   # x, y, yaw
      transitions: {go_shelf: shelf, return: base}
    transitions:
      go_shelf: {duration: 6}        # for the planner, until the first move (see below)
```

The launch file starts one `nav2_performer` per such robot, in its namespace. The Nav2 of each robot must already run in the
same namespace (`/carrier/navigate_to_pose`), the robot being localised where its marking tells. Use `use_sim_time:=true` with a
simulator. To try a mission without Nav2, `fake_navigation:=true` replaces it by straight moves.

**Durations.** Each `robot_node` measures the transitions performed by an action server, Nav2 or not, and gives the mean to the
next plans, the last measures weighing more (`learn_durations: false` keeps the declared durations). The measures are logged, and
lost when the node stops: copy them to the system file.

**Interrupted moves.** After a failure or a cancellation, a robot is somewhere between two places, but its marking has not
changed. Before anything else, it is sent back to where it was (known from TF, on `tf` in the namespace of the robot), unless
the new plan begins with the same move or it has not moved. This is also done for a robot the mission does not need, which may
be in the way; the mission goes on if it fails. If a robot that is needed cannot go
back within `recovery_timeout` (120 s, coordinator), the mission fails: check the robot, then call its service `set_marking`.
Other performers can do the same by overriding `recover()` of `ActionPerformer`; by default, an interrupted transition is
assumed to have no effect.

The planner does not prevent collisions between robots: it is up to Nav2, or to the model (a shared corridor, for instance).

### Demo in Gazebo

The package `ros2dss_planner_gazebo` runs the warehouse example with two simulated robots (wheels, lidar), each with its own
localisation (AMCL) and Nav2. It needs Gazebo and Nav2:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2
colcon build --packages-up-to ros2dss_planner_gazebo --cmake-force-configure && source install/setup.bash
ros2 launch ros2dss_planner_gazebo warehouse.launch.py              # headless:=true: without the window of Gazebo
```

Wait for "Managed nodes are active" (twice, once per robot), then in another terminal:

```bash
ros2 run ros2dss_planner mission "courier: delivered" "carrier: at_base" --execute
```
  
To see a replanning, put a crate that is not on the map at point A of the carrier, then ask for a second delivery. Nav2 tries for
about 40 s before it gives up; the handover is then made at point B:

```bash
ros2 run ros_gz_sim create -world warehouse -name crate -x 3 -y 2 -z 0.4 \
    -file $(ros2 pkg prefix --share ros2dss_planner_gazebo)/models/crate.sdf
ros2 run ros2dss_planner mission "courier: delivered >= 2" "carrier: at_base" --execute
```

The assembly cell (5 modules) has its own world. The boxes and the arm only illustrate the markings; the robots are moved by Nav2:

```bash
ros2 launch ros2dss_planner_gazebo assembly_cell.launch.py          # headless:=true: without the window of Gazebo
ros2 run ros2dss_planner_gui planner_gui $(ros2 pkg prefix --share ros2dss_planner)/examples/assembly_cell/system_nav2.yaml
```

In the interface, choose *File > Missions > one_product*, then *Execute*. To see a replanning, block station A with a crate and execute
the mission again: the shipper gives up after about 25 s, and takes the product at station B.

```bash
ros2 run ros_gz_sim create -world assembly_cell -name crate -x -0.8 -y 0 -z 0.4 \
    -file $(ros2 pkg prefix --share ros2dss_planner_gazebo)/models/crate.sdf
```

`config/nav2.yaml` is a small Nav2 configuration made for these robots: it is not meant for a real one.

## Graphical interface

![Schedule, nets and fleet during a recovery](ros2dss_planner_gui/doc/gui.png)

```bash
sudo apt install qt6-base-dev qt6-svg-dev libyaml-cpp-dev
colcon build --packages-up-to ros2dss_planner_gui --cmake-force-configure && source install/setup.bash
ros2 run ros2dss_planner_gui planner_gui system.yaml              # the file given to planner.launch.py
ros2 run ros2dss_planner_gui planner_gui system.yaml --offline    # sandbox, without any node
```

Without a file, the last one is opened. `--mission file.yaml` loads a mission saved from the File menu. The folder `missions` next to
a system file is proposed in *File > Missions*: each example has several ones, some of them impossible on purpose.

- **Mission.** Goals are checked while they are typed, and the names of places and transitions are completed (Ctrl+Space: all).
  *Plan* only computes a plan; *Execute* moves the robots.
- **Schedule.** One lane per robot; a coloured bridge links the lanes of a synchronisation, and the loop is shaded. Hover a step to
  see its predecessors, click it to find it in the nets. After a replanning, the previous plan is kept in a tab. Ctrl+wheel zooms,
  Ctrl+E exports (SVG, PDF). The starts are the planned ones; the colours and the filling show the real execution.
- **Nets.** Solid green: can be fired; dashed: waits for another robot; pulsing blue: being performed. Nodes can be moved, and their
  places are remembered. When nothing is executed, right-click a place to correct its tokens, and click a transition to perform
  it (after a confirmation: **the robot moves**) or right-click it to recover from it.
- **Fleet and events.** Nodes and action servers, markings, positions from `/<robot>/tf` and Nav2 targets, learned durations.

The interface only listens to the topics of the nodes: it also shows the missions started by `mission`, and can cancel them.
When it is closed during a mission, it asks whether to cancel it. "Proven minimal" is only known for a plan that has been
previewed with *Plan*, or in the sandbox.

**Sandbox.** The same planner runs in the window, and the execution is simulated: pause, advance step by step, right-click a step
to make it fail and see the replanning, click transitions to play with a net, and F5 to reload the models after editing them.

## Limits

- The durations are minimised for the `duration` given to each transition (1 s by default): they must be realistic, also for
  the transitions performed by an action server. Delays during the execution are not anticipated.
- The **makespan is minimal** when the optimisation ends in time. The **period** is the best one found: it may not be proven
  minimal, in particular when robots compete for a shared resource.
- With a loop, the period comes first, then the time needed to reach the loop.
- A robot performs one transition at a time.
- The nets must be bounded, with at most 255 tokens per place.
- It is a task planner: it does not plan paths nor avoid collisions. If every cell of a grid is a shared resource, almost
  every move is a synchronisation and the search loses its advantage.
- A formula is about one robot. "Never both robots in the zone" is expressed by a shared module, as the corridor of the
  example, or by a formula on such a module.
- With `--laps`, a formula is only fulfilled as far as a finite execution can: it stops after n laps of an infinite plan.
- At most 64 robots with LTL goals; an LTL formula may have 64 propositions and an automaton of 254 states.
- A transition that succeeds is assumed to have the effect given by the net. If the real state differs, correct the marking with the
  service `/<robot>/set_marking`.
- A failed step is assumed to leave the robot in the marking it had before.
- If a robot stops answering during a step, the mission is aborted (no replanning), since its state is unknown.
- One mission at a time; the coordinator is a single point of failure.

## License

GPL-3.0, as ros2dss.
