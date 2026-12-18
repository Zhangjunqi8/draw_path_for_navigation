# draw_path

`draw_path` lets an operator hold the left mouse button and drag a reference
route directly on the floor plane in RViz 2. The route is staged, saved to
YAML only after confirmation, and can be activated for a guide-aware Nav2
global planner.

The package targets ROS 2 Jazzy and uses the Jazzy `rviz_common::Tool` and
`nav2_core::GlobalPlanner` interfaces.

The CMake build detects Nav2 automatically. Without Nav2, as in a standard
ROS 2 Windows release, it builds the drawing manager and both RViz plugins but
skips only the global-planner DLL.

## Build and start

```bash
cd <your-colcon-workspace>
colcon build --symlink-install --packages-select draw_path
source install/setup.bash
ros2 launch draw_path draw_path.launch.py
```

### Windows pixi workspace

For the Windows ROS 2 Jazzy/pixi workspace at `C:\pixi_ws`, build from a x64
Visual Studio Developer Command Prompt after activating pixi:

```bat
cd /d C:\pixi_ws
pixi run colcon build --merge-install ^
  --base-paths E:\project\draw_path ^
  --build-base build_draw_path_test ^
  --install-base install_draw_path_test ^
  --packages-select draw_path
```

Then run the local test launcher:

```bat
cd /d C:\pixi_ws
pixi run E:/project/draw_path/scripts/run_windows_pixi.bat
```

That launcher overrides RMW to `rmw_fastrtps_cpp` for local testing. This
workstation's CycloneDDS configuration is restricted to the `WLAN` interface
and did not reliably discover services between the test client and manager.
Use Fast DDS consistently for the manager and RViz when testing locally.

The manager must be launched as well as RViz. Merely starting RViz loads the
tool and panel libraries, but drawing is disabled until
`/draw_path/stage_stroke` is available.

## Draw and save

1. Set RViz **Fixed Frame** to `map`. The bundled RViz configuration already
   does this. Drawing is intentionally refused in any other fixed frame.
2. Select **Draw Reference Path** in the RViz toolbar.
3. Hold the left mouse button and drag. The orange line is the live stroke.
4. Release the mouse. The cyan line is now a staged draft.
5. Choose a valid guide ID in **Path Editor** and press **Save draft**.
6. **Load as draft** loads a saved route for inspection.
7. **Activate** publishes the route on `/draw_path/active_route`.

Releasing or activating a route never sends a navigation goal by itself.
Start navigation with `NavigateToPose`, using the endpoint of the activated
route as the goal.

Guide IDs contain 1-64 ASCII letters, digits, underscores, or hyphens. By
default the YAML file is `~/.ros/draw_path/guides.yaml`. Saving replaces an
existing route with the same ID; it does not rename or duplicate it.

The tool samples about every 0.05 m. A mouse projection jump larger than 2 m
is rejected. The manager removes samples closer than its configured
`minimum_sample_spacing`, preserves corners, and stores only `x/y` at `z=0`.

## Use the guide-aware planner

Merge [config/nav2_planner_fragment.yaml](config/nav2_planner_fragment.yaml)
into the Nav2 parameter file and make sure:

```text
BT ComputePathToPose.plugin == planner_plugins[0] == GridBased
```

The planner:

- listens to the active route with transient-local QoS;
- requires the robot to be within `maximum_start_connection`;
- removes the already completed part of the route;
- requires the navigation goal to match the route endpoint within
  `goal_tolerance`;
- retains guide vertices as corners and resamples each segment;
- assigns tangent orientations;
- checks every sampled point against the global costmap.

It does not repair a blocked route. A blocked or unknown cell, an endpoint
mismatch, or an excessive start connection causes planning to fail. This is
deliberate: a safe repair bounded by an explicit deviation policy should be a
separate feature. A normal navigation stack can use a Behavior Tree fallback
planner when this plugin fails.

`maximum_allowed_cost` defaults to 252. Nav2 defines 253 as the robot's
inscribed collision cost, 254 as lethal, and 255 as unknown, so the default
allows ordinary inflation while rejecting those blocked categories. Lower the
value to request extra clearance for a particular robot and environment.

The costmap must include an inflation layer with the robot footprint and the
desired safety margin. The planner alone does not guarantee swept-volume
safety for non-circular, non-holonomic robots.

## Route and replanning semantics

The global planner chooses the route segment nearest to the robot. A route
that loops back close to itself can make that choice ambiguous after a
replanning request. For the first version, use non-self-intersecting routes
whose distinct passes are separated farther than the route's clearance. A
proper monotonic progress hint is required before arbitrary self-crossing
routes can be supported safely.

The guide is a route intention, not a dynamic-obstacle guarantee. The local
costmap and FollowPath controller remain responsible for local avoidance and
execution. If they cannot make progress, Nav2 recovery can cancel or replan;
this planner refuses an unsafe route instead of repeatedly returning it.

## TurtleBot3 + Nav2 simulation

The companion launch file starts the stock Nav2 TurtleBot3 sandbox with the
manager and replaces only the global `GridBased` plugin with
`draw_path/GuidedGlobalPlanner`. It starts Gazebo headless by default:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch draw_path nav2_tb3_sim.launch.py \
  use_rviz:=false headless:=true
```

For simulation testing this launcher disables the stock collision monitor's
polygons and laser observation sources by default, while leaving the global
and local costmaps enabled. Velocity commands still pass through the lifecycle
node. Use `disable_collision_monitor:=false` to restore the stock collision
monitor:

```bash
ros2 launch draw_path nav2_tb3_sim.launch.py \
  use_rviz:=false headless:=true disable_collision_monitor:=false
```

For an interactive RViz session in a graphical session, use:

```bash
ros2 launch draw_path nav2_tb3_sim.launch.py \
  use_rviz:=true headless:=true
```

The tested WSL Jazzy overlay is installed persistently at
`~/draw_path_ws/install`. It can be used in place of `install/setup.bash` in
the commands above.

1. Use **Set Robot Pose** and place the initial pose at `(-2.0, -0.5, 0)`.
2. Select **Hand Drawn Path Tool** and draw a free area on the map.
3. Save and activate it in **Path Editor**.
4. Select **Nav2 Goal** and click the route's endpoint.
5. Nav2's global plan is shown as **Nav2 global plan** and FollowPath executes.

The activation rereads YAML from disk. YAML saved in one manager session can
therefore be loaded or activated after RViz and the manager are restarted.

The repository also contains an automated integration test. With the
simulation launch running in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 "$(ros2 pkg prefix draw_path)/share/draw_path/test/nav2_sim_integration.py"
```

It sets AMCL's initial pose, submits and saves a curved stroke, clears the
draft, reloads and activates the YAML, then sends `NavigateToPose`. It passes
only if Nav2 reports success, the robot travels more than 1 m, the final
position is within 0.35 m of the route endpoint, and no recovery behavior was
needed.

## Runtime interface

Services:

```text
/draw_path/stage_stroke
/draw_path/save_guide
/draw_path/load_guide
/draw_path/activate_guide
/draw_path/list_guides
/draw_path/clear_draft
```

Transient-local topics:

```text
/draw_path/draft_marker
/draw_path/active_marker
/draw_path/active_route
```

The manager has no dependency on RViz. It can be unit-tested and launched
headlessly; RViz only supplies mouse interaction.

## Drawing-only launch

When only mouse drawing and YAML persistence are under test, use:

```bash
ros2 launch draw_path draw_only.launch.py
```

This starts only the TurtleBot sandbox map server, `draw_path_manager`, and a
drawing-oriented RViz window. It does not start Gazebo, Nav2, AMCL, a
controller, a planner, collision monitoring, or any recovery behavior, so
there is no navigation component that can move the robot or reject a stroke.
