# Polygon Coverage Planning for ROS 2 Humble

A practical ROS 2 Humble application for generating complete coverage paths inside irregular polygons with exclusion zones.

This repository is derived from [`serapann/polygon_coverage_ros2`](https://github.com/serapann/polygon_coverage_ros2), which adapts the polygon coverage-planning stack developed by ETH Zürich in [`ethz-asl/polygon_coverage_planning`](https://github.com/ethz-asl/polygon_coverage_planning).

The underlying coverage algorithms—Boustrophedon Cellular Decomposition, sweep-plan graph construction, visibility-graph routing, and Generalized Traveling Salesman Problem optimization—come from the ETH Zürich project. The repository structure and initial ROS 2 adaptation come from Serapann. My work focuses on completing, repairing, integrating, testing, and operationalizing that inherited codebase for Ubuntu 22.04 and ROS 2 Humble.

Current development branch:

```text
ros2-humble-port
```

---

# 1. What This Project Can Do

## 1.1 Simple overview

This project lets a user draw an irregular area in RViz, add internal exclusion zones, and generate a coverage route that attempts to sweep the entire valid area while avoiding those exclusions.

The complete workflow is:

```text
Draw area and exclusions in RViz
            ↓
Publish polygon-with-holes
            ↓
Send a ROS 2 coverage-planning request
            ↓
Decompose the area into sweepable cells
            ↓
Generate sweep alternatives for each cell
            ↓
Calculate obstacle-aware transitions
            ↓
Optimize the order of all coverage cells
            ↓
Return ordered waypoints
            ↓
Display the final route in RViz
```

The application can be started with one command:

```bash
ros2 launch polygon_coverage_ros2 interactive_coverage.launch.py
```

After launch, the user can:

1. select the polygon-drawing tool in RViz;
2. draw the outer mission boundary;
3. add one or more exclusion zones as polygon holes;
4. change the planning altitude;
5. press **Enter** to submit the geometry;
6. wait for the planner to generate a route;
7. inspect the resulting coverage path in RViz.

## 1.2 Supported geometry

A single planning request supports:

- one connected outer polygon;
- convex or concave boundaries;
- irregular boundaries;
- zero or more internal polygon holes;
- small, large, and very large areas;
- routes containing hundreds of waypoints.

The planner interprets the request as:

```text
free space = outer boundary - polygon holes
```

The current ROS 2 service intentionally accepts **one connected polygon-with-holes per request**.

If exclusion subtraction produces multiple disconnected free-space components, those components must be separated and planned individually by a higher-level geometry adapter. The current service does not silently choose only the largest component.

## 1.3 Interactive RViz editing

The custom RViz tool supports:

| Input | Action |
|---|---|
| Left click | Add a vertex |
| Right click | Remove a nearby vertex |
| `h` | Start/add a hole |
| `n` | Move to the next polygon |
| `v` | Move to the next vertex |
| `r` | Reset the selected polygon |
| `c` | Clear the geometry |
| Mouse wheel | Change altitude |
| Enter | Publish the completed geometry |

The tool publishes:

```text
Topic: /polygon
Type:  polygon_coverage_msgs/msg/PolygonWithHolesStamped
```

The outer boundary and all holes are published at the selected altitude.

## 1.4 Coverage-planning pipeline

The project uses the inherited ETH Zürich planning stack.

### Boustrophedon Cellular Decomposition

The polygonal free space is decomposed into cells that can each be covered using back-and-forth sweeps.

This allows the planner to handle:

- concave outer boundaries;
- internal holes;
- narrow passages;
- geometry that cannot be covered by one global sweep pattern.

### Sweep-direction evaluation

The planner evaluates candidate directions derived from polygon-edge directions.

For each candidate decomposition, the planner estimates the sweep cost of the resulting cells and chooses a favorable decomposition.

### Sweep-plan graph

Each cell can have multiple valid sweep alternatives.

The planner generates these alternatives and inserts them into a sweep-plan graph representing:

- candidate cell sweeps;
- possible entry and exit configurations;
- transitions between coverage choices.

### Visibility-graph routing

Transitions between sweep segments are calculated through the valid free space.

This prevents transitions from blindly crossing polygon holes.

### GTSP optimization

The included GkMa solver is used to solve the Generalized Traveling Salesman Problem over the sweep-plan graph.

The optimizer selects:

- one sweep alternative for each required cell;
- an ordering of all selected alternatives;
- a complete route from the requested start to the requested goal.

## 1.5 ROS 2 planning interface

The project exposes the service:

```text
/plan_coverage
```

Service type:

```text
polygon_coverage_msgs/srv/PlanCoverage
```

Service definition:

```srv
polygon_coverage_msgs/PolygonWithHolesStamped polygon
geometry_msgs/PoseStamped start_pose
geometry_msgs/PoseStamped goal_pose
float64 lateral_footprint
float64 lateral_overlap
---
bool success
string message
geometry_msgs/PoseArray waypoints
```

### Request meaning

- `polygon`: one connected planning region with zero or more holes;
- `start_pose`: desired route start;
- `goal_pose`: desired route end;
- `lateral_footprint`: width covered by one sweep pass;
- `lateral_overlap`: fractional overlap between adjacent passes.

### Response meaning

- `success`: whether planning completed successfully;
- `message`: diagnostic result;
- `waypoints`: ordered route poses.

Example successful response message:

```text
planned 309 waypoints
```

## 1.6 Published route outputs

The interactive client publishes two route representations:

```text
/coverage_waypoints
geometry_msgs/msg/PoseArray
```

and:

```text
/coverage_path
nav_msgs/msg/Path
```

`/coverage_waypoints` is suitable for downstream mission or control software.

`/coverage_path` is suitable for RViz visualization.

The most recent successful route is cached and periodically republished.

Reliable, transient-local QoS is used so late subscribers can receive the latest route.

## 1.7 Validation and failure behavior

The planner rejects malformed requests before entering the native planning pipeline.

Validation includes:

- non-empty polygon frame;
- at least three outer-boundary points;
- at least three points per hole;
- finite `x`, `y`, and `z` values;
- finite start and goal coordinates;
- compatible polygon, start, and goal frames;
- positive lateral footprint;
- overlap in the interval `[0, 1)`.

The planner also checks:

- polygon conversion success;
- planner setup success;
- planner initialization;
- route-solver success;
- non-empty waypoint output.

Failures are returned explicitly through:

```text
success = false
message = <diagnostic reason>
```

## 1.8 Runtime recovery

The interactive application includes recovery behavior for native planner failures.

The interactive client:

- allows only one active request at a time;
- assigns request IDs;
- monitors request duration;
- times out stalled requests;
- releases itself for future requests after timeout;
- rejects stale late responses;
- caches the latest valid route;
- republishes that route for RViz.

The launch file starts the planner with:

```text
respawn = true
respawn_delay = 2.0 seconds
```

If the native planner crashes, ROS 2 launch starts a new planner process automatically.

## 1.9 Single-command application

The launch application starts:

1. an identity static transform from `world` to `map`;
2. the `coverage_planner` service node;
3. the `interactive_coverage_client`;
4. RViz using the provided configuration.

Launch command:

```bash
ros2 launch polygon_coverage_ros2 interactive_coverage.launch.py
```

Available launch arguments:

```text
lateral_footprint
lateral_overlap
republish_period
use_rviz
```

Example:

```bash
ros2 launch polygon_coverage_ros2 interactive_coverage.launch.py \
  lateral_footprint:=1.0 \
  lateral_overlap:=0.10 \
  republish_period:=1.0 \
  use_rviz:=true
```

## 1.10 Current tested capability

The completed stack has been tested with:

- rectangular polygons;
- convex polygons;
- concave polygons;
- irregular polygons;
- polygons with one hole;
- polygons with several holes;
- large polygons;
- very large polygons;
- routes with hundreds of waypoints;
- sequential service requests;
- repeated identical service requests;
- exact full-precision geometry captured from RViz;
- invalid hulls;
- zero footprint;
- invalid overlap;
- deliberate planner termination and automatic respawn.

Two repeated stress tests were completed:

- 25 consecutive requests using the same large geometry;
- 25 consecutive requests using an exact full-precision RViz polygon.

## 1.11 Current scope

The current project is a functional interactive and service-based **single-component coverage planner**.

It does not yet directly process the complete five-drone geographic mission JSON format.

The planned higher-level pipeline is:

```text
mission_output.json
        ↓
mission_geometry_adapter.py
        ↓
planner_requests/drone_X_component_Y.json
        ↓
bcd_planner_client.py
        ↓
/plan_coverage
        ↓
planned_routes.json
        ↓
mission_validator.py
        ↓
mission_generator.py
        ↓
dedicated_vehicle_uploader.py
```

Future mission-specific work must:

- interpret input coordinates correctly as longitude/latitude;
- project them into EPSG:32643 metres;
- shift geometry to a numerically stable local origin;
- buffer exclusions for vehicle clearance;
- subtract predetermined and dynamic exclusions;
- preserve every disconnected `MultiPolygon` component;
- send one request per connected component;
- join route groups without crossing exclusions;
- validate the completed mission;
- generate and upload ArduPilot missions.

---

# 2. My Contributions Beyond `serapann/polygon_coverage_ros2`

## 2.1 Scope of the change

Compared with Serapann's `master` branch at base commit:

```text
c01a87484b20c08278112b94de0328e1fb613aed
```

the `ros2-humble-port` milestone changes:

```text
32 files
1,739 additions
277 deletions
```

The contribution is not a replacement for ETH Zürich's coverage algorithms.

The contribution is the transformation of Serapann's partial repository into a buildable, request-driven, interactive, tested, and recoverable ROS 2 Humble application.

## 2.2 ROS 2 Humble build-system completion

I repaired and completed the repository's ROS 2 build and package integration for:

```text
Ubuntu 22.04
ROS 2 Humble
```

### ROSIDL generation fixes

In `polygon_coverage_msgs/CMakeLists.txt`, I corrected the interface-generation target and registered the new planning service.

The interface generation now uses the package target directly:

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PolygonWithHoles.msg"
  "msg/PolygonWithHolesStamped.msg"
  "srv/PlannerService.srv"
  "srv/PolygonService.srv"
  "srv/PlanCoverage.srv"
  DEPENDENCIES geometry_msgs std_msgs trajectory_msgs
)
```

This replaced the previous incomplete target configuration.

### Message helper library

I separated the conversion helpers into a shared library:

```text
polygon_coverage_msgs_helpers
```

The library now links:

- ROS 2 message type support;
- `polygon_coverage_geometry`;
- MPFR;
- GMP.

I added:

```cmake
rosidl_get_typesupport_target(...)
```

and linked the generated C++ type-support target explicitly.

### Dependency exports

I corrected package dependency roles, including:

- `rosidl_default_generators` as a build tool;
- `rosidl_default_runtime` as a runtime dependency;
- exported runtime dependencies for downstream packages.

### Planner executable linking

I added explicit planner links for:

```text
mpfr
gmp
```

and declared the required `ament_target_dependencies` for:

- `rclcpp`;
- `geometry_msgs`;
- `polygon_coverage_msgs`;
- `polygon_coverage_geometry`;
- `polygon_coverage_planners`.

### Runtime asset installation

I added installation rules for:

- the Python interactive client;
- launch files;
- RViz configuration.

This allows the installed workspace to run the application through standard ROS 2 package discovery.

### Colcon package filtering

I added intentional `COLCON_IGNORE` files to:

```text
CGAL-5.0.2/
polygon_coverage_benchmark/
test1/
```

This prevents Colcon from incorrectly treating vendored or currently unsupported directories as active ROS 2 packages.

### Repository hygiene

I added `.gitignore` rules for:

- `build/`;
- `install/`;
- `log/`;
- Python caches;
- test caches;
- temporary backup files;
- editor state.

I also added `UPSTREAM_VERSION.txt` to record:

- the upstream project;
- the exact local base commit;
- the target operating system;
- the target ROS 2 distribution.

## 2.3 New `PlanCoverage` service

I designed and added:

```text
polygon_coverage_msgs/srv/PlanCoverage.srv
```

This service did not exist in Serapann's base branch.

The service provides a single complete planning transaction:

```srv
polygon_coverage_msgs/PolygonWithHolesStamped polygon
geometry_msgs/PoseStamped start_pose
geometry_msgs/PoseStamped goal_pose
float64 lateral_footprint
float64 lateral_overlap
---
bool success
string message
geometry_msgs/PoseArray waypoints
```

### Architectural purpose

The new interface separates downstream applications from the internal C++ planner implementation.

A future program can call `/plan_coverage` without needing to:

- instantiate `PolygonStripmapPlanner`;
- configure `SweepPlanGraph::Settings`;
- manipulate CGAL polygons;
- call the GkMa solver directly;
- convert internal paths into ROS messages.

### Explicit diagnostics

The service returns both:

```text
success
message
```

This allows the caller to distinguish:

- invalid request;
- conversion failure;
- planner setup failure;
- route-solver failure;
- empty output;
- C++ exception.

## 2.4 Stateless coverage-planner server

I replaced the previous planner-node behavior with a request-driven service server in:

```text
polygon_coverage_ros2/src/coverage_planner_node.cc
```

### Per-request initialization

Every request constructs a new:

```cpp
PolygonStripmapPlanner planner(settings);
```

This prevents one request's planner state from leaking into the next request.

### Request validation

I implemented dedicated validation for polygon messages.

The server rejects:

- empty `frame_id`;
- outer hulls with fewer than three points;
- holes with fewer than three points;
- non-finite hull coordinates;
- non-finite hole coordinates;
- non-finite start or goal coordinates;
- non-positive footprint;
- overlap outside `[0, 1)`;
- inconsistent start, goal, and polygon frames.

Example checks include:

```cpp
request->lateral_footprint <= 0.0
```

and:

```cpp
request->lateral_overlap < 0.0 ||
request->lateral_overlap >= 1.0
```

### Internal planner configuration

For every valid request, the server creates:

```cpp
SweepPlanGraph::Settings settings;
```

and configures:

```cpp
settings.polygon = polygon;
settings.cost_function = computeEuclideanPathCost;
settings.sensor_model =
    std::make_shared<Line>(
        request->lateral_footprint,
        request->lateral_overlap);
settings.decomposition_type = DecompositionType::kBCD;
settings.wall_distance = 0.0;
settings.offset_polygons = false;
settings.sweep_single_direction = false;
```

`wall_distance = 0.0` and `offset_polygons = false` are deliberate.

The mission-specific geometry adapter is expected to apply clearance buffering before the geometry is sent to this service.

### Planner lifecycle checks

The service checks:

```cpp
planner.setup()
planner.isInitialized()
planner.solve(...)
```

and rejects empty route output.

### Output construction

The internal `std::vector<Point_2>` route is converted into:

```text
geometry_msgs/msg/PoseArray
```

The output:

- preserves the planning frame;
- preserves the selected altitude;
- receives the current ROS timestamp;
- assigns identity orientation to every pose.

### Exception boundary

I added both:

```cpp
catch (const std::exception& exception)
```

and:

```cpp
catch (...)
```

to return explicit planning diagnostics when exceptions remain recoverable within the process.

## 2.5 Polygon-message conversion repairs

I repaired:

```text
polygon_coverage_msgs/src/conversion.cc
```

The inherited Boolean conversion functions did not return success on all valid paths, causing undefined behavior.

### Added output checks

Conversion now rejects null output pointers.

### Deterministic container state

Before conversion, the code clears:

```text
msg->points
msg->holes
```

This prevents old geometry from remaining in reused message objects.

### Capacity reservation

Polygon output reserves storage according to the internal polygon size before appending points.

### Checked conversion flow

`convertPolygonWithHolesToMsg` now verifies outer-boundary conversion and every hole conversion.

A failure in any component propagates to the caller instead of being ignored.

### Explicit successful returns

Both polygon conversion functions now return `true` after successful completion.

This eliminated a real segmentation fault encountered when the RViz tool published a polygon.

## 2.6 XML-RPC conversion repair

I corrected a missing success return in:

```text
polygon_coverage_msgs/src/msg_from_xml_rpc.cc
```

This removed another undefined-return path from the inherited ROS parameter conversion code.

## 2.7 CGAL offset API compatibility

I updated:

```text
polygon_coverage_geometry/src/offset.cc
```

### Removed duplicate offset execution

The inherited source performed an unused call to:

```cpp
CGAL::create_interior_skeleton_and_offset_polygons_with_holes_2(...)
```

before repeating the calculation.

I removed that redundant call.

### Explicit kernel argument

I updated offset generation to use the compatible templated form:

```cpp
CGAL::create_interior_skeleton_and_offset_polygons_with_holes_2(
    offset,
    polygon,
    K());
```

This change was applied to:

- the maximum-offset attempt;
- the binary-search offset attempts.

## 2.8 GkMa and Mono solver integration

I substantially reworked the GkMa solver integration across:

```text
polygon_coverage_solvers/CMakeLists.txt
polygon_coverage_solvers/package.xml
polygon_coverage_solvers/patches/MakefileCpp
polygon_coverage_solvers/patches/MakefileCs
polygon_coverage_solvers/patches/linux_compat.h
polygon_coverage_solvers/src/gk_ma.cc
```

### Build compatibility

I added or corrected:

- position-independent compilation;
- Linux-native compatibility definitions;
- native shared-library generation;
- C++ compiler flags;
- C# compiler flags;
- shared-library linkage;
- generated solver artifact installation.

### Linux compatibility layer

I added:

```text
polygon_coverage_solvers/patches/linux_compat.h
```

to bridge platform-specific assumptions in the inherited solver code.

### Mono runtime initialization

I hardened initialization of the embedded Mono runtime.

The integration now checks failures in:

- Mono domain creation;
- managed assembly loading;
- managed image access;
- class lookup;
- method lookup;
- managed object construction.

### Managed constructor invocation

I corrected the creation and invocation flow for the managed GkMa object.

This includes:

- locating the intended constructor;
- preparing native-to-managed arguments;
- invoking it through Mono;
- checking for managed exceptions.

### Jagged-array marshalling

The GkMa interface requires managed jagged arrays.

I corrected construction and population of managed array structures representing:

- problem nodes;
- groups;
- adjacency or cost data;
- solver input structures.

This required careful conversion from native C++ containers into Mono-managed arrays rather than treating nested arrays as flat memory.

### Exception and pointer safety

I added checks for:

- null managed objects;
- failed method invocation;
- managed exceptions;
- invalid result pointers;
- failed result extraction.

### Native runtime dependencies

I added the required linkage and compatibility handling for:

```text
System.Native
MPFR
GMP
```

### Verification

I confirmed that:

```text
GkMa.LoadFromTask
```

loads and runs in a clean environment.

I also confirmed the inherited planner tests for random convex and random simple polygons pass with the repaired solver integration.

## 2.9 RViz plugin loading and symbol resolution

I repaired the custom RViz plugin across:

```text
rviz_polygon_tool/CMakeLists.txt
rviz_polygon_tool/include/rviz_polygon_tool/polygon_tool.h
rviz_polygon_tool/package.xml
rviz_polygon_tool/src/polygon_tool.cc
```

### Missing projection method

The plugin referenced but did not define:

```text
PolygonTool::getPointOnPlaneFromWindowXY(...)
```

I implemented this method using:

- the RViz `RenderPanel`;
- the active view controller;
- the Ogre camera;
- viewport dimensions;
- camera-to-viewport rays;
- ray-plane intersection.

This converts mouse coordinates into a 3D point on the polygon drawing plane.

### Native symbol linkage

I added the required links for:

- `polygon_coverage_geometry`;
- MPFR;
- GMP.

This fixed unresolved symbols when RViz loaded the plugin.

### Plugin message linkage

I linked the plugin against the corrected message helper library and generated ROS 2 type support.

## 2.10 RViz polygon-publication crash repair

Pressing Enter originally caused a segmentation fault inside polygon-to-message conversion.

The root cause was the undefined Boolean-return behavior in the conversion helpers.

I repaired the conversion functions and verified successful publication of:

- a hull without holes;
- a hull with one hole;
- a hull with multiple holes.

## 2.11 Altitude-plane interaction fix

The plugin originally rendered geometry at the selected altitude but performed mouse intersection against:

```text
z = 0
```

This caused holes or later vertices to be created on a different plane from the visible polygon.

I replaced the fixed ground plane with a plane passing through:

```text
z = altitude_
```

The drawing interaction and rendered geometry now use the same altitude.

## 2.12 New interactive coverage client

I created:

```text
polygon_coverage_ros2/scripts/interactive_coverage_client.py
```

This file adds the application layer connecting RViz to the planner service.

### Configurable parameters

The node declares parameters for:

```text
polygon_topic
service_name
path_topic
waypoints_topic
lateral_footprint
lateral_overlap
request_timeout
republish_period
```

Default values include:

```text
polygon_topic      = /polygon
service_name       = /plan_coverage
path_topic         = /coverage_path
waypoints_topic    = /coverage_waypoints
lateral_footprint  = 1.0
lateral_overlap    = 0.10
request_timeout    = 15.0 seconds
republish_period   = 1.0 second
```

### QoS configuration

I created a reliable transient-local QoS profile with depth 1.

It is used for:

- polygon subscription;
- path publication;
- waypoint publication.

This lets the client recover the latest latched polygon after restart and lets late route subscribers receive the latest route.

### Client-side validation

Before making a service request, the node validates:

- outer hull length;
- hole lengths;
- non-empty frame;
- finite coordinates;
- positive footprint;
- valid overlap.

### Interactive start and goal policy

For the current demonstration workflow:

- the first hull vertex is used as start;
- the final hull vertex is used as goal.

This policy is clearly marked as interactive-demo behavior rather than production mission logic.

### Request state machine

I implemented:

```text
pending_request_id
pending_started_at
next_request_id
pending_future
```

This prevents multiple simultaneous requests from corrupting the interactive workflow.

### Timeout watchdog

A 0.25-second watchdog timer checks the active request.

If elapsed time exceeds the configured timeout, the client:

- marks the request stale;
- clears active-request state;
- logs the timeout;
- becomes available for a new polygon.

### Stale-response protection

Each asynchronous callback captures its request ID.

A response is ignored if its ID no longer matches the active request.

This prevents a late result from an old timed-out request from overwriting a newer route.

### Route conversion

Successful `PoseArray` results are converted into:

```text
nav_msgs/msg/Path
```

Each route pose receives the planner response header.

### Route caching and republishing

The node stores:

```text
last_waypoints
last_path
```

and republishes them on a timer.

This prevents RViz startup timing from permanently hiding a valid route.

## 2.13 Single-command launch application

I created:

```text
polygon_coverage_ros2/launch/interactive_coverage.launch.py
```

### Static TF

The launch file creates an identity transform:

```text
world -> map
```

using `tf2_ros/static_transform_publisher`.

### Planner process

It starts:

```text
polygon_coverage_ros2/coverage_planner
```

with:

```text
respawn = true
respawn_delay = 2.0
```

### Interactive client

It starts the Python client and passes typed launch parameters for:

- footprint;
- overlap;
- republish period.

### RViz

It starts RViz with the installed interactive configuration.

RViz startup can be disabled through:

```text
use_rviz:=false
```

## 2.14 Dedicated RViz configuration

I created:

```text
polygon_coverage_ros2/rviz/interactive_coverage.rviz
```

The configuration includes:

- the custom polygon-selection tool;
- the `/coverage_path` display;
- billboard line rendering;
- configured line width;
- reliable subscription;
- transient-local durability;
- the expected TF frame arrangement.

This makes the application reproducible without manually recreating the RViz setup.

## 2.15 Runtime resilience

I added recovery behavior at both the node and launch levels.

### Client-level recovery

The client recovers from:

- unavailable service at startup;
- invalid polygon input;
- invalid coverage parameters;
- failed service response;
- empty waypoint response;
- timeout;
- late stale response.

### Process-level recovery

The launch system automatically respawns the native planner after abnormal termination.

### Tested crash recovery

I deliberately sent `SIGSEGV` to the running planner process and verified:

1. the planner exited;
2. ROS 2 launch restarted it;
3. `/plan_coverage` returned;
4. a later polygon was planned successfully.

## 2.16 Validation and stress testing

I performed functional tests beyond a single demonstration.

### Geometry tests

Successful cases included:

- rectangle;
- convex polygon;
- concave polygon;
- irregular polygon;
- polygon with one hole;
- polygon with several holes;
- large polygon;
- very large polygon;
- hundreds of returned waypoints.

### Invalid-request tests

The service correctly rejected:

- hull with too few vertices;
- zero footprint;
- overlap equal to `1.0`.

The server remained alive after these invalid requests.

### Sequential-state tests

Multiple requests were sent sequentially to verify that fresh planner construction prevents stale-state reuse.

### Large-geometry repetition

One large geometry was submitted 25 consecutive times to the same planner process.

All 25 requests succeeded.

### Full-precision RViz replay

A polygon was captured directly from `/polygon` with full float precision and replayed 25 consecutive times.

All 25 requests succeeded.

### Known native issue

One isolated segmentation fault occurred inside the inherited BCD path during one RViz request.

The exact condition could not be reproduced afterward.

The issue is therefore documented but not claimed as solved.

Mitigations now include:

- client timeout;
- stale-request release;
- automatic planner respawn;
- fail-closed behavior expected from the future production pipeline.

## 2.17 Documentation and project continuity

I added:

```text
docs/ROS2_HUMBLE_PORT_STATUS.md
```

This document records:

- completed porting work;
- architecture;
- service contract;
- runtime tests;
- known issues;
- geometry invariants;
- component-preservation rules;
- exclusion handling;
- planned multi-drone pipeline;
- connector policy;
- exact next milestone.

This makes the repository understandable and continueable without relying on undocumented terminal history.

## 2.18 Exact files added

The milestone adds:

```text
.gitignore
CGAL-5.0.2/COLCON_IGNORE
UPSTREAM_VERSION.txt
docs/ROS2_HUMBLE_PORT_STATUS.md
polygon_coverage_benchmark/COLCON_IGNORE
polygon_coverage_msgs/srv/PlanCoverage.srv
polygon_coverage_ros2/launch/interactive_coverage.launch.py
polygon_coverage_ros2/rviz/interactive_coverage.rviz
polygon_coverage_ros2/scripts/interactive_coverage_client.py
polygon_coverage_solvers/patches/linux_compat.h
test1/COLCON_IGNORE
```

## 2.19 Major existing files modified

The milestone substantially modifies:

```text
polygon_coverage_geometry/src/offset.cc

polygon_coverage_msgs/CMakeLists.txt
polygon_coverage_msgs/package.xml
polygon_coverage_msgs/src/conversion.cc
polygon_coverage_msgs/src/msg_from_xml_rpc.cc

polygon_coverage_ros2/CMakeLists.txt
polygon_coverage_ros2/cfg/rviz/rviz.rviz
polygon_coverage_ros2/include/polygon_coverage_ros2/polygon_planner_base.h
polygon_coverage_ros2/package.xml
polygon_coverage_ros2/src/coverage_planner_node.cc
polygon_coverage_ros2/src/polygon_planner_base.cc
polygon_coverage_ros2/src/ros_interface.cc

polygon_coverage_solvers/CMakeLists.txt
polygon_coverage_solvers/package.xml
polygon_coverage_solvers/patches/MakefileCpp
polygon_coverage_solvers/patches/MakefileCs
polygon_coverage_solvers/src/gk_ma.cc

rviz_polygon_tool/CMakeLists.txt
rviz_polygon_tool/include/rviz_polygon_tool/polygon_tool.h
rviz_polygon_tool/package.xml
rviz_polygon_tool/src/polygon_tool.cc
```

## 2.20 Attribution boundary

### Inherited from ETH Zürich

The underlying algorithmic planning stack includes:

- Boustrophedon Cellular Decomposition;
- sweep-direction evaluation;
- sweep-plan graph logic;
- visibility-graph routing;
- path cost functions;
- polygon stripmap planning;
- GkMa-based GTSP formulation and solving.

### Inherited from Serapann

The base repository provided:

- an initial ROS 2-oriented repository structure;
- copied/adapted ETH packages;
- partial CMake and package manifests;
- early ROS 2 namespace conversions;
- an initial RViz tool port;
- an initial planner wrapper.

### Added or completed in this branch

My work includes:

- functional ROS 2 Humble build integration;
- repaired solver build and Mono runtime integration;
- new `PlanCoverage` service;
- stateless planner server;
- strict request validation;
- explicit diagnostics;
- conversion crash repairs;
- CGAL compatibility fixes;
- repaired RViz projection and altitude behavior;
- interactive polygon-to-route client;
- dedicated RViz setup;
- single-command launch application;
- request timeout handling;
- stale-response protection;
- transient-local route publication;
- route republishing;
- planner process respawn;
- stress testing;
- technical documentation;
- architecture for the future five-drone mission pipeline.

## 2.21 Contribution summary

The inherited repository contained useful planning code and a partial ROS 2 adaptation, but it was not yet a complete operational application on the target system.

This branch turns that base into:

```text
a buildable ROS 2 Humble workspace
+ a working GkMa solver integration
+ a stateless coverage-planning service
+ validated request handling
+ a repaired RViz polygon editor
+ an interactive polygon-to-route client
+ a one-command launch application
+ timeout and stale-response recovery
+ automatic planner respawn
+ repeatable stress-tested behavior
+ documented architecture for future multi-drone planning
```

The contribution does not claim ownership of ETH Zürich's planning algorithms. It provides the engineering work required to make those inherited algorithms accessible, testable, interactive, and recoverable as a modern ROS 2 Humble application.
