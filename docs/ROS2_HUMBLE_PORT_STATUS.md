# ROS 2 Humble Port — Current Project Status

## Repository

* Upstream-derived repository: `polygon_coverage_ros2`
* Active branch: `ros2-humble-port`
* Target platform: Ubuntu with ROS 2 Humble
* ROS 1 and ROS bridge are not used.

## Project Goal

Build a five-drone irregular-area coverage-planning pipeline using the ETH Zurich polygon coverage planner:

```text
mission_output.json
→ mission_geometry_adapter.py
→ planner_requests/drone_X_component_Y.json
→ bcd_planner_client.py
→ /plan_coverage
→ ETH BCD + sweep-plan graph + visibility graph + GkMa
→ planned_routes.json
→ mission validation and ArduPilot mission generation
```

## Completed Work

### Solver and planner backend

* Ported the solver package to the current Linux/ROS 2 environment.
* Fixed GkMa C++ and C# build compatibility.
* Added PIC and native helper compatibility.
* Fixed Mono constructor and jagged-array handling.
* Added required System.Native, MPFR and GMP linking.
* Confirmed `GkMa.LoadFromTask` works in a clean environment.
* ETH planner tests for random convex and random simple polygons pass.

### PlanCoverage service

Added:

```text
polygon_coverage_msgs/srv/PlanCoverage.srv
```

The service accepts:

* one connected polygon with holes;
* start and goal poses;
* lateral footprint;
* lateral overlap.

It returns:

* explicit success status;
* diagnostic message;
* coverage waypoints.

The service implementation is stateless and creates a fresh planner for every request.

Planner configuration currently uses:

```text
wall_distance = 0.0
offset_polygons = false
```

Clearance buffering belongs in the future mission geometry adapter.

### Runtime coverage tests

Confirmed successful planning for:

* rectangles;
* concave irregular polygons;
* polygons with holes;
* large polygons;
* very large polygons with multiple holes;
* sequential repeated requests;
* 25 repeated requests using the same large geometry;
* 25 repeated requests using an exact full-precision RViz polygon.

Invalid hulls, zero footprint and invalid overlap are rejected without terminating the server.

### RViz polygon tool

Ported and repaired `rviz_polygon_tool`.

Supported controls:

* left click: add vertex;
* right click: remove nearby vertex;
* `h`: add hole;
* `n`: next polygon;
* `v`: next vertex;
* `r`: reset selected polygon;
* `c`: clear;
* Enter: publish;
* mouse wheel: altitude.

Fixed:

* missing viewport-to-plane intersection;
* unresolved geometry, MPFR and GMP symbols;
* undefined behaviour from missing conversion returns;
* segmentation fault during polygon publication;
* hole drawing on the incorrect altitude plane.

RViz publishes:

```text
/polygon
polygon_coverage_msgs/msg/PolygonWithHolesStamped
```

### Interactive coverage application

Added:

```text
polygon_coverage_ros2/scripts/interactive_coverage_client.py
polygon_coverage_ros2/launch/interactive_coverage.launch.py
polygon_coverage_ros2/rviz/interactive_coverage.rviz
```

The single application command is:

```bash
ros2 launch polygon_coverage_ros2 interactive_coverage.launch.py
```

It starts:

1. static `world → map` transform;
2. coverage planner;
3. interactive coverage client;
4. RViz.

The client:

* converts `/polygon` messages into `PlanCoverage` requests;
* publishes `/coverage_waypoints`;
* publishes `/coverage_path`;
* republishes the latest route for RViz;
* uses transient-local route output;
* times out stalled service requests;
* ignores stale responses;
* recovers for subsequent requests.

The launch file automatically respawns `coverage_planner` after a crash.

## Known Issue

One isolated segmentation fault occurred inside BCD while processing an RViz polygon.

It was not reproducible afterward:

* the reconstructed geometry passed repeatedly;
* negative altitude was ruled out;
* very large multi-hole geometry passed;
* exact captured RViz geometry passed 25 times.

The crash is not considered solved, but the interactive application now has request timeout and planner respawn protection.

The production mission pipeline must still fail closed if planning fails.

## Binding Geometry Rules

* Input geographic coordinates must be projected into metres before planning.
* Expected source coordinates are longitude/latitude.
* Intended projected CRS is EPSG:32643.
* Planning should use a shifted local map origin for numerical stability.
* One planner request must contain exactly one connected polygon with holes.
* A partition may become a `MultiPolygon` after exclusions are subtracted.
* Every connected component must be preserved and planned.
* Never silently retain only the largest component.
* Initial planner requests should be sequential.
* Exclusions must be intersected with every partition they affect.
* Predetermined exclusions must not be subtracted twice if already reflected in partition geometry.

## Connector Rule Between Disconnected Groups

When two planned route groups must be joined:

1. try a straight connector;
2. reject it if it crosses an exclusion;
3. construct valid clockwise and anticlockwise routes around the relevant exclusion boundary;
4. choose the shorter valid route.

Do not replace this with a custom A* implementation at the current stage.

## Next Milestone

Implement:

```text
mission_geometry_adapter.py
```

Its first milestone is geometry preparation only:

```text
mission_output.json
→ schema validation
→ CRS interpretation
→ projection to EPSG:32643
→ local-coordinate shift
→ exclusion subtraction
→ clearance buffering
→ preservation of every connected component
→ planner_requests/drone_X_component_Y.json
```

Do not add route planning to the adapter’s first implementation.

## Important Files

```text
polygon_coverage_msgs/srv/PlanCoverage.srv
polygon_coverage_ros2/src/coverage_planner_node.cc
polygon_coverage_ros2/scripts/interactive_coverage_client.py
polygon_coverage_ros2/launch/interactive_coverage.launch.py
polygon_coverage_ros2/rviz/interactive_coverage.rviz
rviz_polygon_tool/src/polygon_tool.cc
polygon_coverage_solvers/src/gk_ma.cc
polygon_coverage_solvers/patches/linux_compat.h
```

## Colcon Exclusions

These files are intentional and should remain version controlled:

```text
CGAL-5.0.2/COLCON_IGNORE
polygon_coverage_benchmark/COLCON_IGNORE
test1/COLCON_IGNORE
```
