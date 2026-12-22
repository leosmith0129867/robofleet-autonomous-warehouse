![RoboFleet](assets/banner.svg)

# RoboFleet — Autonomous Warehouse Robot Fleet

[![Python](https://img.shields.io/badge/Python-3.10%2B-blue)](https://www.python.org/)
[![Dependencies](https://img.shields.io/badge/dependencies-zero-brightgreen)](#)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A multi-robot warehouse automation system built from scratch — the same core
algorithms that power Amazon-style fulfillment robots, implemented with
**zero external dependencies** in pure Python, plus a live interactive
browser simulator.

## Live simulator

Open `index.html` in any browser — no build step, no server needed.

- Click any free cell to dispatch a delivery task
- Drop obstacles into a robot's path and watch it **replan in real time**
- Live dashboard: tasks completed, queue, distance, replans, fleet battery

## Features

| System | Implementation |
|---|---|
| Path planning | A\* search with Manhattan heuristic over the warehouse grid |
| Motion control | PID controller smoothing robot velocity / battery use |
| Task allocation | Battery-aware nearest-robot dispatch |
| Dynamic obstacles | Route invalidation detection + automatic replanning |
| Collision avoidance | Cell reservation — robots wait instead of colliding |
| Fleet telemetry | Per-robot position, battery, distance travelled |

## Architecture

```mermaid
flowchart LR
    T[Delivery tasks] --> FM[Fleet Manager]
    FM -->|battery-aware dispatch| R1[Robot 1]
    FM -->|battery-aware dispatch| R2[Robot 2]
    FM -->|battery-aware dispatch| R3[Robot 3]
    R1 --> A[A* Planner]
    R2 --> A
    R3 --> A
    A --> G[(Warehouse grid + obstacles)]
    R1 --> P[PID Controller]
```

## Quick start

```bash
git clone https://github.com/leosmith0129867/robofleet-autonomous-warehouse.git
cd robofleet-autonomous-warehouse
python robot_fleet.py          # run the fleet demo simulation
python -m unittest discover tests -v
```

## Use it as a library

```python
from robot_fleet import FleetManager, warehouse_obstacles

fleet = FleetManager(obstacles=warehouse_obstacles())
fleet.add_robot((1, 1))
fleet.add_robot((22, 14))
fleet.add_task(pickup=(3, 3), dropoff=(21, 12))
fleet.add_obstacle((12, 7))        # a crate falls in the aisle mid-shift
print(fleet.run_until_done())      # robots replan and still deliver
```

## Project structure

```
robofleet-autonomous-warehouse/
├── robot_fleet.py        # A*, PID, fleet manager, task scheduler
├── index.html            # interactive browser simulator
├── tests/                # unit tests for planner, PID, fleet behaviour
└── assets/banner.svg
```

## Roadmap

- [ ] ROS 2 node wrapper for real robot hardware
- [ ] SLAM-style occupancy mapping from simulated lidar
- [ ] Charging-dock scheduling when battery runs low
- [ ] WebSocket telemetry streaming to a React dashboard

## License

MIT — see [LICENSE](LICENSE).
