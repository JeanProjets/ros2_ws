# Implementing Scenario 4: Multi-Drone Tracking with Obstacle Avoidance

## Overview
Scenario 4 combines mobile target tracking with obstacle avoidance while implementing all 5 hackathon challenges. The system will use 4 Crazyflie drones coordinating through ROS2 topics to detect, track, jam, and neutralize a mobile enemy drone navigating around a central obstacle.

**Constraint:** All implementation must be contained within a single Python file: `crazyflie_examples/crazyflie_examples/scenario_4.py`.

## Architecture
The solution will be implemented in a single file using the following classes:

1.  **`DroneRole` (Enum)**: Defines roles (PATROL, NEUTRAL, TARGET, LEADER, FOLLOWER).
2.  **`MissionPhase` (Enum)**: Defines mission phases.
3.  **`DroneState`**: Manages individual drone state.
4.  **`MobileTarget`**: Manages the enemy drone's movement pattern.
5.  **`AStarPathfinder`**: Implements A* algorithm for obstacle avoidance.
6.  **`ScenarioCoordinator`**: Main ROS2 node managing the mission.

## Implementation Steps

### Step 1: File Structure and Imports
Create `crazyflie_examples/crazyflie_examples/scenario_4.py` with the following imports:

```python
#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node
from crazyflie_py import Crazyswarm
from geometry_msgs.msg import Point
from std_msgs.msg import String
import heapq
from enum import Enum
import time
from threading import Thread
import json
from dataclasses import dataclass
from typing import List, Tuple, Optional
```

### Step 2: Define Constants and Configuration
Include these exact constants to match the scenario requirements:

```python
# Arena dimensions
ARENA_X_MAX = 10.0
ARENA_Y_MAX = 6.0
ARENA_Z_MAX = 8.0

# Zone definitions
SAFETY_ZONE_X_MAX = 3.0
HOSTILE_ZONE_X_MIN = 3.0

# Obstacle definition (1m x 1m x 1m box at center of hostile zone)
OBSTACLE_CENTER = [6.5, 3.0, 0.5]
OBSTACLE_SIZE = [1.0, 1.0, 1.0]
OBSTACLE_CLEARANCE = 0.3

# Obstacle boundaries for collision checking (with clearance)
OBSTACLE_X_MIN = 6.0   # 6.5 - 0.5 - 0.3
OBSTACLE_X_MAX = 7.3   # 6.5 + 0.5 + 0.3
OBSTACLE_Y_MIN = 2.2   # 3.0 - 0.5 - 0.3
OBSTACLE_Y_MAX = 3.8   # 3.0 + 0.5 + 0.3
OBSTACLE_Z_MIN = 0.0
OBSTACLE_Z_MAX = 1.3   # 1.0 + 0.3

# Mission parameters
PATROL_HEIGHT = 4.0
TARGET_HEIGHT = 5.0
DETECTION_RANGE = 2.0
JAMMING_DISTANCE = 1.5
NEUTRALIZATION_HEIGHT_OFFSET = 0.4
BATTERY_FULL_SECONDS = 240  # 4 minutes
JAMMING_DURATION = 20.0

# Target movement parameters
TARGET_PATH_RADIUS = 2.0
TARGET_PATH_CENTER = [6.5, 3.0]
TARGET_SPEED = 0.3  # m/s
```

### Step 3: Implement Helper Classes

#### 3.1 Enums and Data Classes
```python
class DroneRole(Enum):
    PATROL = "P"
    NEUTRAL_1 = "N1"
    NEUTRAL_2 = "N2"
    TARGET = "C"
    LEADER = "L"
    FOLLOWER = "S"

class MissionPhase(Enum):
    INIT = "INITIALIZATION"
    PATROL = "PATROL_SEARCH"
    DETECTION = "VISUAL_RECOGNITION"
    COMMUNICATION = "SEND_POSITION"
    ROLE_ASSIGNMENT = "ASSIGN_ROLES"
    APPROACH = "MOVE_TO_TARGET"
    JAMMING = "JAMMING_ATTACK"
    NEUTRALIZATION = "KAMIKAZE"
    MISSION_END = "COMPLETE"

@dataclass
class PathNode:
    position: Tuple[float, float, float]
    g_cost: float = 0
    h_cost: float = 0
    f_cost: float = 0
    parent: Optional['PathNode'] = None

    def __lt__(self, other):
        return self.f_cost < other.f_cost
```

#### 3.2 Battery Manager
Implement `BatteryManager` to track flight time and simulate drain. It must include:
- `start_mission(drone_id)`
- `get_remaining_battery(drone_id)`
- `select_leader_by_battery(drone_ids)`: Returns the drone ID with the highest battery.

#### 3.3 Role Manager
Implement `RoleManager` to handle assignments:
- Initial roles: 0=PATROL, 1=NEUTRAL_1, 2=NEUTRAL_2, 3=TARGET.
- `promote_neutrals_to_attack_roles()`: Uses `BatteryManager` to assign LEADER and FOLLOWER.

#### 3.4 A* Pathfinder
Implement `AStarPathfinder` with:
- `is_position_valid(pos)`: Checks arena bounds and obstacle collision.
- `find_path(start, goal)`: Returns a list of waypoints avoiding the obstacle.
- `simplify_path(path)`: Optional, to reduce waypoint count.

#### 3.5 Target Controller
Implement `TargetController` for the enemy drone:
- Updates position based on circular path around `TARGET_PATH_CENTER`.
- `update_position(dt)`: Calculates new X, Y based on angle.

### Step 4: Main Scenario Logic

#### 4.1 Initialization
- Initialize `Crazyswarm` and `CommunicationManager` (ROS2 node).
- Assign initial roles.
- Takeoff all drones to their starting heights.

#### 4.2 Mission State Machine
Implement the `run()` method to cycle through phases:

1.  **Patrol Phase**:
    - Start enemy movement thread.
    - Neutrals patrol safety zone.
    - Patrol drone scans hostile zone using a search pattern.
    - Check for detection (`distance < DETECTION_RANGE`).

2.  **Detection & Communication**:
    - Broadcast target position via ROS2 topic `/swarm/target`.

3.  **Role Assignment**:
    - Compare battery levels of Neutral drones.
    - Assign LEADER and FOLLOWER.
    - Broadcast roles via `/swarm/roles`.

4.  **Approach**:
    - Calculate A* path for LEADER to reach `target_pos - JAMMING_DISTANCE`.
    - FOLLOWER maintains offset.

5.  **Jamming**:
    - Track moving target for `JAMMING_DURATION` (20s).
    - Maintain formation relative to target.
    - Broadcast jamming status.

6.  **Neutralization**:
    - Patrol drone intercepts target (`target_pos + offset`).
    - Stop target movement.

7.  **End**:
    - Land all drones.
    - Print mission summary.

## Execution
Run the scenario using:
```bash
ros2 run crazyflie_examples scenario_4
```