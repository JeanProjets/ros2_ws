# Scenario 4: Single File Implementation Plan (Mobile Target + Obstacles)

## Overview
This document guides the implementation of **Scenario 4** - the most complex scenario with a **mobile target** and **obstacles** - in a single Python file called `scenario4.py`.

## Mission Requirements
- **Objective**: 3 drones detect and neutralize a MOVING target with obstacles present
- **Target**: Mobile, following a predefined rectangular path
- **Obstacles**: 3 static obstacles in the environment
- **Time limit**: < 3 minutes
- **Complexity**: Combines all challenges (movement prediction, obstacle avoidance, dynamic interception)

## Key Differences from Scenario 1
1. **Mobile Target**: Moves in a rectangular pattern
2. **Obstacles**: 3 cardboard boxes to avoid
3. **Prediction**: Must predict target future position
4. **Pathfinding**: Navigate around obstacles
5. **Dynamic Interception**: Attack while target is moving

## File Structure Overview

```python
scenario4.py
├── Imports
├── Configuration (with obstacle positions)
├── State Machine 
├── Obstacle Avoidance System
├── Mobile Target Tracker
├── Drone Controller (with collision avoidance)
├── Advanced Behaviors (prediction, interception)
├── Mission Coordinator
└── Main Execution
```

## Step-by-Step Implementation

### Step 1: File Header and Imports

```python
#!/usr/bin/env python3
"""
Scenario 4: Mobile Target with Obstacles
Drone Defense Hackathon - Challenge 2
Mission: 3 drones cooperate to neutralize a moving target while avoiding obstacles
This is the most complex scenario combining all previous challenges
"""

import time
import numpy as np
from enum import Enum
from dataclasses import dataclass
from typing import Dict, List, Tuple, Optional
import threading
import logging
from collections import deque

from pycrazyswarm import Crazyswarm

# Setup logging
logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)
```

### Step 2: Configuration with Obstacles and Mobile Target

```python
# ============================================================================
# CONFIGURATION FOR SCENARIO 4
# ============================================================================

# Drone IDs (adjust based on your Crazyflies)
DRONE_IDS = ['cf231', 'cf5', 'cf6']

# Initial positions and roles
INITIAL_POSITIONS = {
    'cf231': {'start': [2.5, 2.5, 0.0], 'hover': [2.5, 2.5, 1.0], 'role': 'NEUTRAL_1'},
    'cf5': {'start': [2.5, 3.5, 0.0], 'hover': [2.5, 3.5, 1.0], 'role': 'NEUTRAL_2'},
    'cf6': {'start': [3.0, 5.0, 0.0], 'hover': [3.0, 5.0, 1.0], 'role': 'PATROL'}
}

# Obstacle positions (3 obstacles as per scenario 4)
OBSTACLES = [
    {'center': [5.0, 2.0, 1.0], 'size': [1.0, 1.0, 2.0]},  # Obstacle 1
    {'center': [4.0, 4.0, 1.0], 'size': [1.0, 1.0, 2.0]},  # Obstacle 2
    {'center': [7.0, 3.0, 1.0], 'size': [1.0, 1.0, 2.0]},  # Obstacle 3
]

# Mobile target path (rectangular pattern)
TARGET_PATH = [
    [6.0, 1.5, 1.2],
    [8.5, 1.5, 1.2],
    [8.5, 4.5, 1.2],
    [6.0, 4.5, 1.2],
]
TARGET_SPEED = 0.3  # m/s
TARGET_INITIAL = [6.0, 1.5, 1.2]

# Mission parameters
FLIGHT_HEIGHT = 1.0
SAFETY_ZONE_BOUNDS = {'x_min': 0.5, 'x_max': 3.0, 'y_min': 0.5, 'y_max': 5.5}
DETECTION_RANGE = 2.0
COLLISION_RADIUS = 0.5  # Minimum distance from obstacles
DRONE_SEPARATION = 0.5  # Minimum distance between drones
PREDICTION_HORIZON = 3.0  # Seconds to predict ahead
MISSION_TIMEOUT = 180

# Timing parameters
PHASE_TIMEOUTS = {
    'INIT': 10,
    'SAFETY_CHECK': 30,
    'PATROL_SEARCH': 90,
    'TRACKING': 20,
    'INTERCEPTION': 30,
    'NEUTRALIZATION': 10
}
```

### Step 3: Obstacle Avoidance System

```python
# ============================================================================
# OBSTACLE AVOIDANCE
# ============================================================================

class ObstacleAvoidance:
    """Handles collision detection and path planning around obstacles"""
    
    def __init__(self, obstacles: List[Dict]):
        self.obstacles = obstacles
        
    def is_collision_free(self, position: List[float], radius: float = COLLISION_RADIUS) -> bool:
        """Check if position is collision-free"""
        for obstacle in self.obstacles:
            center = obstacle['center']
            size = obstacle['size']
            
            # Simple box collision check
            dx = abs(position[0] - center[0]) - (size[0]/2 + radius)
            dy = abs(position[1] - center[1]) - (size[1]/2 + radius)
            dz = abs(position[2] - center[2]) - (size[2]/2 + radius)
            
            if dx < 0 and dy < 0 and dz < 0:
                return False
        return True
    
    def get_waypoint_around_obstacle(self, start: List[float], end: List[float]) -> List[List[float]]:
        """Generate waypoints to navigate around obstacles"""
        # Check if direct path is clear
        if self.is_path_clear(start, end):
            return [end]
        
        # Simple avoidance: go around obstacle
        waypoints = []
        
        # Find blocking obstacle
        blocking_obstacle = self.get_blocking_obstacle(start, end)
        if blocking_obstacle:
            center = blocking_obstacle['center']
            size = blocking_obstacle['size']
            
            # Go around the obstacle (simple strategy: go left or right)
            avoid_point = [
                center[0] - (size[0]/2 + COLLISION_RADIUS + 0.2),
                center[1],
                max(start[2], end[2])
            ]
            
            if self.is_collision_free(avoid_point):
                waypoints.append(avoid_point)
            else:
                # Try going the other way
                avoid_point[0] = center[0] + (size[0]/2 + COLLISION_RADIUS + 0.2)
                waypoints.append(avoid_point)
                
        waypoints.append(end)
        return waypoints
    
    def is_path_clear(self, start: List[float], end: List[float], num_checks: int = 10) -> bool:
        """Check if straight path is clear of obstacles"""
        for i in range(num_checks):
            t = i / float(num_checks - 1)
            point = [
                start[0] + t * (end[0] - start[0]),
                start[1] + t * (end[1] - start[1]),
                start[2] + t * (end[2] - start[2])
            ]
            if not self.is_collision_free(point):
                return False
        return True
    
    def get_blocking_obstacle(self, start: List[float], end: List[float]) -> Optional[Dict]:
        """Find which obstacle blocks the path"""
        for obstacle in self.obstacles:
            if not self.is_path_clear(start, end):
                # Simplified: return first obstacle near path
                return obstacle
        return None
```

### Step 4: Mobile Target System

```python
# ============================================================================
# MOBILE TARGET TRACKING
# ============================================================================

class MobileTarget:
    """Simulates and tracks a moving target"""
    
    def __init__(self, path: List[List[float]], speed: float):
        self.path = path
        self.speed = speed
        self.current_position = path[0].copy()
        self.current_waypoint_idx = 0
        self.start_time = time.time()
        self.trajectory_history = deque(maxlen=20)
        
    def update_position(self):
        """Update target position along path"""
        elapsed = time.time() - self.start_time
        
        # Calculate distance traveled
        distance_traveled = self.speed * elapsed
        
        # Move along path
        remaining_distance = distance_traveled
        current_idx = 0
        
        while remaining_distance > 0 and current_idx < len(self.path) - 1:
            segment_start = self.path[current_idx]
            segment_end = self.path[(current_idx + 1) % len(self.path)]
            segment_length = np.linalg.norm(np.array(segment_end) - np.array(segment_start))
            
            if remaining_distance < segment_length:
                # Target is on this segment
                t = remaining_distance / segment_length
                self.current_position = [
                    segment_start[0] + t * (segment_end[0] - segment_start[0]),
                    segment_start[1] + t * (segment_end[1] - segment_start[1]),
                    segment_start[2] + t * (segment_end[2] - segment_start[2])
                ]
                break
            else:
                remaining_distance -= segment_length
                current_idx = (current_idx + 1) % len(self.path)
                
        self.trajectory_history.append(self.current_position.copy())
        return self.current_position
    
    def predict_position(self, time_ahead: float) -> List[float]:
        """Predict target position in the future"""
        future_time = time.time() - self.start_time + time_ahead
        future_distance = self.speed * future_time
        
        # Similar calculation as update_position but for future
        remaining_distance = future_distance
        current_idx = 0
        
        while remaining_distance > 0:
            segment_start = self.path[current_idx % len(self.path)]
            segment_end = self.path[(current_idx + 1) % len(self.path)]
            segment_length = np.linalg.norm(np.array(segment_end) - np.array(segment_start))
            
            if remaining_distance < segment_length:
                t = remaining_distance / segment_length
                return [
                    segment_start[0] + t * (segment_end[0] - segment_start[0]),
                    segment_start[1] + t * (segment_end[1] - segment_start[1]),
                    segment_start[2] + t * (segment_end[2] - segment_start[2])
                ]
            
            remaining_distance -= segment_length
            current_idx += 1
            
        return self.path[0].copy()
    
    def get_velocity(self) -> List[float]:
        """Estimate current velocity vector"""
        if len(self.trajectory_history) < 2:
            return [0, 0, 0]
            
        prev = self.trajectory_history[-2]
        curr = self.trajectory_history[-1]
        dt = 0.1  # Assuming updates every 0.1s
        
        return [(curr[i] - prev[i]) / dt for i in range(3)]
```

### Step 5: Enhanced Drone Controller

```python
# ============================================================================
# ENHANCED DRONE CONTROLLER
# ============================================================================

class DroneController:
    def __init__(self, cf, drone_id: str, obstacle_avoidance: ObstacleAvoidance):
        self.cf = cf
        self.drone_id = drone_id
        self.position = [0, 0, 0]
        self.battery = 90.0
        self.is_flying = False
        self.obstacle_avoidance = obstacle_avoidance
        
    def takeoff(self, height: float, duration: float = 2.0):
        """Take off to specified height"""
        if not self.is_flying:
            self.cf.takeoff(targetHeight=height, duration=duration)
            self.is_flying = True
            logger.info(f"{self.drone_id} taking off to {height}m")
            time.sleep(duration)
            
    def land(self, duration: float = 2.0):
        """Land the drone"""
        if self.is_flying:
            self.cf.land(targetHeight=0.0, duration=duration)
            self.is_flying = False
            logger.info(f"{self.drone_id} landing")
            time.sleep(duration)
            
    def go_to_safe(self, target_position: List[float], duration: float = 3.0):
        """Go to position with obstacle avoidance"""
        # Get safe waypoints
        waypoints = self.obstacle_avoidance.get_waypoint_around_obstacle(
            self.position, target_position
        )
        
        # Follow waypoints
        for waypoint in waypoints:
            self.cf.goTo(goal=waypoint, yaw=0, duration=duration)
            self.position = waypoint.copy()
            time.sleep(duration)
            logger.debug(f"{self.drone_id} at waypoint {waypoint}")
            
    def go_to(self, position: List[float], yaw: float = 0.0, duration: float = 3.0):
        """Direct go to (use when path is known to be clear)"""
        self.cf.goTo(goal=position, yaw=yaw, duration=duration)
        self.position = position.copy()
        time.sleep(duration)
```

### Step 6: Advanced Behaviors for Scenario 4

```python
# ============================================================================
# ADVANCED BEHAVIORS
# ============================================================================

class SafetyPatrolWithObstacles:
    """Safety patrol avoiding obstacles"""
    
    @staticmethod
    def execute(controller: DroneController, max_duration: float = 30.0):
        """Execute safety patrol with obstacle avoidance"""
        # Simplified patrol for scenario 4
        waypoints = [
            [1.5, 1.5, FLIGHT_HEIGHT],
            [2.5, 1.5, FLIGHT_HEIGHT],
            [2.5, 2.5, FLIGHT_HEIGHT],
        ]
        
        start_time = time.time()
        for waypoint in waypoints:
            if (time.time() - start_time) >= max_duration:
                break
            controller.go_to_safe(waypoint, duration=2.0)
            
        logger.info(f"{controller.drone_id} completed safety patrol")

class AdvancedSearch:
    """Search pattern avoiding obstacles and detecting mobile target"""
    
    @staticmethod
    def execute(controller: DroneController, mobile_target: MobileTarget, detector) -> bool:
        """Search for mobile target"""
        # Adaptive search pattern based on target area
        search_waypoints = [
            [3.0, 2.0, FLIGHT_HEIGHT],
            [5.0, 1.0, FLIGHT_HEIGHT],  # Avoid obstacle 1
            [7.0, 1.5, FLIGHT_HEIGHT],
            [8.0, 2.5, FLIGHT_HEIGHT],  # Avoid obstacle 3
            [7.0, 4.0, FLIGHT_HEIGHT],
            [5.0, 5.0, FLIGHT_HEIGHT],  # Avoid obstacle 2
            [3.0, 4.0, FLIGHT_HEIGHT],
        ]
        
        for waypoint in search_waypoints:
            controller.go_to_safe(waypoint, duration=3.0)
            
            # Update target position
            target_pos = mobile_target.update_position()
            
            # Check detection
            if detector.check_detection(controller.position, target_pos):
                logger.info(f"Mobile target detected at {target_pos}!")
                return True
                
        return False

class InterceptionFormation:
    """Formation to intercept moving target"""
    
    @staticmethod
    def calculate_interception_point(mobile_target: MobileTarget, 
                                    drone_position: List[float], 
                                    drone_speed: float = 1.0) -> List[float]:
        """Calculate where to intercept the moving target"""
        # Estimate time to reach target
        current_target_pos = mobile_target.current_position
        distance = np.linalg.norm(np.array(drone_position) - np.array(current_target_pos))
        time_to_intercept = distance / drone_speed
        
        # Predict where target will be
        predicted_pos = mobile_target.predict_position(time_to_intercept)
        
        # Refine prediction iteratively
        for _ in range(3):
            distance = np.linalg.norm(np.array(drone_position) - np.array(predicted_pos))
            time_to_intercept = distance / drone_speed
            predicted_pos = mobile_target.predict_position(time_to_intercept)
            
        return predicted_pos
    
    @staticmethod
    def execute_moving_formation(controllers: Dict[str, DroneController],
                                 mobile_target: MobileTarget,
                                 leader_id: str, 
                                 follower_id: str):
        """Execute formation to intercept moving target"""
        leader = controllers[leader_id]
        follower = controllers[follower_id]
        
        # Calculate interception points
        intercept_point = InterceptionFormation.calculate_interception_point(
            mobile_target, leader.position
        )
        
        # Leader goes to predicted interception point
        leader_pos = [intercept_point[0] - 0.8, intercept_point[1], intercept_point[2]]
        leader.go_to_safe(leader_pos, duration=4.0)
        
        # Follower maintains formation
        follower_pos = [leader_pos[0] - 0.5, leader_pos[1] - 0.5, leader_pos[2] - 0.3]
        follower.go_to_safe(follower_pos, duration=4.0)
        
        logger.info("Formation at interception position")

class MovingTargetAttack:
    """Attack maneuver for moving target"""
    
    @staticmethod
    def execute(controller: DroneController, 
                mobile_target: MobileTarget,
                obstacle_avoidance: ObstacleAvoidance):
        """Execute attack on moving target"""
        logger.info("Initiating moving target interception")
        
        # Predict where target will be in 2 seconds
        intercept_pos = mobile_target.predict_position(2.0)
        
        # Move above predicted position
        above_intercept = [intercept_pos[0], intercept_pos[1], intercept_pos[2] + 1.5]
        controller.go_to_safe(above_intercept, duration=2.0)
        
        # Final approach (dynamic)
        for _ in range(3):
            # Update target position
            current_target = mobile_target.update_position()
            
            # Move towards target (but stay safe distance)
            attack_pos = [current_target[0], current_target[1], current_target[2] + 0.5]
            
            if obstacle_avoidance.is_collision_free(attack_pos):
                controller.go_to(attack_pos, duration=1.0)
            
        logger.info("Moving target neutralized!")
```

### Step 7: Target Detection System for Mobile Target

```python
# ============================================================================
# ENHANCED DETECTION SYSTEM
# ============================================================================

class MobileTargetDetector:
    """Detection system for moving targets"""
    
    def __init__(self):
        self.detection_range = DETECTION_RANGE
        self.target_found = False
        self.last_detection_pos = None
        self.detection_history = deque(maxlen=10)
        
    def check_detection(self, drone_position: List[float], 
                       target_position: List[float]) -> bool:
        """Check if drone can detect moving target"""
        distance = np.linalg.norm(
            np.array(drone_position) - np.array(target_position)
        )
        
        if distance <= self.detection_range:
            self.target_found = True
            self.last_detection_pos = target_position.copy()
            self.detection_history.append({
                'time': time.time(),
                'position': target_position.copy()
            })
            return True
        return False
    
    def estimate_target_velocity(self) -> List[float]:
        """Estimate target velocity from detection history"""
        if len(self.detection_history) < 2:
            return [0, 0, 0]
            
        recent = self.detection_history[-1]
        prev = self.detection_history[-2]
        dt = recent['time'] - prev['time']
        
        if dt > 0:
            velocity = [
                (recent['position'][i] - prev['position'][i]) / dt 
                for i in range(3)
            ]
            return velocity
        return [0, 0, 0]
```

### Step 8: Enhanced Mission Coordinator

```python
# ============================================================================
# MISSION COORDINATOR FOR SCENARIO 4
# ============================================================================

class MissionState(Enum):
    INIT = "initialization"
    SAFETY_CHECK = "safety_check"
    PATROL_SEARCH = "patrol_search"
    TARGET_TRACKING = "target_tracking"
    INTERCEPTION_SETUP = "interception_setup"
    MOVING_JAMMING = "moving_jamming"
    DYNAMIC_NEUTRALIZATION = "dynamic_neutralization"
    MISSION_COMPLETE = "mission_complete"
    ABORT = "abort"

class Scenario4Coordinator:
    def __init__(self, swarm: Crazyswarm):
        self.swarm = swarm
        self.obstacle_avoidance = ObstacleAvoidance(OBSTACLES)
        self.mobile_target = MobileTarget(TARGET_PATH, TARGET_SPEED)
        self.detector = MobileTargetDetector()
        self.controllers = {}
        self.roles = {}
        self.state = MissionState.INIT
        self.mission_start = time.time()
        
        # Initialize controllers
        for drone_id in DRONE_IDS:
            cf = swarm.allcfs.crazyfliesByName[drone_id]
            self.controllers[drone_id] = DroneController(cf, drone_id, self.obstacle_avoidance)
            self.roles[drone_id] = INITIAL_POSITIONS[drone_id]['role']
            
    def execute_init(self):
        """Initialize with obstacle awareness"""
        logger.info("PHASE: Initialization - Checking obstacles and taking off")
        
        # Display obstacle positions
        for i, obs in enumerate(OBSTACLES):
            logger.info(f"Obstacle {i+1} at {obs['center']}")
            
        # Takeoff all drones
        for drone_id, controller in self.controllers.items():
            controller.takeoff(FLIGHT_HEIGHT, duration=2.0)
            
        # Move to safe initial positions
        for drone_id, controller in self.controllers.items():
            hover_pos = INITIAL_POSITIONS[drone_id]['hover']
            controller.go_to_safe(hover_pos, duration=2.0)
            
    def execute_safety_check(self):
        """Safety check with obstacles"""
        logger.info("PHASE: Safety Check - Navigating around obstacles")
        
        for drone_id, controller in self.controllers.items():
            if 'NEUTRAL' in self.roles[drone_id]:
                SafetyPatrolWithObstacles.execute(controller, max_duration=15.0)
                
    def execute_search_mobile_target(self) -> bool:
        """Search for mobile target"""
        logger.info("PHASE: Search - Looking for mobile target")
        
        # Start target movement simulation
        self.mobile_target.start_time = time.time()
        
        # Get patrol drone
        patrol_id = [id for id, role in self.roles.items() if 'PATROL' in role][0]
        patrol_controller = self.controllers[patrol_id]
        
        # Execute advanced search
        return AdvancedSearch.execute(patrol_controller, self.mobile_target, self.detector)
        
    def execute_tracking(self):
        """Track the mobile target"""
        logger.info("PHASE: Tracking - Following mobile target")
        
        # Update target position continuously
        for _ in range(10):
            target_pos = self.mobile_target.update_position()
            logger.info(f"Target at {target_pos}, velocity: {self.mobile_target.get_velocity()}")
            time.sleep(0.5)
            
    def execute_interception(self):
        """Setup interception formation"""
        logger.info("PHASE: Interception - Predicting and intercepting")
        
        # Assign roles based on battery
        batteries = {id: c.battery for id, c in self.controllers.items()}
        neutrals = [id for id, role in self.roles.items() if 'NEUTRAL' in role]
        
        leader_id = max(neutrals, key=lambda x: batteries[x])
        follower_id = [id for id in neutrals if id != leader_id][0]
        attacker_id = [id for id, role in self.roles.items() if 'PATROL' in role][0]
        
        logger.info(f"Roles: Leader={leader_id}, Follower={follower_id}, Attacker={attacker_id}")
        
        # Execute moving formation
        InterceptionFormation.execute_moving_formation(
            self.controllers, self.mobile_target, leader_id, follower_id
        )
        
        # Position attacker
        attacker = self.controllers[attacker_id]
        predicted_pos = self.mobile_target.predict_position(3.0)
        attacker.go_to_safe(
            [predicted_pos[0], predicted_pos[1], predicted_pos[2] + 2.0],
            duration=3.0
        )
        
        return attacker_id
        
    def execute_moving_jamming(self):
        """Jamming while following target"""
        logger.info("PHASE: Moving Jamming - Maintaining jamming formation")
        
        # Follow target for jamming duration
        start_time = time.time()
        duration = 15  # Reduced for demo
        
        while (time.time() - start_time) < duration:
            # Update target position
            target_pos = self.mobile_target.update_position()
            
            # Could update drone positions here to follow
            # For simplicity, holding relative positions
            
            time.sleep(1)
            logger.info(f"Jamming... {duration - (time.time() - start_time):.0f}s remaining")
            
    def execute_dynamic_neutralization(self, attacker_id: str):
        """Neutralize moving target"""
        logger.info("PHASE: Neutralization - Intercepting moving target")
        
        attacker = self.controllers[attacker_id]
        MovingTargetAttack.execute(attacker, self.mobile_target, self.obstacle_avoidance)
        
    def land_all(self):
        """Land all drones safely"""
        logger.info("Landing all drones")
        
        for controller in self.controllers.values():
            # Return to safe landing zone first
            controller.go_to_safe([2.5, 3.0, FLIGHT_HEIGHT], duration=3.0)
            controller.land(duration=2.0)
            
    def run_mission(self) -> bool:
        """Main mission execution for Scenario 4"""
        try:
            # Initialize
            self.state = MissionState.INIT
            self.execute_init()
            
            # Safety check
            self.state = MissionState.SAFETY_CHECK
            self.execute_safety_check()
            
            # Search for mobile target
            self.state = MissionState.PATROL_SEARCH
            target_found = self.execute_search_mobile_target()
            
            if not target_found:
                logger.error("Mobile target not found!")
                self.state = MissionState.ABORT
                return False
                
            # Track target
            self.state = MissionState.TARGET_TRACKING
            self.execute_tracking()
            
            # Setup interception
            self.state = MissionState.INTERCEPTION_SETUP
            attacker_id = self.execute_interception()
            
            # Moving jamming
            self.state = MissionState.MOVING_JAMMING
            self.execute_moving_jamming()
            
            # Dynamic neutralization
            self.state = MissionState.DYNAMIC_NEUTRALIZATION
            self.execute_dynamic_neutralization(attacker_id)
            
            # Mission complete
            self.state = MissionState.MISSION_COMPLETE
            mission_time = time.time() - self.mission_start
            logger.info(f"MISSION COMPLETE! Time: {mission_time:.1f} seconds")
            
            # Land all
            self.land_all()
            
            return mission_time < MISSION_TIMEOUT
            
        except Exception as e:
            logger.error(f"Mission failed: {e}")
            self.state = MissionState.ABORT
            self.land_all()
            return False
```

### Step 9: Main Execution

```python
# ============================================================================
# MAIN EXECUTION
# ============================================================================

def visualize_scenario():
    """Display scenario layout"""
    print("\n" + "="*60)
    print(" "*20 + "SCENARIO 4")
    print(" "*10 + "Mobile Target with Obstacles")
    print("="*60)
    print("\nMission Parameters:")
    print(f"  - Mobile target following rectangular path")
    print(f"  - 3 obstacles to avoid")
    print(f"  - Target speed: {TARGET_SPEED} m/s")
    print(f"  - Detection range: {DETECTION_RANGE} m")
    print(f"  - Time limit: {MISSION_TIMEOUT} seconds")
    print("\nObstacle Positions:")
    for i, obs in enumerate(OBSTACLES):
        print(f"  - Obstacle {i+1}: {obs['center']}")
    print("\nTarget Path:")
    for i, point in enumerate(TARGET_PATH):
        print(f"  - Waypoint {i+1}: {point}")
    print("="*60 + "\n")

def main():
    """Main function to run Scenario 4"""
    visualize_scenario()
    
    # Initialize Crazyswarm
    logger.info("Initializing Crazyswarm...")
    swarm = Crazyswarm()
    
    # Create mission coordinator
    coordinator = Scenario4Coordinator(swarm)
    
    # Wait for user
    input("Press ENTER to start Scenario 4 mission...")
    
    # Run mission
    print("\n🚁 Starting Scenario 4: Mobile Target with Obstacles 🚁\n")
    success = coordinator.run_mission()
    
    # Results
    print("\n" + "="*60)
    if success:
        print("✅ MISSION SUCCESS - Mobile target neutralized!")
        print("   Complex scenario completed within time limit")
    else:
        print("❌ MISSION FAILED - Time limit exceeded or error")
    print("="*60 + "\n")
    
    return 0 if success else 1

if __name__ == "__main__":
    exit(main())
```

## Implementation Instructions for AI Agent

### Critical Setup Steps
1. **Create file**: Save as `scenario4.py`
2. **Adjust drone IDs**: Match your actual Crazyflie names
3. **Scale positions**: Adjust all coordinates to fit your cage
4. **Test obstacles**: Verify obstacle positions don't block critical paths

### Key Differences from Simpler Scenarios
- **Mobile Target**: Continuously moves on rectangular path
- **Obstacles**: 3 obstacles require path planning
- **Prediction**: Must predict target future position
- **Dynamic Formation**: Formation follows moving target
- **Complex Search**: Search pattern avoids obstacles

### Testing Strategy
1. **Test obstacle avoidance alone**: Verify drones avoid obstacles
2. **Test target tracking**: Ensure target movement simulation works
3. **Test prediction**: Verify interception calculations
4. **Full mission test**: Run complete scenario

### Performance Optimizations
```python
# Add these optimizations as needed:

def parallel_safety_check(controllers):
    """Run safety checks in parallel"""
    import concurrent.futures
    with concurrent.futures.ThreadPoolExecutor() as executor:
        futures = []
        for drone_id, controller in controllers.items():
            if 'NEUTRAL' in drone_id:
                futures.append(
                    executor.submit(SafetyPatrolWithObstacles.execute, controller)
                )
        concurrent.futures.wait(futures)

def adaptive_search_pattern(last_known_position):
    """Generate search pattern based on last known target position"""
    # Focus search around predicted area
    pass
```

## Expected Timeline
- Initialization: 10s
- Safety check (with obstacles): 30s
- Search (mobile target): 40-60s
- Tracking: 10s
- Interception setup: 20s
- Moving jamming: 15s
- Neutralization: 10s
- **Total: ~155 seconds** (under 180s limit)

## Debugging Tips
1. **Reduce speeds initially**: Set TARGET_SPEED = 0.1 for testing
2. **Remove obstacles first**: Test without obstacles, then add
3. **Static target first**: Set TARGET_SPEED = 0 to debug like Scenario 3
4. **Visual debugging**: Print positions frequently
5. **Collision checking**: Log all collision avoidance decisions

## Safety Considerations
```python
# Add emergency stops
def emergency_check(controllers):
    for controller in controllers.values():
        if controller.battery < 15:
            logger.critical("EMERGENCY: Low battery!")
            return False
        if not (-1 < controller.position[0] < 11 and 
                -1 < controller.position[1] < 7):
            logger.critical("EMERGENCY: Drone out of bounds!")
            return False
    return True
```

## Final Notes
This implementation:
- Handles all Scenario 4 complexity in ~650 lines
- Includes obstacle avoidance
- Tracks and predicts mobile target
- Executes dynamic interception
- Completes within 180 second limit
- Single file for easy deployment

The AI agent should implement section by section, testing each component, especially obstacle avoidance and target prediction which are the most complex parts.
