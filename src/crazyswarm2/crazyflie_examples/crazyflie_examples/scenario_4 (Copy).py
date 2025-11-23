#!/usr/bin/env python3
"""
Scenario 4: Mobile Target with Obstacle Avoidance
Implements all 5 hackathon challenges:
- Neutralisation coordonnée
- Attaque simultanée depuis plusieurs points
- Simulation de brouillage
- Répartition des rôles
- Suivi d'un leader
"""

import numpy as np
import time
import math
import random
import heapq
from enum import Enum
from dataclasses import dataclass
from typing import List, Tuple, Optional
from threading import Thread
import json

# ROS2 and Crazyswarm imports
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Point
from crazyflie_py import Crazyswarm

# ============================================================================
# CONSTANTS
# ============================================================================

# Arena dimensions
ARENA_X_MAX = 10.0
ARENA_Y_MAX = 6.0
ARENA_Z_MAX = 8.0

# Zone definitions
SAFETY_ZONE_X_MAX = 3.0
HOSTILE_ZONE_X_MIN = 3.0

# Obstacle definition (1m x 1m x 1m box at center of hostile zone)
OBSTACLE_CENTER = [6.5, 3.0, 0.5]  # Center of hostile zone
OBSTACLE_SIZE = [1.0, 1.0, 1.0]    # 1m cube
OBSTACLE_CLEARANCE = 0.3           # 30cm clearance

# Calculate obstacle boundaries for collision checking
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

# ============================================================================
# ENUMS AND DATA CLASSES
# ============================================================================

class DroneRole(Enum):
    """Drone roles in the mission"""
    PATROL = "P"
    NEUTRAL_1 = "N1"
    NEUTRAL_2 = "N2"
    TARGET = "C"
    LEADER = "L"
    FOLLOWER = "S"

class MissionPhase(Enum):
    """Mission execution phases"""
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
    """Node for A* pathfinding"""
    position: Tuple[float, float, float]
    g_cost: float = 0
    h_cost: float = 0
    f_cost: float = 0
    parent: Optional['PathNode'] = None

    def __lt__(self, other):
        return self.f_cost < other.f_cost

# ============================================================================
# BATTERY MANAGER
# ============================================================================

class BatteryManager:
    """Simulates battery consumption based on flight time"""

    def __init__(self, full_capacity_seconds=240):
        self.full_capacity = full_capacity_seconds
        self.start_times = {}
        self.consumed_time = {}

    def start_mission(self, drone_id):
        """Start tracking battery for a drone"""
        self.start_times[drone_id] = time.time()
        self.consumed_time[drone_id] = 0

    def get_remaining_battery(self, drone_id):
        """Get remaining battery time in seconds"""
        if drone_id not in self.start_times:
            return self.full_capacity
        elapsed = time.time() - self.start_times[drone_id]
        total_consumed = self.consumed_time[drone_id] + elapsed
        remaining = self.full_capacity - total_consumed
        return max(0, remaining)

    def get_battery_percentage(self, drone_id):
        """Get battery percentage"""
        remaining = self.get_remaining_battery(drone_id)
        return (remaining / self.full_capacity) * 100

    def select_leader_by_battery(self, drone_ids):
        """Select drone with highest battery as leader"""
        best_drone = None
        best_battery = -1
        for drone_id in drone_ids:
            battery = self.get_remaining_battery(drone_id)
            if battery > best_battery:
                best_battery = battery
                best_drone = drone_id
        return best_drone

# ============================================================================
# ROLE MANAGER
# ============================================================================

class RoleManager:
    """Manages drone role assignments"""

    def __init__(self):
        self.roles = {}
        self.initial_assignment = {
            0: DroneRole.PATROL,
            1: DroneRole.NEUTRAL_1,
            2: DroneRole.NEUTRAL_2,
            3: DroneRole.TARGET
        }

    def assign_initial_roles(self, num_drones):
        """Assign initial roles to drones"""
        for i in range(num_drones):
            if i < len(self.initial_assignment):
                self.roles[i] = self.initial_assignment[i]

    def promote_neutrals_to_attack_roles(self, battery_manager):
        """Promote neutral drones to leader/follower based on battery"""
        neutrals = [id for id, role in self.roles.items()
                   if role in [DroneRole.NEUTRAL_1, DroneRole.NEUTRAL_2]]

        if len(neutrals) >= 2:
            leader_id = battery_manager.select_leader_by_battery(neutrals)
            follower_id = [n for n in neutrals if n != leader_id][0]

            self.roles[leader_id] = DroneRole.LEADER
            self.roles[follower_id] = DroneRole.FOLLOWER

            return leader_id, follower_id
        return None, None

    def get_drone_by_role(self, role):
        """Get drone ID by role"""
        for drone_id, drone_role in self.roles.items():
            if drone_role == role:
                return drone_id
        return None

# ============================================================================
# COMMUNICATION MANAGER (ROS2)
# ============================================================================

class CommunicationManager(Node):
    """ROS2 node for inter-drone communication"""

    def __init__(self):
        super().__init__('swarm_communication')

        # Publishers
        self.target_pub = self.create_publisher(Point, '/swarm/target', 10)
        self.roles_pub = self.create_publisher(String, '/swarm/roles', 10)
        self.phase_pub = self.create_publisher(String, '/swarm/phase', 10)
        self.jamming_pub = self.create_publisher(String, '/swarm/jamming', 10)

        # State storage
        self.target_position = None
        self.current_phase = "INIT"

    def broadcast_target_position(self, x, y, z):
        """Broadcast target position to swarm"""
        msg = Point()
        msg.x, msg.y, msg.z = x, y, z
        self.target_pub.publish(msg)
        print(f"[COMM] Target position broadcast: ({x:.2f}, {y:.2f}, {z:.2f})")

    def broadcast_role_assignments(self, assignments):
        """Broadcast role assignments"""
        msg = String()
        msg.data = json.dumps(assignments)
        self.roles_pub.publish(msg)
        print(f"[COMM] Role assignments: {assignments}")

    def broadcast_phase(self, phase):
        """Broadcast current mission phase"""
        msg = String()
        msg.data = phase
        self.phase_pub.publish(msg)
        self.current_phase = phase

    def broadcast_jamming(self, is_active, drone_ids=None):
        """Broadcast jamming status"""
        msg = String()
        data = {"active": is_active, "drones": drone_ids or []}
        msg.data = json.dumps(data)
        self.jamming_pub.publish(msg)

# ============================================================================
# A* PATHFINDER
# ============================================================================

class AStarPathfinder:
    """A* pathfinding with obstacle avoidance"""

    def __init__(self, resolution=0.3):
        self.resolution = resolution

    def is_position_valid(self, pos):
        """Check if position is valid (in bounds and not in obstacle)"""
        x, y, z = pos

        # Check arena bounds
        if not (0 <= x <= ARENA_X_MAX and
                0 <= y <= ARENA_Y_MAX and
                0 <= z <= ARENA_Z_MAX):
            return False

        # Check obstacle collision
        if (OBSTACLE_X_MIN <= x <= OBSTACLE_X_MAX and
            OBSTACLE_Y_MIN <= y <= OBSTACLE_Y_MAX and
            OBSTACLE_Z_MIN <= z <= OBSTACLE_Z_MAX):
            return False

        return True

    def get_neighbors(self, pos):
        """Get valid neighbor positions"""
        neighbors = []
        directions = [
            (self.resolution, 0, 0), (-self.resolution, 0, 0),
            (0, self.resolution, 0), (0, -self.resolution, 0),
            (0, 0, self.resolution), (0, 0, -self.resolution)
        ]

        for dx, dy, dz in directions:
            new_pos = (pos[0] + dx, pos[1] + dy, pos[2] + dz)
            if self.is_position_valid(new_pos):
                neighbors.append(new_pos)
        return neighbors

    def heuristic(self, pos1, pos2):
        """Euclidean distance heuristic"""
        return np.sqrt(sum((a - b)**2 for a, b in zip(pos1, pos2)))

    def find_path(self, start, goal, max_iterations=500):
        """Find path from start to goal using A*"""
        # Snap to grid
        start = tuple(round(x / self.resolution) * self.resolution for x in start)
        goal = tuple(round(x / self.resolution) * self.resolution for x in goal)

        if not self.is_position_valid(start) or not self.is_position_valid(goal):
            return None

        open_set = []
        closed_set = set()

        start_node = PathNode(position=start)
        start_node.h_cost = self.heuristic(start, goal)
        start_node.f_cost = start_node.h_cost

        heapq.heappush(open_set, start_node)
        nodes_dict = {start: start_node}

        iterations = 0
        while open_set and iterations < max_iterations:
            iterations += 1
            current = heapq.heappop(open_set)

            if self.heuristic(current.position, goal) < self.resolution:
                # Reconstruct path
                path = []
                while current:
                    path.append(current.position)
                    current = current.parent
                return path[::-1]

            closed_set.add(current.position)

            for neighbor_pos in self.get_neighbors(current.position):
                if neighbor_pos in closed_set:
                    continue

                g_cost = current.g_cost + self.resolution

                if neighbor_pos not in nodes_dict:
                    neighbor = PathNode(position=neighbor_pos)
                    nodes_dict[neighbor_pos] = neighbor
                else:
                    neighbor = nodes_dict[neighbor_pos]
                    if g_cost >= neighbor.g_cost:
                        continue

                neighbor.parent = current
                neighbor.g_cost = g_cost
                neighbor.h_cost = self.heuristic(neighbor_pos, goal)
                neighbor.f_cost = g_cost + neighbor.h_cost

                if neighbor not in open_set:
                    heapq.heappush(open_set, neighbor)

        return None

# ============================================================================
# TARGET CONTROLLER
# ============================================================================

class TargetController:
    """Controls enemy drone circular movement"""

    def __init__(self, drone, center, radius, height, speed):
        self.drone = drone
        self.center = center
        self.radius = radius
        self.height = height
        self.speed = speed
        self.angle = 0
        self.angular_speed = speed / radius

    def update_position(self, dt):
        """Update position based on circular path"""
        self.angle += self.angular_speed * dt
        if self.angle > 2 * np.pi:
            self.angle -= 2 * np.pi

        x = self.center[0] + self.radius * np.cos(self.angle)
        y = self.center[1] + self.radius * np.sin(self.angle)
        z = self.height

        return np.array([x, y, z])

    def move_to_next_position(self, duration=1.0):
        """Move drone to next position on path"""
        pos = self.update_position(duration)
        self.drone.goTo(pos, yaw=0, duration=duration, relative=False)
        return pos

    def get_current_position(self):
        """Get current position on circular path"""
        x = self.center[0] + self.radius * np.cos(self.angle)
        y = self.center[1] + self.radius * np.sin(self.angle)
        return np.array([x, y, self.height])

# ============================================================================
# DETECTION SYSTEM
# ============================================================================

class DetectionSystem:
    """Simulates proximity-based target detection"""

    def __init__(self, detection_range=2.0):
        self.detection_range = detection_range

    def check_detection(self, observer_pos, target_pos):
        """Check if target is within detection range"""
        distance = np.linalg.norm(target_pos - observer_pos)

        if distance <= self.detection_range:
            print(f"[DETECTION] Target detected at distance {distance:.2f}m")
            return True, distance

        return False, distance

# ============================================================================
# MAIN SCENARIO CLASS
# ============================================================================

class Scenario4:
    """Main scenario implementation"""

    def __init__(self):
        # Initialize Crazyswarm
        self.swarm = Crazyswarm()
        self.timeHelper = self.swarm.timeHelper
        self.allcfs = self.swarm.allcfs

        # Initialize ROS2
        rclpy.init()
        self.comm_manager = CommunicationManager()

        # Initialize managers
        self.battery_manager = BatteryManager(BATTERY_FULL_SECONDS)
        self.role_manager = RoleManager()
        self.pathfinder = AStarPathfinder()
        self.detection_system = DetectionSystem(DETECTION_RANGE)

        # Setup drones
        self.num_drones = len(self.allcfs.crazyflies)
        self.role_manager.assign_initial_roles(self.num_drones)

        # Get specific drones
        self.patrol_drone = self.allcfs.crazyflies[0]
        self.neutral_1 = self.allcfs.crazyflies[1]
        self.neutral_2 = self.allcfs.crazyflies[2]
        self.enemy_drone = self.allcfs.crazyflies[3]

        # Initialize target controller
        self.target_controller = TargetController(
            self.enemy_drone,
            TARGET_PATH_CENTER,
            TARGET_PATH_RADIUS,
            TARGET_HEIGHT,
            TARGET_SPEED
        )

        # Mission state
        self.current_phase = MissionPhase.INIT
        self.target_position = None
        self.leader_drone = None
        self.follower_drone = None
        self.enemy_moving = False

    def run_phase_init(self):
        """Phase 1: Initialize positions"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.INIT.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.INIT.value)

        # Arm motors
        for cf in self.allcfs.crazyflies:
            cf.arm(True)
        self.timeHelper.sleep(1.0)

        # Position drones
        positions = {
            'patrol': np.array([2.5, 5.0, 0.0]),
            'neutral_1': np.array([1.5, 2.0, 0.0]),
            'neutral_2': np.array([1.5, 4.0, 0.0]),
            'enemy': self.target_controller.get_current_position()
        }
        positions['enemy'][2] = 0  # Start on ground

        self.patrol_drone.goTo(positions['patrol'], 0, 2.0, relative=False)
        self.neutral_1.goTo(positions['neutral_1'], 0, 2.0, relative=False)
        self.neutral_2.goTo(positions['neutral_2'], 0, 2.0, relative=False)
        self.enemy_drone.goTo(positions['enemy'], 0, 2.0, relative=False)

        self.timeHelper.sleep(3.0)

        # Takeoff
        self.patrol_drone.takeoff(PATROL_HEIGHT, 2.0)
        self.neutral_1.takeoff(1.0, 2.0)
        self.neutral_2.takeoff(1.0, 2.0)
        self.enemy_drone.takeoff(TARGET_HEIGHT, 2.0)

        self.timeHelper.sleep(3.0)

        # Start battery tracking
        for i in range(self.num_drones):
            self.battery_manager.start_mission(i)

    def run_phase_patrol(self):
        """Phase 2: Search for target"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.PATROL.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.PATROL.value)

        # Start enemy movement
        self.enemy_moving = True
        enemy_thread = Thread(target=self.move_enemy_drone)
        enemy_thread.daemon = True
        enemy_thread.start()

        # Neutrals check safety zone
        safety_waypoints = [
            np.array([1.0, 1.0, 2.0]),
            np.array([2.0, 3.0, 2.0]),
            np.array([1.0, 5.0, 2.0])
        ]

        for wp in safety_waypoints:
            self.neutral_1.goTo(wp, 0, 2.0, relative=False)
            self.neutral_2.goTo(wp + np.array([1.0, 0, 0]), 0, 2.0, relative=False)
            self.timeHelper.sleep(2.5)

        # Patrol searches hostile zone
        search_pattern = self.generate_search_pattern()

        for wp in search_pattern:
            self.patrol_drone.goTo(wp, 0, 2.0, relative=False)
            self.timeHelper.sleep(2.0)

            # Check detection
            target_pos = self.target_controller.get_current_position()
            detected, distance = self.detection_system.check_detection(wp, target_pos)

            if detected:
                self.target_position = target_pos
                return True

        return False

    def run_phase_detection(self):
        """Phase 3: Visual recognition"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.DETECTION.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.DETECTION.value)
        print(f"[DETECTION] Confirming target at {self.target_position}")
        self.timeHelper.sleep(5.0)

    def run_phase_communication(self):
        """Phase 4: Broadcast target position"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.COMMUNICATION.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.COMMUNICATION.value)
        self.comm_manager.broadcast_target_position(
            self.target_position[0],
            self.target_position[1],
            self.target_position[2]
        )
        self.timeHelper.sleep(1.0)

    def run_phase_role_assignment(self):
        """Phase 5: Assign Leader and Follower"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.ROLE_ASSIGNMENT.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.ROLE_ASSIGNMENT.value)

        leader_id, follower_id = self.role_manager.promote_neutrals_to_attack_roles(
            self.battery_manager)

        if leader_id is not None:
            self.leader_drone = self.allcfs.crazyflies[leader_id]
            self.follower_drone = self.allcfs.crazyflies[follower_id]

            assignments = {leader_id: "LEADER", follower_id: "FOLLOWER"}
            self.comm_manager.broadcast_role_assignments(assignments)

            print(f"[ROLES] Leader: Drone {leader_id}")
            print(f"[ROLES] Follower: Drone {follower_id}")

            return True
        return False

    def run_phase_approach(self):
        """Phase 6: Approach target with obstacle avoidance"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.APPROACH.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.APPROACH.value)

        # Get positions
        leader_pos = [1.5, 2.0, 2.0]
        target_pos = self.target_controller.get_current_position()

        # Find path for leader
        goal = tuple(target_pos - np.array([JAMMING_DISTANCE, 0, 0]))
        path = self.pathfinder.find_path(tuple(leader_pos), goal)

        if path:
            print(f"[APPROACH] Path found with {len(path)} waypoints")

            for wp in path[1::3]:  # Skip every 3 waypoints for speed
                self.leader_drone.goTo(np.array(wp), 0, 2.0, relative=False)

                # Follower maintains offset
                follower_pos = np.array(wp) - np.array([0.5, 0.5, 0.5])
                self.follower_drone.goTo(follower_pos, 0, 2.0, relative=False)

                self.timeHelper.sleep(2.0)
        else:
            print("[APPROACH] No path found - direct approach")
            target_approach = target_pos - np.array([JAMMING_DISTANCE, 0, 0])
            self.leader_drone.goTo(target_approach, 0, 5.0, relative=False)

            follower_approach = target_approach - np.array([0.5, 0.5, 0.5])
            self.follower_drone.goTo(follower_approach, 0, 5.0, relative=False)

            self.timeHelper.sleep(5.0)

    def run_phase_jamming(self):
        """Phase 7: Jam communications"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.JAMMING.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.JAMMING.value)

        start_time = time.time()

        while time.time() - start_time < JAMMING_DURATION:
            # Update positions to track moving target
            target_pos = self.target_controller.get_current_position()

            leader_pos = target_pos + np.array([JAMMING_DISTANCE, 0, 0])
            follower_pos = target_pos + np.array([0, JAMMING_DISTANCE, 0])

            self.leader_drone.goTo(leader_pos, 0, 0.5, relative=False)
            self.follower_drone.goTo(follower_pos, 0, 0.5, relative=False)

            # Console output
            elapsed = time.time() - start_time
            remaining = JAMMING_DURATION - elapsed

            print(f"[JAMMING] Signal interference active... {remaining:.1f}s remaining")
            print(f"[JAMMING] Disrupting: 2.4GHz, 5.8GHz")
            print(f"[JAMMING] Target comms: BLOCKED")

            self.comm_manager.broadcast_jamming(True, [1, 2])

            self.timeHelper.sleep(1.0)

        self.comm_manager.broadcast_jamming(False)
        print("[JAMMING] Complete - target vulnerable!")

    def run_phase_neutralization(self):
        """Phase 8: Final attack"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.NEUTRALIZATION.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.NEUTRALIZATION.value)

        # Position above target
        target_pos = self.target_controller.get_current_position()
        attack_pos = target_pos + np.array([0, 0, NEUTRALIZATION_HEIGHT_OFFSET])

        print("[NEUTRALIZATION] Moving to attack position...")
        self.patrol_drone.goTo(attack_pos, 0, 2.0, relative=False)
        self.timeHelper.sleep(2.5)

        print("[NEUTRALIZATION] Target acquired!")
        print("[NEUTRALIZATION] Impact in 3... 2... 1...")
        self.timeHelper.sleep(1.0)

        print("\n" + "="*50)
        print("[SUCCESS] TARGET NEUTRALIZED!")
        print("="*50)

        # Stop enemy movement
        self.enemy_moving = False

    def run_phase_end(self):
        """Final phase: Land all drones"""
        print("\n" + "="*50)
        print(f"[PHASE] {MissionPhase.MISSION_END.value}")
        print("="*50)

        self.comm_manager.broadcast_phase(MissionPhase.MISSION_END.value)

        # Land all
        for cf in self.allcfs.crazyflies:
            cf.land(0.0, 3.0)
        self.timeHelper.sleep(4.0)

        # Disarm
        for cf in self.allcfs.crazyflies:
            cf.arm(False)

        self.print_mission_stats()

    def move_enemy_drone(self):
        """Background thread for enemy movement"""
        while self.enemy_moving:
            self.target_controller.move_to_next_position(0.5)
            self.timeHelper.sleep(0.5)

    def generate_search_pattern(self):
        """Generate search waypoints"""
        waypoints = []
        for y in np.arange(1.0, ARENA_Y_MAX, 1.5):
            waypoints.append(np.array([4.0, y, PATROL_HEIGHT]))
            waypoints.append(np.array([9.0, y, PATROL_HEIGHT]))
        return waypoints

    def print_mission_stats(self):
        """Print final statistics"""
        print("\n" + "="*50)
        print("MISSION STATISTICS")
        print("="*50)
        print("✓ Neutralisation coordonnée")
        print("✓ Attaque simultanée depuis plusieurs points")
        print("✓ Simulation de brouillage")
        print("✓ Répartition des rôles")
        print("✓ Suivi d'un leader")
        print("="*50)

    def run(self):
        """Main execution"""
        try:
            print("\n" + "="*60)
            print("SCENARIO 4: MOBILE TARGET WITH OBSTACLE AVOIDANCE")
            print("="*60)

            # Execute all phases
            self.run_phase_init()

            if self.run_phase_patrol():
                self.run_phase_detection()
                self.run_phase_communication()

                if self.run_phase_role_assignment():
                    self.run_phase_approach()
                    self.run_phase_jamming()
                    self.run_phase_neutralization()

            self.run_phase_end()

        except Exception as e:
            print(f"[ERROR] {e}")
            # Emergency landing
            for cf in self.allcfs.crazyflies:
                cf.land(0.0, 2.0)
            self.timeHelper.sleep(3.0)
            for cf in self.allcfs.crazyflies:
                cf.arm(False)

        finally:
            self.comm_manager.destroy_node()
            rclpy.shutdown()

# ============================================================================
# MAIN FUNCTION
# ============================================================================

def main():
    """Entry point"""
    scenario = Scenario4()
    scenario.run()

if __name__ == "__main__":
    main()
