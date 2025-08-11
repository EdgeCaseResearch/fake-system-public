#!/usr/bin/env python3
"""
Path Generation Engine (PGE)

This is the core algorithmic module. It takes the tactical decision from the BP
and the detailed world state to compute a kinematically plausible, collision-free path.
This path is often represented as a sequence of waypoints (x,y,theta,v) over a
short time horizon.
"""

import numpy as np

class PathGenerationEngine:
    def __init__(self):
        self.planning_horizon = 5.0  # seconds
        self.time_step = 0.1  # seconds
        self.max_acceleration = 2.0  # m/s^2
        self.max_deceleration = 4.0  # m/s^2
        self.max_lateral_accel = 1.5  # m/s^2
        self.obstacle_prediction_horizon = 5.0  # seconds (for SR-02)
        self.speed_limit_tolerance = 1.0  # m/s
        
    def generate_path(self, world_state, behavior_params):
        """
        Generate a kinematically feasible, collision-free path based on
        the world state and the requested behavior
        """
        if not world_state or not behavior_params:
            return self._emergency_stop_trajectory(world_state)
            
        behavior = behavior_params.get("behavior", "LANE_FOLLOW")
        
        # Determine the path based on behavior
        if behavior == "LANE_FOLLOW":
            trajectory = self._generate_lane_follow_path(world_state, behavior_params)
        elif behavior == "LANE_CHANGE_LEFT":
            trajectory = self._generate_lane_change_path(world_state, behavior_params, "left")
        elif behavior == "LANE_CHANGE_RIGHT":
            trajectory = self._generate_lane_change_path(world_state, behavior_params, "right")
        elif behavior == "STOP_FOR_TRAFFIC_LIGHT" or behavior == "STOP_FOR_STOP_SIGN":
            trajectory = self._generate_stop_path(world_state, behavior_params)
        elif behavior == "MINIMAL_RISK_CONDITION":
            trajectory = self._generate_minimal_risk_condition_path(world_state)
        else:
            # Default to emergency stop for any unhandled behavior
            return self._emergency_stop_trajectory(world_state)
            
        # Apply safety checks before returning the trajectory
        trajectory = self._avoid_static_obstacles(trajectory, world_state)  # SR-01
        trajectory = self._avoid_dynamic_obstacles(trajectory, world_state)  # SR-02
        trajectory = self._enforce_lane_boundaries(trajectory, world_state, behavior)  # SR-05
        trajectory = self._enforce_speed_limits(trajectory, world_state)  # SR-08
        
        return trajectory
    
    def _generate_lane_follow_path(self, world_state, behavior_params):
        """Generate a path that follows the current lane"""
        # Placeholder for lane following algorithm
        # In a real system, this might use various techniques:
        # - Pure pursuit
        # - Stanley controller
        # - MPC (Model Predictive Control)
        # - Optimization-based approaches
        
        ego_state = world_state.get('ego_vehicle')
        target_speed = behavior_params.get('target_speed', 0.0)
        
        # Number of points in the trajectory
        n_points = int(self.planning_horizon / self.time_step)
        
        # Initialize trajectory
        trajectory = {
            'x': np.zeros(n_points),
            'y': np.zeros(n_points),
            'theta': np.zeros(n_points),
            'v': np.zeros(n_points),
            'a': np.zeros(n_points),
            'time_stamps': np.zeros(n_points)
        }
        
        # Placeholder: In a real system, this would contain the actual path planning logic
        # Here we just create a dummy straight-line path for visualization
        for i in range(n_points):
            t = i * self.time_step
            trajectory['x'][i] = ego_state['x'] + ego_state['v'] * t * np.cos(ego_state['theta'])
            trajectory['y'][i] = ego_state['y'] + ego_state['v'] * t * np.sin(ego_state['theta'])
            trajectory['theta'][i] = ego_state['theta']
            
            # Simple speed profile that maintains or approaches target speed
            if i == 0:
                trajectory['v'][i] = ego_state['v']
            else:
                speed_diff = target_speed - trajectory['v'][i-1]
                if abs(speed_diff) < 0.1:
                    # Maintain speed
                    trajectory['v'][i] = trajectory['v'][i-1]
                    trajectory['a'][i] = 0.0
                elif speed_diff > 0:
                    # Accelerate
                    accel = min(self.max_acceleration, speed_diff/self.time_step)
                    trajectory['v'][i] = trajectory['v'][i-1] + accel * self.time_step
                    trajectory['a'][i] = accel
                else:
                    # Decelerate
                    decel = min(self.max_deceleration, -speed_diff/self.time_step)
                    trajectory['v'][i] = max(0.0, trajectory['v'][i-1] - decel * self.time_step)
                    trajectory['a'][i] = -decel
                    
            trajectory['time_stamps'][i] = t
            
        return trajectory
        
    def _generate_lane_change_path(self, world_state, behavior_params, direction):
        """Generate a path for changing lanes"""
        # Placeholder for lane change path generation
        # This would use more sophisticated algorithms in a real system
        return self._generate_lane_follow_path(world_state, behavior_params)
        
    def _generate_stop_path(self, world_state, behavior_params):
        """Generate a path that brings the vehicle to a stop at a specific location"""
        # Placeholder for stop path generation
        ego_state = world_state.get('ego_vehicle')
        
        # Number of points in the trajectory
        n_points = int(self.planning_horizon / self.time_step)
        
        # Initialize trajectory
        trajectory = {
            'x': np.zeros(n_points),
            'y': np.zeros(n_points),
            'theta': np.zeros(n_points),
            'v': np.zeros(n_points),
            'a': np.zeros(n_points),
            'time_stamps': np.zeros(n_points)
        }
        
        # Simple deceleration profile
        initial_speed = ego_state['v']
        decel = min(self.max_deceleration, initial_speed / (n_points * self.time_step))
        
        for i in range(n_points):
            t = i * self.time_step
            
            # Speed profile with constant deceleration
            if i == 0:
                trajectory['v'][i] = initial_speed
            else:
                trajectory['v'][i] = max(0.0, initial_speed - decel * t)
                
            trajectory['a'][i] = -decel if trajectory['v'][i] > 0 else 0.0
            
            # Position based on deceleration
            distance = initial_speed * t - 0.5 * decel * t * t
            trajectory['x'][i] = ego_state['x'] + distance * np.cos(ego_state['theta'])
            trajectory['y'][i] = ego_state['y'] + distance * np.sin(ego_state['theta'])
            trajectory['theta'][i] = ego_state['theta']
            trajectory['time_stamps'][i] = t
            
        return trajectory
        
    def _emergency_stop_trajectory(self, world_state):
        """Generate an emergency stop trajectory"""
        # Maximum deceleration path
        if not world_state:
            # If we don't have world state, return empty trajectory
            return {
                'x': np.array([]),
                'y': np.array([]),
                'theta': np.array([]),
                'v': np.array([]),
                'a': np.array([]),
                'time_stamps': np.array([])
            }
            
        return self._generate_stop_path(world_state, {"target_speed": 0.0})
        
    def _generate_minimal_risk_condition_path(self, world_state):
        """Generate a minimal risk condition path according to SR-06"""
        # For this demo, MRC is just a controlled stop in the current lane
        return self._generate_stop_path(world_state, {"target_speed": 0.0})
        
    def _avoid_static_obstacles(self, trajectory, world_state):
        """Avoid static obstacles according to SR-01"""
        # In a real system, this would check for intersections with static obstacle bounding boxes
        # and modify the trajectory if needed
        return trajectory
        
    def _avoid_dynamic_obstacles(self, trajectory, world_state):
        """Avoid dynamic obstacles according to SR-02"""
        # In a real system, this would predict obstacle motion over the time horizon
        # and check for potential collisions
        return trajectory
        
    def _enforce_lane_boundaries(self, trajectory, world_state, behavior):
        """Enforce lane boundaries according to SR-05"""
        # Skip this check for lane change behaviors
        if behavior == "LANE_CHANGE_LEFT" or behavior == "LANE_CHANGE_RIGHT":
            return trajectory
            
        # In a real system, this would ensure the trajectory stays within lane boundaries
        return trajectory
        
    def _enforce_speed_limits(self, trajectory, world_state):
        """Enforce speed limits according to SR-08"""
        if 'road' not in world_state or 'speed_limit' not in world_state['road']:
            return trajectory
            
        speed_limit = world_state['road']['speed_limit']
        max_allowed_speed = speed_limit + self.speed_limit_tolerance
        
        # Cap speeds in the trajectory
        for i in range(len(trajectory['v'])):
            if trajectory['v'][i] > max_allowed_speed:
                trajectory['v'][i] = max_allowed_speed
                
        return trajectory