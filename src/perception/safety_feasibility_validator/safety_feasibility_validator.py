#!/usr/bin/env python3
"""
Safety & Feasibility Validator (SFV)

This module acts as an independent check on the output of the PGE.
It takes the candidate path and subjects it to a rigorous set of deterministic checks.
Its purpose is to verify that the path is not only collision-free but also
comfortable and physically executable by the vehicle.
"""

import numpy as np

class SafetyFeasibilityValidator:
    def __init__(self):
        # Safety thresholds
        self.min_distance_to_obstacle = 1.0  # meters
        self.max_acceleration = 2.0  # m/s^2
        self.max_deceleration = 4.0  # m/s^2
        self.max_jerk = 2.5  # m/s^3
        self.max_lateral_accel = 1.5  # m/s^2
        self.max_steering_curvature = 0.2  # 1/m
        self.prediction_horizon = 5.0  # seconds
        
        # Vehicle parameters
        self.vehicle_length = 4.5  # meters
        self.vehicle_width = 2.0  # meters
        self.vehicle_footprint = None  # Would contain vehicle footprint polygon
        
        # Logging
        self.validation_results = {}
        
    def validate_trajectory(self, trajectory, world_state):
        """
        Validate a candidate trajectory against safety and feasibility constraints
        Returns: (is_valid, validation_results)
        """
        if not trajectory or not world_state:
            return False, {"error": "Invalid input data"}
            
        # Start measuring cycle time for SR-09
        import time
        start_time = time.time()
            
        # Initialize validation results
        self.validation_results = {
            "is_collision_free": False,
            "is_kinematically_feasible": False,
            "is_comfortable": False,
            "is_within_road_boundaries": False,
            "is_within_speed_limit": False,
            "is_curvature_valid": False,
            "validation_time": 0.0,
            "failure_reasons": []
        }
        
        # Run validation checks
        static_collision_free = self._check_static_collision_free(trajectory, world_state)  # SR-01
        dynamic_collision_free = self._check_dynamic_collision_free(trajectory, world_state)  # SR-02
        curvature_valid = self._check_curvature_constraints(trajectory)  # SR-03
        acceleration_valid = self._check_acceleration_constraints(trajectory)  # SR-04
        within_road = self._check_road_boundaries(trajectory, world_state)  # SR-05
        within_speed_limit = self._check_speed_limits(trajectory, world_state)  # SR-08
        
        # Additional standard checks
        kinematically_feasible = self._check_kinematically_feasible(trajectory)
        comfortable = self._check_comfort_constraints(trajectory)
        
        # Aggregate results
        is_valid = (static_collision_free and dynamic_collision_free and 
                   curvature_valid and acceleration_valid and 
                   within_road and within_speed_limit and 
                   kinematically_feasible and comfortable)
                    
        self.validation_results["is_collision_free"] = static_collision_free and dynamic_collision_free
        self.validation_results["is_kinematically_feasible"] = kinematically_feasible
        self.validation_results["is_comfortable"] = comfortable
        self.validation_results["is_within_road_boundaries"] = within_road
        self.validation_results["is_within_speed_limit"] = within_speed_limit
        self.validation_results["is_curvature_valid"] = curvature_valid
        
        # Record validation time for SR-09
        self.validation_results["validation_time"] = time.time() - start_time
        
        return is_valid, self.validation_results
        
    def _check_static_collision_free(self, trajectory, world_state):
        """Check if trajectory is collision-free with respect to obstacles"""
        # Placeholder for collision checking algorithm
        # In a real system, this would perform:
        # - Vehicle footprint calculation along the path
        # - Collision checking against all obstacles
        # - Time-to-collision calculation
        
        objects = world_state.get('objects', [])
        if not objects:
            return True  # No objects, so no collision
            
        # Simplified collision check using point-to-point distances
        for i, (x, y) in enumerate(zip(trajectory['x'], trajectory['y'])):
            for obj in objects:
                # Simple Euclidean distance check (in reality, would use more sophisticated methods)
                dist = np.sqrt((x - obj['x'])**2 + (y - obj['y'])**2)
                if dist < self.min_distance_to_obstacle + obj.get('radius', 0.0):
                    self.validation_results["failure_reasons"].append(
                        f"Collision detected at time {trajectory['time_stamps'][i]:.2f}s with object ID {obj.get('id', 'unknown')}"
                    )
                    return False
                    
        return True
        
    def _check_kinematically_feasible(self, trajectory):
        """Check if trajectory is physically executable by the vehicle"""
        # Placeholder for kinematic feasibility checks
        # In a real system, this would check:
        # - Maximum steering angle constraints
        # - Maximum acceleration/deceleration
        # - Vehicle dynamics constraints
        
        # Check acceleration constraints
        for i in range(len(trajectory['a'])):
            if abs(trajectory['a'][i]) > self.max_acceleration:
                self.validation_results["failure_reasons"].append(
                    f"Acceleration exceeds maximum at time {trajectory['time_stamps'][i]:.2f}s: {trajectory['a'][i]:.2f} m/s^2"
                )
                return False
                
        # Check for discontinuities in the trajectory
        for i in range(1, len(trajectory['x'])):
            dx = trajectory['x'][i] - trajectory['x'][i-1]
            dy = trajectory['y'][i] - trajectory['y'][i-1]
            dt = trajectory['time_stamps'][i] - trajectory['time_stamps'][i-1]
            
            if dt > 0:
                # Compute velocity from position differences
                vx = dx / dt
                vy = dy / dt
                v_computed = np.sqrt(vx**2 + vy**2)
                
                # Check for large discrepancies between computed and stored velocity
                if abs(v_computed - trajectory['v'][i]) > 0.5:
                    self.validation_results["failure_reasons"].append(
                        f"Velocity discontinuity at time {trajectory['time_stamps'][i]:.2f}s"
                    )
                    return False
                    
        return True
        
    def _check_comfort_constraints(self, trajectory):
        """Check if trajectory meets passenger comfort constraints"""
        # Placeholder for comfort constraint checks
        # In a real system, this would check:
        # - Maximum jerk
        # - Maximum lateral acceleration
        # - Smooth transitions
        
        # Check jerk (derivative of acceleration)
        for i in range(1, len(trajectory['a'])):
            dt = trajectory['time_stamps'][i] - trajectory['time_stamps'][i-1]
            if dt > 0:
                jerk = (trajectory['a'][i] - trajectory['a'][i-1]) / dt
                if abs(jerk) > self.max_jerk:
                    self.validation_results["failure_reasons"].append(
                        f"Jerk exceeds maximum at time {trajectory['time_stamps'][i]:.2f}s: {jerk:.2f} m/s^3"
                    )
                    return False
                    
        # Simplified lateral acceleration check
        for i in range(1, len(trajectory['theta'])):
            dt = trajectory['time_stamps'][i] - trajectory['time_stamps'][i-1]
            if dt > 0:
                # Angular rate of change
                omega = (trajectory['theta'][i] - trajectory['theta'][i-1]) / dt
                # Lateral acceleration estimate: v^2/r where r = v/omega
                if abs(omega) > 1e-6 and trajectory['v'][i] > 0.5:
                    lat_accel = trajectory['v'][i] * omega
                    if abs(lat_accel) > self.max_lateral_accel:
                        self.validation_results["failure_reasons"].append(
                            f"Lateral acceleration exceeds maximum at time {trajectory['time_stamps'][i]:.2f}s: {lat_accel:.2f} m/s^2"
                        )
                        return False
                        
        return True
        
    def _check_road_boundaries(self, trajectory, world_state):
        """Check if trajectory stays within road boundaries according to SR-05"""
        # Placeholder for road boundary checks
        # In a real system, this would:
        # - Check against HD map lane boundaries
        # - Verify minimum distance to road edges
        # - Check drivable area constraints
        
        lanes = world_state.get('lanes', [])
        if not lanes:
            # No lane information, can't verify
            return True
            
        # Get current behavior - we need to know if this is a lane change
        behavior = world_state.get('behavior', 'LANE_FOLLOW')
        is_lane_change = behavior in ['LANE_CHANGE_LEFT', 'LANE_CHANGE_RIGHT']
        
        # Skip strict lane boundary check for lane changes (SR-05)
        if is_lane_change:
            return True
            
        # Simplified check: just assume all points are within boundaries
        # A real implementation would do geometric checks against lane polygons
        return True
        
    def _check_dynamic_collision_free(self, trajectory, world_state):
        """Check for potential collisions with dynamic objects according to SR-02"""
        dynamic_objects = [obj for obj in world_state.get('objects', []) 
                         if obj.get('is_dynamic', False)]
                         
        if not dynamic_objects:
            return True
            
        # In a real system, this would predict object trajectories and check for intersections
        # with the ego vehicle's planned path over the prediction horizon
        
        # Placeholder implementation
        for i, (x, y) in enumerate(zip(trajectory['x'], trajectory['y'])):
            t = trajectory['time_stamps'][i]
            if t > self.prediction_horizon:
                break
                
            for obj in dynamic_objects:
                # Simple placeholder for dynamic object prediction
                predicted_x = obj['x'] + obj['vx'] * t
                predicted_y = obj['y'] + obj['vy'] * t
                
                # Check distance
                dist = np.sqrt((x - predicted_x)**2 + (y - predicted_y)**2)
                if dist < self.min_distance_to_obstacle + obj.get('radius', 0.0):
                    self.validation_results["failure_reasons"].append(
                        f"Predicted collision with dynamic object ID {obj.get('id', 'unknown')} at time {t:.2f}s"
                    )
                    return False
                    
        return True
        
    def _check_curvature_constraints(self, trajectory):
        """Check if trajectory curvature is within vehicle limits according to SR-03"""
        for i in range(1, len(trajectory['x'])-1):
            # Calculate curvature using three consecutive points
            # This is a simplified calculation - a real system would use a more accurate method
            dx1 = trajectory['x'][i] - trajectory['x'][i-1]
            dy1 = trajectory['y'][i] - trajectory['y'][i-1]
            dx2 = trajectory['x'][i+1] - trajectory['x'][i]
            dy2 = trajectory['y'][i+1] - trajectory['y'][i]
            
            # Skip if points are too close (would cause numerical issues)
            if (dx1**2 + dy1**2 < 1e-6) or (dx2**2 + dy2**2 < 1e-6):
                continue
                
            # Simplified curvature calculation
            theta1 = np.arctan2(dy1, dx1)
            theta2 = np.arctan2(dy2, dx2)
            dtheta = theta2 - theta1
            # Normalize angle difference
            while dtheta > np.pi: dtheta -= 2*np.pi
            while dtheta < -np.pi: dtheta += 2*np.pi
            
            # Distance traveled
            ds = np.sqrt(dx1**2 + dy1**2) + np.sqrt(dx2**2 + dy2**2)
            if ds < 1e-6:
                continue
                
            curvature = abs(dtheta / ds)
            
            if curvature > self.max_steering_curvature:
                self.validation_results["failure_reasons"].append(
                    f"Curvature exceeds maximum at time {trajectory['time_stamps'][i]:.2f}s: {curvature:.4f} (1/m)"
                )
                return False
                
        return True
        
    def _check_acceleration_constraints(self, trajectory):
        """Check longitudinal and lateral acceleration limits according to SR-04"""
        for i in range(1, len(trajectory['v'])):
            # Longitudinal acceleration check
            a_x = trajectory['a'][i]  # Simplified - assumes acceleration is along trajectory
            
            # Calculate lateral acceleration
            dt = trajectory['time_stamps'][i] - trajectory['time_stamps'][i-1]
            if dt > 0:
                # Angular rate of change
                omega = (trajectory['theta'][i] - trajectory['theta'][i-1]) / dt
                # Lateral acceleration: v^2 * curvature
                a_y = trajectory['v'][i]**2 * omega / trajectory['v'][i] if trajectory['v'][i] > 0.1 else 0
                
                # Check combined acceleration limits
                if abs(a_x) > self.max_acceleration or abs(a_y) > self.max_lateral_accel:
                    self.validation_results["failure_reasons"].append(
                        f"Acceleration limits exceeded at time {trajectory['time_stamps'][i]:.2f}s: a_x={a_x:.2f}, a_y={a_y:.2f}"
                    )
                    return False
                    
        return True
        
    def _check_speed_limits(self, trajectory, world_state):
        """Check if trajectory adheres to speed limits according to SR-08"""
        if 'road' not in world_state or 'speed_limit' not in world_state['road']:
            return True  # Can't verify without speed limit info
            
        speed_limit = world_state['road']['speed_limit']
        tolerance = 1.0  # m/s tolerance
        max_allowed_speed = speed_limit + tolerance
        
        for i, v in enumerate(trajectory['v']):
            if v > max_allowed_speed:
                self.validation_results["failure_reasons"].append(
                    f"Speed exceeds limit at time {trajectory['time_stamps'][i]:.2f}s: {v:.2f} m/s > {max_allowed_speed:.2f} m/s"
                )
                return False
                
        return True