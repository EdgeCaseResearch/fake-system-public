#!/usr/bin/env python3
"""
Trajectory Publisher (TP)

Once a path has been validated by the SFV, this module performs final formatting
and publishes it to the downstream vehicle control system. It also includes
mechanisms to ensure the integrity of the published message.
"""

import hashlib
import json
import time

class TrajectoryPublisher:
    def __init__(self):
        self.last_published_timestamp = 0
        self.sequence_number = 0
        self.publish_rate = 10  # Hz
        self.min_publish_interval = 1.0 / self.publish_rate
        self.last_trajectory_hash = None
        self.cycle_start_time = None
        self.max_cycle_time = 0.1  # 100ms for SR-09
        
    def publish_trajectory(self, trajectory, validation_result):
        """
        Format and publish a validated trajectory to the vehicle control system
        
        Args:
            trajectory: The validated trajectory to publish
            validation_result: Results from the SFV validation
            
        Returns:
            success: Boolean indicating if publication was successful
        """
        if not trajectory or not validation_result:
            return False
            
        # Only publish if trajectory is valid
        is_valid = validation_result[0]
        if not is_valid:
            # Don't publish invalid trajectories
            print("Cannot publish invalid trajectory")
            return False
            
        # Check if enough time has passed since last publication
        current_time = time.time()
        if current_time - self.last_published_timestamp < self.min_publish_interval:
            # Skip publication - too soon since last publish
            return False
            
        # Format trajectory for publication
        formatted_trajectory = self._format_trajectory(trajectory)
        
        # Check total cycle time (SR-09)
        if self.cycle_start_time is not None:
            cycle_time = current_time - self.cycle_start_time
            if cycle_time > self.max_cycle_time:
                print(f"Warning: Planning cycle time {cycle_time*1000:.2f}ms exceeds maximum {self.max_cycle_time*1000}ms")
            
        # Calculate checksum for data integrity (SR-10)
        trajectory_hash = self._calculate_checksum(formatted_trajectory)
        
        # Check if trajectory is different from last published one
        if trajectory_hash == self.last_trajectory_hash:
            # Skip publication - identical to last trajectory
            return False
            
        # Add metadata
        formatted_trajectory["header"] = {
            "sequence": self.sequence_number,
            "timestamp": current_time,
            "checksum": trajectory_hash  # SR-10
        }
        
        # Publish to control system
        success = self._send_to_control_system(formatted_trajectory)
        
        if success:
            # Update state
            self.last_published_timestamp = current_time
            self.sequence_number += 1
            self.last_trajectory_hash = trajectory_hash
            
        return success
        
    def _format_trajectory(self, trajectory):
        """Format the trajectory data for the control system"""
        # Convert numpy arrays to lists for JSON serialization
        formatted = {
            "x": trajectory['x'].tolist(),
            "y": trajectory['y'].tolist(),
            "theta": trajectory['theta'].tolist(),
            "v": trajectory['v'].tolist(),
            "a": trajectory['a'].tolist(),
            "time_stamps": trajectory['time_stamps'].tolist(),
            "metadata": {
                "planning_timestamp": time.time(),
                "trajectory_duration": trajectory['time_stamps'][-1],
                "points_count": len(trajectory['x'])
            }
        }
        
        return formatted
        
    def _calculate_checksum(self, formatted_trajectory):
        """Calculate a checksum for data integrity verification according to SR-10"""
        # Convert to string and hash
        data_str = json.dumps(formatted_trajectory, sort_keys=True)
        return hashlib.sha256(data_str.encode()).hexdigest()
        
    def _send_to_control_system(self, formatted_trajectory):
        """Send the formatted trajectory to the vehicle control system"""
        # Placeholder for actual publication mechanism
        # In a real system, this would use:
        # - ROS publisher
        # - ZeroMQ
        # - Custom IPC/network protocol
        # - etc.
        
        # Simulate successful publication
        print(f"Trajectory with {formatted_trajectory['metadata']['points_count']} points published")
        return True
        
    def start_cycle_timer(self):
        """Start timing the planning cycle for SR-09"""
        self.cycle_start_time = time.time()
        
    def verify_message_integrity(self, received_message):
        """Verify the integrity of a received message using the checksum (SR-10)"""
        if not received_message or "header" not in received_message or "checksum" not in received_message["header"]:
            return False
            
        # Extract the checksum from the header
        received_checksum = received_message["header"].pop("checksum")
        
        # Calculate the checksum of the received message (without the checksum field)
        calculated_checksum = self._calculate_checksum(received_message)
        
        # Put the checksum back
        received_message["header"]["checksum"] = received_checksum
        
        # Compare checksums
        return received_checksum == calculated_checksum