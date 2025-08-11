#!/usr/bin/env python3
"""
World Model Interface (WMI)

This module is the sole entry point for all external data required for planning.
It subscribes to data from other systems like perception, localization, and HD maps.
Its primary role is to aggregate, time-synchronize, and validate input data,
presenting a unified "world view" to the planning modules.
"""

class WorldModelInterface:
    def __init__(self):
        self.perception_data = None
        self.localization_data = None
        self.hd_map_data = None
        self.traffic_light_data = None
        self.stale_data_threshold = 0.5  # seconds
        
    def update_perception(self, data):
        """Update perception data from sensors"""
        self.perception_data = data
        
    def update_localization(self, data):
        """Update vehicle localization data"""
        self.localization_data = data
        
    def update_hd_map(self, data):
        """Update HD map data around current location"""
        self.hd_map_data = data
        
    def update_traffic_lights(self, data):
        """Update traffic light status data"""
        self.traffic_light_data = data
        
    def get_synchronized_world_state(self):
        """
        Aggregate all data sources, perform time synchronization,
        and return a validated world state
        """
        # Placeholder for time synchronization logic
        if not all([self.perception_data, self.localization_data, self.hd_map_data]):
            return None
            
        # Perform data validation
        if not self._validate_data():
            return None
            
        # Create synchronized world view
        world_state = {
            'timestamp': self.localization_data.timestamp,
            'ego_vehicle': self.localization_data.vehicle_state,
            'objects': self.perception_data.objects,
            'lanes': self.hd_map_data.lanes,
            'traffic_lights': self.traffic_light_data
        }
        
        return world_state
        
    def _validate_data(self):
        """Validate that all data is consistent and within expected bounds"""
        # Check for stale data (SR-07)
        if not self._check_data_freshness(self.perception_data.timestamp, self.stale_data_threshold):
            return False
        if not self._check_data_freshness(self.localization_data.timestamp, self.stale_data_threshold):
            return False
        if not self._check_data_freshness(self.hd_map_data.timestamp, self.stale_data_threshold):
            return False
            
        return True
        
    def _check_data_freshness(self, timestamp, threshold):
        """Check if data is fresh enough according to SR-07"""
        import time
        current_time = time.time()
        return (current_time - timestamp) <= threshold
        
    def measure_cycle_time(self, start_time):
        """Measure the time taken for the planning cycle according to SR-09"""
        import time
        cycle_time = time.time() - start_time
        max_cycle_time = 0.1  # 100ms
        
        # Log if cycle time exceeds threshold
        if cycle_time > max_cycle_time:
            print(f"Warning: Planning cycle time {cycle_time*1000:.2f}ms exceeds maximum {max_cycle_time*1000}ms")