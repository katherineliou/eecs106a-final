import numpy as np
from geometry_msgs.msg import PointStamped

class TrajectorySubscriber(Node):
    def __init__(self):
        self.positions = []  # To store positions (X, Y, Z)
        self.timestamps = []  # To store timestamps of when the positions were recorded

    def add_position(self, position, timestamp):
        """Adds a new position and its timestamp to the trajectory."""
        self.positions.append(position)
        self.timestamps.append(timestamp)

    def calculate_velocity(self):
        """Calculates the velocity based on the change in position over time."""
        if len(self.positions) < 2:
            return None  # Not enough data to calculate velocity
        
        velocities = []
        for i in range(1, len(self.positions)):
            # Get the change in position (Delta X, Delta Y, Delta Z)
            delta_position = np.array(self.positions[i]) - np.array(self.positions[i - 1])
            # Get the change in time (Delta t)
            delta_time = self.timestamps[i] - self.timestamps[i - 1]
            
            if delta_time > 0:
                velocity = delta_position / delta_time
                velocities.append(velocity)
        
        # Return the average velocity (if applicable)
        if velocities:
            return np.mean(velocities, axis=0)
        return None

    def calculate_acceleration(self):
        """Calculates the acceleration based on the change in velocity over time."""
        if len(self.positions) < 3:
            return None  # Not enough data to calculate acceleration
        
        velocities = []
        accelerations = []
        for i in range(1, len(self.positions)):
            # Calculate velocity between two points
            delta_position = np.array(self.positions[i]) - np.array(self.positions[i - 1])
            delta_time = self.timestamps[i] - self.timestamps[i - 1]
            if delta_time > 0:
                velocity = delta_position / delta_time
                velocities.append(velocity)
        
        # Calculate acceleration from velocity changes
        for i in range(1, len(velocities)):
            delta_velocity = velocities[i] - velocities[i - 1]
            delta_time = self.timestamps[i + 1] - self.timestamps[i]
            if delta_time > 0:
                acceleration = delta_velocity / delta_time
                accelerations.append(acceleration)

        if accelerations:
            return np.mean(accelerations, axis=0)
        return None

    def predict_future_position(self, future_time):
        """Predicts the future position of the object based on current velocity and acceleration."""
        velocity = self.calculate_velocity()
        acceleration = self.calculate_acceleration()
        
        if velocity is None or acceleration is None:
            return None  # Can't predict without velocity or acceleration
        
        # Get the last recorded position and timestamp
        last_position = np.array(self.positions[-1])
        last_timestamp = self.timestamps[-1]
        
        # Calculate the time difference from the last timestamp to the future time
        delta_time = future_time - last_timestamp
        
        # Predict the future position using the equations of motion
        predicted_position = last_position + velocity * delta_time + 0.5 * acceleration * delta_time ** 2
        return predicted_position
