import numpy as np
import matplotlib.pyplot as plt
from collections import deque
import time


class TimeBasedMovingAverageFilter:
    def __init__(self, window_size_seconds):
        self.window_size_seconds = window_size_seconds
        self.data_points = deque()
        self.timestamps = deque()

    def update(self, new_data_point, new_timestamp):
        """
        Updates the filter with a new data point and its timestamp.
        
        Parameters:
        - new_data_point: The new data point to add.
        - new_timestamp: The timestamp of the new data point.
        
        Returns:
        - The current moving average after adding the new data point.
        """
        # Add the new data point and its timestamp to the buffers
        self.data_points.append(new_data_point)
        self.timestamps.append(new_timestamp)
        
        # Remove old data points that are outside the time window
        while self.timestamps and new_timestamp - self.timestamps[0] > self.window_size_seconds:
            self.data_points.popleft()
            self.timestamps.popleft()
        
        # Calculate and return the moving average
        return sum(self.data_points) / len(self.data_points)

if __name__ == "__main__":
    # Generate a noisy signal for demonstration
    np.random.seed(0) # for reproducibility
    t = np.linspace(0, 1, 1000) # time vector
    original_signal = np.sin(2 * np.pi * 5 * t) # 5 Hz sine wave
    noisy_signal = original_signal + np.random.normal(0, 0.5, t.shape) # add noise

    # Example usage
    window_size_seconds = 0.1  # 100 milliseconds window
    filter = TimeBasedMovingAverageFilter(window_size_seconds)

    # Simulate receiving data points one by one with timestamps
    simulated_timestamps = np.linspace(0, 1, 1000)  # simulate 1 second of data
    simulated_data_points = noisy_signal  # using the previously generated noisy signal

    # Apply the filter to each data point
    smoothed_signal_time_based = [filter.update(data_point, timestamp) for data_point, timestamp in zip(simulated_data_points, simulated_timestamps)]

    # Plotting the original, noisy, and smoothed signals with time-based moving average
    plt.figure(figsize=(14, 7))
    plt.plot(simulated_timestamps, original_signal, label='Original Signal')
    plt.plot(simulated_timestamps, noisy_signal, label='Noisy Signal', alpha=0.5)
    plt.plot(simulated_timestamps, smoothed_signal_time_based, label='Time-Based Smoothed Signal', linewidth=2)
    plt.legend()
    plt.title('Time-Based Moving Average Filter')
    plt.xlabel('Time')
    plt.ylabel('Amplitude')
    plt.show()
