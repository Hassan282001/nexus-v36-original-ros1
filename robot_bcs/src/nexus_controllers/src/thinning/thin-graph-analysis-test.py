#!/usr/bin/env python
import unittest
from unittest.mock import MagicMock, patch
from thin_graph_analysis import Thinner  # Adjust the import path to match your project structure
from nexus_msgs.msg import objectPoints, objectPoint  # Adjust with your actual message types

def getObjectPoints(coordinates, ids):
    mock_msg = objectPoints()
    mock_msg.boxes = []

    for i, (c, id) in enumerate(zip(coordinates, ids)):
        point = objectPoint()
        point.base = [c[0], c[1], 0]
        point.id = id
        mock_msg.boxes.append(point)
    return mock_msg

def run(thinner, mock_msg, outofframe_msg):
    before_state = thinner.state
    before_proce = thinner.processed
        
    thinner.process_crops(mock_msg, outofframe_msg) 

    after_state = thinner.state
    after_proce = thinner.processed

    return (before_state, before_proce), (after_state, after_proce)

class TestThinnerProcessCrops(unittest.TestCase):
    def setUp(self):
        # Initialize the Thinner instance with a mock thin_distance
        self.thinner = Thinner(thin_distance=0.2, minimum_distance=0.2, inter_row_distance=0.1)
        # Mock the publisher to avoid actual ROS topic interactions
        self.thinner.publisher = MagicMock()

    def assertStateAndProcessed(self, after_info, expected_state_values, expected_processed_values):
        state_dict, processed_dict = after_info
        self.assertCountEqual(state_dict.keys(), expected_state_values.keys())
        self.assertCountEqual(processed_dict.keys(), expected_processed_values.keys())
        for key, expected_value in expected_state_values.items():
            self.assertEqual(state_dict.get(key), expected_value, f"State value mismatch for key {key}")
        for key, expected_value in expected_processed_values.items():
            self.assertEqual(processed_dict.get(key), expected_value, f"Processed value mismatch for key {key}")

    def test_points_survive(self):
        mock_msg = getObjectPoints([[0,0], [1,0]], [0,1])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)
        self.assertStateAndProcessed(after_info, {0: False, 1: False}, {0: False, 1: False})

    def test_first_point_survives(self):
        mock_msg = getObjectPoints([[0,0], [0.1,0]], [0,1])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)
        self.assertStateAndProcessed(after_info, {0: False, 1: True}, {0: False, 1: False})

    def test_first_point_survives_processed_twice(self):
        mock_msg = getObjectPoints([[0,0], [0.1,0]], [0,1])
        outofframe_msg = getObjectPoints([], [])
        run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {0: False, 1: True}, {0: False, 1: False})

    def test_processed_outofframe_firstpoint_removal(self):
        mock_msg = getObjectPoints([[0,0], [0.1,0]], [0,1])
        outofframe_msg = getObjectPoints([], [])
        run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed

        outofframe_msg = getObjectPoints([[0,0]], [0])
        mock_msg = getObjectPoints([[0,0], [0.1,0]], [0,1])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        
        self.assertStateAndProcessed(after_info, {0:False, 1: True}, {0: True, 1: False})

        outofframe_msg = getObjectPoints([[0,0], [0.1,0]], [0,1])
        mock_msg = getObjectPoints([[0,0], [0.1,0]], [0,1])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {0:False, 1: True}, {0: True, 1: True})
        
        outofframe_msg = getObjectPoints([[0.1,0]], [1])
        mock_msg = getObjectPoints([[0.1,0]], [1])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {1: True}, {1: True})

    def test_first_point_survives_processed_twice_with_twice_removal(self):
        mock_msg = getObjectPoints([[0,0], [0.1,0], [0.15, 0]], [0,1,2])
        outofframe_msg = getObjectPoints([], [])
        run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        
        mock_msg = getObjectPoints([[0,0], [0.1,0], [0.15, 0]], [0,1,2])
        outofframe_msg = getObjectPoints([[0,0]], [0])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {0:False, 1: True, 2: True}, {0:True, 1: False, 2: False})

        mock_msg = getObjectPoints([[0.1,0], [0.15, 0]], [1,2])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {1: True, 2: True}, {1: False, 2: False})

        mock_msg = getObjectPoints([[0.1,0], [0.15, 0]], [1,2])
        outofframe_msg = getObjectPoints([[0.1,0]], [1])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {1: True, 2: True}, {1: True, 2: False})
        
        mock_msg = getObjectPoints([[0.1,0], [0.15, 0]], [1,2])
        outofframe_msg = getObjectPoints([[0.1,0], [0.15, 0]], [1,2])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {1: True, 2: True}, {1: True, 2: True})

        mock_msg = getObjectPoints([[0.15, 0]], [2])
        outofframe_msg = getObjectPoints([[0.15, 0]], [2])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # Second run
        self.assertStateAndProcessed(after_info, {2: True}, {2: True})
    
    def test_two_row_threepoint(self):
        mock_msg = getObjectPoints([[0, 0], [0.1, -0.2], [0.15, 0]], [0, 1, 2])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: False, 2: True}, {0:False, 1: False, 2: False})

    def test_one_row_staggered_threepoint(self):
        mock_msg = getObjectPoints([[0, 0], [0.1, -0.09], [0.15, 0]], [0, 1, 2])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: True, 2: True}, {0: False, 1: False, 2: False})
    
    def test_two_row_staggered(self):
        mock_msg = getObjectPoints([[0, 0], [0.1, -0.15], [0.25, 0], [0.35, -0.15]], [0, 1, 2, 3])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: False, 2: False, 3: False}, {0: False, 1: False, 2: False, 3: False})
        
    def test_two_row_staggered2(self):
        mock_msg = getObjectPoints([[0, 0], [0.1, -0.15], [0.15, 0], [0.25, -0.15]], [0, 1, 2, 3])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: False, 2: True, 3: True}, {0: False, 1: False, 2: False, 3: False})
        
    def test_three_row_staggered(self):
        mock_msg = getObjectPoints([[0, 0], [0.1, 0], [0.25, 0],
                                    [0.1, 0.15], [0.2, 0.15], [0.35, 0.15],
                                    [0.2, -0.15], [0.3, -0.15], [0.45, -0.15]], 
                                    [0, 1, 2, 
                                     3, 4, 5,
                                     6, 7, 8])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: True, 2: False, 3: False, 4: True, 5: False, 6: False, 7: True, 8: False}, {0: False, 1: False, 2: False, 3: False, 4: False, 5: False, 6: False, 7: False, 8: False})
        
    def test_three_row_staggered_with_deletion(self):
        mock_msg = getObjectPoints([[0, 0], [0.1, 0], [0.25, 0],
                                    [0.1, 0.15], [0.2, 0.15], [0.35, 0.15],
                                    [0.2, -0.15], [0.3, -0.15], [0.45, -0.15]], 
                                    [0, 1, 2, 
                                     3, 4, 5,
                                     6, 7, 8])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: True, 2: False, 3: False, 4: True, 5: False, 6: False, 7: True, 8: False}, {0: False, 1: False, 2: False, 3: False, 4: False, 5: False, 6: False, 7: False, 8: False})
        
        mock_msg = getObjectPoints([[0.1, 0], [0.25, 0],
                                    [0.2, 0.15], [0.35, 0.15],
                                    [0.3, -0.15], [0.45, -0.15]], 
                                    [1, 2, 
                                     4, 5,
                                     7, 8])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {1: True, 2: False, 4: True, 5: False, 7: True, 8: False}, {1: False, 2: False, 4: False, 5: False, 7: False, 8: False})
    
    def test_removing_intermediate(self):

        # Initialize the Thinner instance with a mock thin_distance
        self.thinner = Thinner(thin_distance=0.26, minimum_distance=0.255, inter_row_distance=0.1)
        # Mock the publisher to avoid actual ROS topic interactions
        self.thinner.publisher = MagicMock()

        mock_msg = getObjectPoints([[0, 0], [0.1, 0], [0.25, 0]], 
                                    [0, 1, 2])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: True, 2: True}, {0: False, 1: False, 2: False})
    
    def test_removing_intermediate2(self):

        # Initialize the Thinner instance with a mock thin_distance
        self.thinner = Thinner(thin_distance=0.21, minimum_distance=0.18, inter_row_distance=0.1)
        # Mock the publisher to avoid actual ROS topic interactions
        self.thinner.publisher = MagicMock()

        mock_msg = getObjectPoints([[0, 0], [0.19, 0], [0.2, 0]], 
                                    [0, 1, 2])
        outofframe_msg = getObjectPoints([], [])
        _, after_info = run(self.thinner, mock_msg, outofframe_msg)  # First run to modify state and processed
        self.assertStateAndProcessed(after_info, {0: False, 1: True, 2: False}, {0: False, 1: False, 2: False})
        
"""
rostest --text nexus_controllers thin-graph-node.test
"""

if __name__ == '__main__':
    import rostest
    rostest.rosrun('nexus_controllers', 'thinner_process_crops_test', TestThinnerProcessCrops)
