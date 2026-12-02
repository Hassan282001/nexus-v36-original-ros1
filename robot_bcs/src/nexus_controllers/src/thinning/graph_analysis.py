import numpy as np
from collections import deque

def compute_connected_regions(sorted_objects, r, l):
    n = len(sorted_objects)
    adj_list = [[] for _ in range(n)]  # Adjacency list indexed by position in sorted_objects
    distance_matrix = [[float('inf') for _ in range(n)] for _ in range(n)]  # Distance matrix

    # Function to calculate squared Euclidean distance between two objectPoints using base[] field
    def squared_euclidean_distance(obj1, obj2):
        return (obj1.base[0] - obj2.base[0]) ** 2 + (obj1.base[1] - obj2.base[1]) ** 2

    def squared_x_distance(obj1, obj2):
        return (obj1.base[0] - obj2.base[0]) ** 2

    # Function to check if obj2 falls within a rectangular region centered at obj1
    def is_within_rectangular_region(obj1, obj2, r, l):
        dx = abs(obj1.base[0] - obj2.base[0])
        dy = abs(obj1.base[1] - obj2.base[1])
        return dx <= r and dy <= l # Rectangular region dimensions: 2*r in x, l in y

    # Construct adjacency list and distance matrix based on distance r
    for i in range(n):
        for j in range(i + 1, n):
            #distance = squared_euclidean_distance(sorted_objects[i], sorted_objects[j])
            distance = squared_x_distance(sorted_objects[i], sorted_objects[j])
            
            distance_matrix[i][j] = distance_matrix[j][i] = distance

            if is_within_rectangular_region(sorted_objects[i], sorted_objects[j], r, l):
                adj_list[i].append(j)
                adj_list[j].append(i)
                
    # BFS to identify connected regions
    visited = [False] * n
    connected_regions = []

    for i, obj in enumerate(sorted_objects):
        if not visited[i]:
            queue = deque([i])
            visited[i] = True
            component = [i]

            while queue:
                current_idx = queue.popleft()
                for neighbor_idx in adj_list[current_idx]:
                    if not visited[neighbor_idx]:
                        visited[neighbor_idx] = True
                        queue.append(neighbor_idx)
                        component.append(neighbor_idx)
            
            connected_regions.append(component)

    return connected_regions, adj_list, distance_matrix

def determine_removals(region, distance_matrix, pivot_index, r_sq, minimum_distance_sq):
    to_remove = set()

    while pivot_index < len(region) - 1:
        closest_point_index = None
        min_diff = float('inf')

        for i in range(pivot_index + 1, len(region)):
            distance = distance_matrix[region[pivot_index]][region[i]]
            diff = abs(distance - r_sq)  # Assuming distance_matrix stores squared distances

            if diff < min_diff:
                min_diff = diff
                closest_point_index = i
        if closest_point_index is None:
            raise Exception("closest_point_index is None")

        if closest_point_index is not None:
            distance_to_closest = distance_matrix[region[pivot_index]][region[closest_point_index]]

            if distance_to_closest < minimum_distance_sq:
                # Add all points between pivot and the closest point (exclusive) to the removal list
                to_remove.update(region[pivot_index + 1:closest_point_index + 1])
                pivot_index = closest_point_index + 1
            else:
                # Add all points between pivot (exclusive) and closest point to the removal list
                to_remove.update(region[pivot_index + 1:closest_point_index])
                pivot_index = closest_point_index

    return to_remove

# Main function to process points as described, including all modifications
def thinning(sorted_objects, incoming_outofframe_ids, state, processed, r, r_sq, inter_row_d, minimum_distance_sq):

    all_points_processed = all(processed[sorted_objects[i].id] for i in range(len(sorted_objects)))
    if all_points_processed: 
        return

    connected_regions, _, distance_matrix = compute_connected_regions(sorted_objects, r, inter_row_d)

    # Initialize lists for points that will remain 
    single_point_region_points = []
    multi_point_regions = []

    initial_ids = set()

    for region in connected_regions:
        # Check if all points in the region are processed
        all_points_processed = all(processed[sorted_objects[point].id] for point in region)
        multi_region = len(region) > 1

        if not all_points_processed:
            if multi_region:
                first_element_state = state[sorted_objects[region[0]].id]
                while first_element_state:
                    region = region[1:]
                    if not len(region): break
                    first_element_state = state[sorted_objects[region[0]].id]

            if multi_region and len(region) > 1:
                multi_point_regions.append(region)
                initial_ids |= set(sorted_objects[idx].id for idx in region)
            elif not multi_region:
                single_point_region_points.extend(sorted_objects[idx] for idx in region)
                initial_ids |= set(sorted_objects[idx].id for idx in region)

    new_points_set = []
    for region in multi_point_regions:
        pivot_index = 0
        to_remove_indices = determine_removals(region, distance_matrix, pivot_index, r_sq, minimum_distance_sq)
        new_region = [idx for idx in region if idx not in to_remove_indices]
        new_points_set.extend([sorted_objects[idx] for idx in new_region])
    
    points_to_process = new_points_set + single_point_region_points
    
    final_ids = set(point.id for point in points_to_process)

    # Calculate the difference: IDs in final_ids but not in initial_ids
    newly_added_ids = initial_ids - final_ids

    for point_id in initial_ids:
        state[point_id] = False

    for point_id in incoming_outofframe_ids:
        processed[point_id] = True
        
    # Update the state for these newly added points to True
    for point_id in newly_added_ids:
        state[point_id] = True
    