#!/usr/bin/env python3
import rospy
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
import actionlib
from nexus_static_transforms.msg import InterpolateTransformAction, InterpolateTransformGoal, InterpolateTransformFeedback, InterpolateTransformResult

def slerp(rot1, rot2, t):
    """ Spherical Linear Interpolation (Slerp) between two quaternions. """
    # Combine rotations into a single Rotation object
    rots = R.concatenate([rot1, rot2])

    # Create a Slerp object
    slerp = Slerp([0, 1], rots)

    # Perform the interpolation
    interpolated_rot = slerp([t])[0]
    return interpolated_rot

def lerp(vec1, vec2, t):
    """ Linear Interpolation (Lerp) between two vectors. """
    return (1 - t) * vec1 + t * vec2

def interpolate_transforms(transform_dict, key1, key2, t):
    """ Interpolate between two transforms given by keys. """
    rot1 = R.from_quat([
        transform_dict[key1]['rotation']['x'],
        transform_dict[key1]['rotation']['y'],
        transform_dict[key1]['rotation']['z'],
        transform_dict[key1]['rotation']['w']
    ])
    rot2 = R.from_quat([
        transform_dict[key2]['rotation']['x'],
        transform_dict[key2]['rotation']['y'],
        transform_dict[key2]['rotation']['z'],
        transform_dict[key2]['rotation']['w']
    ])
    trans1 = np.array([
        transform_dict[key1]['translation']['x'],
        transform_dict[key1]['translation']['y'],
        transform_dict[key1]['translation']['z']
    ])
    trans2 = np.array([
        transform_dict[key2]['translation']['x'],
        transform_dict[key2]['translation']['y'],
        transform_dict[key2]['translation']['z']
    ])

    interpolated_rot = slerp(rot1, rot2, t)
    interpolated_trans = lerp(trans1, trans2, t)

    return interpolated_rot, interpolated_trans

def create_transform_stamped(rot, trans, parent_frame, child_frame):
    """ Create a TransformStamped message. """
    transform_stamped = TransformStamped()
    transform_stamped.header.stamp = rospy.Time.now()
    transform_stamped.header.frame_id = parent_frame
    transform_stamped.child_frame_id = child_frame
    transform_stamped.transform.translation.x = trans[0]
    transform_stamped.transform.translation.y = trans[1]
    transform_stamped.transform.translation.z = trans[2]
    quat = rot.as_quat()
    transform_stamped.transform.rotation.x = quat[0]
    transform_stamped.transform.rotation.y = quat[1]
    transform_stamped.transform.rotation.z = quat[2]
    transform_stamped.transform.rotation.w = quat[3]
    return transform_stamped

class TransformInterpolatorServer:
    def __init__(self):
        # Get Bed Height from Parameter server
        self.bed_height = rospy.get_param("~bed_height", 6)
        
        # Load and interpolate transforms for each parent-child pair
        self.transform_pairs = set()
        
        # Identify unique parent-child pairs
        for param in rospy.get_param_names():
            if param.startswith('/nexus/transform_interpolator/'):
                pair = param.split('/')[3]
                if pair.startswith('t-'):
                    #modified_pair = pair.replace('t-', '')
                    self.transform_pairs.add(pair)

        self.broadcaster = StaticTransformBroadcaster()
        rospy.loginfo("Transform Interpolator Action Server Started")

        self.publish_transforms()
        rospy.loginfo("Transforms Published for Bed Height {}".format(self.bed_height))

    def publish_transforms(self):
        # Your existing logic to load, interpolate, and publish transforms
        transform_stamped_list = []
    
        for pair in self.transform_pairs:
            # Aggregate transform data for each integer key
            transform_dict = {}
            for key in ['0', '3', '6', '9', '12']:  # Adjust according to available keys
                try:
                    translation = rospy.get_param(f'/nexus/transform_interpolator/{pair}/{key}/translation')
                    rotation = rospy.get_param(f'/nexus/transform_interpolator/{pair}/{key}/rotation')
                    transform_dict[key] = {'translation': translation, 'rotation': rotation}
                except KeyError:
                    continue
            
            # Interpolation (same as before)
            keys = sorted(transform_dict.keys(), key=int)
            floatKeys = [float(i) for i in keys]
            
            if self.bed_height < min(floatKeys):
                # Extrapolate below the minimum key
                key1, key2 = keys[0], keys[1]
                rot1 = R.from_quat([
                    transform_dict[key1]['rotation']['x'],
                    transform_dict[key1]['rotation']['y'],
                    transform_dict[key1]['rotation']['z'],
                    transform_dict[key1]['rotation']['w']
                ])
                rot2 = R.from_quat([
                    transform_dict[key2]['rotation']['x'],
                    transform_dict[key2]['rotation']['y'],
                    transform_dict[key2]['rotation']['z'],
                    transform_dict[key2]['rotation']['w']
                ])
                trans1 = np.array([
                    transform_dict[key1]['translation']['x'],
                    transform_dict[key1]['translation']['y'],
                    transform_dict[key1]['translation']['z']
                ])
                trans2 = np.array([
                    transform_dict[key2]['translation']['x'],
                    transform_dict[key2]['translation']['y'],
                    transform_dict[key2]['translation']['z']
                ])
                # Compute transformation from key2 to key1
                delta_rot = rot2.inv() * rot1
                delta_trans = trans1 - trans2

                # Compute extrapolation factor
                t = (self.bed_height - float(key1)) / (float(key2) - float(key1))
                # Scale transformation
                scaled_rot = delta_rot * R.from_rotvec(delta_rot.as_rotvec() * abs(t))
                extrapolated_rot = rot1 * scaled_rot
                extrapolated_trans = trans1 + delta_trans * abs(t)
                
            elif self.bed_height > max(floatKeys):
                # Extrapolate above the maximum key
                key1, key2 = keys[-2], keys[-1]
                rot1 = R.from_quat([
                    transform_dict[key1]['rotation']['x'],
                    transform_dict[key1]['rotation']['y'],
                    transform_dict[key1]['rotation']['z'],
                    transform_dict[key1]['rotation']['w']
                ])
                rot2 = R.from_quat([
                    transform_dict[key2]['rotation']['x'],
                    transform_dict[key2]['rotation']['y'],
                    transform_dict[key2]['rotation']['z'],
                    transform_dict[key2]['rotation']['w']
                ])
                trans1 = np.array([
                    transform_dict[key1]['translation']['x'],
                    transform_dict[key1]['translation']['y'],
                    transform_dict[key1]['translation']['z']
                ])
                trans2 = np.array([
                    transform_dict[key2]['translation']['x'],
                    transform_dict[key2]['translation']['y'],
                    transform_dict[key2]['translation']['z']
                ])
                # Compute transformation from key1 to key2
                delta_rot = rot1.inv() * rot2
                delta_trans = trans2 - trans1

                # Compute extrapolation factor
                t = (self.bed_height - float(key2)) / (float(key2) - float(key1))

                # Scale transformation
                scaled_rot = delta_rot * R.from_rotvec(delta_rot.as_rotvec() * abs(t))
                extrapolated_rot = rot2 * scaled_rot
                extrapolated_trans = trans2 + delta_trans * abs(t)
            else:
                for i, key in enumerate(keys):
                    
                    if int(key) == self.bed_height:
                        interpolated_rot = R.from_quat([
                                            transform_dict[key]['rotation']['x'],
                                            transform_dict[key]['rotation']['y'],
                                            transform_dict[key]['rotation']['z'],
                                            transform_dict[key]['rotation']['w']
                                    ])
                        interpolated_trans = np.array([
                                        transform_dict[key]['translation']['x'],
                                        transform_dict[key]['translation']['y'],
                                        transform_dict[key]['translation']['z']
                                    ])

                    elif int(key) > self.bed_height:
                        key1 = keys[max(0, i-1)]
                        key2 = keys[min(i, len(keys)-1)]
                        
                        t = (self.bed_height - float(key1)) / (float(key2) - float(key1)) if key1 != key2 else 0
                        interpolated_rot, interpolated_trans = interpolate_transforms(transform_dict, key1, key2, t)

                    else:
                        continue
                    
                    break

            pair = pair.replace("t-", "", 1)
            parent_frame, child_frame = pair.split('-')

            if self.bed_height < min(floatKeys) or self.bed_height > max(floatKeys):
                transform_stamped = create_transform_stamped(extrapolated_rot, extrapolated_trans, parent_frame, child_frame)
            else:
                transform_stamped = create_transform_stamped(interpolated_rot, interpolated_trans, parent_frame, child_frame)

            transform_stamped_list.append(transform_stamped)
            
            rospy.loginfo(f"Published Transform: {parent_frame} to {child_frame}")
            
        self.broadcaster.sendTransform(transform_stamped_list)
    
def transform_interpolator_node():
    rospy.init_node('transform_interpolator')
    transform_interpolator = TransformInterpolatorServer()
    rospy.spin()

if __name__ == '__main__':
    transform_interpolator_node()
