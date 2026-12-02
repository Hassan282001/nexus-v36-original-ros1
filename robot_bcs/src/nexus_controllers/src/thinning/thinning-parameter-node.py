#!/usr/bin/env python
import rospy
import dynamic_reconfigure.server
from nexus_controllers.cfg import ThinnerConfig  # Adjust the import path according to your package name
from nexus_controllers.srv import SetThinningParameters, SetThinningParametersRequest

class DynamicThinningParameter:
    def __init__(self):
        # Initialize node
        rospy.init_node('dynamic_thinner_node')

        self.thin_distance = rospy.get_param("~thin_distance", 0.2)
        self.minimum_distance = rospy.get_param("~minimum_distance", 0.2)
        self.inter_row_distance = rospy.get_param("~inter_row_distance", 0.1)

        # Initialize service clients
        # Replace 'Empty' with your actual service message type
        self.service_left = rospy.ServiceProxy('crop_thin_left', SetThinningParameters)
        self.service_right = rospy.ServiceProxy('crop_thin_right', SetThinningParameters)
        self.service_mid = rospy.ServiceProxy('crop_thin_mid', SetThinningParameters)

        # Initialize dynamic reconfigure server without initial configuration
        self.cfg_server = dynamic_reconfigure.server.Server(ThinnerConfig, self.config_callback)
        # Set initial values
        config = {"thin_distance": self.thin_distance, "minimum_distance": self.minimum_distance, "inter_row_distance": self.inter_row_distance}
        self.cfg_server.update_configuration(config)


    def config_callback(self, config, level):
        # Here you can access and use the updated parameters
        # Create service request with updated parameters
        req = SetThinningParametersRequest(thin_distance=config['thin_distance'], 
                                     minimum_distance=config['minimum_distance'], 
                                     inter_row_distance=config['inter_row_distance'])

        # Call services with updated parameters
        try:
            resp_left = self.service_left(req)
        except rospy.ServiceException as exc:
            pass
        
        try:
            resp_mid = self.service_mid(req)
        except rospy.ServiceException as exc:
            pass
        
        try:
            resp_right = self.service_right(req)
        except rospy.ServiceException as exc:
            pass
        
        return config


if __name__ == "__main__":
    dt = DynamicThinningParameter()
    rospy.spin()
