#ifndef MRPT_INCLUDES_H_
#define MRPT_INCLUDES_H_

#include <mrpt/version.h>
#include <mrpt/bayes/CParticleFilter.h>
#include <mrpt/bayes/CParticleFilterCapable.h>
#include <mrpt/poses/SO_SE_average.h>
#include <mrpt/poses/CPosePDFGaussian.h>

#include <mrpt/math/CQuaternion.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPoseRandomSampler.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/math/distributions.h>
#include <mrpt/math/CMatrixDynamic.h>

#include <ros/ros.h>
#include "sensor_msgs/CameraInfo.h"
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>
#include <geometry_msgs/PoseArray.h>
#include <nav_msgs/Odometry.h>

#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/PolygonStamped.h>
#include <sensor_msgs/Image.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <nexus_action_service_definition/purge.h>
#include <image_transport/image_transport.h>
#include <image_transport/subscriber_filter.h>

#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.h>

#include <exception>

#include <assert.h>
#include <numeric>
#include <mutex>
#include <thread>

#include <nexus_msgs/objectPoint.h>
#include <nexus_msgs/objectPoints.h>
#include <nexus_msgs/intArray.h>

#include <Eigen/Core>
#include <Eigen/Dense>

#include "cmatrix_dynamic_extensions.h"

using namespace Eigen;

#endif
