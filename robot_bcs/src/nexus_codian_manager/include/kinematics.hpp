#ifndef KINEMATICS_HPP_
#define KINEMATICS_HPP_

#include "kinematics_constants.hpp"
#include "linear_algebra_utility_functions.h"
#include "algebra_helper.hpp"
#include <algorithm>
#include <iostream>
#include "three_spheres.hpp"
#include "vec_types/vec.h"
#include <eigen3/Eigen/Dense>
#include "line_intersection.hpp"
#include <tf/transform_listener.h>

using namespace nexus_utility;

namespace codian_td4_kinematics
{

	class TD4_Codian
	{
	private:
		bool debug_;
		int process_ik_pairs(const double &x, const double &y, const double &z, const double &a1min, const double &a1max, const double &a2min, const double &a2max, const double &a3min, const double &a3max, double &j1, double &j2, double &j3, bool check_ws_limit = true) const;
		void jacobianInverse(const Vec3 &pose, Eigen::Matrix3d &iJ);

		Eigen::Matrix3d phi1;
		Eigen::Matrix3d phi2;
		Eigen::Matrix3d phi3;
		void elbowPoints(const double &j1, const double &j2, const double &j3,
						 double &x1, double &y1, double &z1,
						 double &x2, double &y2, double &z2,
						 double &x3, double &y3, double &z3) const;

		bool workspace_limit(const double &x, const double &y, const double &z, const double shrink_distance = 0.0) const;

		std::vector<std::pair<double, double>> wall_points_;
		std::vector<std::pair<double, double>> wall_points_shrunk_;

	public:
		bool check_wall_limit(const double &x, const double &y, const double shrink_distance = 0.0) const;
		bool workspace_limit_interface(const double &x, const double &y, const double &z, const double shrink_distance = 0.0) const;
		/* joint values */
		Vec3 joints_;

		/* EE values */
		Vec3 pose_;

		explicit TD4_Codian(const std::vector<std::pair<double, double>> &wall_points, const std::vector<std::pair<double, double>> &wall_points_shrunk, const bool debug = false);
		~TD4_Codian();
		
		enum INVERSE_KINEMATIC_RESULT
		{
			SUCCESS,
			WALL_VIOLATION,
			WORKSPACE_VIOLATION,
			KINEMATIC_ERROR
		};

		int forward_kinematics(const Vec3 &joints, Vec3 &pose) const;
		INVERSE_KINEMATIC_RESULT inverse_kinematics(const Vec3 &pose, Vec3 &joints, bool check_ws_limit = true) const;
		bool velocityInverseKinematics(const Vec3 &pose, const Vec3 &joints, const Vec3 &pose_d, Vec3 &joints_d);
		bool velocityForwardKinematics(const Vec3 &pose, const Vec3 &joints, Vec3 &pose_d, const Vec3 &joints_d);

		void get_wrist_points(const Vec3 &pose, std::vector<Vec3> &out) const;
		void get_elbow_points(const Vec3 &joints, std::vector<Vec3> &out) const;

		

	};

	double getRadius(const double &theta1);
	double getAngle(const tf::Vector3 &);
}

#endif