#ifndef COLLISION_CHECKER_H
#define COLLISION_CHECKER_H

#include "trajectory.h"
#include "vec_types/vec.h"
#include "kinematics.hpp"
#include "linear_algebra_utility_functions.h"
#include "arrangement_constants.hpp"
#include "codian_manager.h"
#include <mutex>

int findClosestIndex(const std::vector<double>& vec, double query);

class CollisionCheck
{
private:
    
    // std::mutex m_mtx;
    tf::TransformListener listener_;
    std::vector<bool> nogos_;

    std::vector<std::vector<Vec3>> elbow_, wrist_;
    std::vector<Vec3> pose_;
    std::vector<nexus_types::Trajectory *> trajs_tmp_;
    std::vector<std::vector<double>> absolute_times_;

    std::vector<Eigen::Matrix4d> base_poses_;
    std::vector<std::vector<bool>> rInvolved_; // other robots involved with each robot
    Vec3 transfer_to_global_frame(Vec3 &point, const size_t robot_index) const;
    bool run(const size_t robot_index);
    bool collision_check(const size_t other_index, const size_t robot_index);
    bool update_involvement(size_t first_robot, size_t second_robot);

    bool checkLL(const double &safe, const Vec3 &a0, const Vec3 &a1, const Vec3 &b0, const Vec3 &b1) const;
    bool checkPP(const double &safe, const Vec3 &a0, const Vec3 &b0) const;
    bool checkLP(const double &safe, const Vec3 &a0, const Vec3 &a1, const Vec3 &b) const;
    bool nogo_check(const size_t other_index);

    // collision pairs of each robot
    // ex: collisions of robot 0 with robot 1, between leg 2 of robot 0 and leg 3 of robot 1 => col_pairs_[0][1][0] = pair(2,3)
    // and same robots, another pair: between leg 5 and 6 (just as an example) => col_pairs_[0][1][1] = pair(5,6)
    std::vector<std::vector<std::vector<std::pair<size_t, size_t>>>> col_pairs_;


    std::map<std::string, uint8_t> initialized_frames_;
    bool test_mode_ = false;

public:
    //Things for unit test
    std::vector<std::vector<std::vector<std::pair<Vec3, Vec3>>>> pose_tested_;
    std::vector<std::unique_ptr<codian_td4_kinematics::TD4_Codian>> codians_;

    CollisionCheck()
    {
    }
    void getAbsoluteTime(std::vector<double>& absolute_time, nexus_types::Trajectory* trajectory);
    
    std::vector<nexus_types::Trajectory> trajs_;

    size_t num_robots_;

    uint8_t initialize();
    static double relative_time(const double &abs_time, const ros::Time &start_time);
    void add_nogo_check(size_t robot_index);
    void add_leg_collision_pairs(size_t first_robot, size_t second_robot,
                                 size_t leg_first_robot, size_t leg_second_robot);

    bool update_traj(nexus_types::Trajectory &new_traj, const size_t robot_index, const bool justUpdate);
    bool registerController(const Vec3 &pose, const std::string &frame_name, uint8_t &collision_index);
    void testmode(bool v);
    

    enum COLLISION_CAUSE
    {
        NO_COLLISION,
        EE_TO_LINK,
        LINK_TO_EE,
        LINK_TO_LINK,
        EE_TO_EE,
        EE_TO_NOGO
    };
    COLLISION_CAUSE getCause(const size_t robot_index);

    std::vector<COLLISION_CAUSE> causes_;
};

#endif
