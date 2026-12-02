#include "collision_avoidance.h"

int findClosestIndex(const std::vector<double>& vec, double query) {
    if (vec.empty()) throw std::logic_error("empty lsit in find Closest Index"); // Empty vector
    
    int lo = 0, hi = vec.size() - 1;
    
    // Binary search
    while (lo <= hi) {
        int mid = lo + (hi - lo) / 2;
        
        if (vec[mid] == query) return mid; // Exact match found
        else if (vec[mid] < query) lo = mid + 1;
        else hi = mid - 1;
    }

    // After binary search, 'lo' and 'hi' are around the closest elements
    // Check which one is actually closer
    if (hi < 0) return lo;
    if (lo >= vec.size()) return hi;
    
    if (std::abs(vec[lo] - query) < std::abs(vec[hi] - query)) return lo;
    return hi;
}

bool CollisionCheck::registerController(const Vec3 &pose, const std::string &frame_name, uint8_t &collision_index)
{

    auto it = initialized_frames_.find(frame_name);
    if (it != initialized_frames_.end())
    {
        collision_index = it->second;
        ROS_WARN_STREAM("Frame for delta " << frame_name << " already registered in collision controller");
        return true;
    }

    tf::StampedTransform transform;
    try
    {
        listener_.waitForTransform("base_footprint", frame_name, ros::Time(0), ros::Duration(3));
        listener_.lookupTransform("base_footprint", frame_name, ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_FATAL("[CollisionCheck::registerController]: %s", ex.what());
        return false;
    }

    Eigen::Matrix4d base_pose;
    base_pose.setZero();
    base_pose.block<3, 3>(0, 0) << transform.getBasis()[0][0], transform.getBasis()[0][1], transform.getBasis()[0][2],
        transform.getBasis()[1][0], transform.getBasis()[1][1], transform.getBasis()[1][2],
        transform.getBasis()[2][0], transform.getBasis()[2][1], transform.getBasis()[2][2];

    base_pose.block<3, 1>(0, 3) << transform.getOrigin()[0], transform.getOrigin()[1], transform.getOrigin()[2];
    base_pose(3, 3) = 1;

    CodianManager codian_manager;
    codian_manager.registerCodian(frame_name);
    std::unique_ptr<codian_td4_kinematics::TD4_Codian> codian = std::make_unique<TD4_Codian>(codian_manager.getDeltaWallCoordinate(), codian_manager.getDeltaWallShrunkCoordinate());

    assert(codian != nullptr);
    codians_.push_back(std::move(codian));
    base_poses_.push_back(base_pose);
    pose_.push_back(pose);
    causes_.resize(base_poses_.size());

    collision_index = base_poses_.size() - 1;
    initialized_frames_.emplace(frame_name, collision_index);

    return true;
}

void CollisionCheck::testmode(bool v)
{
    test_mode_ = v;
}

uint8_t CollisionCheck::initialize()
{

    num_robots_ = base_poses_.size();
    ROS_INFO("Collision Check Initialized with %d robots", num_robots_);

    trajs_.resize(num_robots_);
    wrist_.resize(num_robots_);
    elbow_.resize(num_robots_);
    nogos_.resize(num_robots_);
    trajs_tmp_.resize(num_robots_);
    absolute_times_.resize(num_robots_);

    Vec3 joints_tmp;

    for (size_t i = 0; i < num_robots_; i++)
    {
        causes_[i] = COLLISION_CAUSE::NO_COLLISION;
        std::vector<bool> self_involve(num_robots_, false);
        rInvolved_.push_back(self_involve);

        codians_[i]->inverse_kinematics(pose_[i], joints_tmp, false);
        codians_[i]->get_wrist_points(pose_[i], wrist_[i]);
        codians_[i]->get_elbow_points(joints_tmp, elbow_[i]);
        trajs_[i].c_positions.push_back(pose_[i]);
        trajs_[i].j_positions.push_back(joints_tmp);
        trajs_[i].times.push_back(0.0);
        trajs_[i].start_time = ros::Time::now();

    }

    std::vector<std::vector<std::pair<size_t, size_t>>> col_other(num_robots_);
    col_pairs_.resize(num_robots_, col_other);

    std::vector<std::vector<std::pair<Vec3, Vec3>>> pose_map(num_robots_);
    pose_tested_.resize(num_robots_, pose_map);

    return num_robots_;
}

void CollisionCheck::add_leg_collision_pairs(size_t first_robot, size_t second_robot,
                                             size_t leg_first_robot, size_t leg_second_robot)
{
    col_pairs_[first_robot][second_robot].push_back(std::make_pair(leg_first_robot, leg_second_robot));
    col_pairs_[second_robot][first_robot].push_back(std::make_pair(leg_second_robot, leg_first_robot));

    update_involvement(first_robot, second_robot);
}

void CollisionCheck::add_nogo_check(size_t robot_index)
{
    nogos_[robot_index] = true;
}

bool CollisionCheck::update_involvement(size_t first_robot, size_t second_robot)
{
    rInvolved_[first_robot].at(second_robot) = true;
    rInvolved_[second_robot].at(first_robot) = true;
}

double CollisionCheck::relative_time(const double &abs_time, const ros::Time &start_time)
{
    return abs_time + start_time.toSec();
}

bool CollisionCheck::update_traj(nexus_types::Trajectory &new_traj, const size_t robot_index, const bool just_update)
{
    bool success = false;
    trajs_tmp_[robot_index] = &new_traj;
    
    if (just_update)
    {
        success = true;
    }
    else
    {
        for (size_t i = 0; i < trajs_.size(); i++)
        {
            if (i != robot_index){
                trajs_tmp_[i] = &trajs_[i];   
            }
        }

        success = run(robot_index);
    }
    
    if (success)
    {
        causes_[robot_index] = COLLISION_CAUSE::NO_COLLISION;
        trajs_[robot_index] = *trajs_tmp_[robot_index];
    }

    return success;
}

CollisionCheck::COLLISION_CAUSE CollisionCheck::getCause(const size_t robot_index)
{
    return causes_[robot_index];
}

void CollisionCheck::getAbsoluteTime(std::vector<double>& absolute_time, nexus_types::Trajectory* trajectory)
{
    absolute_time.clear();
    absolute_time.resize(trajectory->times.size());

    for (int i = 0; i < trajectory->times.size(); i++)
    {
        absolute_time.at(i) = relative_time(trajectory->times.at(i), trajectory->start_time);
    }
}

bool CollisionCheck::run(const size_t robot_index)
{

    Vec3 pose_tmp, joints_tmp;
    bool isResultReliable = true;
    size_t nPoints = trajs_tmp_[robot_index]->times.size();
    std::vector<std::vector<Vec3>> elbow_tmp;
    std::vector<std::vector<Vec3>> wrist_tmp;
    elbow_tmp.reserve(nPoints);
    wrist_tmp.reserve(nPoints);
    double dist;
    int status;

    std::vector<size_t> ti = {0, 0, 0};
    std::vector<size_t> ti_final = {0, 0, 0};
    std::vector<size_t> ti_max_checked = {0, 0, 0};

    std::vector<bool> rInvolved = rInvolved_[robot_index];

    size_t other_index;

    getAbsoluteTime(absolute_times_[robot_index], trajs_tmp_[robot_index]);
        
    for (size_t rob = 0; rob < num_robots_; rob++)
    {
        if (rob == robot_index || !rInvolved[rob])
            continue;
        
        getAbsoluteTime(absolute_times_[rob], trajs_tmp_[rob]);
        
        for (size_t i = trajs_tmp_[rob]->times.size(); i-- > 0;)
        {
            if (absolute_times_[rob].at(i) <
                absolute_times_[robot_index].front())
            {
                ti[rob] = i;
                break;
            }
        }

        ti_final[rob] = trajs_tmp_[rob]->times.size();
        
        for (size_t i = ti[rob]; i < trajs_tmp_[rob]->times.size(); i++)
        {
            if (absolute_times_[rob].at(i) >
                absolute_times_[robot_index].back())
            {
                ti_final[rob] = i+1;
                break;
            }
        }

    }

    if (nogos_[robot_index])
    {

        for (size_t i = 0; i < trajs_tmp_[robot_index]->times.size(); i++)
        {
            pose_[robot_index] = trajs_tmp_[robot_index]->c_positions.at(i);
            if (!nogo_check(robot_index))
            {
                ROS_DEBUG_STREAM("Collision between EE of delta " << robot_index << " and NOGO area ");
                return false;
            }
        }
    }

    for (size_t rob = 0; rob < num_robots_; rob++)
    {
        if (rob == robot_index || !rInvolved[rob]) continue;

        if (test_mode_)
        {
            pose_tested_[robot_index][rob].clear();
        }
    
        std::vector<double> partial_time_list;
        partial_time_list.insert(partial_time_list.begin(), absolute_times_[rob].begin() + ti[rob], absolute_times_[rob].begin() + ti_final[rob]);
        
        for (size_t i = 0; i < trajs_tmp_[robot_index]->times.size(); i++)
        {

            codians_[robot_index]->get_elbow_points(trajs_tmp_[robot_index]->j_positions.at(i), elbow_[robot_index]);
            codians_[robot_index]->get_wrist_points(trajs_tmp_[robot_index]->c_positions.at(i), wrist_[robot_index]);
            pose_[robot_index] = trajs_tmp_[robot_index]->c_positions.at(i);

            double query = absolute_times_[robot_index].at(i);
            int idx = findClosestIndex(partial_time_list, query);
            
            size_t rob_idx = ti[rob] + idx;
            codians_[rob]->get_elbow_points(trajs_tmp_[rob]->j_positions.at(rob_idx), elbow_[rob]);
            codians_[rob]->get_wrist_points(trajs_tmp_[rob]->c_positions.at(rob_idx), wrist_[rob]);
            pose_[rob] = trajs_tmp_[rob]->c_positions.at(rob_idx);
            
            if (i == (trajs_tmp_[robot_index]->times.size() - 1))
            {
                if ((rob_idx) == (ti_final[rob] - 1))
                {
                    ti_max_checked[rob] = ti_final[rob] + 1;
                }
                else
                {
                    ti_max_checked[rob] = ti_final[rob];
                }
            }
            
            if (test_mode_)
            {            
                pose_tested_[robot_index][rob].push_back(std::make_pair(pose_[robot_index], pose_[rob]));
            }

            if (!collision_check(rob, robot_index))
            {
                ROS_DEBUG_STREAM("Collision pose of robot " << robot_index << " at abs time: " << trajs_tmp_[rob]->times.at(rob_idx));
                return false;
            }
            
        }

    }
    
    //get last of robot index
    codians_[robot_index]->get_elbow_points(trajs_tmp_[robot_index]->j_positions.back(), elbow_[robot_index]);
    codians_[robot_index]->get_wrist_points(trajs_tmp_[robot_index]->c_positions.back(), wrist_[robot_index]);
    pose_[robot_index] = trajs_tmp_[robot_index]->c_positions.back();

    for (size_t rob = 0; rob < num_robots_; rob++)
    {
        if (rob == robot_index || !rInvolved[rob]) continue;

        for (size_t i = ti_max_checked[rob]-1; i < trajs_tmp_[rob]->times.size(); i++)
        {
            codians_[rob]->get_elbow_points(trajs_tmp_[rob]->j_positions.at(i), elbow_[rob]);
            codians_[rob]->get_wrist_points(trajs_tmp_[rob]->c_positions.at(i), wrist_[rob]);
            pose_[rob] = trajs_tmp_[rob]->c_positions.at(i);

            if (test_mode_)
            {
                pose_tested_[robot_index][rob].push_back(std::make_pair(pose_[robot_index], pose_[rob]));
            }

            if (!collision_check(rob, robot_index))
            {
                ROS_DEBUG_STREAM("Collision pose of robot " << robot_index << " at abs time: " << trajs_tmp_[rob]->times.at(i));
                return false;
            }
        }   
        
    }

    return true;
}

bool CollisionCheck::nogo_check(const size_t index)
{

    if (codians_[index]->check_wall_limit(pose_[index][0], pose_[index][1]))
        return true;
    causes_[index] = COLLISION_CAUSE::EE_TO_NOGO;
    return false;
}

bool CollisionCheck::collision_check(const size_t other_index, const size_t robot_index)
{

    Vec3 e1A, e1B, e2A, e2B, w1A, w1B, w2A, w2B;         // bundle points in local frate
    Vec3 e1Ag, e1Bg, e2Ag, e2Bg, w1Ag, w1Bg, w2Ag, w2Bg; // bundle points in global frame;
    Vec3 pose_Robot, pose_Other;
    // set of sphere to represent EE of other robot, and current robot
    std::vector<Vec3> EE_points = {Vec3(0, 0, 0),
                                   Vec3(0, 0, -0.1),
                                   Vec3(0, 0, -0.3)};
        
    pose_Robot = transfer_to_global_frame(pose_[robot_index], robot_index);
    pose_Other = transfer_to_global_frame(pose_[other_index], other_index);

    for (size_t j = 0; j < EE_points.size(); j++)
    {
        for (size_t k = 0; k < EE_points.size(); k++)
        {
            Vec3 a = EE_points[j] + pose_Robot;
            Vec3 b = EE_points[k] + pose_Other;

            if (!checkPP(safe_dist_EE_arr, a, b))
            {
                causes_[robot_index] = COLLISION_CAUSE::EE_TO_EE;
                ROS_DEBUG_STREAM("Collision between EE of delta " << other_index << " and EE delta " << robot_index);
                return false;
            }
        }
    }

    for (size_t pair = 0; pair < col_pairs_[robot_index][other_index].size(); pair++)
    {

        size_t legR1 = col_pairs_[robot_index][other_index][pair].first;
        size_t legR2 = col_pairs_[robot_index][other_index][pair].second;

        e1Ag = transfer_to_global_frame(elbow_[robot_index][legR1], robot_index);
        w1Ag = transfer_to_global_frame(wrist_[robot_index][legR1], robot_index);
        
        e2Ag = transfer_to_global_frame(elbow_[other_index][legR2], other_index);
        w2Ag = transfer_to_global_frame(wrist_[other_index][legR2], other_index);
        
        for (size_t k = 0; k < EE_points.size(); k++)
        {
            Vec3 b = EE_points[k] + pose_Robot;
            if (!checkLP(safe_dist_EE_arr, b, e2Ag, w2Ag))
            {

                causes_[robot_index] = COLLISION_CAUSE::EE_TO_LINK;
                ROS_DEBUG_STREAM("Collision between EE of delta " << robot_index << " and link " << legR2 << " of delta " << other_index);
                return false;
            }
        }

        // EE other - link cri collision
        for (size_t k = 0; k < EE_points.size(); k++)
        {
            Vec3 b = EE_points[k] + pose_Other;
            if (!checkLP(safe_dist_EE_arr, b, e1Ag, w1Ag))
            {
                causes_[robot_index] = COLLISION_CAUSE::EE_TO_LINK;
                ROS_DEBUG_STREAM("Collision between link " << legR1 << " of delta " << robot_index << " and EE of delta " << other_index);
                return false;
            }
        }

        // link-link collision
        /*
        if (!checkLL(safe_dist_link_arr, e1Ag, w1Ag, e2Ag, w2Ag))
        {
            causes_[robot_index] = COLLISION_CAUSE::LINK_TO_LINK;
            std::cout << "link2link" << '\n';
            ROS_DEBUG_STREAM("Collision between leg " << legR1 << " of delta " << robot_index << " and leg " << legR2 << " delta " << other_index);
            return false;
        }
        */
        
    }

    return true;
}

bool CollisionCheck::checkLP(const double &safe, const Vec3 &b, const Vec3 &a0, const Vec3 &a1) const
{
    double dist = point_line_distance(b, a0, a1);
    return dist > safe;
}

bool CollisionCheck::checkPP(const double &safe, const Vec3 &a0, const Vec3 &b0) const
{
    double dist = point_point_distance(a0, b0);
    return dist > safe;
}

/*
bool CollisionCheck::checkLL(const double &safe, const Vec3 &a0, const Vec3 &a1, const Vec3 &b0, const Vec3 &b1) const
{
    double dist = line_line_distance(a0, a1, b0, b1);
    return dist > safe;
}
*/

Vec3 CollisionCheck::transfer_to_global_frame(Vec3 &point, const size_t robot_index) const
{
    Eigen::Matrix4d pt;
    pt << 1.0, 0.0, 0.0, point[0],
          0.0, 1.0, 0.0, point[1],
          0.0, 0.0, 1.0, point[2],
          0.0, 0.0, 0.0, 1.0;
    pt = base_poses_[robot_index] * pt;
    return Vec3(pt(0, 3), pt(1, 3), pt(2, 3));
}
