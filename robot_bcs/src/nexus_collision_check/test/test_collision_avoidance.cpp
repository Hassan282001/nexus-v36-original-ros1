#include <gtest/gtest.h>
#include "collision_avoidance.h"

// Utility function to create a populated trajectory
nexus_types::Trajectory create_trajectory(
    ros::Time start_time, 
    const std::vector<Vec3>& positions, 
    const std::vector<double>& times,
    std::shared_ptr<CollisionCheck> &collision_checker, 
    uint8_t index
) 
{
    nexus_types::Trajectory trajectory;
    trajectory.start_time = start_time;
    trajectory.c_positions = positions;

    for (auto p : trajectory.c_positions) {
        Vec3 joint;
        collision_checker->codians_[index]->inverse_kinematics(p, joint, false);
        trajectory.j_positions.push_back(joint);
    }

    trajectory.times = times;
    return trajectory;
}

// Utility function for running the collision check
bool run_collision_check(nexus_types::Trajectory &trajectory, uint8_t index, std::shared_ptr<CollisionCheck> &collision_checker) {
    bool ret = collision_checker->update_traj(trajectory, index, false);
    return ret;
}

// Initialize and register the collision checker
void init_collision_checker(std::shared_ptr<CollisionCheck> &collision_checker, Vec3 current_pos_left, Vec3 current_pos_mid, Vec3 current_pos_right, uint8_t &left_index, uint8_t &mid_index, uint8_t &right_index) {
    collision_checker = std::make_shared<CollisionCheck>();
    collision_checker->registerController(current_pos_left, "left_delta_base_frame", left_index);
    collision_checker->registerController(current_pos_mid, "mid_delta_base_frame", mid_index);
    collision_checker->registerController(current_pos_right, "right_delta_base_frame", right_index);
    collision_checker->initialize();
    collision_checker->testmode(true);
    collision_checker->add_leg_collision_pairs(left_index, mid_index, 0, 0);
    collision_checker->add_leg_collision_pairs(left_index, mid_index, 1, 2);
    
    collision_checker->add_leg_collision_pairs(mid_index, right_index, 0, 0);
    collision_checker->add_leg_collision_pairs(mid_index, right_index, 1, 2);
    
}

void check_pose_tested(const std::shared_ptr<CollisionCheck>& collision_checker,
                       const uint8_t& mid_index,
                       const uint8_t& left_index,
                       const uint8_t& right_index,
                       const std::vector<Vec3>& expected_mid_l_positions,
                       const std::vector<Vec3>& expected_left_positions,
                       const std::vector<Vec3>& expected_mid_r_positions,
                       const std::vector<Vec3>& experted_right_positions)
{
    for (size_t i = 0; i < expected_left_positions.size(); ++i) {
        ASSERT_EQ(collision_checker->pose_tested_[mid_index][left_index][i].first, expected_mid_l_positions[i]);
        ASSERT_EQ(collision_checker->pose_tested_[mid_index][left_index][i].second, expected_left_positions[i]);
    }

    for (size_t i = 0; i < experted_right_positions.size(); ++i) {
        ASSERT_EQ(collision_checker->pose_tested_[mid_index][right_index][i].first, expected_mid_r_positions[i]);
        ASSERT_EQ(collision_checker->pose_tested_[mid_index][right_index][i].second, experted_right_positions[i]);
    }
}

TEST(Test1, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2)
    };
    std::vector<double> left_times = {0, 0.1, 0.2};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now, mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::cout <<"tested" << '\n';

    std::vector<Vec3> expected_left_positions = {
        left_positions[0], 
        left_positions[1],
        left_positions[2]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);

}

TEST(Test2, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2)
    };
    std::vector<double> left_times = {0, 0.1, 0.2};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(2), mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);
}



TEST(Test3, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2)
    };
    std::vector<double> left_times = {0, 0.1, 0.2};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(0.04), mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[0], 
        left_positions[1],
        left_positions[2]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);
}

TEST(Test4, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2)
    };
    std::vector<double> left_times = {0, 0.1, 0.2};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(0.1), mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[1], 
        left_positions[2],
        left_positions[2]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);
}

TEST(Test5, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2)
    };
    std::vector<double> left_times = {0, 1.0, 2.0};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.25};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.3), mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[1], 
        left_positions[1],
        left_positions[2]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);
}

TEST(Test6, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2)
    };
    std::vector<double> left_times = {0, 1.0, 2.0};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.9), mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);
    
    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);
}

TEST(Test7, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2),
        current_pos_left + Vec3(0, 0, -0.3)
    };
    std::vector<double> left_times = {0, 1.0, 2.0, 3.0};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.9), mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2],
        left_positions[3]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);

}

TEST(Test8, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2),
        current_pos_left + Vec3(0, 0, -0.3),
        current_pos_left + Vec3(0, 0, -0.35)
    };
    std::vector<double> left_times = {0, 1.0, 2.0, 3.0, 4.0};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.9), mid_positions, mid_times, m_collision_checker, mid_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2],
        left_positions[3],
        left_positions[4]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2],
        mid_positions[2],
        mid_positions[2]
    }; 

    std::vector<Vec3> experted_right_positions;

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       experted_right_positions);
}

TEST(Test9, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2),
        current_pos_left + Vec3(0, 0, -0.3),
        current_pos_left + Vec3(0, 0, -0.35)
    };
    std::vector<double> left_times = {0, 1.0, 2.0, 3.0, 4.0};

    std::vector<Vec3> right_positions = {
        current_pos_right,
        current_pos_right + Vec3(0, 0, -0.1),
        current_pos_right + Vec3(0, 0, -0.2),
        current_pos_right + Vec3(0, 0, -0.3),
        current_pos_right + Vec3(0, 0, -0.35)
    };
    std::vector<double> right_times = {0, 1.0, 2.0, 3.0, 4.0};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.9), mid_positions, mid_times, m_collision_checker, mid_index);
    nexus_types::Trajectory right_trajectory = create_trajectory(now, right_positions, right_times, m_collision_checker, right_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll right" << '\n';
    run_collision_check(right_trajectory, right_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2],
        left_positions[3],
        left_positions[4]
    };
    
    std::vector<Vec3> expected_right_positions = {
        right_positions[2], 
        right_positions[2],
        right_positions[2],
        right_positions[3],
        right_positions[4]
    };

    std::vector<Vec3> expected_mid_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2],
        mid_positions[2],
        mid_positions[2]
    }; 

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_positions,
                       expected_left_positions,
                       expected_mid_positions,
                       expected_right_positions);
}

TEST(Test10, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2),
        current_pos_left + Vec3(0, 0, -0.3),
        current_pos_left + Vec3(0, 0, -0.35)
    };
    std::vector<double> left_times = {0, 1.0, 2.0, 3.0, 4.0};

    std::vector<Vec3> right_positions = {
        current_pos_right,
        current_pos_right + Vec3(0, 0, -0.1),
        current_pos_right + Vec3(0, 0, -0.2),
        current_pos_right + Vec3(0, 0, -0.3),
        current_pos_right + Vec3(0, 0, -0.35)
    };
    std::vector<double> right_times = {0, 0.1, 0.2, 0.3, 0.4};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.9), mid_positions, mid_times, m_collision_checker, mid_index);
    nexus_types::Trajectory right_trajectory = create_trajectory(now, right_positions, right_times, m_collision_checker, right_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll right" << '\n';
    run_collision_check(right_trajectory, right_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2],
        left_positions[3],
        left_positions[4]
    };
    
    std::vector<Vec3> expected_right_positions = {
        right_positions[4], 
        right_positions[4],
        right_positions[4]
    };

    std::vector<Vec3> expected_mid_l_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2],
        mid_positions[2],
        mid_positions[2]
    }; 

    std::vector<Vec3> expected_mid_r_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_l_positions,
                       expected_left_positions,
                       expected_mid_r_positions,
                       expected_right_positions);
}

TEST(Test11, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2),
        current_pos_left + Vec3(0, 0, -0.3),
        current_pos_left + Vec3(0, 0, -0.35)
    };
    std::vector<double> left_times = {0, 1.0, 2.0, 3.0, 4.0};

    std::vector<Vec3> right_positions = {
        current_pos_right,
        current_pos_right + Vec3(0, 0, -0.1),
        current_pos_right + Vec3(0, 0, -0.2)
    };
    std::vector<double> right_times = {0, 0.5, 1.0};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.9), mid_positions, mid_times, m_collision_checker, mid_index);
    nexus_types::Trajectory right_trajectory = create_trajectory(now + ros::Duration(1.5), right_positions, right_times, m_collision_checker, right_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll right" << '\n';
    run_collision_check(right_trajectory, right_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2],
        left_positions[3],
        left_positions[4]
    };
    
    std::vector<Vec3> expected_right_positions = {
        right_positions[1], 
        right_positions[1],
        right_positions[1],
        right_positions[2]
    };

    std::vector<Vec3> expected_mid_l_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2],
        mid_positions[2],
        mid_positions[2]
    }; 

    std::vector<Vec3> expected_mid_r_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2],
        mid_positions[2]
    }; 

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_l_positions,
                       expected_left_positions,
                       expected_mid_r_positions,
                       expected_right_positions);
}

TEST(Test12, nan) {
    std::shared_ptr<CollisionCheck> m_collision_checker;
    uint8_t left_index, mid_index, right_index;
    Vec3 current_pos_left = Vec3(0, 0, -0.6);
    Vec3 current_pos_mid = Vec3(0, 0, -0.6);   
    Vec3 current_pos_right = Vec3(0, 0, -0.6);

    init_collision_checker(m_collision_checker, current_pos_left, current_pos_mid, current_pos_right, left_index, mid_index, right_index);

    ros::Time now = ros::Time::now();
    std::vector<Vec3> left_positions = {
        current_pos_left,
        current_pos_left + Vec3(0, 0, -0.1),
        current_pos_left + Vec3(0, 0, -0.2),
        current_pos_left + Vec3(0, 0, -0.3),
        current_pos_left + Vec3(0, 0, -0.35)
    };
    std::vector<double> left_times = {0, 1.0, 2.0, 3.0, 4.0};

    std::vector<Vec3> right_positions = {
        current_pos_right,
        current_pos_right + Vec3(0, 0, -0.1),
        current_pos_right + Vec3(0, 0, -0.2)
    };
    std::vector<double> right_times = {0, 0.5, 0.55};

    std::vector<Vec3> mid_positions = {
        current_pos_mid,
        current_pos_mid + Vec3(0, 0, -0.1),
        current_pos_mid + Vec3(0, 0, -0.2)
    };
    std::vector<double> mid_times = {0, 0.1, 0.2};
    
    nexus_types::Trajectory left_trajectory = create_trajectory(now, left_positions, left_times, m_collision_checker, left_index);
    nexus_types::Trajectory mid_trajectory = create_trajectory(now + ros::Duration(1.9), mid_positions, mid_times, m_collision_checker, mid_index);
    nexus_types::Trajectory right_trajectory = create_trajectory(now + ros::Duration(1.5), right_positions, right_times, m_collision_checker, right_index);

    std::cout << "running coll left" << '\n';
    run_collision_check(left_trajectory, left_index, m_collision_checker);

    std::cout << "running coll right" << '\n';
    run_collision_check(right_trajectory, right_index, m_collision_checker);

    std::cout << "running coll mid" << '\n';
    run_collision_check(mid_trajectory, mid_index, m_collision_checker);

    std::vector<Vec3> expected_left_positions = {
        left_positions[2], 
        left_positions[2],
        left_positions[2],
        left_positions[3],
        left_positions[4]
    };
    
    std::vector<Vec3> expected_right_positions = {
        right_positions[1], 
        right_positions[1],
        right_positions[2]
    };

    std::vector<Vec3> expected_mid_l_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2],
        mid_positions[2],
        mid_positions[2]
    }; 

    std::vector<Vec3> expected_mid_r_positions = {
        mid_positions[0], 
        mid_positions[1],
        mid_positions[2]
    }; 

    check_pose_tested(m_collision_checker,
                       mid_index,
                       left_index,
                       right_index,
                       expected_mid_l_positions,
                       expected_left_positions,
                       expected_mid_r_positions,
                       expected_right_positions);
}

TEST(Test13, nan) {

    std::vector<std::pair<double, double>> wall_points, wall_points_shrunk;
    codian_td4_kinematics::TD4_Codian codian = TD4_Codian(wall_points, wall_points_shrunk);

    Vec3 pose;
    
    Vec3 joint;
    std::vector<Vec3> wrist;
    std::vector<Vec3> elbow;
    
    pose = Vec3(0, 0, -0.6);
    
    codian.inverse_kinematics(pose, joint, false);
    codian.get_wrist_points(pose, wrist);
    codian.get_elbow_points(joint, elbow);

    pose = Vec3(0.1, 0, -0.6);
    
    codian.inverse_kinematics(pose, joint, false);
    codian.get_wrist_points(pose, wrist);
    codian.get_elbow_points(joint, elbow);
    
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "collision_avoidance_test");
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
