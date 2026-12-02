#include <gtest/gtest.h>
#include <ros/ros.h>
#include <Services/safety_zone_service.hpp>
#include "Services/map_service.hpp"

TEST(safety_service_tests, single_row_simple_x_test)
{
    auto safety_service = SafetyZoneService(true);

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}};
    safety_service.set_safety_zone(map);
    auto state = safety_service.get_safety_state({0, 0});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({2, 0});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);

    state = safety_service.get_safety_state({8, 0});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);

    state = safety_service.get_safety_state({10, 0});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({-6, 0});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);

    state = safety_service.get_safety_state({16, 0});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);
}

TEST(safety_service_tests, single_row_simple_y_test)
{
    auto safety_service = SafetyZoneService(true);

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {0, 2}, {0, 8}, {0, 10}}};
    safety_service.set_safety_zone(map);
    auto state = safety_service.get_safety_state({0, 0});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({0, 2});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);

    state = safety_service.get_safety_state({0, 8});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);

    state = safety_service.get_safety_state({0, 10});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({0, -6});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);

    state = safety_service.get_safety_state({0, 16});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);
}

TEST(safety_service_tests, single_row_edge_test)
{
    auto safety_service = SafetyZoneService(true);

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}};
    safety_service.set_safety_zone(map);
    auto state = safety_service.get_safety_state({0.49, 0});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({2, 0.29});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);
    state = safety_service.get_safety_state({2, 0.31});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);

    state = safety_service.get_safety_state({8, -0.29});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);

    state = safety_service.get_safety_state({8, -0.31});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);

    state = safety_service.get_safety_state({10, 4.9});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({10, 5.1});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);

    state = safety_service.get_safety_state({-6, 0});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);

    state = safety_service.get_safety_state({16, 0});
    ASSERT_TRUE(state == SAFETY_STATE::OUTSIDE_SAFETY_MESURE);
}

TEST(safety_service_tests, single_row_edge_zone_disable_test)
{
    auto safety_service = SafetyZoneService(false);

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}};
    safety_service.set_safety_zone(map);
    auto state = safety_service.get_safety_state({0.49, 0});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({2, 0.29});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);
    state = safety_service.get_safety_state({2, 0.31});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({8, -0.29});
    ASSERT_TRUE(state == SAFETY_STATE::RESTRICTED_ZONE);

    state = safety_service.get_safety_state({8, -0.31});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({10, 4.9});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({10, 5.1});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({-6, 0});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);

    state = safety_service.get_safety_state({16, 0});
    ASSERT_TRUE(state == SAFETY_STATE::SAFETY_ZONE);
}

TEST(safety_service_tests, safety_with_map_services_integration)
{
    auto safety_service = SafetyZoneService(false);
    MapService map_service;
    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {0, 3}, {0, 10}, {0, 13}},{{2, 0}, {2, 3}, {2, 10}, {2, 13}}};
    std::vector<int> to_do_row = {0,1};
    
    safety_service.set_safety_zone(map);
    map_service.set_map(map);
    map_service.set_task(to_do_row);
    std::pair<double,double> pos = {0,0};
    auto safety_state = safety_service.get_safety_state(pos);
    map_service.initialise_segment(pos,0,safety_state);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);

    pos = {0,1.49};
    safety_state = safety_service.get_safety_state(pos);
    map_service.initialise_segment(pos,0,safety_state);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);
    
    pos = {0,1.51};
    safety_state = safety_service.get_safety_state(pos);
    map_service.initialise_segment(pos,0,safety_state);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);

    pos = {0,1.49};
    safety_state = safety_service.get_safety_state(pos);
    map_service.initialise_segment(pos,-M_PI/2,safety_state);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);
    
    pos = {0,1.51};
    safety_state = safety_service.get_safety_state(pos);
    map_service.initialise_segment(pos,-M_PI/2,safety_state);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 3.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 0.0);

    map_service.set_task({1});
    pos = {0,1.49};
    safety_state = safety_service.get_safety_state(pos);
    map_service.initialise_segment(pos,-M_PI/2,safety_state);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 1.49);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    
    pos = {0,1.51};
    safety_state = safety_service.get_safety_state(pos);
    map_service.initialise_segment(pos,-M_PI/2,safety_state);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 3.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 0.0);
}

TEST(safety_service_tests, safety_disable_with_map_services_unselected_integration)
{
    auto safety_service = SafetyZoneService(false);
    MapService map_service;
    std::vector<std::vector<std::pair<double, double>>> map = {
        {{0, 0}, {0, 3}, {0, 10}, {0, 13}},
        {{2, 0}, {2, 3}, {2, 10}, {2, 13}},
        {{4, 0}, {4, 3}, {4, 10}, {4, 13}},
    };
    std::vector<int> to_do_row = {1};
    safety_service.set_safety_zone(map);
    map_service.set_map(map);
    map_service.set_task(to_do_row);
    
    std::pair<double,double> pos = {0,5};
    auto safety_state = safety_service.get_safety_state(pos);
    ASSERT_EQ(safety_state, SAFETY_STATE::RESTRICTED_ZONE);
    map_service.initialise_segment(pos,M_PI/2,safety_state);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 3.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 10.0);
    
    pos = {4,5};
    safety_state = safety_service.get_safety_state(pos);
    ASSERT_EQ(safety_state, SAFETY_STATE::RESTRICTED_ZONE);
}
int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "safety_zone");
    return RUN_ALL_TESTS();
}