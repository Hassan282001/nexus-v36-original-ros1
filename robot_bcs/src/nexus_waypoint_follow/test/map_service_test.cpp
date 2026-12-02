#include <ros/ros.h>
#include <gtest/gtest.h>
#include "Services/map_service.hpp"
#include "Services/navigation_tools.hpp"

TEST(map_service_name, single_row_simple_test)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}};
    std::vector<int> to_do_row = {0};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 0}, 0.0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 0}, M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({0, 0}, M_PI, SAFETY_ZONE);
    map_service.set_task({});
    segment = map_service.get_segment();

    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    std::vector<std::vector<std::pair<double, double>>> map2 = {{{0, 0}, {0, 2}, {0, 8}, {0, 10}}};
    map_service.set_map(map2);
    map_service.set_task(to_do_row);
    map_service.initialise_segment({0, -1}, M_PI / 2, SAFETY_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_EQ(segment.first.second, -1.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({0, 11}, -M_PI / 2, SAFETY_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.second.second, 10.0);
    ASSERT_EQ(segment.first.second, 11.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    std::vector<std::vector<std::pair<double, double>>> map3 = {{{0, 0}, {2, 2}, {8, 8}, {10, 10}}};
    map_service.set_map(map3);
    map_service.set_task(to_do_row);
    map_service.initialise_segment({-1, -1}, M_PI / 4, SAFETY_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, -1.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 11}, -M_PI + M_PI / 4, SAFETY_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 10.0);
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_EQ(segment.first.second, 11.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, single_row_in_row_test)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}};
    std::vector<int> to_do_row = {0};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({1, 0}, 0, RESTRICTED_ZONE);
    auto segment = map_service.get_segment();

    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({9, 0}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({5, 0}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(map_service.is_on_crop());

    map_service.initialise_segment({5, 0}, M_PI, RESTRICTED_ZONE);
    segment = map_service.get_segment();

    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(map_service.is_on_crop());
}

TEST(map_service_name, three_rows_in_row_test_all_selected_10cm_offset)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);

    map_service.initialise_segment({0, 2}, M_PI, RESTRICTED_ZONE);
    map_service.set_task({});
    auto segment = map_service.get_segment();

    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.set_task(to_do_row);
    map_service.initialise_segment({1, 2.1}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({9, 2.1}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({5, 3.9}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(map_service.is_on_crop());

    map_service.initialise_segment({9.5, 4.1}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, reverse_three_rows_in_row_test_all_selected_10cm_offset)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({1, 2.1}, M_PI, RESTRICTED_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({9, 2.1}, M_PI, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_EQ(segment.first.first, 10.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({5, 3.9}, M_PI, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_TRUE(map_service.is_on_crop());

    map_service.initialise_segment({9.5, 4.1}, M_PI, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_EQ(segment.first.first, 10.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_in_row_test_all_selected_01rad_offset)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({1, 2}, 0.1, RESTRICTED_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({9, 2}, -0.1, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({5, 4}, -0.1, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(map_service.is_on_crop());

    map_service.initialise_segment({9.5, 4}, 0.1, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, reverse_three_rows_in_row_test_all_selected_01rad_offset)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({1, 2}, M_PI - 0.1, RESTRICTED_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({9, 2}, -M_PI + 0.1, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_EQ(segment.first.first, 10.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({5, 4}, M_PI - 0.1, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_TRUE(map_service.is_on_crop());

    map_service.initialise_segment({9.5, 4}, -M_PI + 0.1, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_EQ(segment.first.first, 10.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_row_test_all_selected)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 2}, 0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 2}, M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({-2, 4}, 0, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -2.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({12, 4}, -M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 12.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_row_test_all_selected_50cm_offset)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 2.5}, 0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 2.5);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 1.5}, M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_EQ(segment.first.second, 1.5);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({-2, 4.5}, 0, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -2.0);
    ASSERT_EQ(segment.first.second, 4.5);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({12, 4.5}, -M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 12.0);
    ASSERT_EQ(segment.first.second, 4.5);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_row_test_all_selected_05rad_offset)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 2}, 0.5, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 2}, M_PI - 0.5, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({-2, 4}, -0.5, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -2.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({12, 4}, -M_PI + 0.5, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 12.0);
    ASSERT_EQ(segment.first.second, 4.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_row_test_all_selected_between_rows)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 2.999}, 0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 2.999);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 1.001}, M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_EQ(segment.first.second, 1.001);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({-2, 4.999}, 0, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -2.0);
    ASSERT_EQ(segment.first.second, 4.999);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({12, 4.999}, -M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 12.0);
    ASSERT_EQ(segment.first.second, 4.999);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_row_test_all_selected_between_rows_poor_orientation)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 2.999}, M_PI - 0.1, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 2.999);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 1.001}, 0.32, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_EQ(segment.first.second, 1.001);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({-2, 4.999}, -1.12, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -2.0);
    ASSERT_EQ(segment.first.second, 4.999);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({12, 4.999}, -M_PI + 2.28, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 12.0);
    ASSERT_EQ(segment.first.second, 4.999);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_row_test_all_selected_far_from_rows)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-10, 8}, M_PI - 0.1, OUTSIDE_SAFETY_MESURE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -10.0);
    ASSERT_EQ(segment.first.second, 8);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({-11, 1.001}, 0.32, OUTSIDE_SAFETY_MESURE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -11.0);
    ASSERT_EQ(segment.first.second, 1.001);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({4, -12}, -1.12, OUTSIDE_SAFETY_MESURE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 4.0);
    ASSERT_EQ(segment.first.second, -12);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_row_test_all_selected_close_to_start_point)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-0.15, 0}, M_PI - 0.1, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({10.1, -0.1}, 0.32, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 10.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, three_rows_in_not_selected_row_test)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({1, 0}, 0, RESTRICTED_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({5, 0}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(map_service.is_on_crop());

    map_service.initialise_segment({9, 0}, 0, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({5, 0}, M_PI, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(map_service.is_on_crop());
}

TEST(map_service_name, three_rows_out_not_selected_row_test)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 0}, 0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({4, -2}, 0, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 4.0);
    ASSERT_EQ(segment.first.second, -2.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.initialise_segment({11, 8}, 0, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 11.0);
    ASSERT_EQ(segment.first.second, 8.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 4.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, set_next_segment_one_row_test)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 0}, 0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(map_service.is_on_crop());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());
}

TEST(map_service_name, set_next_segment_two_row_test)
{

    MapService map_service;

    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({-1, 0}, 0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, -1.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(!map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 0.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 10.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(!map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 10.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 8.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());

    map_service.set_next_segment();
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 2.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());
}

TEST(map_service_name, segment_offset_test)
{
    std::pair<double, double> start = {0, 0};
    std::pair<double, double> end = {10, 0};
    auto res = NavigationTools::offset_segment(0.0, start, end);
    ASSERT_EQ(res.first.first, 0.0);
    ASSERT_EQ(res.first.second, 0.0);
    ASSERT_EQ(res.second.first, 10.0);
    ASSERT_EQ(res.second.second, 0.0);
    res = NavigationTools::offset_segment(0.0, end, start);
    ASSERT_EQ(res.first.first, 10.0);
    ASSERT_EQ(res.first.second, 0.0);
    ASSERT_EQ(res.second.first, 0.0);
    ASSERT_EQ(res.second.second, 0.0);

    start = {0, 0};
    end = {10, 0};
    res = NavigationTools::offset_segment(1.0, start, end);
    ASSERT_EQ(res.first.first, 0.0);
    ASSERT_EQ(res.first.second, -1.0);
    ASSERT_EQ(res.second.first, 10.0);
    ASSERT_EQ(res.second.second, -1.0);
    res = NavigationTools::offset_segment(1.0, end, start);
    ASSERT_EQ(res.first.first, 10.0);
    ASSERT_EQ(res.first.second, 1.0);
    ASSERT_EQ(res.second.first, 0.0);
    ASSERT_EQ(res.second.second, 1.0);

    start = {0, 0};
    end = {0, 10};
    res = NavigationTools::offset_segment(1.0, start, end);
    ASSERT_EQ(res.first.first, 1.0);
    ASSERT_EQ(res.first.second, 0.0);
    ASSERT_EQ(res.second.first, 1.0);
    ASSERT_EQ(res.second.second, 10.0);
    res = NavigationTools::offset_segment(1.0, end, start);
    ASSERT_EQ(res.first.first, -1.0);
    ASSERT_EQ(res.first.second, 10.0);
    ASSERT_EQ(res.second.first, -1.0);
    ASSERT_EQ(res.second.second, 0.0);

    start = {0, 0};
    end = {10, 0};
    res = NavigationTools::offset_segment(-1.0, start, end);
    ASSERT_EQ(res.first.first, 0.0);
    ASSERT_EQ(res.first.second, 1.0);
    ASSERT_EQ(res.second.first, 10.0);
    ASSERT_EQ(res.second.second, 1.0);
    res = NavigationTools::offset_segment(-1.0, end, start);
    ASSERT_EQ(res.first.first, 10.0);
    ASSERT_EQ(res.first.second, -1.0);
    ASSERT_EQ(res.second.first, 0.0);
    ASSERT_EQ(res.second.second, -1.0);

    start = {0, 0};
    end = {0, 10};
    res = NavigationTools::offset_segment(-1.0, start, end);
    ASSERT_EQ(res.first.first, -1.0);
    ASSERT_EQ(res.first.second, 0.0);
    ASSERT_EQ(res.second.first, -1.0);
    ASSERT_EQ(res.second.second, 10.0);
    res = NavigationTools::offset_segment(-1.0, end, start);
    ASSERT_EQ(res.first.first, 1.0);
    ASSERT_EQ(res.first.second, 10.0);
    ASSERT_EQ(res.second.first, 1.0);
    ASSERT_EQ(res.second.second, 0.0);

    start = {0, 0};
    end = {10, 10};
    res = NavigationTools::offset_segment(1.0, start, end);
    ASSERT_NEAR(res.first.first, 1.41 / 2, 0.01);
    ASSERT_NEAR(res.first.second, -1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.first, 10 + 1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.second, 10 - 1.41 / 2, 0.01);

    start = {0, 0};
    end = {10, 10};
    res = NavigationTools::offset_segment(-1.0, start, end);
    ASSERT_NEAR(res.first.first, -1.41 / 2, 0.01);
    ASSERT_NEAR(res.first.second, 1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.first, 10 - 1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.second, 10 + 1.41 / 2, 0.01);

    start = {10, 10};
    end = {0, 0};
    res = NavigationTools::offset_segment(1.0, start, end);
    ASSERT_NEAR(res.first.first, 10 - 1.41 / 2, 0.01);
    ASSERT_NEAR(res.first.second, 10 + 1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.first, -1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.second, 1.41 / 2, 0.01);

    start = {10, 10};
    end = {0, 0};
    res = NavigationTools::offset_segment(-1.0, start, end);
    ASSERT_NEAR(res.first.first, 10 + 1.41 / 2, 0.01);
    ASSERT_NEAR(res.first.second, 10 - 1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.first, +1.41 / 2, 0.01);
    ASSERT_NEAR(res.second.second, -1.41 / 2, 0.01);
}
TEST(map_service_name, is_on_crop_test)
{
    MapService map_service;
    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {2, 0}, {8, 0}, {10, 0}}, {{0, 2}, {2, 2}, {8, 2}, {10, 2}}, {{0, 4}, {2, 4}, {8, 4}, {10, 4}}};
    std::vector<int> to_do_row = {0, 1};
    map_service.set_map(map);
    map_service.set_task(to_do_row);

    map_service.initialise_segment({8, 2}, 0, RESTRICTED_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 8.0);
    ASSERT_EQ(segment.first.second, 2.0);
    ASSERT_EQ(segment.second.first, 10.0);
    ASSERT_EQ(segment.second.second, 2.0);
    ASSERT_TRUE(!map_service.is_on_crop());
    ASSERT_TRUE(map_service.is_in_row());
    ASSERT_TRUE(map_service.is_previous_segment_on_crop());
}
TEST(map_service_name, safety_vs_restricted)
{
    MapService map_service;
    std::vector<std::vector<std::pair<double, double>>> map = {{{0, 0}, {0, 3}, {0, 10}, {0, 13}}};
    std::vector<int> to_do = {0};
    map_service.set_map(map);
    map_service.set_task(to_do);

    map_service.initialise_segment({0, 1.0}, 0, SAFETY_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);

    map_service.initialise_segment({0, 1.0}, M_PI, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);

    map_service.initialise_segment({0, 1.0}, M_PI / 2 - 0.001, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);

    map_service.initialise_segment({0, 2.0}, -M_PI / 2, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 3.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 0.0);

    map_service.initialise_segment({0, 2.0}, M_PI / 2, RESTRICTED_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 0.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 3.0);
}
TEST(map_service_name, safety_vs_restricted_unselected_row)
{
    MapService map_service;
    std::vector<std::vector<std::pair<double, double>>> map = {
        {{0, 0}, {0, 3}, {0, 10}, {0, 13}},
        {{2, 0}, {2, 3}, {2, 10}, {2, 13}},
        {{4, 0}, {4, 3}, {4, 10}, {4, 13}},
    };
    std::vector<int> to_do = {1};
    map_service.set_map(map);
    map_service.set_task(to_do);

    map_service.initialise_segment({0, 5}, M_PI / 2, RESTRICTED_ZONE);
    auto segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 3.0);
    ASSERT_EQ(segment.second.first, 0.0);
    ASSERT_EQ(segment.second.second, 10.0);

    map_service.initialise_segment({0, 1}, M_PI / 2, SAFETY_ZONE);
    segment = map_service.get_segment();
    ASSERT_EQ(segment.first.first, 0.0);
    ASSERT_EQ(segment.first.second, 1.0);
    ASSERT_EQ(segment.second.first, 2.0);
    ASSERT_EQ(segment.second.second, 0.0);
}

TEST(map_service_name, reverse_get_segment)
{
    MapService map_service;
    std::vector<std::vector<std::pair<double, double>>> map = {
        {{0, 0}, {0, 3}, {0, 10}, {0, 13}},
        {{2, 0}, {2, 3}, {2, 10}, {2, 13}},
        {{4, 0}, {4, 3}, {4, 10}, {4, 13}},
    };
    std::vector<int> to_do = {0, 1, 2};
    map_service.set_map(map);
    map_service.set_task(to_do);

    map_service.initialise_segment({0, 5}, M_PI / 2, RESTRICTED_ZONE);
    auto [segment_start, segment_end] = map_service.get_segment();
    ASSERT_EQ(segment_start.first, 0.0);
    ASSERT_EQ(segment_start.second, 3.0);
    ASSERT_EQ(segment_end.first, 0.0);
    ASSERT_EQ(segment_end.second, 10.0);

    map_service.set_previous_segment();
    auto [prev_segment_start, prev_segment_end] = map_service.get_segment();
    ASSERT_EQ(prev_segment_start.first, 0.0);
    ASSERT_EQ(prev_segment_start.second, 0.0);
    ASSERT_EQ(prev_segment_end.first, segment_start.first);
    ASSERT_EQ(prev_segment_end.second, segment_start.second);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "map_service");
    return RUN_ALL_TESTS();
}