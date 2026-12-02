#ifndef TRAJECTORY_H_
#define TRAJECTORY_H_

#include <vector>
#include <vec_types/vec.h>
#include <functional>
#include <unordered_map>
#include <utility>
#include <iostream>
#include <fstream>
#include <memory>
#include <assert.h>
#include <optional>
#include "ros/ros.h"

namespace nexus_types
{

    enum SIZEOPTION
    {
        C_POS,
        C_VEL,
        J_POS,
        J_VEL,
        T,
        G_POS,
        G_VEL
    };

    class Trajectory
    {
    public:
        std::vector<Vec3> c_positions;
        std::vector<Vec3> j_positions;
        std::vector<Vec3> c_velocities;
        std::vector<Vec3> j_velocities;
        std::vector<double> times;

        std::vector<double> g_positions;
        std::vector<double> g_velocities;

        std::optional<Vec3> spline_final_position;
        std::optional<Vec3> total_final_position;

        std::optional<double> spline_duration;
        std::optional<double> total_duration;
        std::optional<double> gripper_duration;

        ros::Time start_time;

        Trajectory();

        void clear();

        bool hasSplinePosition() const;

        bool hasFinalPosition() const;

        bool hasSplineDuration() const;

        bool hasTotalDuration() const;

        bool hasGripperDuration() const;

        Vec3 getSplinePosition() const;

        Vec3 getFinalPosition() const;

        double getSplineDuration() const;

        double getTotalDuration() const;

        double getGripperDuration() const;

        void getSizeOption(std::map<SIZEOPTION, bool> &size_options) const
        {

            size_options[SIZEOPTION::C_POS] = c_positions.size() > 0;
            size_options[SIZEOPTION::C_VEL] = c_velocities.size() > 0;
            size_options[SIZEOPTION::J_POS] = j_positions.size() > 0;
            size_options[SIZEOPTION::J_VEL] = j_velocities.size() > 0;
            size_options[SIZEOPTION::G_POS] = g_positions.size() > 0;
            size_options[SIZEOPTION::G_VEL] = g_velocities.size() > 0;
            size_options[SIZEOPTION::T] = times.size() > 0;
        }

        std::string pointToString(Vec3 p) const
        {
            return std::to_string(p[0]) + " " + std::to_string(p[1]) + " " + std::to_string(p[2]);
        }

        friend std::ostream &operator<<(std::ostream &os, const Trajectory &t)
        {

            std::map<SIZEOPTION, bool> size_options;
            t.getSizeOption(size_options);

            std::cout.precision(6);

            std::vector<size_t> sizes;
            if (size_options[SIZEOPTION::C_POS])
                sizes.push_back(t.c_positions.size());
            if (size_options[SIZEOPTION::C_VEL])
                sizes.push_back(t.c_velocities.size());
            if (size_options[SIZEOPTION::J_POS])
                sizes.push_back(t.j_positions.size());
            if (size_options[SIZEOPTION::J_VEL])
                sizes.push_back(t.j_velocities.size());
            if (size_options[SIZEOPTION::G_POS])
                sizes.push_back(t.g_positions.size());
            if (size_options[SIZEOPTION::G_VEL])
                sizes.push_back(t.g_velocities.size());
            if (size_options[SIZEOPTION::T])
                sizes.push_back(t.times.size());

            if (!sizes.size())
                os << "empty trajectory!" << '\n';

            bool eq = std::adjacent_find(sizes.begin(), sizes.end(), std::not_equal_to<size_t>()) == sizes.end();

            if (!eq)
            {
                if (size_options[SIZEOPTION::C_POS])
                    std::cerr << "c_positions " << t.c_positions.size() << '\n';
                if (size_options[SIZEOPTION::C_VEL])
                    std::cerr << "c_velocities " << t.c_velocities.size() << '\n';
                if (size_options[SIZEOPTION::J_POS])
                    std::cerr << "j_positions " << t.j_positions.size() << '\n';
                if (size_options[SIZEOPTION::J_VEL])
                    std::cerr << "j_velocities " << t.j_velocities.size() << '\n';
                if (size_options[SIZEOPTION::G_POS])
                    std::cerr << "g_positions " << t.g_positions.size() << '\n';
                if (size_options[SIZEOPTION::G_VEL])
                    std::cerr << "g_velocities " << t.g_velocities.size() << '\n';
                if (size_options[SIZEOPTION::T])
                    std::cerr << "times " << t.times.size() << '\n';
                throw std::runtime_error("not all vectors are equal length");
            }
            for (size_t i = 0; i < sizes[0]; i++)
            {
                os << i << std::fixed << (size_options[SIZEOPTION::C_POS] ? " C_Pos: " : "") << (size_options[SIZEOPTION::C_POS] ? t.pointToString(t.c_positions[i]) : "") << (size_options[SIZEOPTION::C_VEL] ? " C_Vel: " : "") << (size_options[SIZEOPTION::C_VEL] ? t.pointToString(t.c_velocities[i]) : "") << (size_options[SIZEOPTION::J_POS] ? " J_Pos: " : "") << (size_options[SIZEOPTION::J_POS] ? t.pointToString(t.j_positions[i]) : "") << (size_options[SIZEOPTION::J_VEL] ? " J_Vel: " : "") << (size_options[SIZEOPTION::J_VEL] ? t.pointToString(t.j_velocities[i]) : "") << (size_options[SIZEOPTION::G_POS] ? " G_Pos: " : "") << (size_options[SIZEOPTION::G_POS] ? std::to_string(t.g_positions[i]) : "") << (size_options[SIZEOPTION::G_VEL] ? " G_Vel: " : "") << (size_options[SIZEOPTION::G_VEL] ? std::to_string(t.g_velocities[i]) : "") << (size_options[SIZEOPTION::T] ? " T: " : "") << (size_options[SIZEOPTION::T] ? std::to_string(t.times[i]) : "") << '\n';
            }

            if (t.hasSplinePosition())
                os << "Spline Final Position: " << t.getSplinePosition() << '\n';
            if (t.hasFinalPosition())
                os << "Total Final Position: " << t.getFinalPosition() << '\n';
            if (t.hasSplineDuration())
                os << "Spline Duration: " << t.getSplineDuration() << '\n';
            if (t.hasTotalDuration())
                os << "Total Duration: " << t.getTotalDuration() << '\n';
            if (t.hasGripperDuration())
                os << "Gripper Duration: " << t.getGripperDuration() << '\n';

            return os;
        }
    };

}

#endif // TRAJECTORY_H_
