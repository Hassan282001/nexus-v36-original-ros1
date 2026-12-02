#include "helper.h"
#include "kd.h"

template <int DIM>
void findNeighbors(const nexus_msgs::objectPoints &measurements, double *query_pt, const std::vector<int> &input_indices, const double &radius, std::vector<int> &output_indices)
{
    size_t N = input_indices.size();
    PointCloud<double> points;
    points.pts.resize(N);

    for (size_t i = 0; i < N; i++)
    {
        if (DIM == 2)
        {
            points.pts[i].x = measurements.boxes[input_indices[i]].delta[0];
            points.pts[i].y = measurements.boxes[input_indices[i]].delta[1];
        }
        else
        {
            points.pts[i].x = measurements.boxes[input_indices[i]].delta[0];
            points.pts[i].y = measurements.boxes[input_indices[i]].delta[1];
            points.pts[i].z = measurements.boxes[input_indices[i]].delta[2];
        }
    }

    if (DIM == 2)
    {
        my_2_kd_tree_t index(DIM /*dim*/, points, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));
        index.buildIndex();

        std::vector<std::pair<size_t, double>> indices_dists;
        RadiusResultSet<double, size_t> resultSet(radius, indices_dists);

        index.findNeighbors(resultSet, query_pt, nanoflann::SearchParams(10, 0, false));
        for (const auto &p : indices_dists)
        {
            output_indices.push_back(input_indices[p.first]);
        }
    }
    else if (DIM == 3)
    {
        my_3_kd_tree_t index(DIM /*dim*/, points, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));
        index.buildIndex();

        std::vector<std::pair<size_t, double>> indices_dists;
        RadiusResultSet<double, size_t> resultSet(radius, indices_dists);

        index.findNeighbors(resultSet, query_pt, nanoflann::SearchParams(10, 0, false));
        for (const auto &p : indices_dists)
        {
            output_indices.push_back(input_indices[p.first]);
        }
    }
    else
    {
        throw std::runtime_error("dim has to be 2 or 3");
    }
}

template <int DIM>
int getNearest(const nexus_msgs::objectPoints &measurements, const std::vector<int> &input_indices, double *query_pt)
{

    size_t N = input_indices.size();
    PointCloud<double> points;
    points.pts.resize(N);

    for (size_t i = 0; i < N; i++)
    {
        if (DIM == 2)
        {
            points.pts[i].x = measurements.boxes[input_indices[i]].delta[0];
            points.pts[i].y = measurements.boxes[input_indices[i]].delta[1];
        }
        else
        {
            points.pts[i].x = measurements.boxes[input_indices[i]].delta[0];
            points.pts[i].y = measurements.boxes[input_indices[i]].delta[1];
            points.pts[i].z = measurements.boxes[input_indices[i]].delta[2];
        }
    }

    if (DIM == 2)
    {
        my_2_kd_tree_t index(DIM /*dim*/, points, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));
        index.buildIndex();
        const size_t num_results = 1;
        size_t ret_index;
        double out_dist_sqr;
        nanoflann::KNNResultSet<double> resultSet(num_results);
        resultSet.init(&ret_index, &out_dist_sqr);
        index.findNeighbors(resultSet, &query_pt[0], nanoflann::SearchParams(10, 0, false));
        return input_indices[ret_index];
    }
    else if (DIM == 3)
    {
        my_3_kd_tree_t index(DIM /*dim*/, points, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));
        index.buildIndex();
        const size_t num_results = 1;
        size_t ret_index;
        double out_dist_sqr;
        nanoflann::KNNResultSet<double> resultSet(num_results);
        resultSet.init(&ret_index, &out_dist_sqr);
        index.findNeighbors(resultSet, &query_pt[0], nanoflann::SearchParams(10, 0, false));
        return input_indices[ret_index];
    }
    else
    {
        throw std::runtime_error("dim has to be 2 or 3");
    }
}

template void findNeighbors<2>(const nexus_msgs::objectPoints &measurements, double *query_pt, const std::vector<int> &input_indices, const double &radius, std::vector<int> &output_indices);
template void findNeighbors<3>(const nexus_msgs::objectPoints &measurements, double *query_pt, const std::vector<int> &input_indices, const double &radius, std::vector<int> &output_indices);

template int getNearest<2>(const nexus_msgs::objectPoints &measurements, const std::vector<int> &input_indices, double *query_pt);
template int getNearest<3>(const nexus_msgs::objectPoints &measurements, const std::vector<int> &input_indices, double *query_pt);
