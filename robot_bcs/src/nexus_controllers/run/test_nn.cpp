#include "controller.h"

int getNearestToGripper(const nexus_msgs::objectPoints &m_weed_measurements, const geometry_msgs::Point *m_delta_pose, size_t &ret_index, double &out_dist_sqr)
{

    size_t N = m_weed_measurements.boxes.size();

    PointCloud<double> points;
    points.pts.resize(N);
    for (size_t i = 0; i < N; i++)
    {
        points.pts[i].x = m_weed_measurements.boxes[i].delta[0];
        points.pts[i].y = m_weed_measurements.boxes[i].delta[1];
        points.pts[i].z = m_weed_measurements.boxes[i].delta[2];
    }

    double query_pt[3];
    {

        query_pt[0] = m_delta_pose->x;
        query_pt[1] = m_delta_pose->y;
        query_pt[2] = m_delta_pose->z;
    }

    my_3_kd_tree_t index(3 /*dim*/, points, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));
    index.buildIndex();

    const size_t num_results = 1;
    nanoflann::KNNResultSet<double> resultSet(num_results);
    resultSet.init(&ret_index, &out_dist_sqr);
    index.findNeighbors(resultSet, &query_pt[0], nanoflann::SearchParams(10, 0, false));

    return ret_index;
}

nexus_msgs::objectPoints getPoints(std::vector<std::vector<double>> pts)
{
    nexus_msgs::objectPoints points;

    for (size_t i = 0; i < pts.size(); i++)
    {
        nexus_msgs::objectPoint pt;
        pt.delta.resize(3);
        pt.delta[0] = pts[i][0];
        pt.delta[1] = pts[i][1];
        pt.delta[2] = pts[i][2];

        points.boxes.push_back(pt);
    }

    return points;
}

int main()
{
    nexus_msgs::objectPoints pts = getPoints({{0, 0, 0}, {1, 1, 1}, {2, 2, 2}});
    geometry_msgs::Point *delta_pose = new geometry_msgs::Point();
    delta_pose->x = 1.5;
    delta_pose->y = 1.5;
    delta_pose->z = 1.5;

    size_t ret_index;
    double out_dist_sqr;
    getNearestToGripper(pts, delta_pose, ret_index, out_dist_sqr);

    std::cout << "ret_index " << ret_index << '\n';
    std::cout << "out_dist_sqr " << out_dist_sqr << '\n';

    delete delta_pose;
    return 0;
}