#include "weed_isolator.h"

WeedIsolator::WeedIsolator(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{

    m_weed_pub = m_nh.advertise<nexus_msgs::objectPoints>("weed_out_topic", 1);
    // m_crop_pub = m_nh.advertise<nexus_msgs::objectPoints>("crop_out_topic", 1);

    m_weed_sub.subscribe(m_nh, "weed_topic", 1);
    m_crop_sub.subscribe(m_nh, "crop_topic", 1);
    /*
    Synchronize topics for callback
    */
    m_pnh.param<double>("filter_radius", m_radius, 0.05);

    m_exact_synchronizer = new message_filters::Synchronizer<m_exact_policy>(m_exact_policy(5), m_weed_sub, m_crop_sub);
    m_exact_synchronizer->registerCallback(boost::bind(&WeedIsolator::weedCropCb, this, _1, _2));
}

WeedIsolator::~WeedIsolator() {}

void WeedIsolator::weedCropCb(const nexus_msgs::objectPoints::ConstPtr &weed_msg, const nexus_msgs::objectPoints::ConstPtr &crop_msg)
{
    nexus_msgs::objectPoints weed_measurements = *weed_msg;
    nexus_msgs::objectPoints crop_measurements = *crop_msg;

    filterNeighbors(weed_measurements, crop_measurements);

    m_weed_pub.publish(weed_measurements);
}

void WeedIsolator::filterNeighbors(nexus_msgs::objectPoints &weed_measurements, nexus_msgs::objectPoints &crop_measurements)
{

    size_t N = crop_measurements.boxes.size();

    if (N == 0)
    {
        weed_measurements.boxes.clear();
        return;
    }

    PointCloud points;

    points.pts.resize(N);
    for (size_t i = 0; i < N; i++)
    {
        points.pts[i].x = crop_measurements.boxes[i].base[0];
        points.pts[i].y = crop_measurements.boxes[i].base[1];
    }

    my_kd_tree_t index(2, points, KDTreeSingleIndexAdaptorParams(10));
    index.buildIndex();

    std::vector<nexus_msgs::objectPoint>::iterator wm_it = weed_measurements.boxes.begin();

    double r = pow(m_radius, 2);

    while (wm_it != weed_measurements.boxes.end())
    {
        double query_pt[2];
        query_pt[0] = wm_it->base[0];
        query_pt[1] = wm_it->base[1];

        std::vector<std::pair<size_t, double>> indices_dists;
        RadiusResultSet<double, size_t> resultSet(r, indices_dists);
        index.findNeighbors(resultSet, query_pt, nanoflann::SearchParams(32, 0, false));

        if (resultSet.size())
        {
            ++wm_it;
        }
        else
        {
            wm_it = weed_measurements.boxes.erase(wm_it);
        }
    }
}
