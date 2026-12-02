// we will look at crop landmarks and weed landmarks, construct kd tree, and only have certain weed landmarks
#include "radius_filter.h"

template <typename T, typename FwdIt>
void append(FwdIt src_begin, FwdIt src_end, std::vector<T> &dst)
{
    dst.reserve(dst.size() + std::distance(src_begin, src_end));
    // capacity checks might slow the loop inside `insert` down
    dst.insert(dst.end(), src_begin, src_end);
}

RadiusFilter::RadiusFilter(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{
    m_radius = m_pnh.param("radius", 0.1);
    m_filter_close_to_crop = m_pnh.param("filter_close_to_crop", false);
    m_enabled = m_pnh.param("enable_on_start", false);

    m_radius_sq = pow(m_radius, 2);

    m_ddr.reset(new ddynamic_reconfigure::DDynamicReconfigure(m_pnh));
    setupDdreconfigureParams();

    m_weed_sub.subscribe(m_nh, "weed_topic", 1);
    m_crop_sub.subscribe(m_nh, "crop_topic", 1);

    m_filtered_weed_pub = m_nh.advertise<nexus_msgs::objectPoints>("weed_radius_filter_topic", 1);

    m_exact_sync = std::make_unique<message_filters::Synchronizer<m_exact_sync_policy>>(m_exact_sync_policy(5), m_weed_sub, m_crop_sub);
    m_exact_sync->registerCallback(boost::bind(&RadiusFilter::callback, this, _1, _2));
}

void RadiusFilter::setupDdreconfigureParams()
{
    m_ddr->registerVariable<double>("radius", m_radius, boost::bind(&RadiusFilter::radiusCB, this, _1), "radius", 0.0, 0.4);
    m_ddr->registerVariable<bool>("filter_close_to_crop", m_filter_close_to_crop, boost::bind(&RadiusFilter::filterCloseToCropCB, this, _1));
    m_ddr->registerVariable<bool>("enable", m_enabled, boost::bind(&RadiusFilter::enableCB, this, _1));
	m_ddr->publishServicesTopics();
}

void RadiusFilter::radiusCB(double v)
{
    m_radius = v;
    m_radius_sq = pow(m_radius, 2);
}

void RadiusFilter::filterCloseToCropCB(bool v)
{
    m_filter_close_to_crop = v;
}

void RadiusFilter::enableCB(bool v)
{
    m_enabled = v;
}

void RadiusFilter::callback(const nexus_msgs::objectPoints::ConstPtr &weeds, const nexus_msgs::objectPoints::ConstPtr &crops)
{
    nexus_msgs::objectPoints weed_out = *weeds;
    filter_nn(crops, weed_out);

    m_filtered_weed_pub.publish(weed_out);
}

void RadiusFilter::filter_nn(const nexus_msgs::objectPoints::ConstPtr &crops, nexus_msgs::objectPoints &weeds)
{

    if (!m_enabled || (weeds.boxes.size() == 0) || (crops->boxes.size() == 0)){
        return;
    }
    
    size_t N = crops->boxes.size();
    PointCloud<double> points;
    points.pts.resize(N);

    for (size_t i = 0; i < N; i++)
    {
        points.pts[i].x = crops->boxes[i].base[0];
        points.pts[i].y = crops->boxes[i].base[1];
    }

    my_2_kd_tree_t index(2, points, KDTreeSingleIndexAdaptorParams(10 /* max leaf */));
    index.buildIndex();

    std::vector<nexus_msgs::objectPoint>::iterator it = weeds.boxes.begin();

    while (it != weeds.boxes.end())
    {
        const size_t num_results = 1;
        size_t ret_index;
        double out_dist_sqr;
        nanoflann::KNNResultSet<double> resultSet(num_results);

        double query_pt[2];
        query_pt[0] = it->base[0];
        query_pt[1] = it->base[1];

        resultSet.init(&ret_index, &out_dist_sqr);
        index.findNeighbors(resultSet, &query_pt[0], nanoflann::SearchParams(10, 0, false));
        
        if ((out_dist_sqr > m_radius_sq) && !m_filter_close_to_crop)
        {
            it = weeds.boxes.erase(it);
        }
        else if ((out_dist_sqr < m_radius_sq) && m_filter_close_to_crop)
        {
            it = weeds.boxes.erase(it);
        }
        else
        {
            ++it;
        }
    }
}
