
#include <rosbag/bag.h>
#include <nexus_msgs/objectPoints.h>
#include <nexus_msgs/objectPoint.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Point.h>
#include <ros/ros.h>
#include <tf/transform_listener.h>
#include <codian_manager.h>
#include <chrono>
#include <thread>
#include <nav_msgs/Odometry.h>

int random_num_in_range(int s)
{
    std::random_device rd;                       // obtain a random number from hardware
    std::mt19937 gen(rd());                      // seed the generator
    std::uniform_int_distribution<> distr(0, s); // define the range
    return distr(gen);
}

// Samples randomly from (b, e) into o, n elements
template <typename It, typename OutIt>
void sample(It b, It e, OutIt o, size_t n)
{
    // Number of elements in range.
    const size_t s = std::distance(b, e);
    // Generate n samples.
    for (size_t i = 0; i < n; ++i)
    {
        It it = b;
        // Move b iterator random number of steps forward.
        std::advance(it, random_num_in_range(s));
        // Write into output
        *(o++) = *it;
    }
}

template <typename T, typename Size>
inline std::vector<T> linspace(const T &x1, const T &x2, Size N)
{
    typedef std::vector<T> vector_type;

    vector_type ret(N);
    if ((N - 1) == Size())
    {
        ret[0] = x1;
    }
    else
    {
        const T h = (x2 - x1) / (N - 1);
        std::generate(ret.begin(), ret.end(),
                      [x = x1 - h, h]() mutable
                      {x += h; return x; });
    }
    return ret;
}

void appendObjects(nexus_msgs::objectPoints &objects, std::vector<std::vector<double>> base_points, ros::Time stamp, uint32_t start_id, int16_t classname = 2)
{
    uint32_t i = 1;
    for (auto base_point : base_points)
    {
        nexus_msgs::objectPoint object;
        object.base.push_back(base_point[0]);
        object.base.push_back(base_point[1]);
        object.base.push_back(base_point[2]);
        object.id = start_id + i;
        object.class_name = classname;
        objects.boxes.push_back(object);
        i++;
    }

    objects.header.stamp = stamp;
}

namespace fs = boost::filesystem;

std::string getFullPath(const std::string &folder, const std::string &filename)
{
    fs::path dir(folder);
    fs::path file(filename);
    fs::path full_path = dir / file;
    return full_path.string();
}

void flatten_z_base(std::vector<std::vector<double>> &v)
{
    double s = 0;
    for (auto i : v)
    {
        s += i[2];
    }
    double av = s / v.size();
    for (auto &i : v)
    {
        i[2] = av;
    }
}

double degreeToRad(double degree)
{
    return degree * M_PI / 180;
}

class LandmarkBagGenerator
{

public:
    LandmarkBagGenerator(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
    {
        readParams();
        if (!prepareROS())
        {
            ROS_ERROR("Failed to prepare ros");
            return;
        }
        else
        {
            ROS_INFO("Prepared ROS");
        }

        process();
    }

    void readParams()
    {

        assert(m_pnh.hasParam("output_path"));
        m_pnh.getParam("output_path", m_outpath);

        m_pnh.param("read_from_file", m_read_from_file, false);
        if (m_read_from_file)
        {
            assert(m_pnh.hasParam("input_path"));
            m_pnh.getParam("input_path", m_input_path);

            m_left_weed_points_file = getFullPath(m_input_path, "left_weed_points.txt");
            m_mid_weed_points_file = getFullPath(m_input_path, "mid_weed_points.txt");
            m_right_weed_points_file = getFullPath(m_input_path, "right_weed_points.txt");

            m_crop_points_file = getFullPath(m_input_path, "crop_points.txt");

        }

        m_pnh.param<bool>("flatten_base", m_flatten_base, false);
        m_pnh.param<bool>("include_odom", m_include_odom, false);
        m_pnh.param<bool>("sample_grid", m_sample_grid, false);

        m_pnh.param<double>("mid_min_angle", mid_min_angle, 0);
        m_pnh.param<double>("mid_max_angle", mid_max_angle, 2*M_PI);
        
        m_pnh.param<double>("left_min_angle", left_min_angle, 0);
        m_pnh.param<double>("left_max_angle", left_max_angle, 2*M_PI);
        
        m_pnh.param<double>("right_min_angle", right_min_angle, 0);
        m_pnh.param<double>("right_max_angle", right_max_angle, 2*M_PI);
        
        m_pnh.param<double>("mid_min_radius", mid_min_radius, 0);
        m_pnh.param<double>("mid_max_radius", mid_max_radius, 1);
        
        m_pnh.param<double>("left_min_radius", left_min_radius, 0);
        m_pnh.param<double>("left_max_radius", left_max_radius, 1);
        
        m_pnh.param<double>("right_min_radius", right_min_radius, 0);
        m_pnh.param<double>("right_max_radius", right_max_radius, 1);
        
        if (m_sample_grid)
        {
            assert(m_pnh.hasParam("start_x"));
            m_pnh.getParam("start_x", m_start_x);
            assert(m_pnh.hasParam("end_x"));
            m_pnh.getParam("end_x", m_end_x);

            assert(m_pnh.hasParam("start_y"));
            m_pnh.getParam("start_y", m_start_y);
            assert(m_pnh.hasParam("end_y"));
            m_pnh.getParam("end_y", m_end_y);

            assert(m_pnh.hasParam("start_z"));
            m_pnh.getParam("start_z", m_start_z);
            assert(m_pnh.hasParam("end_z"));
            m_pnh.getParam("end_z", m_end_z);

            assert(m_pnh.hasParam("grid_resolution"));
            m_pnh.getParam("grid_resolution", m_grid_resolution);
        }

        m_pnh.param("random_sampling", m_sample_random, false);

        m_pnh.param("lin_x", lin_x, 0.05);
        m_pnh.param("lin_y", lin_y, 0.0);
        m_pnh.param("lin_z", lin_z, 0.0);

        m_pnh.param("ang_x", ang_x, 0.0);
        m_pnh.param("ang_y", ang_y, 0.0);
        m_pnh.param("ang_z", ang_z, 0.0);

        m_pnh.param("num_points", m_num_points, 1);

        m_pnh.param<int>("start_id", start_id, 0);
        m_pnh.param<double>("depth", m_random_point_depth, -0.78);
        if (m_random_point_depth > -0.6 || m_random_point_depth < -0.9)
        {
            ROS_ERROR("depth out of bounds setting to -0.75");
            m_random_point_depth = -0.75;
        }
    }

    struct dataPoint
    {
        double x, y, z;
        bool weed_frame;
        bool polar;
    };

    std::vector<dataPoint> readFromFile(std::string f)
    {

        std::vector<dataPoint> data_points;

        std::ifstream file(f);
        std::string line;

        assert(std::ifstream(f));

        while (std::getline(file, line))
        {
            dataPoint dp;
            std::stringstream linestream(line);
            std::string frame;
            double val1;
            double val2;
            double val3;

            // If you have truly tab delimited data use getline() with third parameter.
            // If your data is just white space separated data
            // then the operator >> will do (it reads a space separated word into a string).
            std::getline(linestream, frame, ' '); // read up-to the first tab (discard tab).

            // Read the integers using the operator >>
            linestream >> val1 >> val2 >> val3;

            dp.x = val1;
            dp.y = val2;
            dp.z = val3;

            if (frame.find('b') != std::string::npos)
            {
                dp.weed_frame = false;
                dp.polar = false;
            }
            else if (frame.find('p') != std::string::npos)
            {
                dp.weed_frame = true;
                dp.polar = true;
            }
            else
            {
                dp.weed_frame = true;
                dp.polar = false;
            }

            data_points.push_back(dp);
        }

        return data_points;
    }

    bool checkTransform(std::string frame)
    {
        return m_listener.waitForTransform("base_footprint", frame,
                                           ros::Time(0), ros::Duration(3));
    }

    bool getGripperOffset(double &gripper_offset_x, double &gripper_offset_y, double &gripper_offset_z, std::string delta_ee_name, std::string delta_gripper_frame_name)
    {

        tf::StampedTransform transform;
        try
        {
            m_listener.waitForTransform(delta_ee_name, delta_gripper_frame_name, ros::Time(0), ros::Duration(3));
            m_listener.lookupTransform(delta_ee_name, delta_gripper_frame_name, ros::Time(0), transform);
        }
        catch (tf::TransformException ex)
        {
            ROS_ERROR("%s", ex.what());
            return false;
        }

        gripper_offset_x = transform.getOrigin().getX();
        gripper_offset_y = transform.getOrigin().getY();
        gripper_offset_z = transform.getOrigin().getZ();
        return true;
    }

    bool prepareROS()
    {
        std::string path = getFullPath(m_outpath, "test.bag");

        bag.open(path, rosbag::bagmode::Write);

        if (!checkTransform(mid_delta_frame))
        {
            ROS_ERROR("Could not find base_footprint to %s", mid_delta_frame.c_str());
            return false;
        }

        if (!checkTransform(left_delta_frame))
        {
            ROS_ERROR("Could not find base_footprint to %s", left_delta_frame.c_str());
            return false;
        }

        if (!checkTransform(right_delta_frame))
        {
            ROS_ERROR("Could not find base_footprint to %s", left_delta_frame.c_str());
            return false;
        }

        manager.registerCodian("mid_delta_base_frame");

        if (!getGripperOffset(mid_gripper_offset_x, mid_gripper_offset_y, mid_gripper_offset_z, mid_delta_ee_name, mid_delta_gripper_frame_name))
            return false;

        if (!getGripperOffset(right_gripper_offset_x, right_gripper_offset_y, right_gripper_offset_z, right_delta_ee_name, right_delta_gripper_frame_name))
            return false;

        if (!getGripperOffset(left_gripper_offset_x, left_gripper_offset_y, left_gripper_offset_z, left_delta_ee_name, left_delta_gripper_frame_name))
            return false;

        std::cout << "mid_gripper_offset_x, mid_gripper_offset_y, mid_gripper_offset_z" << '\n';
        std::cout << mid_gripper_offset_x << ' ' << mid_gripper_offset_y << ' ' << mid_gripper_offset_z << '\n';

        return true;
    }

    bool transformPointToBase(std::vector<double> delta_point, std::string delta_frame_name, std::vector<double> &base_point)
    {

        geometry_msgs::PointStamped d_point;
        d_point.header.frame_id = delta_frame_name;
        d_point.header.stamp = ros::Time(0);
        d_point.point.x = delta_point[0];
        d_point.point.y = delta_point[1];
        d_point.point.z = delta_point[2];

        geometry_msgs::PointStamped b_point;

        try
        {
            m_listener.transformPoint("base_footprint", d_point, b_point);
        }
        catch (tf::TransformException)
        {
            ROS_ERROR("[AreaChecker]: Failed to transform from (base_footprint) to (%s)", delta_frame_name.c_str());
            return false;
        }

        base_point.clear();
        base_point.push_back(b_point.point.x);
        base_point.push_back(b_point.point.y);
        base_point.push_back(b_point.point.z);

        return true;
    }

    void getRandomPoints(std::vector<dataPoint> &weed_points, 
                         const double &gripper_offset_x, 
                         const double &gripper_offset_y, 
                         const double &gripper_offset_z, 
                         const std::string &delta_frame,
                         const double& min_angle,
                         const double& max_angle,
                         const double& min_radius,
                         const double& max_radius
                         )
    {
        for (size_t i = 0; i < m_num_points; i++)
        {
            geometry_msgs::Point random_point;
            double min_angle_v = min_angle;
            double max_angle_v = max_angle;
            double min_radius_v = min_radius;
            double max_radius_v = max_radius;
            
            if (!manager.sampleRandom2DPointinRange(random_point, m_random_point_depth, min_angle_v, max_angle_v, min_radius_v, max_radius_v))
            {
                i--;
                continue;
            }

            std::vector<double> delta_point = std::vector<double>({random_point.x + gripper_offset_x, random_point.y + gripper_offset_y, m_random_point_depth + gripper_offset_z});
            std::vector<double> base_point;
            transformPointToBase(delta_point, delta_frame, base_point);

            if (base_point.size())
            {
                dataPoint dp;
                dp.weed_frame = false;
                dp.polar = false;
                dp.x = base_point[0];
                dp.y = base_point[1];
                dp.z = base_point[2];

                weed_points.push_back(dp);
            }
            else
            {
                i--;
            }
        }
    }

    void getLatticeGridPoints(std::vector<dataPoint> &weed_points, const double &gripper_offset_x, const double &gripper_offset_y, const double &gripper_offset_z, const std::string &delta_frame)
    {
        for (int i = 0; i < x_axis.size(); i++)
        {
            for (int j = 0; j < y_axis.size(); j++)
            {
                for (int k = 0; k < z_axis.size(); k++)
                {
                    bool isin = manager.isInWorkingArea(x_axis[i] + gripper_offset_x, y_axis[j] + gripper_offset_y, z_axis[k] + gripper_offset_z);
                    if (!isin)
                    {
                        continue;
                    }

                    std::vector<double> delta_point = std::vector<double>({x_axis[i] + gripper_offset_x, y_axis[j] + gripper_offset_y, z_axis[k] + gripper_offset_z});
                    std::vector<double> base_point;
                    transformPointToBase(delta_point, delta_frame, base_point);

                    if (base_point.size())
                    {
                        dataPoint dp;
                        dp.weed_frame = false;
                        dp.polar = false;
                        dp.x = base_point[0];
                        dp.y = base_point[1];
                        dp.z = base_point[2];

                        weed_points.push_back(dp);
                    }
                    else
                    {
                        i--;
                    }
                }
            }
        }
    }

    void getRandomGridPoints(std::vector<dataPoint> &weed_points, const double &gripper_offset_x, const double &gripper_offset_y, const double &gripper_offset_z, const std::string &delta_frame)
    {
        std::vector<double> x;
        std::vector<double> y;
        std::vector<double> z;

        for (size_t i = 0; i < m_num_points; i++)
        {
            x.clear();
            sample(x_axis.begin(), x_axis.end(), std::back_inserter(x), 1);
            y.clear();
            sample(y_axis.begin(), y_axis.end(), std::back_inserter(y), 1);
            z.clear();
            sample(z_axis.begin(), z_axis.end(), std::back_inserter(z), 1);

            bool isin = manager.isInWorkingArea(x[0] + gripper_offset_x, y[0] + gripper_offset_y, z[0] + gripper_offset_z);
            if (!isin)
            {
                i--;
                continue;
            }
            std::vector<double> delta_point = std::vector<double>({x[0] + gripper_offset_x, y[0] + gripper_offset_y, z[0] + gripper_offset_z});
            std::vector<double> base_point;
            transformPointToBase(delta_point, delta_frame, base_point);

            if (base_point.size())
            {
                dataPoint dp;
                dp.weed_frame = false;
                dp.polar = false;
                dp.x = base_point[0];
                dp.y = base_point[1];
                dp.z = base_point[2];

                weed_points.push_back(dp);
            }
            else
            {
                i--;
            }
        }
    }

    void process()
    {
        std::vector<dataPoint> mid_weed_points, left_weed_points, right_weed_points, crop_points;
        if (m_read_from_file)
        {
            mid_weed_points = readFromFile(m_mid_weed_points_file);
            left_weed_points = readFromFile(m_left_weed_points_file);
            right_weed_points = readFromFile(m_right_weed_points_file);

            crop_points = readFromFile(m_crop_points_file);
            for (const auto i : crop_points)
            {
                if (i.weed_frame)
                {
                    ROS_ERROR("Crop Points should be provided in base frame");
                    return;
                }
            }
        }
        else if (m_sample_grid)
        {

            x_axis = linspace<double, int>(m_start_x, m_end_x, m_grid_resolution);
            y_axis = linspace<double, int>(m_start_y, m_end_y, m_grid_resolution);
            z_axis = linspace<double, int>(m_start_z, m_end_z, m_grid_resolution);

            if (m_sample_random)
            {
                getRandomGridPoints(mid_weed_points, mid_gripper_offset_x, mid_gripper_offset_y, mid_gripper_offset_z, mid_delta_frame);
                getRandomGridPoints(left_weed_points, left_gripper_offset_x, left_gripper_offset_y, left_gripper_offset_z, left_delta_frame);
                getRandomGridPoints(right_weed_points, right_gripper_offset_x, right_gripper_offset_y, right_gripper_offset_z, right_delta_frame);
            }
            else
            {
                getLatticeGridPoints(mid_weed_points, mid_gripper_offset_x, mid_gripper_offset_y, mid_gripper_offset_z, mid_delta_frame);
                getLatticeGridPoints(left_weed_points, left_gripper_offset_x, left_gripper_offset_y, left_gripper_offset_z, left_delta_frame);
                getLatticeGridPoints(right_weed_points, right_gripper_offset_x, right_gripper_offset_y, right_gripper_offset_z, right_delta_frame);
            }
        }
        else if (m_sample_random)
        {

            getRandomPoints(mid_weed_points, mid_gripper_offset_x, mid_gripper_offset_y, mid_gripper_offset_z, mid_delta_frame, mid_min_angle, mid_max_angle, mid_min_radius, mid_max_radius);
            getRandomPoints(left_weed_points, left_gripper_offset_x, left_gripper_offset_y, left_gripper_offset_z, left_delta_frame, left_min_angle, left_max_angle, left_min_radius, left_max_radius);
            getRandomPoints(right_weed_points, right_gripper_offset_x, right_gripper_offset_y, right_gripper_offset_z, right_delta_frame, right_min_angle, right_max_angle, right_min_radius, right_max_radius);
        }
        else
        {
            ROS_ERROR("Please select an option <read_from_file,sample_grid,sample_random>");
            return;
        }

        std::vector<std::vector<double>> mid_weed_base_points = covertToBaseFrame(mid_weed_points, mid_gripper_offset_x, mid_gripper_offset_y, mid_gripper_offset_z, mid_delta_frame);
        std::vector<std::vector<double>> left_weed_base_points = covertToBaseFrame(left_weed_points, left_gripper_offset_x, left_gripper_offset_y, left_gripper_offset_z, left_delta_frame);
        std::vector<std::vector<double>> right_weed_base_points = covertToBaseFrame(right_weed_points, right_gripper_offset_x, right_gripper_offset_y, right_gripper_offset_z, right_delta_frame);

        std::vector<std::vector<double>> crop_base_points;
        for (const auto i : crop_points)
        {
            if (i.weed_frame)
            {
                ROS_ERROR("Crop Points should be provided in base frame");
                return;
            }

            crop_base_points.push_back(std::vector<double>({i.x, i.y, i.z}));
        }

        convertToROSTypes(mid_weed_base_points, left_weed_base_points, right_weed_base_points, crop_base_points);
    }

    void get_xy_from_theta(double th, double scale, double &x, double &y)
    {
        assert(scale <= 1.0);
        std::cout << "th " << th << ' ' << "scale " << scale << '\n';

        double radius = codian_td4_kinematics::getRadius(th);
        std::cout << "radius " << radius << '\n';
        radius *= scale;
        std::cout << "s radius " << radius << '\n';

        x = radius * cos(th);
        y = radius * sin(th);
    }

    std::vector<std::vector<double>> covertToBaseFrame(const std::vector<dataPoint> &data_points, const double &gripper_offset_x, const double &gripper_offset_y, const double &gripper_offset_z, const std::string &delta_frame)
    {
        std::vector<std::vector<double>> base_points;
        for (const auto &i : data_points)
        {
            if (i.polar)
            {
                std::vector<double> delta_point;
                delta_point.resize(3);
                get_xy_from_theta(degreeToRad(i.x), i.y, delta_point[0], delta_point[1]);
                delta_point[2] = i.z;

                delta_point = std::vector<double>({delta_point[0] + gripper_offset_x, delta_point[1] + gripper_offset_y, delta_point[2] + gripper_offset_z});
                std::vector<double> base_point;
                transformPointToBase(delta_point, delta_frame, base_point);

                if (base_point.size())
                    base_points.push_back(base_point);
            }
            else if (i.weed_frame)
            {

                std::vector<double> delta_point = std::vector<double>({i.x + gripper_offset_x, i.y + gripper_offset_y, i.z + gripper_offset_z});
                std::vector<double> base_point;
                transformPointToBase(delta_point, delta_frame, base_point);

                if (base_point.size())
                    base_points.push_back(base_point);
            }
            else
            {
                std::vector<double> base_point;
                base_point.push_back(i.x);
                base_point.push_back(i.y);
                base_point.push_back(i.z);
                base_points.push_back(base_point);
            }
        }
        return base_points;
    }

    void convertToROSTypes(std::vector<std::vector<double>> &mid_weed_base_points,
                           std::vector<std::vector<double>> &left_weed_base_points,
                           std::vector<std::vector<double>> &right_weed_base_points,
                           std::vector<std::vector<double>> &crop_base_points)
    {

        ros::Time now = ros::Time::now();

        nexus_msgs::objectPoints total_objects_mid;
        nexus_msgs::objectPoints weed_objects_mid;
        nexus_msgs::objectPoints crop_objects_mid;

        nexus_msgs::objectPoints total_objects_left;
        nexus_msgs::objectPoints weed_objects_left;
        nexus_msgs::objectPoints crop_objects_left;

        nexus_msgs::objectPoints total_objects_right;
        nexus_msgs::objectPoints weed_objects_right;
        nexus_msgs::objectPoints crop_objects_right;

        if (m_flatten_base)
        {
            flatten_z_base(mid_weed_base_points);
            flatten_z_base(left_weed_base_points);
            flatten_z_base(right_weed_base_points);
            flatten_z_base(crop_base_points);
        }

        appendObjects(weed_objects_mid, mid_weed_base_points, now, start_id);
        appendObjects(total_objects_mid, mid_weed_base_points, now, start_id);

        appendObjects(weed_objects_left, left_weed_base_points, now, start_id + (uint32_t)weed_objects_left.boxes.size());
        appendObjects(total_objects_left, left_weed_base_points, now, start_id + (uint32_t)weed_objects_left.boxes.size());

        appendObjects(weed_objects_right, right_weed_base_points, now, start_id + (uint32_t)weed_objects_right.boxes.size());
        appendObjects(total_objects_right, right_weed_base_points, now, start_id + (uint32_t)weed_objects_right.boxes.size());

        appendObjects(crop_objects_mid, crop_base_points, now, 0, 1);
        appendObjects(crop_objects_left, crop_base_points, now, 0, 1);
        appendObjects(crop_objects_right, crop_base_points, now, 0, 1);

        appendObjects(total_objects_mid, crop_base_points, now, 0, 1);
        appendObjects(total_objects_left, crop_base_points, now, 0, 1);
        appendObjects(total_objects_right, crop_base_points, now, 0, 1);

        if (m_include_odom)
        {
            nav_msgs::Odometry odom_msg;
            odom_msg.header.stamp = now;
            odom_msg.twist.twist.linear.x = lin_x;
            odom_msg.twist.twist.linear.y = lin_y;
            odom_msg.twist.twist.linear.z = lin_y;
            odom_msg.twist.twist.angular.x = ang_x;
            odom_msg.twist.twist.angular.y = ang_y;
            odom_msg.twist.twist.angular.z = ang_z;

            bag.write("/nexus/four_wheel/odom", now, odom_msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            bag.write("/nexus/four_wheel/odom", now + ros::Duration(0.1), odom_msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        bag.write("/nexus/landmarks/mid/weed", now + ros::Duration(2 * 0.1), weed_objects_mid);
        bag.write("/nexus/landmarks/mid/crop", now + ros::Duration(2 * 0.1), crop_objects_mid);
        bag.write("/nexus/landmarks/mid", now + ros::Duration(2 * 0.1), total_objects_mid);

        bag.write("/nexus/landmarks/left/weed", now + ros::Duration(2 * 0.1), weed_objects_left);
        bag.write("/nexus/landmarks/left/crop", now + ros::Duration(2 * 0.1), crop_objects_left);
        bag.write("/nexus/landmarks/left", now + ros::Duration(2 * 0.1), total_objects_left);

        bag.write("/nexus/landmarks/right/weed", now + ros::Duration(2 * 0.1), weed_objects_right);
        bag.write("/nexus/landmarks/right/crop", now + ros::Duration(2 * 0.1), crop_objects_right);
        bag.write("/nexus/landmarks/right", now + ros::Duration(2 * 0.1), total_objects_right);

        bag.close();
    }

private:
    std::string m_outpath;
    bool m_read_from_file;
    std::string m_input_path;
    bool m_flatten_base;
    bool m_include_odom;
    bool m_sample_grid;
    bool m_grid_resolution;
    double m_start_x, m_end_x;
    double m_start_y, m_end_y;
    double m_start_z, m_end_z;
    std::string m_left_weed_points_file;
    std::string m_mid_weed_points_file;
    std::string m_right_weed_points_file;

    std::string m_crop_points_file;
    double lin_x, lin_y, lin_z;
    double ang_x, ang_y, ang_z;
    bool m_sample_random;
    int m_num_points;
    double m_random_point_depth;

    double mid_min_angle;
    double mid_max_angle;
    
    double left_min_angle;
    double left_max_angle;
    
    double right_min_angle;
    double right_max_angle;
    
    double left_min_radius;
    double left_max_radius;
    
    double mid_min_radius;
    double mid_max_radius;
    
    double right_min_radius;
    double right_max_radius;

    std::string mid_delta_frame = "mid_delta_base_frame";
    std::string left_delta_frame = "left_delta_base_frame";
    std::string right_delta_frame = "right_delta_base_frame";

    std::string mid_delta_ee_name = "mid_delta_end_effector";
    std::string mid_delta_gripper_frame_name = "mid_delta_gripper_frame";

    std::string right_delta_ee_name = "right_delta_end_effector";
    std::string right_delta_gripper_frame_name = "right_delta_gripper_frame";

    std::string left_delta_ee_name = "left_delta_end_effector";
    std::string left_delta_gripper_frame_name = "left_delta_gripper_frame";

    tf::TransformListener m_listener;
    rosbag::Bag bag;
    CodianManager manager;
    double mid_gripper_offset_x, mid_gripper_offset_y, mid_gripper_offset_z;
    double left_gripper_offset_x, left_gripper_offset_y, left_gripper_offset_z;
    double right_gripper_offset_x, right_gripper_offset_y, right_gripper_offset_z;

    std::vector<std::vector<double>> mid_weed_base_points;
    std::vector<std::vector<double>> left_weed_base_points;
    std::vector<std::vector<double>> right_weed_base_points;

    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;

    std::vector<double> x_axis;
    std::vector<double> y_axis;
    std::vector<double> z_axis;

    int start_id;
};

int main(int argc, char *argv[])
{

    ros::init(argc, argv, "generate_landmark_bag");
    ros::NodeHandle nh, pnh("~");

    LandmarkBagGenerator lm(nh, pnh);
    return 0;
}
