#ifndef PARTICLE_H_
#define PARTICLE_H_

#include "landmarks.h"

void get_quaternion(const double &roll, const double &pitch, const double &yaw, double &x, double &y, double &z, double &r);

class Particle
{
public:
    Particle();
    Particle(bool twod);
    Particle(VectorXd &xv, Landmarks &lms);
    ~Particle();

    // getters
    VectorXd &xv(); // robot pose
    Landmarks &lms();

    MatrixXd &Hf();

    // setters
    void setXv(VectorXd &xv);
    void setXf(std::vector<VectorXd> &xf);
    void setXfi(unsigned long i, VectorXd &vec);
    void setPf(std::vector<MatrixXd> &Pf);
    void setPfi(unsigned long i, MatrixXd &m);

    const double &getqX() { return _q_x; }
    const double &getqY() { return _q_y; }
    const double &getqZ() { return _q_z; }
    const double &getqR() { return _q_r; }

    std::vector<std::pair<int, int>> current_association;

    std::unordered_map<std::string, geometry_msgs::PointStamped> current_camera_point;
    std::unordered_map<std::string, tf::StampedTransform> current_world_to_camera_transform;
    std::unordered_map<std::string, Eigen::MatrixXd> current_camera_to_world_transform;

    std::vector<std::pair<size_t, double>> neg_info_indices_dists;

    uint16_t particle_id;

private:
    bool _twod;
    VectorXd _xv;
    MatrixXd _Hf;
    Landmarks _lms;
    double _q_x;
    double _q_y;
    double _q_z;
    double _q_r;
};
#endif