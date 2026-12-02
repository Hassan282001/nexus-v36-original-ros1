#include "particle.h"

void get_quaternion(const double &roll, const double &pitch, const double &yaw, double &x, double &y, double &z, double &r)
{
    const double yaw_div_2 = yaw * 0.5;
    const double pitch_div_2 = pitch * 0.5;
    const double roll_div_2 = roll * 0.5;

    const double cy = cos(yaw_div_2), sy = sin(yaw_div_2);
    const double cp = cos(pitch_div_2), sp = sin(pitch_div_2);
    const double cr = cos(roll_div_2), sr = sin(roll_div_2);

    const double ccc = cr * cp * cy;
    const double ccs = cr * cp * sy;
    const double css = cr * sp * sy;
    const double sss = sr * sp * sy;
    const double scc = sr * cp * cy;
    const double ssc = sr * sp * cy;
    const double csc = cr * sp * cy;
    const double scs = sr * cp * sy;

    r = (ccc + sss);
    x = (scc - css);
    y = (csc + scs);
    z = (ccs - ssc);
}

Particle::Particle()
{
}

Particle::Particle(bool twod)
{
    _twod = twod;
    if (twod)
    {
        _xv = VectorXd(3);
        _xv.setZero(3);
    }
    else
    {
        _xv = VectorXd(6);
        _xv.setZero(6);
    }

    _Hf = MatrixXd(3, 3);
    _Hf.setZero(3, 3);
}

Particle::Particle(VectorXd &xv,
                   Landmarks &lms)
{
    _xv = xv;
    _lms = lms;
}

Particle::~Particle()
{
}

VectorXd &Particle::xv()
{
    return _xv;
}

MatrixXd &Particle::Hf()
{
    return _Hf;
}

Landmarks &Particle::lms()
{
    return _lms;
}

void Particle::setXv(VectorXd &xv)
{

    _xv = xv;
    if (_twod)
    {
        get_quaternion(0, 0, _xv(2), _q_x, _q_y, _q_z, _q_r);
    }
    else
    {
        get_quaternion(_xv(3), _xv(4), _xv(5), _q_x, _q_y, _q_z, _q_r);
    }
}
