#ifndef LANDMARK_H_
#define LANDMARK_H_
#include "mrpt_includes.h"

struct LandMark
{
    VectorXd xf_ = VectorXd::Zero(3);
    MatrixXd Pf_ = MatrixXd::Zero(3, 3);
    VectorXd zp_ = VectorXd::Zero(3);

    MatrixXd Sf_ = MatrixXd::Zero(3, 3);

    double u;
    double v;

    VectorXd &xf()
    {
        return xf_;
    }

    MatrixXd &Pf()
    {
        return Pf_;
    }

    VectorXd &Zp()
    {
        return zp_;
    }

    MatrixXd &Sf()
    {
        return Sf_;
    }

    void setXf(VectorXd &xf)
    {
        xf_ = xf;
    }

    VectorXd getXf() const
    {
        return xf_;
    }

    void setPf(MatrixXd &Pf)
    {
        Pf_ = Pf;
    }

    void setSf(MatrixXd &Sf)
    {
        Sf_ = Sf;
    }

    int reliability_count;
    uint32_t id;
    int16_t class_name;
};

struct Landmarks
{

    std::vector<LandMark> nodes;
    int s;
    std::optional<std::vector<double>> divisors;
    Eigen::MatrixXd m_transform = Eigen::MatrixXd::Identity(4, 4);

    Landmarks()
    {
        s = 0;
    }

    LandMark *get_landmark_by_index(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return &(nodes[i]);
    }

    double *get_landmark_pose(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return &(nodes[i]).xf()(0);
    }

    int16_t &get_landmark_class(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return nodes[i].class_name;
    }

    const uint32_t get_landmark_id(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return nodes[i].id;
    }

    int get_landmark_index_from_id(const uint32_t id)
    {
        for (int index = 0; index < nodes.size(); index++)
        {
            if (nodes[index].id == id)
                return index;
        }
        return -1;
    }

    Eigen::MatrixXd get_landmark_covariance(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return nodes[i].Pf();
    }

    int &get_landmark_reliability_count(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return nodes[i].reliability_count;
    }

    const double &get_landmark_u_coordinate(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return nodes[i].u;
    }

    const double &get_landmark_v_coordinate(const uint32_t i)
    {
        assert(i >= 0 && i < nodes.size());
        return nodes[i].v;
    }

    int size() const
    {
        return this->nodes.size();
    }

    void clear_landmarks()
    {
        this->nodes.clear();
        s = 0;
        return;
    }

    void setTransform(const Eigen::MatrixXd &transform)
    {
        m_transform = transform;
    }

    void remove_lm_idx(int index_to_remove)
    {

        assert(index_to_remove < this->size());
        this->nodes.erase(nodes.begin() + index_to_remove);
    }

    inline double kdtree_get_pt(const size_t idx, int dim) const
    {
        return get_kd_pt(idx, dim);
    }

    inline size_t kdtree_get_point_count() const
    {
        return size();
    }

    template <class BBOX>
    bool kdtree_get_bbox(BBOX & /* bb */) const
    {
        return false;
    }

    double get_kd_pt(const size_t idx, int dim) const
    {

        assert(static_cast<int>(idx) < this->size());
        assert(dim == 0 || dim == 1 || dim == 2);

        if (!m_transform.isIdentity(1e-4))
        {
            VectorXd mu_homo(4);
            VectorXd xf = nodes[idx].getXf();
            mu_homo << xf(0), xf(1), xf(2), 1;
            VectorXd mutrans = m_transform * mu_homo;

            return mutrans(dim);
        }
        else
        {
            VectorXd xf = nodes[idx].getXf();
            return xf(dim);
        }
    }

    /* Function to insert a node at the beginning or end of the linked list */
    int insert(LandMark &landmark)
    {

        landmark.id = s;
        nodes.push_back(landmark);
        s++;

        return this->size() - 1;
    }

    int insert_known_id(LandMark &landmark, const int id)
    {

        landmark.id = id;
        nodes.push_back(landmark);
        s++;

        return this->size() - 1;
    }

    void print_list()
    {
        for (int i = 0; i < nodes.size(); i++)
        {
            std::cout << "idx: " << i << " : reliability : " << nodes[i].reliability_count << '\n';
            std::cout << "pose " << nodes[i].xf() << '\n';
            std::cout << "cov " << nodes[i].Pf() << '\n';
            
        }
    }
};

#endif
