#ifndef VEC_H
#define VEC_H

#include <cmath>
#include <stdexcept>
#include <vector>
#include <iostream>
#include <algorithm>
#include <assert.h>

template<int DIM>
class Vec {
    public:

        std::vector<double> vec;
        // -------------------------------------------------------------------------
        /// @name Constructors
        // -------------------------------------------------------------------------

        Vec<DIM>() { vec.resize(DIM, 0.0);}
        
        Vec<DIM>(const std::vector<double>& v){
            assert (v.size() == DIM);
            vec = v;
        }

        Vec<DIM>(const Vec<DIM>& v_){
            *this = v_;
        }
    
         Vec<DIM>(const double& v) { 
            vec.resize(DIM, 0.0);
            for (auto &i : vec)
                i = v;
        }

         Vec<DIM>(const double& v1, const double& v2) { 
            if (DIM == 1)
            {
                vec.resize(1);
                vec[0] = v1;
            }
            else if (DIM == 2)
            {
                vec.resize(2);
                vec[0] = v1;
                vec[1] = v2;
            }
        }
        
         Vec<DIM>(const double& v1, const double& v2, const double& v3) { 
            if (DIM == 1)
            {
                vec.resize(1);
                vec[0] = v1;
            }
            else if (DIM == 2)
            {
                vec.resize(2);
                vec[0] = v1;
                vec[1] = v2;
            }
            else if (DIM == 3)
            {
                vec.resize(3);
                vec[0] = v1;
                vec[1] = v2;
                vec[2] = v3;
            }
        }
                 
        size_t size() const{
            return vec.size();
        }

        static Vec<DIM> unit_x()    { 
            if (DIM == 2)
                return Vec<DIM>(1.0, 0.0);
            else if (DIM == 3)
                return Vec<DIM>(1.0, 0.0, 0.0);

        }
    
        static Vec<DIM> unit_y()    { 
            if (DIM == 2)
                return Vec<DIM>(0.0, 1.0);
            else if (DIM == 3)
                return Vec<DIM>(0.0, 1.0, 0.0);

        }
        
        static Vec<DIM> unit_z()    { 
            if (DIM == 3)
                return Vec<DIM>(0.0, 0.0, 1.0);
            else
                throw std::runtime_error("vec of size less than 3");
        }

        static Vec<DIM> zero()      { 
            return Vec<DIM>();
        }

        static size_t dimension(){ return DIM; }
                
        // -------------------------------------------------------------------------
        /// @name Overload operators
        // -------------------------------------------------------------------------

        // ----------
        // Additions
        // ----------


        Vec<DIM> operator+(const Vec<DIM> &v_) const {
            Vec<DIM> sum;
            for (size_t i = 0; i<DIM; i++){
                sum[i] = vec[i] + v_[i]; 
            }
            return sum;
        }

        Vec<DIM>& operator+= (const Vec<DIM> &v_) {
            for (size_t i = 0; i<DIM; i++){
                vec[i] += v_[i];
            }
            return *this;
        }

        Vec<DIM> operator+(const double& f_) const {
            Vec<DIM> sum;
            for (size_t i = 0; i<DIM; i++){
                sum[i]=vec[i] + f_;
            }
            return sum;
        }

        /// lhs scalar cwise addition
        friend Vec<DIM> operator+(const double& d_, const Vec<DIM>& vec) {
            Vec<DIM> sum;
            for (size_t i = 0; i<DIM; i++){
                sum[i]=d_+vec[i];
            }
            return sum;
        }

        Vec<DIM>& operator+= (const double& f_) {
            for (size_t i = 0; i<DIM; i++){
                vec[i] += f_;
            }
            return *this;
        }

        // -------------
        // Substractions
        // -------------


        Vec<DIM> operator-(const Vec<DIM> &v_) const {
            Vec<DIM> diff;
            for (size_t i = 0; i<DIM; i++){
                diff[i]=vec[i] - v_[i];
            }
            return diff;
        }

        Vec<DIM>& operator-= (const Vec<DIM>& v_) {
            for (size_t i = 0; i<DIM; i++){
                vec[i] -= v_[i];
            }
            return *this;
        }

        /// opposite vector

        Vec<DIM> operator-() const {
            Vec<DIM> neg;
            for (size_t i = 0; i<DIM; i++){
                neg[i]=-vec[i];
            }
            return neg;
        }

        Vec<DIM> operator-(const double& f_) const { 
            Vec<DIM> neg;
            for (size_t i = 0; i<DIM; i++){
                neg[i] = vec[i]-f_;
            }
            return neg; 
        }

        /// lhs scalar cwise substraction
        friend Vec<DIM> operator-(const double& d_, const Vec<DIM>& vec) {
            Vec<DIM> neg;
            for (size_t i = 0; i<DIM; i++){
                neg[i] = d_-vec[i];
            }
            return neg; 
        }

        Vec<DIM>& operator-= (const double& f_) {
            for (size_t i = 0; i<DIM; i++){
                vec[i] -= f_;
            }
            return *this;
        }

        // -------------
        // Comparisons
        // -------------

        bool operator!= (const Vec<DIM> &v_) const {
            
            std::vector<bool> elements;
            for (size_t i = 0; i<DIM; i++)
            {
                elements.push_back(vec[i] == v_[i]);
            }

            return !std::all_of(elements.begin(), elements.end(), [](bool v) { return v; });

        }


        bool operator==(const Vec<DIM>& d_) const {
            std::vector<bool> elements;
            for (size_t i = 0; i<DIM; i++)
            {
                elements.push_back(vec[i] == d_[i]);
            }
            return std::all_of(elements.begin(), elements.end(), [](bool v) { return v; });
        }

        // -------------
        // Divisions
        // -------------

        Vec<DIM> operator/(const double& d_) const {
            Vec<DIM> div;
            for (size_t i = 0; i<DIM; i++){
                div[i] = vec[i]/d_;
            }
            return div; 
        }

        Vec<DIM>& operator/=(const double& d_) {  
            for (size_t i = 0; i<DIM; i++){
                vec[i] /= d_;
            }
            return *this;
        }

        Vec<DIM> operator/(const Vec<DIM> &v_) const {
            Vec<DIM> div;
            for (size_t i = 0; i<DIM; i++){
                div[i] = vec[i]/v_[i];
            }
            return div; 
        }

        // ----------------
        // Multiplication
        // ----------------

        /// rhs scalar multiplication
        Vec<DIM> operator*(const double& d_) const {
            Vec<DIM> mul;
            for (size_t i = 0; i<DIM; i++)
            {
                mul[i]=vec[i]*d_;
            }
            return mul;
        }

        /// lhs scalar multiplication
        friend Vec<DIM> operator*(const double& d_, const Vec<DIM>& vec) {
            Vec<DIM> mul;
            for (size_t i = 0; i<DIM; i++)
            {
                mul[i]=d_*vec[i];
            }
            return mul;
        }

        Vec<DIM>& operator*=(const double& d_) {

            for (size_t i = 0; i<DIM; i++)
            {
                vec[i]*=d_;
            }
            return *this;
        }

        Vec<DIM> operator*(const Vec<DIM> &v_) const {
            
            Vec<DIM> mul;
            for (size_t i = 0; i<DIM; i++)
            {
                mul[i] = vec[i]*v_[i];
            }
            return mul;
        }

        Vec<DIM> operator*=(const Vec<DIM>& d_) {
            for (size_t i = 0; i<DIM; i++)
            {
                vec[i]=d_[i]*vec[i];
            }
            return *this;
        }

        // -------------------------------------------------------------------------
        /// @name Operators on vector
        // -------------------------------------------------------------------------

        /// cross product
        Vec<DIM> cross(const Vec<DIM>& v_) const {

            if (vec.size() == 3)
            {
                Vec<DIM> cross;
                cross[0] = vec[1]*v_[2]-vec[2]*v_[1];
                cross[1] = vec[2]*v_[0]-vec[0]*v_[2];
                cross[2] = vec[0]*v_[1]-vec[1]*v_[0];
                return cross;

            }
            else
            {
                throw std::runtime_error("not implemented");
            }
            
        }

        /// dot product
        double dot(const Vec<DIM>& v_) const {
            double sum = 0;
            for (size_t i = 0; i<DIM; i++)
            {
                sum += vec[i]*v_[i];
            }
            return sum;
        }

        /// Compute the cotangente (i.e. 1./tan) between 'this' and v_
        double cotan(const Vec<DIM>& v_) const {
            // cot(alpha ) = dot(v1, v2) / ||cross(v1, v2)||
            // = ||v1||*||v2||*cos( angle(v1, v2) ) / ||v1||*||v2|| * sin( angle(v1, v2) )
            // = cos( angle(v1, v2) ) / sin( angle(v1, v2) )
            // = 1 / tan( angle(v1, v2) )
            // = cot( angle(v1, v2) ) = cot( alpha )
            return (this->dot(v_)) / (this->cross(v_)).norm();
        }

        double norm_squared() const {
            return dot(*this);
        }

        Vec<DIM> normalized() const {
            return (*this) * (double(1)/std::sqrt(norm_squared()));
        }

        double normalize() {
            double l = std::sqrt(norm_squared());
            double f = double(1) / l;

            for (size_t i = 0; i<this->size(); i++)
            {
                this->vec[i]*=f;
            }
            return l;
        }

        double norm() const {
            return std::sqrt(norm_squared());
        }

        // -------------------------------------------------------------------------
        /// @name Accessors
        // -------------------------------------------------------------------------

        const double& operator[](int i) const{
            return this->vec[i];
        }

        double& operator[](int i){
            return this->vec[i];
        }

        /// Conversion returns the memory address of the vector.
        /// Very convenient to pass a Vec pointer as a parameter to OpenGL:
        /// @code
        /// Vec pos, normal;
        /// glNormal3fv(normal);
        /// glVertex3fv(pos);
        /// @endcode
        operator const double*() const { return &this->vec[0]; }

        /// Conversion returns the memory address of the vector. (Non const version)
        operator double*() { return &this->vec[0]; }

        friend std::ostream& operator<<(std::ostream& os, const Vec<DIM>& v)
        {
            for (auto& i : v.vec)
                os << i << ' ';

            return os;
        }
};

typedef Vec<3> Vec3;
typedef Vec<2> Vec2;
typedef Vec<1> Vec1;

#endif // VEC_H
