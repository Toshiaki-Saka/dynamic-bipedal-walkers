#pragma once
// body.hpp
// Inertia matrix, bias vector and mass-related quantities.
//
// Every mass sits at   tip + sum_k c_k (sin th_k, cos th_k) ,
// so with  s_k = sum_i m_i c_ik  and  W_jk = sum_i m_i c_ij c_ik (+ inertia)
//   M_xk = s_k cos th_k ,  M_yk = -s_k sin th_k ,  M_jk = W_jk cos(th_j - th_k)
//   h_x  = -sum_k s_k sin th_k dth_k^2 ,  h_y = m g - sum_k s_k cos th_k dth_k^2
//   h_j  = -g s_j sin th_j + sum_k W_jk sin(th_j - th_k) dth_k^2
// Without torso and arms this is exactly get_M / get_h of model 5.

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace robot {

constexpr int NA = NQ - 2;   // number of link angles
constexpr int NM = 8;        // number of masses

struct Body {
    Eigen::Matrix<double, NM, 1>  m;      // masses
    Eigen::Matrix<double, NM, NA> c;      // position coefficients
    Eigen::Matrix<double, NA, NA> W;
    Eigen::Matrix<double, NA, 1>  s;
    double mass;

    Body(double m_hip, double m_torso, double m_arm, double I_torso, double I_arm)
    {
        //    shank1 thigh1 hip    torso    stance arm swing arm thigh2 shank2
        m << m1,    m2,    m_hip, m_torso, m_arm,     m_arm,    m2,    m1;
        //   th1  th2   th3   th4   phi   as    aw
        c << a1,  0,    0,    0,    0,    0,    0,
             L1,  a2,   0,    0,    0,    0,    0,
             L1,  L2,   0,    0,    0,    0,    0,
             L1,  L2,   0,    0,    ct,   0,    0,
             L1,  L2,   0,    0,    Lt,  -ca,   0,
             L1,  L2,   0,    0,    Lt,   0,   -ca,
             L1,  L2,  -b2,   0,    0,    0,    0,
             L1,  L2,  -L2,  -b1,   0,    0,    0;
        W = c.transpose() * m.asDiagonal() * c;
        W(4,4) += I_torso;  W(5,5) += I_arm;  W(6,6) += I_arm;
        s = c.transpose() * m;
        mass = m.sum();
    }
};

inline const Body& body()
{
    static const Body b(mh, mt, ma, It, Ia);
    return b;
}

inline MatQ get_M(const State& q, const Body& b = body())
{
    MatQ M = MatQ::Zero();
    M(0,0) = M(1,1) = b.mass;
    for (int j = 0; j < NA; ++j) {
        M(0,2+j) = M(2+j,0) =  b.s(j)*std::cos(q(2+j));
        M(1,2+j) = M(2+j,1) = -b.s(j)*std::sin(q(2+j));
        for (int k = 0; k < NA; ++k)
            M(2+j,2+k) = b.W(j,k)*std::cos(q(2+j) - q(2+k));
    }
    return M;
}

inline VecQ get_h(const State& q, const Body& b = body())
{
    VecQ h = VecQ::Zero();
    h(1) = b.mass*g;
    for (int j = 0; j < NA; ++j) {
        const double w2 = q(NQ+2+j)*q(NQ+2+j);
        h(0) -= b.s(j)*std::sin(q(2+j))*w2;
        h(1) -= b.s(j)*std::cos(q(2+j))*w2;
        h(2+j) -= g*b.s(j)*std::sin(q(2+j));
        for (int k = 0; k < NA; ++k) {
            const double wk = q(NQ+2+k);
            h(2+j) += b.W(j,k)*std::sin(q(2+j) - q(2+k))*wk*wk;
        }
    }
    return h;
}

/// Height of the centre of mass.
inline double comHeight(const State& q)
{
    double y = q(1);
    for (int k = 0; k < NA; ++k) y += body().s(k)/body().mass*std::cos(q(2+k));
    return y;
}

/// Total mechanical energy.
inline double energy(const State& q)
{
    const VecQ dq = q.tail<NQ>();
    return 0.5*dq.dot(get_M(q)*dq) + body().mass*g*comHeight(q);
}

/// Lateral position of each mass, positive on the stance side.  The legs lean
/// inwards from the hip joints (w_hip) to the feet (w_step).
inline const Eigen::Matrix<double, NM, 1>& lateral()
{
    static const Eigen::Matrix<double, NM, 1> z = [] {
        const double thigh = w_hip + (w_step - w_hip)*b2/(L1 + L2);
        const double shank = w_hip + (w_step - w_hip)*(L2 + b1)/(L1 + L2);
        Eigen::Matrix<double, NM, 1> v;
        v << shank, thigh, 0, 0, w_shoulder, -w_shoulder, -thigh, -shank;
        return v;
    }();
    return z;
}

/// Moment about the vertical axis through the stance foot that the ground must
/// supply in single support so that the body does not turn [N m].
///
/// The motion stays planar; the lateral positions of the masses give every
/// fore-aft acceleration a lever arm:
///     Mz = sum_i m_i (z_i - z_foot) ddx_i ,     z > 0 on the stance side.
inline double yawMoment(const State& q, const VecQ& ddq)
{
    const Body& b = body();
    const auto& z = lateral();
    double Mz = 0;
    for (int i = 0; i < NM; ++i) {
        double ax = ddq(0);
        for (int k = 0; k < NA; ++k)
            ax += b.c(i,k)*( std::cos(q(2+k))*ddq(2+k)
                           - std::sin(q(2+k))*q(NQ+2+k)*q(NQ+2+k) );
        Mz += b.m(i)*(z[i] - w_step)*ax;
    }
    return Mz;
}

/// Moment of inertia of the whole body about the vertical axis through the
/// contact point of the stance foot [kg m^2].
inline double yawInertia(const State& q)
{
    const Body& b = body();
    const auto& z = lateral();
    double I = 0;
    for (int i = 0; i < NM; ++i) {
        double x = -R*std::sin(q(2));          // tip relative to the contact point
        for (int k = 0; k < NA; ++k) x += b.c(i,k)*std::sin(q(2+k));
        I += b.m(i)*(x*x + (z[i] - w_step)*(z[i] - w_step));
    }
    return I;
}

} // namespace robot
