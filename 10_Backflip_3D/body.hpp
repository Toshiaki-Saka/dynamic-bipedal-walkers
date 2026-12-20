#pragma once
// body.hpp
// Kinematics, inertia matrix, bias vector, contact and torque matrices.
//
// Every point is   tip of leg 1 + sum_k c_k e_k ,   where e_k is a unit vector
// fixed in one of the seven links.  With the angular velocity w of the link
//   d/dt e = w x e ,   d2/dt2 e = dw x e + w x (w x e).

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include "parameter.hpp"

namespace robot {

enum Link { SHANK1, THIGH_1, TORSO_, ARM_1, ARM_2, THIGH_2, SHANK2, NL };
enum UnitVec { E_SH1, E_TH1, E_TR, E_LAT, E_A1, E_A2, E_TH2, E_SH2, NE };   // E_LAT: lateral axis
constexpr int NM = 8;                        // number of masses
using Coef = Eigen::Matrix<double, NE, 1>;

constexpr int kLinkCoord[NL][3] = {          // yaw, roll, pitch
    { A1, B1, TH1 }, { A1, B1, TH2 }, { PSI, RHO, PHI },
    { PSI, RHO, AS }, { PSI, RHO, AW }, { A2, B2, TH3 }, { A2, B2, TH4 } };
constexpr int kUnitLink[NE] = { SHANK1, THIGH_1, TORSO_, TORSO_, ARM_1, ARM_2, THIGH_2, SHANK2 };

/// Points of the robot as coefficients of the unit vectors.  side = +1 when
/// leg 1 is the left leg, -1 when it is the right one.
inline Coef point(double sh1, double th1, double tr, double lat,
                  double ar1 = 0, double ar2 = 0, double th2 = 0, double sh2 = 0)
{
    Coef c;
    c << sh1, th1, tr, lat, ar1, ar2, th2, sh2;
    return c;
}
inline Coef kneePoint1()            { return point(L1, 0, 0, 0); }
inline Coef hipPoint1()             { return point(L1, L2, 0, 0); }
inline Coef pelvisPoint(int s)      { return point(L1, L2, 0, -s*w_hip); }
inline Coef shoulderPoint1(int s)   { return point(L1, L2, Lt, s*(w_shoulder - w_hip)); }
inline Coef shoulderPoint2(int s)   { return point(L1, L2, Lt, -s*(w_shoulder + w_hip)); }
inline Coef hipPoint2(int s)        { return point(L1, L2, 0, -2*s*w_hip); }
inline Coef kneePoint2(int s)       { return point(L1, L2, 0, -2*s*w_hip, 0, 0, -L2); }
inline Coef tipPoint2(int s)        { return point(L1, L2, 0, -2*s*w_hip, 0, 0, -L2, -L1); }

struct Masses { double m[NM]; Coef c[NM]; };
inline const Masses& masses(int side)
{
    static const auto make = [](int s) {
        Masses b{ { m1, m2, mh, mt, ma, ma, m2, m1 }, {} };
        b.c[0] = point(a1, 0, 0, 0);
        b.c[1] = point(L1, a2, 0, 0);
        b.c[2] = pelvisPoint(s);
        b.c[3] = pelvisPoint(s);     b.c[3](E_TR)  = ct;
        b.c[4] = shoulderPoint1(s);  b.c[4](E_A1)  = -ca;
        b.c[5] = shoulderPoint2(s);  b.c[5](E_A2)  = -ca;
        b.c[6] = hipPoint2(s);       b.c[6](E_TH2) = -b2;
        b.c[7] = kneePoint2(s);      b.c[7](E_SH2) = -b1;
        return b;
    };
    static const Masses left = make(1), right = make(-1);
    return side > 0 ? left : right;
}

/// Principal moments of inertia (x, y, z axes of the link).
inline Vec3 linkInertia(int link)
{
    switch (link) {
    case TORSO_:             return { I_torso_x, I_torso_y, I_torso_z };
    case ARM_1: case ARM_2:  return { I_arm, I_arm, I_arm_z };
    default:                 return { 0.0, 0.0, I_leg_z };
    }
}

/// Positions and velocities of all links for one state.
struct Kin {
    int  side;
    Vec3 tip, vtip;
    Vec3 ax[NL][3];        // columns of the angular Jacobian: yaw, roll, pitch axis
    Vec3 bx[NL], bz[NL];   // x and z axes of the link (its y axis is ax[.][2])
    Vec3 w[NL], dw[NL];    // angular velocity; angular acceleration for ddq = 0
    Vec3 e[NE];

    Kin(const State& q, int side_) : side(side_), tip(q.head<3>()), vtip(q.segment<3>(NQ))
    {
        for (int l = 0; l < NL; ++l) {
            const int* k = kLinkCoord[l];
            const double ca_ = std::cos(q(k[0])), sa = std::sin(q(k[0]));
            const double cb = std::cos(q(k[1])), sb = std::sin(q(k[1]));
            const double ct_ = std::cos(q(k[2])), st = std::sin(q(k[2]));
            ax[l][0] = Vec3::UnitZ();
            ax[l][1] = Vec3(ca_, sa, 0);
            ax[l][2] = Vec3(-sa*cb, ca_*cb, sb);
            const Vec3 z(sa*sb, -ca_*sb, cb);
            bx[l] = ct_*ax[l][1] - st*z;
            bz[l] = st*ax[l][1] + ct_*z;
            const Vec3 w0 = q(NQ+k[0])*ax[l][0], w1 = q(NQ+k[1])*ax[l][1], w2 = q(NQ+k[2])*ax[l][2];
            w[l]  = w0 + w1 + w2;
            dw[l] = w0.cross(w1) + (w0 + w1).cross(w2);
        }
        for (int k = 0; k < NE; ++k) e[k] = k == E_LAT ? ax[TORSO_][2] : bz[kUnitLink[k]];
    }
    Vec3 pos(const Coef& c) const
    {
        Vec3 p = tip;
        for (int k = 0; k < NE; ++k) if (c(k) != 0) p += c(k)*e[k];
        return p;
    }
    Vec3 vel(const Coef& c) const
    {
        Vec3 v = vtip;
        for (int k = 0; k < NE; ++k) if (c(k) != 0) v += c(k)*w[kUnitLink[k]].cross(e[k]);
        return v;
    }
    /// Acceleration for ddq = 0.
    Vec3 accBias(const Coef& c) const
    {
        Vec3 a = Vec3::Zero();
        for (int k = 0; k < NE; ++k) if (c(k) != 0) {
            const int l = kUnitLink[k];
            a += c(k)*(dw[l].cross(e[k]) + w[l].cross(w[l].cross(e[k])));
        }
        return a;
    }
    Jac3 jac(const Coef& c) const
    {
        Jac3 J = Jac3::Zero();
        J.leftCols<3>().setIdentity();
        for (int k = 0; k < NE; ++k) if (c(k) != 0) {
            const int l = kUnitLink[k];
            for (int i = 0; i < 3; ++i) J.col(kLinkCoord[l][i]) += c(k)*ax[l][i].cross(e[k]);
        }
        return J;
    }
    Jac3 jacRot(int l) const
    {
        Jac3 J = Jac3::Zero();
        for (int i = 0; i < 3; ++i) J.col(kLinkCoord[l][i]) = ax[l][i];
        return J;
    }
    Eigen::Matrix3d inertia(int l) const
    {
        const Vec3 I = linkInertia(l);
        Eigen::Matrix3d T = I(0)*bx[l]*bx[l].transpose() + I(1)*ax[l][2]*ax[l][2].transpose()
                          + I(2)*bz[l]*bz[l].transpose();
        if (l == TORSO_) {         // the pelvis turns with the torso but does not pitch
            const Vec3 y = ax[l][2];
            T += I_pelvis*(Eigen::Matrix3d::Identity() - y*y.transpose());
        }
        return T;
    }
};

/// Inertia matrix M and bias vector h of  M ddq + h = S u + J^T lambda.
inline void massMatrix(const Kin& kin, MatQ& M, VecQ& h)
{
    M.setZero();
    h.setZero();
    const Masses& b = masses(kin.side);
    for (int i = 0; i < NM; ++i) {
        const Jac3 J = kin.jac(b.c[i]);
        M.noalias() += b.m[i]*J.transpose()*J;
        h.noalias() += b.m[i]*J.transpose()*(kin.accBias(b.c[i]) + g*Vec3::UnitZ());
    }
    for (int l = 0; l < NL; ++l) {
        const Eigen::Matrix3d I = kin.inertia(l);
        const Vec3 n = I*kin.dw[l] + kin.w[l].cross(I*kin.w[l]);
        Eigen::Matrix3d Ax;
        Ax << kin.ax[l][0], kin.ax[l][1], kin.ax[l][2];
        const Eigen::Matrix3d Ml = Ax.transpose()*I*Ax;
        const Vec3 hl = Ax.transpose()*n;
        const int* k = kLinkCoord[l];
        for (int r = 0; r < 3; ++r) {
            h(k[r]) += hl(r);
            for (int s = 0; s < 3; ++s) M(k[r],k[s]) += Ml(r,s);
        }
    }
}

/// Torque matrix.  Every torque acts with + on the distal link (shank, thigh,
/// arm) and with - on the proximal one; hip axes are those of the torso.
inline MatS torqueMatrix(const Kin& kin)
{
    MatS S = MatS::Zero();
    S(TH1,KNEE_1) = 1;      S(TH2,KNEE_1) = -1;
    S(TH4,KNEE_2) = 1;      S(TH3,KNEE_2) = -1;
    S(AS,SHOULDER_1) = 1;   S(PHI,SHOULDER_1) = -1;
    S(AW,SHOULDER_2) = 1;   S(PHI,SHOULDER_2) = -1;
    Eigen::Matrix3d axes;
    axes << kin.bx[TORSO_], kin.ax[TORSO_][2], kin.bz[TORSO_];
    const Jac3 Jt = kin.jacRot(TORSO_);
    S.middleCols<3>(HIP1_X) = (kin.jacRot(THIGH_1) - Jt).transpose()*axes;
    S.middleCols<3>(HIP2_X) = (kin.jacRot(THIGH_2) - Jt).transpose()*axes;
    return S;
}

/// Contact of the feet on the floor (bit 0: foot 1, bit 1: foot 2).  Rows of each
/// foot: position of the ankle (3), no spin about the vertical (1).  Multipliers:
/// ground force [N] and vertical moment [N m].
inline void contact(const Kin& kin, int feet, JacC& J, VecC& bias)
{
    const int n = (feet & 1) + (feet >> 1 & 1);
    J.resize(n*NC1, NQ);
    bias.resize(n*NC1);
    int r = 0;
    for (int f = 0; f < 2; ++f) if (feet >> f & 1) {
        const Coef c = f ? tipPoint2(kin.side) : Coef(Coef::Zero());
        const int  l = f ? SHANK2 : SHANK1;
        J.middleRows<3>(r) = kin.jac(c);
        J.row(r + 3) = kin.jacRot(l).row(2);
        bias.segment<3>(r) = kin.accBias(c);
        bias(r + 3) = kin.dw[l].z();
        r += NC1;
    }
}

/// Joint torques and the moments that the feet exert on the shanks (world x, y).
inline MatA actuatorMatrix(const Kin& kin)
{
    MatA S;
    S.leftCols<NU>()        = torqueMatrix(kin);
    S.middleCols<2>(NU)     = kin.jacRot(SHANK1).topRows<2>().transpose();
    S.middleCols<2>(NU + 2) = kin.jacRot(SHANK2).topRows<2>().transpose();
    return S;
}

/// Position and velocity of the centre of mass.
inline Vec3 comPosition(const Kin& kin)
{
    Vec3 p = Vec3::Zero();
    const Masses& b = masses(kin.side);
    for (int i = 0; i < NM; ++i) p += b.m[i]/m_total*kin.pos(b.c[i]);
    return p;
}
inline Vec3 comVelocity(const Kin& kin)
{
    Vec3 v = Vec3::Zero();
    const Masses& b = masses(kin.side);
    for (int i = 0; i < NM; ++i) v += b.m[i]/m_total*kin.vel(b.c[i]);
    return v;
}

/// Angular momentum about the centre of mass.
inline Vec3 angularMomentum(const Kin& kin)
{
    const Vec3 p = comPosition(kin), v = comVelocity(kin);
    const Masses& b = masses(kin.side);
    Vec3 H = Vec3::Zero();
    for (int i = 0; i < NM; ++i) H += b.m[i]*(kin.pos(b.c[i]) - p).cross(kin.vel(b.c[i]) - v);
    for (int l = 0; l < NL; ++l) H += kin.inertia(l)*kin.w[l];
    return H;
}

/// Total mechanical energy.
inline double energy(const Kin& kin)
{
    const Masses& b = masses(kin.side);
    double E = 0;
    for (int i = 0; i < NM; ++i)
        E += b.m[i]*(0.5*kin.vel(b.c[i]).squaredNorm() + g*kin.pos(b.c[i]).z());
    for (int l = 0; l < NL; ++l) E += 0.5*kin.w[l].dot(kin.inertia(l)*kin.w[l]);
    return E;
}

/// Jacobian and bias acceleration of the centre of mass.
inline void comJacobian(const Kin& kin, Jac3& J, Vec3& bias)
{
    J.setZero();
    bias.setZero();
    const Masses& b = masses(kin.side);
    for (int i = 0; i < NM; ++i) {
        J    += b.m[i]/m_total*kin.jac(b.c[i]);
        bias += b.m[i]/m_total*kin.accBias(b.c[i]);
    }
}

/// Lowest of head, shoulders, hands, hips and knees.
inline double bodyClearance(const Kin& k)
{
    const int s = k.side;
    Coef head = pelvisPoint(s), h1 = shoulderPoint1(s), h2 = shoulderPoint2(s);
    head(E_TR) = Lt + head_top;
    h1(E_A1) = -La;
    h2(E_A2) = -La;
    double z = 1e9;
    for (const Coef& c : { head, h1, h2, shoulderPoint1(s), shoulderPoint2(s), hipPoint1(),
                           hipPoint2(s), kneePoint1(), kneePoint2(s) })
        z = std::min(z, k.pos(c).z());
    return z;
}

} // namespace robot
