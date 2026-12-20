#pragma once
// simulation.hpp
// Simulation of one backflip: standing, crouch, thrust, flight, landing, standing.
// The equations of motion are integrated with the classical Runge-Kutta method,
// one step per control period; takeoff and touchdown of each foot are located by
// bisection within the step.

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include "parameter.hpp"
#include "body.hpp"
#include "control.hpp"

namespace robot {

/// Disturbances and simulation settings.
struct Setup {
    double t_end = 4.0;             // [s]
    double dt    = 0.001;           // control period and integration step [s]
    Vec3   push  = Vec3::Zero();    // impulse on the whole body at takeoff [N s]
    double twist = 0.0;             // yaw rate added to the whole body at takeoff [rad/s]
    double floor = 0.0;             // height of the floor at the landing [m]
};

struct Sample {
    double t;
    State  q;
    VecA   a;                             // joint torques, ankle moments [N m]
    Eigen::Matrix<double, 8, 1> lambda;   // force x, y, z [N], moment [N m] of foot 1, foot 2
    int    phase, feet;
    Eigen::Matrix<double, 4, 1> cop;      // CoP x, y of foot 1, foot 2, from the ankle [m]
    double energy, clearance;
    Vec3   com, vcom, H;                  // CoM position, velocity, angular momentum
};
using Logger = std::function<void(const Sample&)>;

struct Result {
    bool   ok = false;
    std::string message;
    double t_end = 0;
    double t_takeoff = 0, t_land = 0;     // [s]
    double apex = 0, rise = 0;            // highest CoM, the same above the standing height [m]
    double H_takeoff = 0;                 // angular momentum about the lateral axis [kg m^2/s]
    double rate_max = 0;                  // largest pitch rate of the torso [rad/s]
    double torso_land = 0;                // torso pitch at touchdown, not counting the turn [rad]
    double torso_turned = 0;              // lowest torso pitch reached [rad]
    double dx = 0, dy = 0;                // displacement of the feet [m]
    double peak_takeoff = 0, peak_land = 0;             // vertical force / weight
    double max_torque = 0, max_ankle = 0, max_power = 0; // [N m], [N m], [W]
    double mu = 0;                        // required friction
    double clearance = std::numeric_limits<double>::infinity();   // body in flight [m]
    double knee_max = 0, knee_min = 10, hip_max = 0;    // [rad]
    double work = 0;                      // joint work, sum of |power| dt [J]
    double impact_loss = 0;               // energy lost in the touchdown impacts [J]
    double settle = 0;                    // norm of the velocities at the end
    int    landings = 0;                  // number of touchdown events
};

/// Classical Runge-Kutta step with constant torques.
inline State rk4(const State& q, double h, const VecA& a, int feet)
{
    auto rhs = [&](const State& s) {
        const Dynamics d(Kin(s, 1), feet);
        State x;
        x.head<NQ>() = s.tail<NQ>();
        x.tail<NQ>() = d.F*a + d.f;
        return x;
    };
    const State k1 = rhs(q), k2 = rhs(q + 0.5*h*k1), k3 = rhs(q + 0.5*h*k2), k4 = rhs(q + h*k3);
    return q + h/6*(k1 + 2*k2 + 2*k3 + k4);
}

/// Inelastic impact: afterwards the feet in `feet` are at rest.
inline State impact(const State& q, int feet)
{
    const Kin kin(q, 1);
    MatQ M;
    VecQ h;
    massMatrix(kin, M, h);
    JacC J;
    VecC jq;
    contact(kin, feet, J, jq);
    const Eigen::Matrix<double, NQ, Eigen::Dynamic, 0, NQ, 2*NC1> MiJ = M.llt().solve(J.transpose());
    const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, 2*NC1, 2*NC1> X = (J*MiJ).eval().inverse();
    const VecC v = J*q.tail<NQ>();
    State n = q;
    n.tail<NQ>() -= MiJ*(X*v);
    return n;
}

inline Result simulate(const FlipParam& p, const Setup& su = {}, const Logger& log = {})
{
    constexpr double inf = std::numeric_limits<double>::infinity();
    const double weight = m_total*g;
    Result res;
    State q = standing();
    Control c;
    c.p = p;
    c.z_stand = comPosition(Kin(q, 1)).z() - h_foot;
    c.enter(Phase::Crouch, 0.0, q);
    int    feet = 3;                        // bit 0: foot 1, bit 1: foot 2 on the floor
    bool   flown = false, armed = false;
    double t = 0.0, floor = 0.0;
    const Vec3 start = 0.5*(Kin(q, 1).tip + Kin(q, 1).pos(tipPoint2(1)));

    auto fail = [&](const char* why) {
        res.message = why;
        res.t_end = t;
        return res;
    };
    auto height = [&](const State& s, int f) {            // of the sole above the floor
        const Kin k(s, 1);
        return (f ? k.pos(tipPoint2(1)).z() : k.tip.z()) - h_foot - floor;
    };

    const long n_max = std::lround(su.t_end/su.dt);
    for (long n = 0; n < n_max; ++n) {
        // --- phase switching ---------------------------------------------------
        if (c.phase == Phase::Crouch && t >= p.T_crouch - 1e-9) c.enter(Phase::Thrust, t, q);
        if (c.phase == Phase::Tuck && q(PHI) <= -p.open)        c.enter(Phase::Open, t, q);
        const VecA a = c.torque(t, q, feet);

        // --- monitor -----------------------------------------------------------
        const Kin kin(q, 1);
        Eigen::Matrix<double, 8, 1> lam = Eigen::Matrix<double, 8, 1>::Zero();
        Eigen::Matrix<double, 4, 1> cop = Eigen::Matrix<double, 4, 1>::Zero();
        double fz = 0;
        if (feet) {
            const Dynamics d(kin, feet);
            const VecC l = d.Lu*a + d.l0;
            for (int f = 0, k = 0; f < 2; ++f) if (feet >> f & 1) {
                lam.segment<4>(4*f) = l.segment<4>(k);
                const double Fz = l(k+2);
                if (Fz > 0.05*weight) {
                    cop(2*f)   = -(a(NU+2*f+1) + h_foot*l(k))/Fz;
                    cop(2*f+1) =  (a(NU+2*f) - h_foot*l(k+1))/Fz;
                    res.mu = std::max(res.mu, l.segment<2>(k).norm()/Fz);
                }
                fz += Fz;
                k += NC1;
            }
        }
        const Vec3 com = comPosition(kin);
        const double clear = bodyClearance(kin) - floor;
        if (log) log({ t, q, a, lam, static_cast<int>(c.phase), feet, cop, energy(kin), clear,
                       com, comVelocity(kin), angularMomentum(kin) });
        const VecU pw = a.head<NU>().cwiseProduct(torqueMatrix(kin).transpose()*q.tail<NQ>()).cwiseAbs();
        double& peak = flown ? res.peak_land : res.peak_takeoff;
        peak = std::max(peak, fz/weight);
        res.max_torque   = std::max(res.max_torque, a.head<NU>().cwiseAbs().maxCoeff());
        res.max_ankle    = std::max(res.max_ankle, a.tail<4>().cwiseAbs().maxCoeff());
        res.max_power    = std::max(res.max_power, pw.maxCoeff());
        res.work        += pw.sum()*su.dt;
        res.apex         = std::max(res.apex, com.z());
        res.rate_max     = std::max(res.rate_max, std::abs(q(NQ+PHI)));
        res.torso_turned = std::min(res.torso_turned, q(PHI));
        const double k_1 = q(TH1) - q(TH2), k_2 = q(TH4) - q(TH3);
        const double hip = q(PHI) - std::min(q(TH2), q(TH3));
        res.knee_max = std::max({ res.knee_max, k_1, k_2 });
        res.knee_min = std::min({ res.knee_min, k_1, k_2 });
        res.hip_max  = std::max(res.hip_max, hip);
        if (!feet) res.clearance = std::min(res.clearance, clear);

        if (!q.allFinite() || q.tail<NQ>().cwiseAbs().maxCoeff() > 200) return fail("numerical divergence");
        if (std::max(k_1, k_2) > knee_flex_max || std::min(k_1, k_2) < knee_flex_min)
            return fail("knee exceeds its range of motion");
        if (hip > hip_flex_max)     return fail("thigh hits the torso");
        if (clear < 0.02)           return fail("the body hits the floor");
        if (std::abs(q(RHO)) > 1.0) return fail("falls sideways");
        if (flown && feet && std::abs(q(PHI) - c.turn - torso_stand) > 1.6)
            return fail("falls over after the landing");
        if (flown && !feet && t - res.t_takeoff > 1.5) return fail("no landing");

        // --- one control period --------------------------------------------------
        // Event functions: vertical force of a loaded foot, height of a free one.
        // In the thrust the feet are pulled up as soon as they carry less than 5 % of
        // the weight together; the force cannot be brought to exactly zero with the
        // CoP inside the sole.
        const double f_min = c.phase == Phase::Thrust ? 0.025*weight : 0.0;
        VecA u = a;
        auto event = [&](const State& s, int f) {
            if (feet >> f & 1) {
                const Dynamics d(Kin(s, 1), feet);
                const int k = f == 1 && (feet & 1) ? NC1 : 0;
                return d.Lu.row(k+2).dot(u) + d.l0(k+2) - f_min;
            }
            return armed ? height(s, f) : inf;
        };
        const double t_next = (n + 1)*su.dt;
        for (int guard = 0; t_next - t > 1e-12; ++guard) {
            if (guard > 10) return fail("too many contact changes");
            double h = t_next - t;
            State  qn = rk4(q, h, u, feet);
            int    hit = -1;
            for (int f = 0; f < 2; ++f) if (event(qn, f) < 0) {
                double lo = 0, hi = h;
                while (hi - lo > 1e-11) {
                    const double mid = 0.5*(lo + hi);
                    (event(rk4(q, mid, u, feet), f) < 0 ? hi : lo) = mid;
                }
                hit = f;
                h = hi;
                qn = rk4(q, h, u, feet);
            }
            q = qn;
            t += h;
            if (hit < 0) break;

            if (feet >> hit & 1) {                                // a foot lifts off
                if (feet == 3 && event(q, 1 - hit) < 0.01*weight) feet = 0;   // both together
                else feet &= ~(1 << hit);
                armed = false;
                if (!feet && !flown) {                            // takeoff
                    if (c.phase != Phase::Thrust) return fail("the feet lift off during the crouch");
                    flown = true;
                    res.t_takeoff = t;
                    const Kin k(q, 1);
                    res.H_takeoff = angularMomentum(k).y();
                    const Vec3 arm = k.tip - comPosition(k);      // disturbance of the whole body
                    q.segment<3>(NQ) += su.push/m_total + su.twist*Vec3::UnitZ().cross(arm);
                    for (int i : { A1, A2, PSI }) q(NQ+i) += su.twist;
                    c.turn = -2*pi;
                    c.enter(Phase::Tuck, t, q);
                }
            } else {                                              // touchdown
                if (!res.landings++) {
                    res.t_land = t;
                    res.torso_land = q(PHI) - c.turn;
                }
                feet |= 1 << hit;
                if (feet != 3 && std::abs(height(q, 1 - hit)) < 1e-4) feet = 3;
                for (int f = 0; f < 2; ++f)
                    if ((feet >> f & 1) && std::abs(q(f ? TH4 : TH1) - c.turn) > 1.0)
                        return fail("the sole does not reach the floor flat");
                const double E0 = energy(Kin(q, 1));
                q = impact(q, feet);
                res.impact_loss += E0 - energy(Kin(q, 1));
                if (c.phase != Phase::Land) c.enter(Phase::Land, t, q);
            }
            u = c.torque(t, q, feet);                             // react to the new contact
        }
        t = t_next;
        if (flown && feet != 3 && !armed) {
            double low = inf;
            for (int f = 0; f < 2; ++f) if (!(feet >> f & 1)) low = std::min(low, height(q, f));
            if (low < -0.003) return fail("the feet scuff the floor");
            armed = low > (c.phase == Phase::Land ? 1e-4 : 0.01 + std::max(0.0, su.floor));
            if (armed && !res.landings) floor = su.floor;    // the feet are clear of both levels
        }
    }
    const Kin kin(q, 1);
    const Vec3 end = 0.5*(kin.tip + kin.pos(tipPoint2(1)));
    res.rise   = res.apex - c.z_stand - h_foot;
    res.dx     = end.x() - start.x();
    res.dy     = end.y() - start.y();
    res.settle = q.tail<NQ>().norm();
    res.t_end  = t;
    res.ok     = flown && feet == 3 && res.settle < 0.2;
    res.message = !flown ? "no takeoff" : feet != 3 ? "not standing on both feet"
                : res.ok ? "completed" : "still moving at the end";
    return res;
}

} // namespace robot
