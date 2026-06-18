// main.cpp
// Top-level simulation loop for the semicircular-foot walking robot.

#include <iostream>
#include <fstream>
#include <iomanip>
#include <limits>
#include <charconv>
#include <array>
#include <vector>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <Eigen/Dense>

#include "parameter.hpp"
#include "dynamics.hpp"
#include "change_DLS.hpp"
#include "jacobians.hpp"
#include "get_M.hpp"
#include "get_h.hpp"
#include "get_v.hpp"
#include "get_v2.hpp"
#include "mat_writer.hpp"

using namespace robot;

// Python-compatible shortest round-trip double representation
// Equivalent to Python's repr(float) / str(float)
// Python-compatible shortest round-trip double representation.
// Finds the minimum number of significant digits (1..17) such that
// parsing the string back yields the exact same bit pattern.
static std::string py_repr(double v)
{
    if (std::isnan(v)) return "nan";
    if (std::isinf(v)) return v > 0.0 ? "inf" : "-inf";

    std::array<char, 32> buf;
    for (int p = 1; p <= 17; ++p) {
        auto [ptr, ec] = std::to_chars(buf.data(), buf.data() + buf.size(),
                                       v, std::chars_format::general, p);
        if (ec != std::errc{}) continue;

        double check;
        auto [ptr2, ec2] = std::from_chars(buf.data(), ptr, check);
        if (ec2 == std::errc{} && check == v) {
            std::string s(buf.data(), ptr);
            // Python always shows a decimal point for floats
            if (s.find('.') == std::string::npos && s.find('e') == std::string::npos)
                s += ".0";
            return s;
        }
    }

    // Fallback: full precision
    auto [ptr, ec] = std::to_chars(buf.data(), buf.data() + buf.size(),
                                   v, std::chars_format::general, 17);
    std::string s(buf.data(), ptr);
    if (s.find('.') == std::string::npos && s.find('e') == std::string::npos)
        s += ".0";
    return s;
}

// -----------------------------------------------------------------------
// Dormand-Prince RK45 adaptive-step integrator (equivalent to ode45)
//
// Butcher tableau (DOPRI5 / Dormand-Prince):
//   c2=1/5,  c3=3/10, c4=4/5, c5=8/9, c6=c7=1
//   5th-order propagation weights: b = [35/384, 0, 500/1113, 125/192,
//                                       -2187/6784, 11/84, 0]
//   Error coefficients (b5 - b4):  e = [71/57600, 0, -71/16695, 71/1920,
//                                       -17253/339200, 22/525, -1/40]
//   FSAL property: k7 of accepted step == k1 of next step.
// -----------------------------------------------------------------------
struct StepResult {
    double t_end;
    State  q_end;
    bool   event_hit;
};

StepResult integrate(double t0, double tf,
                     State q0,
                     SimState& ss,
                     double rtol = 1e-6,
                     double atol = 1e-9)
{
    // --- DOPRI5 Butcher tableau coefficients ---
    constexpr double a21 = 1.0/5.0;
    constexpr double a31 = 3.0/40.0,        a32 = 9.0/40.0;
    constexpr double a41 = 44.0/45.0,       a42 = -56.0/15.0,       a43 = 32.0/9.0;
    constexpr double a51 = 19372.0/6561.0,  a52 = -25360.0/2187.0,  a53 = 64448.0/6561.0,  a54 = -212.0/729.0;
    constexpr double a61 = 9017.0/3168.0,   a62 = -355.0/33.0,      a63 = 46732.0/5247.0,  a64 = 49.0/176.0,    a65 = -5103.0/18656.0;
    // 5th-order weights (b)
    constexpr double b1 = 35.0/384.0,  b3 = 500.0/1113.0, b4 = 125.0/192.0,
                     b5 = -2187.0/6784.0,   b6 = 11.0/84.0;
    // Error coefficients (b5th - b4th)
    constexpr double e1 =  71.0/57600.0,   e3 = -71.0/16695.0,        e4 = 71.0/1920.0,
                     e5 = -17253.0/339200.0, e6 = 22.0/525.0,          e7 = -1.0/40.0;

    constexpr double safety    = 0.9;
    constexpr double min_scale = 0.2;
    constexpr double max_scale = 10.0;
    constexpr double h_min     = 1e-12;
    constexpr double h_max     = 0.01;

    double t = t0;
    State  q = q0;

    // Initial step size estimate
    double h = std::min(h_max, (tf - t0) * 0.01);

    double prev_event = heelStrikeEvent(t, q);

    // k1 for FSAL: compute once at start
    SimState ss_k1 = ss;
    State k1 = dyn_DLS2(t, q, ss_k1);
    bool  fsal_valid = true;   // k1 is already computed

    while (t < tf) {
        if (h < h_min)
            throw std::runtime_error("integrate: step size too small");

        h = std::min(h, tf - t);

        // Save ss before this attempted step (for rollback on rejection)
        const SimState ss_saved = ss;

        // --- Stage evaluations (each uses isolated SimState copy) ---
        if (!fsal_valid) {
            SimState ss_tmp = ss;
            k1 = dyn_DLS2(t, q, ss_tmp);
        }

        SimState ss2 = ss;
        const State k2 = dyn_DLS2(t + h/5.0,
                                   q + h*a21*k1,
                                   ss2);

        SimState ss3 = ss;
        const State k3 = dyn_DLS2(t + 3.0*h/10.0,
                                   q + h*(a31*k1 + a32*k2),
                                   ss3);

        SimState ss4 = ss;
        const State k4 = dyn_DLS2(t + 4.0*h/5.0,
                                   q + h*(a41*k1 + a42*k2 + a43*k3),
                                   ss4);

        SimState ss5 = ss;
        const State k5 = dyn_DLS2(t + 8.0*h/9.0,
                                   q + h*(a51*k1 + a52*k2 + a53*k3 + a54*k4),
                                   ss5);

        SimState ss6 = ss;
        const State k6 = dyn_DLS2(t + h,
                                   q + h*(a61*k1 + a62*k2 + a63*k3 + a64*k4 + a65*k5),
                                   ss6);

        // 5th-order solution
        const State q_next = q + h*(b1*k1 + b3*k3 + b4*k4 + b5*k5 + b6*k6);
        const double t_next = t + h;

        // k7 = FSAL: same as k1 of the next step
        SimState ss7 = ss;
        const State k7 = dyn_DLS2(t_next, q_next, ss7);

        // --- Error estimate ---
        const State err_vec = h*(e1*k1 + e3*k3 + e4*k4 + e5*k5 + e6*k6 + e7*k7);

        // Mixed absolute/relative tolerance (RMS norm)
        double err_rms = 0.0;
        for (int i = 0; i < STATE_DIM; ++i) {
            const double sc = atol + rtol * std::max(std::abs(q(i)), std::abs(q_next(i)));
            err_rms += (err_vec(i) / sc) * (err_vec(i) / sc);
        }
        err_rms = std::sqrt(err_rms / STATE_DIM);

        if (err_rms <= 1.0) {
            // --- Accept step ---
            // Commit SimState: re-evaluate at accepted point
            SimState ss_commit = ss;
            (void)dyn_DLS2(t_next, q_next, ss_commit);

            const double cur_event = heelStrikeEvent(t_next, q_next);

            // Heel-strike event detection (downward zero-crossing)
            bool event_now = false;
            if (ss.flag1 == 0 && prev_event * cur_event < 0.0 && prev_event > 0.0) {
                event_now = true;
            }
            if (ss.flag1 == 1) {
                const double tt = t_next - ss.t_tmp;
                if ((q_next(3) - q_next(4)) >= 0.1 && tt > Tset1) {
                    if (prev_event * cur_event < 0.0 && prev_event > 0.0)
                        event_now = true;
                }
            }

            if (event_now) {
                ss = ss_commit;
                return { t_next, q_next, true };
            }

            prev_event = cur_event;
            q  = q_next;
            t  = t_next;
            ss = ss_commit;

            // FSAL: reuse k7 as k1 of next step
            k1         = k7;
            fsal_valid = true;

            // Adjust step size (PI controller approximation)
            const double scale = std::min(max_scale,
                                          std::max(min_scale,
                                                   safety * std::pow(err_rms, -0.2)));
            h = std::min(h * scale, h_max);

        } else {
            // --- Reject step: restore ss and shrink h ---
            ss = ss_saved;
            fsal_valid = false;
            const double scale = std::max(min_scale,
                                          safety * std::pow(err_rms, -0.2));
            h *= scale;
        }
    }

    return { t, q, false };
}

// -----------------------------------------------------------------------
// Compute contact forces lambda and control input U for logging
// -----------------------------------------------------------------------
struct LambdaU {
    Eigen::Vector4d lambda;
    Eigen::Vector3d U;
};

LambdaU get_lambda(const State& q, double tt, SimState& ss)
{
    const auto S   = makeS();
    const auto S13 = makeS13();
    const auto S2  = makeS2();

    const auto M    = get_M(q);
    const auto h    = get_h(q);
    const auto Minv = M.inverse();
    const auto Jv1  = J1(q);
    const auto dJv1 = dJ1(q);
    const auto Jv2  = J2(q);
    const auto dJv2 = dJ2(q);
    const auto Xi2  = Jv2 * Minv * Jv2.transpose();
    const auto Y2   = Eigen::Matrix<double, 6, 6>::Identity()
                    - Jv2.transpose() * Xi2.inverse() * Jv2 * Minv;

    LambdaU out;
    out.lambda.setZero();
    out.U.setZero();

    auto singleStanceLambdaU = [&](const Eigen::Vector3d& v) {
        const auto A = (S.transpose() * Minv * Y2 * S).eval();
        const auto B = (S.transpose() * Minv
                      * (Y2 * h + Jv2.transpose() * Xi2.inverse() * dJv2 * q.segment<6>(6))).eval();

        const Eigen::Vector3d u = A.inverse() * (v + B);
        out.U = u;

        const auto lam2 = (Xi2.inverse() * Jv2 * Minv * (h - S * u)
                         - Xi2.inverse() * dJv2 * q.segment<6>(6)).eval();

        out.lambda(0) = lam2(0);
        out.lambda(1) = lam2(1);
    };

    if (ss.flag1 == 0) {
        const Eigen::Vector3d y  { q(2) - q(3), q(3) - q(4), q(4) - q(5) };
        const Eigen::Vector3d dy { q(8) - q(9), q(9) - q(10), q(10) - q(11) };
        const Eigen::Vector3d v  = -Kd * dy + Kp * (Eigen::Vector3d{0.0, 2.0 * alpha1, 0.0} - y);
        singleStanceLambdaU(v);
        return out;
    }

    if (ss.flag2 == 1) {
        const Eigen::Vector3d u_z = Eigen::Vector3d::Zero();
        out.U = u_z;

        const auto Xi1 = Jv1 * Minv * Jv1.transpose();
        out.lambda = Xi1.inverse() * Jv1 * Minv * (h - S * u_z)
                   - Xi1.inverse() * dJv1 * q.segment<6>(6);
        return out;
    }

    if (ss.flag2 == 2) {
        if (tt < T1) {
            const Eigen::Vector3d u_z = Eigen::Vector3d::Zero();
            out.U = u_z;

            const auto Xi1 = Jv1 * Minv * Jv1.transpose();
            out.lambda = Xi1.inverse() * Jv1 * Minv * (h - S * u_z)
                       - Xi1.inverse() * dJv1 * q.segment<6>(6);
        } else if (tt >= T1 && tt < T2) {
            const Eigen::Vector2d u13{10.0, 0.1};

            const auto Xi1 = Jv1 * Minv * Jv1.transpose();
            const auto Y1  = Eigen::Matrix<double, 6, 6>::Identity()
                           - Jv1.transpose() * Xi1.inverse() * Jv1 * Minv;
            const auto A2  = (S2.transpose() * Minv * Y1 * S2).eval();
            const auto B2  = (S2.transpose() * Minv * Y1 * (S13 * u13 - h)
                            - S2.transpose() * Minv * Jv1.transpose()
                            * Xi1.inverse() * dJv1 * q.segment<6>(6)).eval();

            const double v2 = get_v2(tt, q, ss.flag2, ss.qq);
            const double u2 = (1.0 / A2(0, 0)) * (v2 - B2(0));

            out.U = Eigen::Vector3d{u13(0), u2, u13(1)};

            const auto Su = (S13 * u13 + S2 * u2).eval();
            out.lambda = Xi1.inverse() * Jv1 * Minv * (h - Su)
                       - Xi1.inverse() * dJv1 * q.segment<6>(6);
        } else {
            const double dq3 = q(8);
            const double dq4 = q(9);
            const double dq5 = q(10);
            const double dq6 = q(11);

            const double v1 = -Kd * (dq3 - dq4) + Kp * (-(q(2) - q(3)));
            const double v3 = -Kd * (dq5 - dq6) + Kp * (-(q(4) - q(5)));
            const double v2 = get_v2(tt, q, ss.flag2, ss.qq);

            singleStanceLambdaU(Eigen::Vector3d{v1, v2, v3});
        }

        return out;
    }

    if (ss.flag2 == 3) {
        const Eigen::Vector3d v = get_v(tt, q, ss.flag2);
        singleStanceLambdaU(v);
        return out;
    }

    return out;
}

// -----------------------------------------------------------------------
// main
// -----------------------------------------------------------------------
int main()
{
    double ts = 0.0;
    const double tf = 3.0;

    State q0 = makeQ0();
    SimState ss;

    std::vector<double>          time_log;
    std::vector<State>           result_log;
    std::vector<Eigen::Vector4d> lambda_log;
    std::vector<Eigen::Vector3d> input_log;

    for (int step = 0; step < 100; ++step) {
        if (ts >= tf) {
            std::cout << "Simulation end reached.\n";
            break;
        }

        ss.a = 1;

        // --- Adaptive RK45 (DOPRI5) integration until heel-strike or tf ---
        // Logging is dense: record state at each accepted step
        double t    = ts;
        State  q    = q0;
        bool   event_hit = false;
        double t_end     = tf;
        State  q_end     = q0;

        // Step-size parameters
        constexpr double rtol   = 1e-6;
        constexpr double atol   = 1e-9;
        constexpr double safety    = 0.9;
        constexpr double min_scale = 0.2;
        constexpr double max_scale = 10.0;
        constexpr double h_min     = 1e-12;
        constexpr double h_max_val = 0.01;

        // Dormand-Prince Butcher tableau
        constexpr double a21 = 1.0/5.0;
        constexpr double a31 = 3.0/40.0,       a32 = 9.0/40.0;
        constexpr double a41 = 44.0/45.0,      a42 = -56.0/15.0,      a43 = 32.0/9.0;
        constexpr double a51 = 19372.0/6561.0, a52 = -25360.0/2187.0, a53 = 64448.0/6561.0, a54 = -212.0/729.0;
        constexpr double a61 = 9017.0/3168.0,  a62 = -355.0/33.0,     a63 = 46732.0/5247.0, a64 = 49.0/176.0,  a65 = -5103.0/18656.0;
        constexpr double b1 = 35.0/384.0, b3 = 500.0/1113.0, b4 = 125.0/192.0,
                         b5 = -2187.0/6784.0,  b6 = 11.0/84.0;
        constexpr double e1 =  71.0/57600.0,    e3 = -71.0/16695.0,       e4 = 71.0/1920.0,
                         e5 = -17253.0/339200.0, e6 = 22.0/525.0,          e7 = -1.0/40.0;

        double h = std::min(h_max_val, (tf - ts) * 0.01);
        double prev_event = heelStrikeEvent(t, q);

        // FSAL: compute k1 once
        SimState ss_k1_init = ss;
        State k1 = dyn_DLS2(t, q, ss_k1_init);
        bool fsal_valid = true;

        while (t < tf) {
            if (h < h_min)
                throw std::runtime_error("main loop: step size too small");

            h = std::min(h, tf - t);

            // Log current accepted state before stepping
            time_log.push_back(t);
            result_log.push_back(q);
            const double tt_log = t - ss.t_tmp;
            auto lu = get_lambda(q, tt_log, ss);
            lambda_log.push_back(lu.lambda);
            input_log.push_back(lu.U);

            const SimState ss_saved = ss;

            if (!fsal_valid) {
                SimState ss_tmp = ss;
                k1 = dyn_DLS2(t, q, ss_tmp);
            }

            SimState ss2 = ss;
            const State k2 = dyn_DLS2(t + h/5.0,       q + h*a21*k1,                          ss2);
            SimState ss3 = ss;
            const State k3 = dyn_DLS2(t + 3.0*h/10.0,  q + h*(a31*k1 + a32*k2),               ss3);
            SimState ss4 = ss;
            const State k4 = dyn_DLS2(t + 4.0*h/5.0,   q + h*(a41*k1 + a42*k2 + a43*k3),      ss4);
            SimState ss5 = ss;
            const State k5 = dyn_DLS2(t + 8.0*h/9.0,   q + h*(a51*k1 + a52*k2 + a53*k3 + a54*k4), ss5);
            SimState ss6 = ss;
            const State k6 = dyn_DLS2(t + h,            q + h*(a61*k1 + a62*k2 + a63*k3 + a64*k4 + a65*k5), ss6);

            const State  q_next = q + h*(b1*k1 + b3*k3 + b4*k4 + b5*k5 + b6*k6);
            const double t_next = t + h;

            // k7 (FSAL)
            SimState ss7 = ss;
            const State k7 = dyn_DLS2(t_next, q_next, ss7);

            // Error estimate
            const State err_vec = h*(e1*k1 + e3*k3 + e4*k4 + e5*k5 + e6*k6 + e7*k7);
            double err_rms = 0.0;
            for (int i = 0; i < STATE_DIM; ++i) {
                const double sc = atol + rtol * std::max(std::abs(q(i)), std::abs(q_next(i)));
                err_rms += (err_vec(i)/sc) * (err_vec(i)/sc);
            }
            err_rms = std::sqrt(err_rms / STATE_DIM);

            if (err_rms <= 1.0) {
                // Accept step
                SimState ss_commit = ss;
                (void)dyn_DLS2(t_next, q_next, ss_commit);

                const double cur_event = heelStrikeEvent(t_next, q_next);

                bool ev = false;
                if (ss.flag1 == 0 && prev_event * cur_event < 0.0 && prev_event > 0.0)
                    ev = true;
                if (ss.flag1 == 1) {
                    const double tt2 = t_next - ss.t_tmp;
                    if ((q_next(3) - q_next(4)) >= 0.1 && tt2 > Tset1)
                        if (prev_event * cur_event < 0.0 && prev_event > 0.0)
                            ev = true;
                }

                if (ev) {
                    event_hit = true;
                    t_end = t_next;
                    q_end = q_next;
                    ss = ss_commit;
                    break;
                }

                prev_event = cur_event;
                q  = q_next;
                t  = t_next;
                ss = ss_commit;
                k1 = k7;
                fsal_valid = true;

                const double scale = std::min(max_scale,
                                              std::max(min_scale,
                                                       safety * std::pow(err_rms, -0.2)));
                h = std::min(h * scale, h_max_val);
            } else {
                // Reject step: restore ss, shrink h
                ss = ss_saved;
                fsal_valid = false;
                h *= std::max(min_scale, safety * std::pow(err_rms, -0.2));
            }
        }

        if (!event_hit) {
            t_end = t;
            q_end = q;
        }

        std::cout << "Impact time = " << t_end << "\n";

        ss.t_tmp   = t_end;
        ss.tmp_qpre = q_end;
        ss.flag2   = 1;
        ss.a       = 1;
        ss.flag1   = 1;
        ts         = t_end;

        q0 = change_DLS(q_end, ss.flag2, ss.flag3);
        std::cout << "Post-impact q0: " << q0.transpose() << "\n";

        if (!event_hit) {
            break;
        }
    }

    {
        std::ofstream f("result.csv");
        f << "time,result_0,result_1,result_2,result_3,result_4,result_5,"
             "result_6,result_7,result_8,result_9,result_10,result_11\n";
        for (std::size_t i = 0; i < time_log.size(); ++i) {
            f << py_repr(time_log[i]);
            for (int j = 0; j < 12; ++j) {
                f << "," << py_repr(result_log[i](j));
            }
            f << "\n";
        }
    }

    {
        std::ofstream f("lambda.csv");
        f << "time,l1,l2,l3,l4\n";
        for (std::size_t i = 0; i < time_log.size(); ++i) {
            f << time_log[i];
            for (int j = 0; j < 4; ++j) {
                f << "," << lambda_log[i](j);
            }
            f << "\n";
        }
    }

    {
        std::ofstream f("input.csv");
        f << "time,u1,u2,u3\n";
        for (std::size_t i = 0; i < time_log.size(); ++i) {
            f << time_log[i];
            for (int j = 0; j < 3; ++j) {
                f << "," << input_log[i](j);
            }
            f << "\n";
        }
    }

    // ---- Write MAT-file v5 (binary): data/correct_result.mat ----------
    {
        const int N = static_cast<int>(time_log.size());

        // Flatten time (N×1)
        std::vector<double> time_flat(time_log.begin(), time_log.end());

        // Flatten result (N×12, row-major)
        std::vector<double> result_flat;
        result_flat.reserve(static_cast<size_t>(N) * 12);
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < 12; ++j)
                result_flat.push_back(result_log[i](j));

        // Flatten lambda (N×4, row-major)
        std::vector<double> lambda_flat;
        lambda_flat.reserve(static_cast<size_t>(N) * 4);
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < 4; ++j)
                lambda_flat.push_back(lambda_log[i](j));

        // Flatten input (N×3, row-major)
        std::vector<double> input_flat;
        input_flat.reserve(static_cast<size_t>(N) * 3);
        for (int i = 0; i < N; ++i)
            for (int j = 0; j < 3; ++j)
                input_flat.push_back(input_log[i](j));

        MatWriter mat("data/correct_result.mat");
        if (!mat.is_open()) {
            std::cerr << "Warning: could not open data/correct_result.mat for writing\n";
        } else {
            mat.write_matrix("time",   time_flat,   N,  1);
            mat.write_matrix("result", result_flat, N, 12);
            mat.write_matrix("lambda", lambda_flat, N,  4);
            mat.write_matrix("input",  input_flat,  N,  3);
            std::cout << "Wrote data/correct_result.mat\n";
        }
    }

    std::cout << "Done. Wrote result.csv, lambda.csv, input.csv\n";
    return 0;
}