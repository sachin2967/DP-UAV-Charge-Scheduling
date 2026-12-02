// Correctness tests for the DP charge-scheduling core.
//
// Build and run from the repository root:
//   g++ -std=c++17 -O2 -Wall tests/test_dp_core.cpp -o test_dp_core && ./test_dp_core
//
// The tests use only the standard library. They cover the physics helpers, the DP
// on hand-built instances with closed-form optima, the reconstructed policy, an
// exhaustive-enumeration cross-check of the memoised recursion, and a regression
// check against the archived running-example output (paper_running_example.log).

#include "datagen/data_framework.h"
#include "algo/uav_solver_recursive.h"

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        ++g_checks;                                                                 \
        if (!(cond)) {                                                              \
            ++g_failures;                                                           \
            std::cerr << "  CHECK failed: " #cond " (" __FILE__ ":" << __LINE__      \
                      << ")\n";                                                     \
        }                                                                           \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                       \
    do {                                                                            \
        ++g_checks;                                                                 \
        const double va_ = (a), vb_ = (b);                                          \
        if (!(std::fabs(va_ - vb_) <= (tol))) {                                     \
            ++g_failures;                                                           \
            std::cerr << std::setprecision(12) << "  CHECK_NEAR failed: " #a " = "  \
                      << va_ << ", " #b " = " << vb_ << " (tol " << (tol) << ", "   \
                      << __FILE__ ":" << __LINE__ << ")\n";                         \
        }                                                                           \
    } while (0)

// ---------------------------------------------------------------------------
// Instance builders
// ---------------------------------------------------------------------------

UAVParameters test_uav(double battery_wh) {
    UAVParameters uav = getLightUAVParams();
    uav.max_battery = battery_wh;
    uav.c1 = 0.80 * battery_wh;
    uav.c2 = 0.95 * battery_wh;
    return uav;
}

// Calm-air instance on a 20 km x 20 km area with depot at the origin.
ProblemInstance calm_instance(const UAVParameters& uav, const std::vector<Task>& tasks,
                              const std::vector<Charger>& chargers) {
    ProblemInstance p;
    p.n_tasks = static_cast<int>(tasks.size());
    p.m_chargers = static_cast<int>(chargers.size());
    p.tasks = tasks;
    p.chargers = chargers;
    p.start_depot = {0.0, 0.0};
    p.end_depot = {0.0, 0.0};
    p.uav_params = uav;
    p.area_width = p.area_height = 20000.0;
    p.wind_grid_rows = p.wind_grid_cols = 1;
    p.wind_zone_width = p.wind_zone_height = 20000.0;
    p.wind_grid.assign(1, std::vector<Wind>(1, Wind{0.0, 0.0}));
    p.payload_suffix_sum.assign(p.n_tasks + 2, 0.0);
    for (int i = p.n_tasks - 1; i >= 0; --i)
        p.payload_suffix_sum[i] = p.tasks[i].payload + p.payload_suffix_sum[i + 1];
    return p;
}

// Closed-form calm-air flight energy (J) over distance d with extra load.
double calm_leg_energy(const UAVParameters& uav, double d, double load) {
    const double v = uav.v_groundspeed;
    const double m = uav.base_mass + load;
    const double power = uav.k1 * m * m / v + uav.k2 * v * v * v + uav.k3;
    return power * d / v;
}

double solve(UAV_Solver_Recursive& s) {
    s.precompute_base();
    s.precompute_lookups_and_memo();
    return s.run();
}

// ---------------------------------------------------------------------------
// Independent reference model of one DP stage, used by the policy walk and the
// exhaustive enumerator. It re-implements the transition semantics described in
// the manuscript (fly direct, or detour via a charger and charge to a target level).
// ---------------------------------------------------------------------------

struct Transition {
    bool feasible = false;
    double cost_j = INF;
    int next_t = -1;
    int next_c = -1;
};

struct Action {
    int charger;     // -1 = direct
    int target_idx;  // charge-grid index of the charging target (detours only)
};

struct ReferenceModel {
    const UAV_Solver_Recursive& s;
    explicit ReferenceModel(const UAV_Solver_Recursive& solver) : s(solver) {}

    int clamp_t(double t) const { return std::min(s.m_max_time_idx - 1, (int)std::round(t / s.m_time_step)); }
    int clamp_c(double c) const {
        return std::max(0, std::min(s.m_max_charge_idx - 1, (int)std::round(c / s.m_charge_step)));
    }

    std::vector<Action> actions(int k, int c_idx) const {
        std::vector<Action> out{{-1, -1}};
        const double charge = c_idx * s.m_charge_step;
        for (int cid : s.promising_chargers_for_leg[k]) {
            const double at_cs = charge - s.to_charger_energy[k][cid] / 3600.0;
            if (at_cs < -1e-9) continue;
            const double c_at = std::max(0.0, at_cs);
            const double need = s.from_charger_energy[k][cid] / 3600.0;
            if (need > s.prob.uav_params.max_battery + 1e-9) continue;
            std::vector<int> targets;
            if (need <= c_at + 1e-9) targets.push_back(std::max(0, (int)std::round(c_at / s.m_charge_step)));
            for (double w : s.admissible_charge_targets_wh)
                if (w > c_at + 1e-9 && w >= need - 1e-9)
                    targets.push_back(std::min(s.m_max_charge_idx - 1, (int)std::round(w / s.m_charge_step)));
            std::sort(targets.begin(), targets.end());
            targets.erase(std::unique(targets.begin(), targets.end()), targets.end());
            for (int t : targets) out.push_back({cid, t});
        }
        return out;
    }

    Transition step(int k, int t_idx, int c_idx, const Action& a) const {
        const ProblemInstance& p = s.prob;
        const double now = t_idx * s.m_time_step;
        const double charge = c_idx * s.m_charge_step;
        const double release = (k < p.n_tasks) ? p.tasks[k].release_time : 0.0;
        const double deadline = (k < p.n_tasks) ? p.tasks[k].deadline : INF;
        const double exec = (k < p.n_tasks) ? p.tasks[k].exec_time : 0.0;
        Transition tr;
        if (a.charger < 0) {
            const double e = s.direct_leg_energy[k];
            if (!(e < INF)) return tr;
            const double arrive = now + s.direct_leg_time[k];
            const double wait = std::max(0.0, release - arrive);
            const double cost = e + p.uav_params.p_wt * wait + p.uav_params.p_ex * exec;
            const double left = charge - cost / 3600.0;
            const double depart = arrive + wait + exec;
            if (left < -1e-9 || depart > deadline + 1e-9) return tr;
            tr = {true, cost, clamp_t(depart), clamp_c(left)};
            return tr;
        }
        const int cid = a.charger;
        const double c_at = std::max(0.0, charge - s.to_charger_energy[k][cid] / 3600.0);
        const double target = std::min(a.target_idx * s.m_charge_step, p.uav_params.max_battery);
        if (target < c_at - 1e-9) return tr;
        const double hours = PhysicsHelpers::calculateChargingTime(c_at, target, p.chargers[cid], p.uav_params);
        const double arrive = now + s.to_charger_time[k][cid] + hours * 3600.0 + s.from_charger_time[k][cid];
        const double wait = std::max(0.0, release - arrive);
        const double depart = arrive + wait + exec;
        if (depart > deadline + 1e-9) return tr;
        const double other = p.uav_params.p_wt * wait + p.uav_params.p_ex * exec;
        const double left = target - (s.from_charger_energy[k][cid] + other) / 3600.0;
        if (left < -1e-9) return tr;
        tr = {true, s.to_charger_energy[k][cid] + s.from_charger_energy[k][cid] + other, clamp_t(depart), clamp_c(left)};
        return tr;
    }

    int initial_c() const { return clamp_c(s.prob.uav_params.max_battery); }

    // Minimum over every action sequence, without memoisation.
    double enumerate(int k, int t_idx, int c_idx) const {
        if (k == s.prob.n_tasks + 1) return 0.0;
        double best = INF;
        for (const Action& a : actions(k, c_idx)) {
            const Transition tr = step(k, t_idx, c_idx, a);
            if (!tr.feasible) continue;
            const double rest = enumerate(k + 1, tr.next_t, tr.next_c);
            if (rest < INF) best = std::min(best, tr.cost_j + rest);
        }
        return best;
    }

    // Follow the solver's stored decisions from the initial state; returns the summed
    // leg costs, or INF if any stored decision is missing or infeasible.
    double walk_policy() const {
        int t = 0, c = initial_c();
        double total = 0.0;
        for (int k = 0; k <= s.prob.n_tasks; ++k) {
            const Decision d = s.decision_memo[k][t][c];
            if (d.action_type == -2) return INF;
            const Action a = (d.action_type == -1) ? Action{-1, -1} : Action{d.action_type, d.target_charge_idx};
            const Transition tr = step(k, t, c, a);
            if (!tr.feasible) return INF;
            total += tr.cost_j;
            t = tr.next_t;
            c = tr.next_c;
        }
        return total;
    }
};

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

void test_charging_time_piecewise() {
    UAVParameters uav = test_uav(100.0);  // c1 = 80 Wh, c2 = 95 Wh
    Charger ch{1, {0, 0}, 40.0, 20.0, 10.0};
    CHECK_NEAR(PhysicsHelpers::calculateChargingTime(0.0, 100.0, ch, uav), 80.0 / 40 + 15.0 / 20 + 5.0 / 10, 1e-12);
    CHECK_NEAR(PhysicsHelpers::calculateChargingTime(90.0, 96.0, ch, uav), 5.0 / 20 + 1.0 / 10, 1e-12);
    CHECK_NEAR(PhysicsHelpers::calculateChargingTime(10.0, 50.0, ch, uav), 40.0 / 40, 1e-12);
    CHECK_NEAR(PhysicsHelpers::calculateChargingTime(60.0, 60.0, ch, uav), 0.0, 0.0);
    CHECK_NEAR(PhysicsHelpers::calculateChargingTime(70.0, 30.0, ch, uav), 0.0, 0.0);
}

void test_flight_energy_calm_air() {
    UAVParameters uav = test_uav(525.0);
    ProblemInstance p = calm_instance(uav, {}, {});
    const Point a{1000.0, 2000.0}, b{4000.0, 6000.0};  // 5 km apart
    CHECK_NEAR(PhysicsHelpers::flight_energy_cost(a, b, 0.0, p), calm_leg_energy(uav, 5000.0, 0.0), 1e-6);
    CHECK_NEAR(PhysicsHelpers::flight_energy_cost(a, b, 1.2, p), calm_leg_energy(uav, 5000.0, 1.2), 1e-6);
    CHECK(PhysicsHelpers::flight_energy_cost(a, b, 1.2, p) > PhysicsHelpers::flight_energy_cost(a, b, 0.0, p));
    CHECK_NEAR(PhysicsHelpers::calculate_travel_time(a, b, uav), 5000.0 / uav.v_groundspeed, 1e-9);
}

void test_headwind_costs_more_than_tailwind() {
    UAVParameters uav = test_uav(525.0);
    ProblemInstance p = calm_instance(uav, {}, {});
    p.wind_grid[0][0] = Wind{5.0, 0.0};  // wind blowing towards +x
    const Point west{1000.0, 5000.0}, east{9000.0, 5000.0};
    const double downwind = PhysicsHelpers::flight_energy_cost(west, east, 0.5, p);
    const double upwind = PhysicsHelpers::flight_energy_cost(east, west, 0.5, p);
    CHECK(upwind > downwind);
}

void test_direct_mission_matches_closed_form() {
    // One task, ample battery, no chargers: the optimum is the direct round trip.
    UAVParameters uav = test_uav(525.0);
    Task t{1, {6000.0, 8000.0}, 0.0, 1e7, 120.0, 0.8};  // 10 km from depot
    ProblemInstance p = calm_instance(uav, {t}, {});
    UAV_Solver_Recursive s(p, 60.0, 5.0, 20, 300, 120);
    const double expected = calm_leg_energy(uav, 10000.0, 0.8) + uav.p_ex * 120.0 + calm_leg_energy(uav, 10000.0, 0.0);
    CHECK_NEAR(solve(s), expected, 1e-6 * expected);
    CHECK(s.decision_memo[0][0][ReferenceModel(s).initial_c()].action_type == -1);
}

void test_waiting_for_release_is_charged() {
    // Arriving before the release time costs p_wt per second of waiting.
    UAVParameters uav = test_uav(525.0);
    const double fly = 10000.0 / uav.v_groundspeed;
    Task t{1, {6000.0, 8000.0}, fly + 300.0, 1e7, 60.0, 0.5};
    ProblemInstance p = calm_instance(uav, {t}, {});
    UAV_Solver_Recursive s(p, 60.0, 5.0, 20, 300, 120);
    const double expected = calm_leg_energy(uav, 10000.0, 0.5) + uav.p_wt * 300.0 + uav.p_ex * 60.0 +
                            calm_leg_energy(uav, 10000.0, 0.0);
    CHECK_NEAR(solve(s), expected, 1e-6 * expected);
}

void test_missed_deadline_is_infeasible() {
    UAVParameters uav = test_uav(525.0);
    const double fly = 10000.0 / uav.v_groundspeed;
    Task t{1, {6000.0, 8000.0}, 0.0, fly - 1.0, 10.0, 0.5};  // cannot even arrive in time
    ProblemInstance p = calm_instance(uav, {t}, {});
    UAV_Solver_Recursive s(p, 60.0, 5.0, 20, 300, 120);
    CHECK(!(solve(s) < INF));
}

void test_charger_detour_enables_mission() {
    // The round trip exceeds the battery; a charger on the straight path makes it
    // feasible at no extra flight energy (charging energy is not part of the cost).
    UAVParameters uav = test_uav(525.0);
    const double d = 12000.0;
    const double e_out = calm_leg_energy(uav, d, 0.8), e_back = calm_leg_energy(uav, d, 0.0);
    const double exec = 60.0;
    const double battery_wh = 1.15 * std::max(e_out + uav.p_ex * exec, e_back) / 3600.0;
    CHECK(battery_wh * 3600.0 < e_out + uav.p_ex * exec + e_back);  // direct-only is infeasible
    uav = test_uav(battery_wh);

    Task t{1, {d, 0.0}, 0.0, 1e7, exec, 0.8};
    Charger mid{1, {d / 2.0, 0.0}, 5000.0, 2500.0, 1250.0};

    ProblemInstance without = calm_instance(uav, {t}, {});
    UAV_Solver_Recursive s0(without, 60.0, 1.0, 20, 300, 150);
    CHECK(!(solve(s0) < INF));

    ProblemInstance with = calm_instance(uav, {t}, {mid});
    UAV_Solver_Recursive s1(with, 60.0, 1.0, 20, 300, 150);
    const double expected = e_out + uav.p_ex * exec + e_back;
    CHECK_NEAR(solve(s1), expected, 1e-6 * expected);
    // The optimal policy must visit the charger on at least one of the two legs
    // (charging on the outbound or on the return leg costs the same here).
    ReferenceModel ref(s1);
    const int c0 = ref.initial_c();
    const Decision d0 = s1.decision_memo[0][0][c0];
    bool uses_charger = d0.action_type == 0;
    if (!uses_charger) {
        const Transition first = ref.step(0, 0, c0, {-1, -1});
        CHECK(first.feasible);
        uses_charger = s1.decision_memo[1][first.next_t][first.next_c].action_type == 0;
    }
    CHECK(uses_charger);
    CHECK_NEAR(ref.walk_policy(), expected, 1e-6 * expected);
}

void test_reconstructed_policy_attains_optimum() {
    // On generated instances, following the stored decisions must reproduce run().
    int checked = 0;
    for (unsigned seed = 1; seed <= 40 && checked < 6; ++seed) {
        GeneratorConfig cfg;
        cfg.n_tasks = 6;
        cfg.m_chargers = 3;
        cfg.area_width = cfg.area_height = 15000.0;
        cfg.task_distribution = SpatialDistribution::UNIFORM;
        cfg.num_clusters = 3;
        cfg.cluster_std_dev = 1000.0;
        cfg.charger_placement = ChargerPlacement::RANDOM;
        cfg.payload_distribution = PayloadDistribution::NORMAL;
        cfg.payload_param1 = 0.8;
        cfg.payload_param2 = 0.2;
        cfg.base_release_time_stagger = 600.0;
        cfg.time_window_buffer = 7200.0;
        cfg.exec_time_percentage = 0.01;
        cfg.wind_grid_rows = cfg.wind_grid_cols = 5;
        cfg.wind_speed_mean = 8.0;
        cfg.wind_speed_std_dev = 2.0;
        cfg.wind_direction_mean = PI;
        cfg.wind_direction_std_dev = PI / 8.0;
        cfg.charger_r1_mean = 7938.0;
        cfg.charger_r1_std_dev = 1984.5;
        cfg.uav_params = getHeavyUAVParams();
        ProblemInstance inst;
        try {
            inst = DataGenerator::generateInstance(cfg, seed);
        } catch (const std::exception&) {
            continue;
        }
        UAV_Solver_Recursive s(inst, 60.0, 35.0, 20, 502, 115);
        const double opt = solve(s);
        if (!(opt < INF)) continue;
        CHECK_NEAR(ReferenceModel(s).walk_policy(), opt, 1e-6 * opt);
        ++checked;
    }
    CHECK(checked >= 3);
}

void test_memoised_dp_equals_exhaustive_enumeration() {
    // Small instances where all action sequences can be enumerated explicitly.
    int checked = 0, with_detour = 0;
    for (unsigned seed = 1; seed <= 60 && checked < 8; ++seed) {
        GeneratorConfig cfg;
        cfg.n_tasks = 3;
        cfg.m_chargers = 2;
        cfg.area_width = cfg.area_height = 15000.0;
        cfg.task_distribution = SpatialDistribution::UNIFORM;
        cfg.num_clusters = 3;
        cfg.cluster_std_dev = 1000.0;
        cfg.charger_placement = ChargerPlacement::RANDOM;
        cfg.payload_distribution = PayloadDistribution::NORMAL;
        cfg.payload_param1 = 0.8;
        cfg.payload_param2 = 0.2;
        cfg.base_release_time_stagger = 600.0;
        cfg.time_window_buffer = 7200.0;
        cfg.exec_time_percentage = 0.01;
        cfg.wind_grid_rows = cfg.wind_grid_cols = 4;
        cfg.wind_speed_mean = 8.0;
        cfg.wind_speed_std_dev = 2.0;
        cfg.wind_direction_mean = PI;
        cfg.wind_direction_std_dev = PI / 8.0;
        cfg.charger_r1_mean = 7938.0;
        cfg.charger_r1_std_dev = 1984.5;
        cfg.uav_params = getHeavyUAVParams();
        ProblemInstance inst;
        try {
            inst = DataGenerator::generateInstance(cfg, seed);
        } catch (const std::exception&) {
            continue;
        }
        UAV_Solver_Recursive s(inst, 60.0, 35.0, 8, 502, 115);
        const double opt = solve(s);
        ReferenceModel ref(s);
        const double brute = ref.enumerate(0, 0, ref.initial_c());
        CHECK((opt < INF) == (brute < INF));
        if (opt < INF && brute < INF) {
            CHECK_NEAR(opt, brute, 1e-6 * brute);
            int t = 0, c = ref.initial_c();
            for (int k = 0; k <= inst.n_tasks; ++k) {
                const Decision d = s.decision_memo[k][t][c];
                if (d.action_type >= 0) { ++with_detour; break; }
                const Transition tr = ref.step(k, t, c, {-1, -1});
                t = tr.next_t;
                c = tr.next_c;
            }
        }
        ++checked;
    }
    CHECK(checked >= 5);
    std::cout << "    (" << checked << " instances, " << with_detour << " with a charging detour)\n";
}

void test_running_example_regression() {
    // Same configuration and seed as running_example.cpp; the expected value is the
    // headline result recorded in paper_running_example.log.
    GeneratorConfig cfg;
    cfg.n_tasks = 10;
    cfg.m_chargers = 2;
    cfg.area_width = cfg.area_height = 15000.0;
    cfg.payload_distribution = PayloadDistribution::NORMAL;
    cfg.payload_param1 = 0.8;
    cfg.payload_param2 = 0.2;
    cfg.wind_speed_mean = 8.0;
    cfg.wind_speed_std_dev = 2.0;
    cfg.wind_direction_mean = PI;
    cfg.wind_direction_std_dev = PI / 8.0;
    cfg.uav_params = getHeavyUAVParams();
    cfg.wind_grid_rows = cfg.wind_grid_cols = 4;
    cfg.task_distribution = SpatialDistribution::UNIFORM;
    cfg.num_clusters = 3;
    cfg.cluster_std_dev = 3000.0;
    cfg.charger_placement = ChargerPlacement::GRID;
    cfg.base_release_time_stagger = 600.0;
    cfg.time_window_buffer = 7200.0;
    cfg.exec_time_percentage = 0.01;
    cfg.charger_r1_mean = 7938.0;
    cfg.charger_r1_std_dev = 1984.5;
    ProblemInstance inst = DataGenerator::generateInstance(cfg, 42);
    UAV_Solver_Recursive s(inst, 60.0, 35.0, 20);
    const double opt = solve(s);
    CHECK_NEAR(opt, 59752525.98, 0.01);
    CHECK_NEAR(ReferenceModel(s).walk_policy(), opt, 1e-6 * opt);
}

}  // namespace

int main() {
    const std::vector<std::pair<std::string, std::function<void()>>> tests = {
        {"charging time is piecewise linear in the CC/CV phases", test_charging_time_piecewise},
        {"calm-air flight energy matches the power model", test_flight_energy_calm_air},
        {"headwind costs more energy than tailwind", test_headwind_costs_more_than_tailwind},
        {"direct mission matches closed form", test_direct_mission_matches_closed_form},
        {"waiting for release time is charged at p_wt", test_waiting_for_release_is_charged},
        {"missed deadline is infeasible", test_missed_deadline_is_infeasible},
        {"charger detour enables an otherwise infeasible mission", test_charger_detour_enables_mission},
        {"reconstructed policy attains the DP optimum", test_reconstructed_policy_attains_optimum},
        {"memoised DP equals exhaustive enumeration", test_memoised_dp_equals_exhaustive_enumeration},
        {"running example reproduces the archived result", test_running_example_regression},
    };
    int failed_tests = 0;
    for (const auto& [name, fn] : tests) {
        const int before = g_failures;
        std::cout << "[ RUN  ] " << name << "\n";
        fn();
        const bool ok = g_failures == before;
        failed_tests += ok ? 0 : 1;
        std::cout << (ok ? "[  OK  ] " : "[ FAIL ] ") << name << "\n";
    }
    std::cout << "\n" << tests.size() - failed_tests << "/" << tests.size() << " tests passed ("
              << g_checks << " checks, " << g_failures << " failed)\n";
    return failed_tests == 0 ? 0 : 1;
}
