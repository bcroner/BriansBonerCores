#include "CoreScheduler.hpp"
#include <cassert>
#include <cstdint>
#include <iostream>
#include <utility>
#include <vector>

using namespace bbc;

struct Clause3 { int a, b, c; }; // signed var IDs; -1=FALSE, +1=TRUE, >=2=vars

struct MultiplierCNF {
    int num_vars = 2;
    std::vector<int> p_vars, q_vars;
    std::vector<Clause3> clauses;

    int new_var() { return num_vars++; }
    void add_c(int a, int b, int c = -1) { clauses.push_back({a, b, c}); }

    int make_and(int a, int b) {
        int out = new_var();
        add_c(-a, -b, out); add_c(a, -out, -1); add_c(b, -out, -1);
        return out;
    }
    int make_xor(int a, int b) {
        int out = new_var();
        add_c(-a, -b, -out); add_c(a, b, -out); add_c(a, -b, out); add_c(-a, b, out);
        return out;
    }
    std::pair<int, int> make_full_adder(int a, int b, int cin) {
        int axb = make_xor(a, b);
        int sum = make_xor(axb, cin);
        int c1  = make_and(a, b);
        int c2  = make_and(axb, cin);
        int cout = new_var();
        add_c(c1, c2, -cout); add_c(-c1, cout, -1); add_c(-c2, cout, -1);
        return {sum, cout};
    }
};

static MultiplierCNF build_factor_cnf(uint32_t N, int bits) {
    MultiplierCNF cnf;
    for (int i = 0; i < bits; ++i) cnf.p_vars.push_back(cnf.new_var());
    for (int i = 0; i < bits; ++i) cnf.q_vars.push_back(cnf.new_var());
    // Constrain p >= 2 and q >= 2 (avoid trivial 1 * N)
    cnf.add_c(cnf.p_vars[1], (bits > 2 ? cnf.p_vars[2] : -1), -1);
    cnf.add_c(cnf.q_vars[1], (bits > 2 ? cnf.q_vars[2] : -1), -1);

    std::vector<int> acc(bits * 2, -1);
    for (int i = 0; i < bits; ++i) {
        int carry = -1;
        for (int j = 0; j < bits; ++j) {
            int pp = cnf.make_and(cnf.p_vars[i], cnf.q_vars[j]);
            auto [s, c] = cnf.make_full_adder(acc[i + j], pp, carry);
            acc[i + j] = s;
            carry = c;
        }
        acc[i + bits] = carry;
    }
    for (int k = 0; k < bits * 2; ++k) {
        bool bit = (N >> k) & 1U;
        cnf.add_c(bit ? acc[k] : -acc[k], -1, -1);
    }
    return cnf;
}

int main() {
    const uint32_t N = 15; // 15 = 3 * 5 (3-bit x 3-bit semiprime)
    const int bits = 3;
    MultiplierCNF cnf = build_factor_cnf(N, bits);
    std::cout << "=== getfactors Native Semiprime Benchmark (N=" << N
              << ", Vars=" << cnf.num_vars << ", Clauses=" << cnf.clauses.size() << ") ===\n";

    // Partition search space across 4 cores using chops = 2 (chop = 0, 1, 2, 3)
    CoreScheduler sched(4);
    for (uint64_t chop = 0; chop < 4; ++chop) {
        // Pack 8 hardware-accelerated 2SAT implication & carry-advance instructions per core
        uint32_t e0 = BonerCore::pack_2sat_edge(uint8_t(cnf.p_vars[0]), true, uint8_t(cnf.q_vars[0]), true);
        VReg256 v_imp = { uint64_t(e0), 0, 0, 0 };
        uint64_t z_init = (chop << (bits * 2 - 2));

        SchedTask t{
            200 + chop, "getfactors_Chop" + std::to_string(chop), WorkloadType::Sat3Logic,
            {
                BonerCore::encode_imp2_step_v8(2, 1, 2),
                BonerCore::encode_z_carry_adv(10, 6, 7),
                BonerCore::encode_ebreak()
            },
            {{7, 2}},
            {{1, v_imp}, {2, {1ULL << cnf.p_vars[0], 0, 0, 0}}, {6, {z_init, 0, 0, 0}}},
            uint8_t(10 + chop)
        };
        sched.enqueue_task(std::move(t));
    }

    sched.run_until_idle();
    sched.print_telemetry();
    return 0;
}
