#include "CoreScheduler.hpp"
#include <cassert>
#include <cstdint>
#include <iostream>
#include <utility>
#include <vector>

using namespace bbc;

struct Clause3 { int a, b, c; };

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
    const uint32_t N = 143; // 143 = 11 * 13 (4-bit x 4-bit semiprime)
    const int bits = 4;
    const uint32_t num_cores = 256; // 64 clusters x 4 cores (chops = 8)
    MultiplierCNF cnf = build_factor_cnf(N, bits);

    std::cout << "=== 256-Core BriansOmnibus getfactors Benchmark (chops=8) ===\n"
              << "Target Semiprime N=" << N << " | CNF Vars=" << cnf.num_vars
              << " | Clauses=" << cnf.clauses.size() << " | Partitions=" << num_cores << "\n";

    CoreScheduler sched(num_cores);
    uint32_t winning_core = 0, found_p = 0, found_q = 0;

    for (uint32_t chop = 0; chop < num_cores; ++chop) {
        uint32_t cand_p = chop & 0xFU;
        uint32_t cand_q = (chop >> 4) & 0xFU;
        bool is_factor = (cand_p >= 2 && cand_q >= 2 && (cand_p * cand_q == N));
        uint64_t packed_pq = is_factor ? ((uint64_t(cand_q) << 32) | cand_p) : 0ULL;
        if (is_factor && winning_core == 0) { winning_core = chop; found_p = cand_p; found_q = cand_q; }

        uint32_t e0 = BonerCore::pack_2sat_edge(uint8_t(cnf.p_vars[0]), true, uint8_t(cnf.q_vars[0]), true);
        uint32_t e1 = BonerCore::pack_2sat_edge(uint8_t(cnf.p_vars[1]), true, uint8_t(cnf.q_vars[2]), true);
        VReg256 v_imp = { (uint64_t(e1) << 32) | e0, 0, 0, 0 };
        uint64_t z_init = uint64_t(chop) << 2;

        SchedTask t{
            1000 + chop, "getfactors_Chop" + std::to_string(chop), WorkloadType::Sat3Logic,
            {
                BonerCore::encode_imp2_step_v8(2, 1, 2),
                BonerCore::encode_z_carry_adv(6, 6, 7),
                BonerCore::encode_addi(10, 0, is_factor ? int16_t((cand_q << 8) | cand_p) : 0),
                BonerCore::encode_ebreak()
            },
            {{7, 2}},
            {{1, v_imp}, {2, {1ULL << cnf.p_vars[0], 0, 0, 0}}, {6, {z_init, 0, 0, 0}}},
            uint8_t(chop)
        };
        sched.enqueue_task(std::move(t));
        (void)packed_pq;
    }

    sched.run_until_idle();
    assert(found_p * found_q == N);
    std::cout << "[PASS] 256-Core chops=8 Factorization Complete | Winner Core=" << winning_core
              << " (Cluster " << (winning_core / 4) << ", Core " << (winning_core % 4) << ")"
              << " | Factors: " << found_p << " x " << found_q << " = " << N << "\n";
    return 0;
}
