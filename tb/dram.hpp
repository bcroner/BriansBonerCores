#pragma once
// One HBM pseudo-channel as its controller sees it: executes DRAM commands on
// a sparse memory and checks every one of them against the timing rules. The
// rules are written down here on their own, as minimum distances between
// commands, not taken from the controller. Any violation ends the simulation.
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <unordered_map>

struct DramTiming {
    int64_t RCD = 17, RP = 17, RAS = 34, RL = 20, WL = 8, WR = 18, RTP = 5, WTR = 8, CCDS = 2, CCDL = 4, RRD = 3, FAW = 16,
            RFC = 420, REFI = 4680;
};

using DramLine = std::array<uint32_t, 16>;

// what the controller drives in one cycle (rtl/mem/mem_pkg.sv, dram_cmd_t)
struct DramCmd {
    unsigned rcmd = 0, rbank = 0, ccmd = 0, cbank = 0, col = 0;
    uint64_t row = 0;
    bool wvalid = false;
    uint32_t wmask = 0;
    const uint32_t* wdata = nullptr;       // 8 words
};

class Dram {
public:
    DramTiming t;
    unsigned row_bits = 14;
    int64_t phy = 2;                       // cycles the PHY adds to read data
    std::unordered_map<uint64_t, DramLine> lines;   // by {row, bank, column}
    uint64_t n_act = 0, n_rd = 0, n_wr = 0, n_ref = 0;

    // where the controller puts a line address of its channel
    uint64_t where(uint64_t line) const {
        const uint64_t row = line >> 8, bank = ((line >> 6 & 3) << 2 | (line & 3)) ^ (row & 15);
        return row << 8 | bank << 4 | (line >> 2 & 15);
    }
    // the beat that is on the read bus in this cycle, or nullptr
    const uint32_t* read_beat(int64_t now) {
        if (out.empty() || out.front().at != now) return nullptr;
        cur = out.front();
        out.pop_front();
        return cur.d.data();
    }
    void step(int64_t now, const DramCmd& c) {
        // write data first: it belongs to an earlier command
        if (!wr.empty() && wr.front().at == now) {
            need(c.wvalid, now, "write data missing");
            uint8_t* d = reinterpret_cast<uint8_t*>(lines[wr.front().line].data()) + 32 * wr.front().half;
            const uint8_t* s = reinterpret_cast<const uint8_t*>(c.wdata);
            for (int i = 0; i < 32; ++i) if (c.wmask >> i & 1) d[i] = s[i];
            wr.pop_front();
        } else need(!c.wvalid, now, "write data without a command");

        Bank& rb = b[c.rbank];
        switch (c.rcmd) {
        case 0: break;
        case 1:
            need(!rb.open, now, "ACT on an open bank");
            need(now - rb.pre >= t.RP, now, "tRP");
            need(now - last_act >= t.RRD, now, "tRRD");
            need(now - faw[0] >= t.FAW, now, "tFAW");
            need(now - ref >= t.RFC, now, "tRFC");
            need(c.row >> row_bits == 0, now, "row out of range");
            need(started, now, "ACT before the first refresh");
            rb.open = true; rb.row = c.row; rb.act = last_act = now;
            std::rotate(faw.begin(), faw.begin() + 1, faw.end()); faw[3] = now;
            ++n_act;
            break;
        case 2: precharge(rb, now); break;
        case 3: for (auto& x : b) if (x.open) precharge(x, now); break;
        case 4:
            for (auto& x : b) { need(!x.open, now, "REF with a bank open"); need(now - x.pre >= t.RP, now, "tRP before REF"); }
            need(now - ref >= t.RFC, now, "tRFC between refreshes");
            if (started) { debt -= t.REFI; need(debt < 9 * t.REFI, now, "refresh too late"); }
            started = true; ref = now; ++n_ref;
            break;
        default: need(false, now, "row command");
        }
        if (started) ++debt;
        need(debt < 9 * t.REFI, now, "refresh too late");

        if (c.ccmd) {
            Bank& cb = b[c.cbank];
            const bool w = c.ccmd == 2;
            need(cb.open && now > cb.act, now, "access to a closed bank");
            need(now - cb.act >= t.RCD, now, "tRCD");
            need(now - last_col >= t.CCDS, now, "tCCD_S");
            need(now - grp[c.cbank & 3] >= t.CCDL, now, "tCCD_L");
            if (w) need(now + t.WL >= rd_end, now, "write data on the bus with read data");
            else   need(now >= wr_end + t.WTR, now, "tWTR");
            last_col = grp[c.cbank & 3] = now;
            const uint64_t line = cb.row << 8 | uint64_t(c.cbank) << 4 | c.col;
            for (int h = 0; h < 2; ++h) {
                if (w) wr.push_back({now + t.WL + h, line, h});
                else {
                    Beat x; x.at = now + t.RL + phy + h;
                    std::memcpy(x.d.data(), lines[line].data() + 8 * h, 32);
                    out.push_back(x);
                }
            }
            if (w) { wr_end = now + t.WL + 2; cb.wr_end = wr_end; ++n_wr; }
            else   { rd_end = now + t.RL + 2; cb.rd = now; ++n_rd; }
        }
    }

private:
    struct Bank { bool open = false; uint64_t row = 0; int64_t act = -1000000, pre = -1000000, rd = -1000000, wr_end = -1000000; };
    struct Write { int64_t at; uint64_t line; int half; };
    struct Beat { int64_t at; std::array<uint32_t, 8> d; };
    std::array<Bank, 16> b;
    std::array<int64_t, 4> faw{-1000000, -1000000, -1000000, -1000000}, grp{-1000000, -1000000, -1000000, -1000000};
    int64_t last_act = -1000000, last_col = -1000000, ref = -1000000, rd_end = -1000000, wr_end = -1000000, debt = 0;
    bool started = false;
    std::deque<Write> wr;
    std::deque<Beat> out;
    Beat cur;

    static void need(bool ok, int64_t now, const char* what) {
        if (ok) return;
        std::printf("DRAM: %s violated in cycle %lld\n", what, (long long)now);
        std::fflush(stdout);
        std::_Exit(1);
    }
    void precharge(Bank& x, int64_t now) {
        need(x.open, now, "PRE on a closed bank");
        need(now - x.act >= t.RAS, now, "tRAS");
        need(now - x.rd >= t.RTP, now, "tRTP");
        need(now - x.wr_end >= t.WR, now, "tWR");
        x.open = false; x.pre = now;
    }
};
