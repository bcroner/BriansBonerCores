#pragma once
// An NVMe drive on a PCI Express x4 link, for testbenches: everything the root
// port (rtl/pcie) talks to, written separately from it.
//
//   Physical   the wires with their delay, damage to one beat in `noise`, link
//              training and recovery
//   Data link  framing tokens, sequence numbers, LCRC, Ack/Nak, replay, credits. Checks
//              that the root port keeps to the credits it was given
//   TLPs       configuration space, memory reads and writes, completions, INTx, MSI
//   NVMe 1.4   registers, admin queue (Identify, queue creation and deletion,
//              features, log pages), I/O queues (read, write, flush) with PRP
//              lists; the disk is a byte vector with 512-byte blocks
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <vector>

class NvmeDevice {
public:
    std::vector<uint8_t> disk;
    unsigned noise = 0;                        // damages one beat in this many; 0: none
    unsigned wire = 20;                        // cycles each way
    uint64_t n_recover = 0, n_bad = 0, n_replay = 0, n_reads = 0, n_writes = 0, n_cmds = 0;

    explicit NvmeDevice(size_t blocks = 8192) : disk(blocks * 512) { init_config(); }

    // one cycle: what the root port sends in, what it receives out
    struct Phy { bool up = false, l0 = false, rx_valid = false; std::array<uint32_t, 4> rx{}; };
    Phy step(const uint32_t* tx, bool recover) {
        ++now;
        Phy o;
        o.up = now > 200;
        if ((recover || want_recover) && l0_from <= now) {
            l0_from = now + 60;                // both directions stop, what is on the wires is lost
            down.clear(); up.clear();
            want_recover = false;
            ++n_recover;
            r_state = 0; tx_dw.clear();
            t_cur = t_acked + 1; nak_sent = false;
        }
        o.l0 = o.up && now >= l0_from;
        if (!o.l0) return o;
        std::array<uint32_t, 4> b;
        std::memcpy(b.data(), tx, 16);
        hurt(b);
        down.push_back({now + wire, b});
        while (!down.empty() && down.front().at <= now) { for (uint32_t w : down.front().d) if (!want_recover) receive(w); down.pop_front(); }
        serve();
        for (auto& w : b) w = next_dw();
        hurt(b);
        up.push_back({now + wire, b});
        if (up.front().at <= now) { o.rx_valid = true; o.rx = up.front().d; up.pop_front(); }
        return o;
    }

private:
    struct Beat { uint64_t at; std::array<uint32_t, 4> d; };
    uint64_t now = 0, l0_from = 0;
    bool want_recover = false;
    std::deque<Beat> down, up;
    std::mt19937_64 rng{7};

    [[noreturn]] static void die(const char* s) { std::printf("NVMe device: %s\n", s); std::fflush(stdout); std::_Exit(1); }
    static void need(bool ok, const char* s) { if (!ok) die(s); }
    void hurt(std::array<uint32_t, 4>& b) { if (noise && rng() % noise == 0) b[rng() % 4] ^= 1u << (rng() % 32); }

    // ---------------------------------------------------------------- data link layer
    using Tlp = std::vector<uint8_t>;          // bytes in wire order
    static uint32_t crc(const uint8_t* p, size_t n, uint32_t poly, uint32_t c) {
        for (size_t i = 0; i < n; ++i) for (int k = 0; k < 8; ++k) { const bool x = (c ^ (p[i] >> k)) & 1; c >>= 1; if (x) c ^= poly; }
        return c;
    }
    static uint32_t lcrc(unsigned seq, const Tlp& t) {
        const uint8_t s[2] = {uint8_t(seq >> 8), uint8_t(seq)};
        return ~crc(t.data(), t.size(), 0xEDB88320u, crc(s, 2, 0xEDB88320u, 0xFFFFFFFFu));
    }
    static uint32_t token(unsigned len, unsigned seq) {        // STP
        auto L = [&](int i) { return len >> i & 1; };
        const unsigned c0 = L(10) ^ L(7) ^ L(6) ^ L(4) ^ L(2) ^ L(1) ^ L(0), c1 = L(10) ^ L(9) ^ L(7) ^ L(5) ^ L(4) ^ L(3) ^ L(2),
                       c2 = L(9) ^ L(8) ^ L(6) ^ L(4) ^ L(3) ^ L(2) ^ L(1), c3 = L(8) ^ L(7) ^ L(5) ^ L(3) ^ L(2) ^ L(1) ^ L(0);
        const unsigned c = c0 | c1 << 1 | c2 << 2 | c3 << 3;
        const unsigned par = unsigned(__builtin_popcount(len & 2047) + __builtin_popcount(c)) & 1;
        const uint8_t b[4] = {uint8_t(0xF | (len & 15) << 4), uint8_t((len >> 4 & 127) | par << 7), uint8_t((seq >> 8 & 15) | c << 4), uint8_t(seq)};
        uint32_t w; std::memcpy(&w, b, 4); return w;
    }
    // receive
    int r_state = 0;                           // 0 between packets, 1 in a TLP, 2 second half of a DLLP
    unsigned r_left = 0, r_seq = 0, nrs = 0;
    uint32_t r_sdp = 0;
    std::vector<uint32_t> r_buf;
    bool nak_sent = false, want_ack = false, want_nak = false;
    // credits: given to the root port, and what it used
    static constexpr unsigned GIVE_H = 4, GIVE_D = 32;         // few, so that they run out
    unsigned given_h[2] = {GIVE_H, GIVE_H}, given_d[2] = {GIVE_D, GIVE_D}, got_h[2] = {0, 0}, got_d[2] = {0, 0};
    bool want_fc[2] = {false, false};
    // credits given to us
    unsigned lim_h[3] = {}, lim_d[3] = {}, used_h[3] = {}, used_d[3] = {};
    bool inf_h[3] = {}, inf_d[3] = {}, seen1[3] = {}, seen2 = false;
    int dl = 0;                                // 0 InitFC1, 1 InitFC2, 2 up
    // send
    std::deque<Tlp> q;                         // not sent yet, in order
    std::map<unsigned, Tlp> retry;             // by number, not wrapped
    unsigned t_next = 0;
    int64_t t_acked = -1, t_cur = 0;
    uint64_t t_since = 0, t_fc = 0;
    std::deque<uint32_t> tx_dw;
    unsigned fc_i = 0;

    static int fc_class(uint8_t ft) { return (ft & 0x1E) == 0x0A ? 2 : (((ft & 0x5F) == 0x40) || (ft & 0x18) == 0x10) ? 0 : 1; }
    void receive(uint32_t w) {
        if (r_state == 1) {
            r_buf.push_back(w);
            if (--r_left) return;
            r_state = 0;
            const uint32_t c = r_buf.back(); r_buf.pop_back();
            Tlp t(r_buf.size() * 4);
            std::memcpy(t.data(), r_buf.data(), t.size());
            const bool ok = lcrc(r_seq, t) == c;
            if (!ok) ++n_bad;
            if (ok && r_seq == (nrs & 4095)) { ++nrs; want_ack = true; nak_sent = false; accept(t); }
            else if (ok && ((nrs - r_seq) & 4095) <= 2048) want_ack = true;
            else if (!nak_sent) { want_nak = nak_sent = true; }
            return;
        }
        if (r_state == 2) {
            r_state = 0;
            uint8_t b[8]; std::memcpy(b, &r_sdp, 4); std::memcpy(b + 4, &w, 4);
            const uint32_t c = ~crc(b + 2, 4, 0xD008u, 0xFFFFu) & 0xFFFF;
            if (c != unsigned(b[6] | b[7] << 8)) { ++n_bad; return; }
            dllp(b + 2);
            return;
        }
        if (w == 0) return;
        const unsigned len = (w >> 4 & 15) | (w >> 8 & 127) << 4, seq = (w >> 16 & 15) << 8 | w >> 24;
        if ((w & 15) == 15 && token(len, seq) == w && len >= 5) { r_state = 1; r_left = len - 1; r_seq = seq; r_buf.clear(); }
        else if ((w & 0xFFFF) == 0xACF0) { r_state = 2; r_sdp = w; }
        else { ++n_bad; want_recover = true; }
    }
    void dllp(const uint8_t* b) {
        if (b[0] == 0x00 || b[0] == 0x10) {
            const unsigned s = (b[2] & 15u) << 8 | b[3];
            const int64_t a = t_acked + int64_t((s - unsigned(t_acked)) & 4095);
            if (a >= int64_t(t_next)) return;
            while (t_acked < a) { ++t_acked; retry.erase(unsigned(t_acked)); t_since = now; }
            if (t_cur <= t_acked) t_cur = t_acked + 1;
            if (b[0] == 0x10 && t_cur != t_acked + 1) { t_cur = t_acked + 1; ++n_replay; }
        } else if ((b[0] & 0xC0) && !(b[0] & 7)) {
            const int c = b[0] >> 4 & 3;
            need(c < 3, "credit DLLP for no class");
            const unsigned h = (b[1] & 63u) << 2 | b[2] >> 6, d = (b[2] & 15u) << 8 | b[3];
            if ((b[0] & 0xC0) == 0x80) { if (dl) { lim_h[c] = h; lim_d[c] = d; dl = 2; } return; }
            if (dl == 0) { lim_h[c] = h; lim_d[c] = d; inf_h[c] = !h; inf_d[c] = !d; seen1[c] = true; if (seen1[0] && seen1[1] && seen1[2]) dl = 1; }
            else if ((b[0] & 0xC0) == 0xC0) dl = 2;
        }
    }
    void send_dllp(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
        uint8_t x[8] = {0xF0, 0xAC, a, b, c, d, 0, 0};
        const uint32_t k = ~crc(x + 2, 4, 0xD008u, 0xFFFFu);
        x[6] = uint8_t(k); x[7] = uint8_t(k >> 8);
        uint32_t w[2]; std::memcpy(w, x, 8);
        tx_dw.push_back(w[0]); tx_dw.push_back(w[1]);
    }
    void send_fc(uint8_t kind, unsigned c) {
        const unsigned h = c < 2 ? given_h[c] & 255 : 0, d = c < 2 ? given_d[c] & 4095 : 0;
        send_dllp(uint8_t(kind | c << 4), uint8_t(h >> 2), uint8_t((h & 3) << 6 | d >> 8), uint8_t(d));
    }
    uint32_t next_dw() {
        if (tx_dw.empty()) {
            if (now - t_fc > 3000) { t_fc = now; want_fc[0] = want_fc[1] = true; }
            if (dl < 2 && (dl == 0 || !seen2)) { send_fc(dl ? 0xC0 : 0x40, fc_i); fc_i = (fc_i + 1) % 3; if (dl && !fc_i) seen2 = true; }
            else if (dl < 2) { send_fc(0xC0, fc_i); fc_i = (fc_i + 1) % 3; }
            else if (want_nak || want_ack) { const unsigned s = nrs - 1; send_dllp(want_nak ? 0x10 : 0, 0, uint8_t(s >> 8 & 15), uint8_t(s)); want_nak = want_ack = false; }
            else if (want_fc[0]) { want_fc[0] = false; send_fc(0x80, 0); }
            else if (want_fc[1]) { want_fc[1] = false; send_fc(0x80, 1); }
            else if (t_cur < int64_t(t_next)) put(unsigned(t_cur++));
            else if (!q.empty() && retry.size() < 24 && credit(q.front())) {
                if (retry.empty()) t_since = now;
                retry[t_next] = std::move(q.front()); q.pop_front();
                t_cur = ++t_next;
                put(t_next - 1);
            } else if (rng() % 8 == 0) return 0;
            if (!retry.empty() && now - t_since > 1500) { t_since = now; t_cur = t_acked + 1; ++n_replay; }
        }
        if (tx_dw.empty()) return 0;
        const uint32_t w = tx_dw.front(); tx_dw.pop_front();
        return w;
    }
    void put(unsigned n) {
        const Tlp& t = retry.at(n);
        tx_dw.push_back(token(unsigned(t.size() / 4 + 2), n & 4095));
        for (size_t i = 0; i < t.size(); i += 4) { uint32_t w; std::memcpy(&w, &t[i], 4); tx_dw.push_back(w); }
        tx_dw.push_back(lcrc(n & 4095, t));
    }
    static unsigned data_dw(const Tlp& t) { return t[0] & 0x40 ? unsigned(t.size() / 4 - (t[0] & 0x20 ? 4 : 3)) : 0; }
    bool credit(const Tlp& t) {
        const int c = fc_class(t[0]);
        const unsigned d = (data_dw(t) + 3) / 4;
        if (!inf_h[c] && ((lim_h[c] - used_h[c] - 1) & 255) > 128) return false;
        if (!inf_d[c] && ((lim_d[c] - used_d[c] - d) & 4095) > 2048) return false;
        ++used_h[c]; used_d[c] += d;
        return true;
    }

    // ---------------------------------------------------------------- transaction layer
    static uint32_t be(const uint8_t* p) { return uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3]; }
    static Tlp make(std::initializer_list<uint32_t> h, const uint8_t* d = nullptr, size_t n = 0) {
        Tlp t;
        for (uint32_t w : h) for (int s = 24; s >= 0; s -= 8) t.push_back(uint8_t(w >> s));
        t.insert(t.end(), d, d + n);
        t.resize((t.size() + 3) & ~size_t(3));
        return t;
    }
    std::vector<uint8_t> cfg = std::vector<uint8_t>(4096), cfg_mask = std::vector<uint8_t>(4096);
    uint32_t cfg32(unsigned o) const { uint32_t w; std::memcpy(&w, &cfg[o], 4); return w; }
    void set_cfg(unsigned o, uint32_t v, uint32_t writable = 0) { std::memcpy(&cfg[o], &v, 4); std::memcpy(&cfg_mask[o], &writable, 4); }
    static constexpr unsigned MSI = 0x50, BAR_SIZE = 0x4000;
    void init_config() {
        set_cfg(0x00, 0x00101B36);                             // an emulated drive's IDs (QEMU's), which drivers know
        set_cfg(0x04, 0x00100000, 0x00000547);                 // capabilities list
        set_cfg(0x08, 0x01080202);                             // NVM Express I/O controller
        set_cfg(0x10, 0x00000000, ~(BAR_SIZE - 1));            // BAR0, 32 bits
        set_cfg(0x2C, 0x11001AF4);
        set_cfg(0x34, 0x60);
        set_cfg(0x3C, 0x00000100, 0x000000FF);                 // INTA
        set_cfg(0x60, 0x00025010);                             // PCI Express capability, endpoint; next: MSI
        set_cfg(0x64, 0x00008000);                             // 128-byte payloads
        set_cfg(0x68, 0x00002010, 0x0000FFFF);
        set_cfg(0x6C, 0x00000045);
        set_cfg(0x70, 0x00450000);
        set_cfg(MSI, 0x00800005, 0x00710000);                  // 64-bit MSI, one vector
        set_cfg(MSI + 4, 0, 0xFFFFFFFC);
        set_cfg(MSI + 8, 0, 0xFFFFFFFF);
        set_cfg(MSI + 12, 0, 0x0000FFFF);
    }
    void complete(const uint8_t* h, unsigned status, unsigned dws, const uint8_t* d) {
        const uint32_t req = be(h + 4), a = be(h + 8);
        const unsigned fbe = req & 15, lbe = req >> 4 & 15;
        const unsigned skip = fbe ? unsigned(__builtin_ctz(fbe)) : 0;
        const unsigned n = dws == 0 ? 4 : dws == 1 ? (fbe ? 32 - unsigned(__builtin_clz(fbe)) - skip : 1) : dws * 4 - skip - (lbe ? unsigned(__builtin_clz(lbe)) - 28 : 0);
        const bool is_mem = (h[0] & 0x1F) == 0;
        q.push_back(make({(dws ? 0x4A000000u : 0x0A000000u) | dws, 0x01000000u | status << 13 | n,
                          (req & 0xFFFF0000u) | (req & 0xFF00u) | (is_mem ? (a & 0x7C) | skip : 0)}, d, dws * 4));
    }
    void accept(const Tlp& t) {
        const uint8_t ft = t[0];
        const int c = fc_class(ft);
        const unsigned dd = (data_dw(t) + 3) / 4;
        if (c < 2) {
            got_h[c] += 1; got_d[c] += dd;
            need(int(given_h[c] - got_h[c]) >= 0 && int(given_d[c] - got_d[c]) >= 0, "the root port sent more than its credits allow");
            given_h[c] += 1; given_d[c] += dd;
            want_fc[c] = true;
        }
        const unsigned len = (unsigned(t[2] & 3) << 8 | t[3]) ? (unsigned(t[2] & 3) << 8 | t[3]) : 1024, hd = ft & 0x20 ? 16 : 12;
        need(t.size() == hd + (ft & 0x40 ? len * 4 : 0), "TLP length is not what its header says");
        const uint32_t w1 = be(&t[4]);
        if (ft == 0x04 || ft == 0x44) {                        // configuration
            const unsigned o = (unsigned(t[10] & 15) << 8) | (t[11] & 0xFC);
            const bool here = (t[9] & 7) == 0;                 // function 0 only
            need(len == 1, "configuration request of more than one DW");
            if (ft == 0x04) { if (here) complete(t.data(), 0, 1, &cfg[o]); else complete(t.data(), 1, 0, nullptr); return; }
            for (unsigned i = 0; i < 4; ++i) if (here && (w1 >> i & 1)) cfg[o + i] = uint8_t((cfg[o + i] & ~cfg_mask[o + i]) | (t[12 + i] & cfg_mask[o + i]));
            complete(t.data(), here ? 0 : 1, 0, nullptr);
        } else if (ft == 0x00 || ft == 0x40) {                 // memory
            const uint32_t a = be(&t[8]) & ~3u, bar = cfg32(0x10) & ~15u;
            const bool here = (cfg[4] & 2) && bar && a >= bar && a + len * 4 <= bar + BAR_SIZE;
            if (ft == 0x00) {
                if (!here) { complete(t.data(), 1, 0, nullptr); return; }
                std::vector<uint8_t> d(len * 4);
                for (unsigned i = 0; i < len; ++i) { const uint32_t v = reg_read(a - bar + 4 * i); std::memcpy(&d[4 * i], &v, 4); }
                complete(t.data(), 0, len, d.data());
            } else if (here)
                for (unsigned i = 0; i < len; ++i) {
                    uint32_t v; std::memcpy(&v, &t[12 + 4 * i], 4);
                    const unsigned e = i == 0 ? w1 & 15 : i == len - 1 ? w1 >> 4 & 15 : 15;
                    if (e == 15) reg_write(a - bar + 4 * i, v);
                }
        } else if (ft == 0x4A || ft == 0x0A) {                 // data for one of our reads
            const uint32_t w2 = be(&t[8]);
            const unsigned tag = w2 >> 8 & 255;
            need(reads.count(tag), "completion nobody asked for");
            Read& r = reads.at(tag);
            if (ft == 0x0A) {                                  // refused: the command ends with an error
                need((w1 >> 13 & 7) == 1, "completion without data and without an error");
                refused = true;
                r.have = r.len;
                auto left = r.left; auto done = r.done;
                reads.erase(tag);
                if (--*left == 0) (*done)();
                return;
            }
            need((w1 & 4095) == ((r.len - r.have) & 4095), "wrong byte count in a completion");
            need((w2 & 127) == ((r.addr + r.have) & 127), "wrong lower address in a completion");
            const size_t n = std::min<size_t>(len * 4 - (r.addr + r.have) % 4, r.len - r.have);
            need((r.addr + r.have + n) % 64 == 0 || n == r.len - r.have, "completion ends off a 64-byte boundary");
            std::memcpy(r.to->data() + r.at + r.have, &t[12 + (r.addr + r.have) % 4], n);
            r.have += unsigned(n);
            if (r.have == r.len) {
                auto left = r.left; auto done = r.done;
                reads.erase(tag);
                if (--*left == 0) (*done)();
            }
        } else die("a TLP this device does not expect");
    }

    // ---------------------------------------------------------------- DMA
    using Bytes = std::shared_ptr<std::vector<uint8_t>>;
    struct Read { uint64_t addr; unsigned len, have; size_t at; Bytes to; std::shared_ptr<int> left; std::shared_ptr<std::function<void()>> done; };
    bool refused = false;                      // a read since the last command ended
    std::map<unsigned, Read> reads;
    std::deque<Read> waiting;
    void read_mem(uint64_t addr, size_t n, std::function<void(Bytes)> cb) {
        need(cfg[4] & 4, "DMA before bus mastering is on");
        auto to = std::make_shared<std::vector<uint8_t>>(n);
        auto left = std::make_shared<int>(0);
        auto done = std::make_shared<std::function<void()>>([to, cb] { cb(to); });
        for (size_t at = 0; at < n;) {
            const unsigned k = unsigned(std::min<uint64_t>(n - at, 512 - (addr + at) % 512));
            waiting.push_back({addr + at, k, 0, at, to, left, done});
            ++*left;
            at += k;
        }
    }
    void start_reads() {
        while (!waiting.empty() && reads.size() < 16) {
            unsigned tag = 0;
            while (reads.count(tag)) ++tag;
            const Read r = waiting.front(); waiting.pop_front();
            const unsigned a = unsigned(r.addr & 3), dws = (a + r.len + 3) / 4, e = (a + r.len) & 3;
            unsigned fbe = 15u << a & 15, lbe = e ? 15u >> (4 - e) : 15;
            if (dws == 1) { fbe &= lbe; lbe = 0; }
            q.push_back(request(0x00, r.addr, dws, 0x01000000u | tag << 8 | lbe << 4 | fbe, nullptr, 0));
            reads[tag] = r;
            ++n_reads;
        }
    }
    static Tlp request(uint32_t ft, uint64_t addr, unsigned dws, uint32_t w1, const uint8_t* d, size_t n) {
        if (addr >> 32) return make({(ft | 0x20) << 24 | (dws & 1023), w1, uint32_t(addr >> 32), uint32_t(addr) & ~3u}, d, n);
        return make({ft << 24 | (dws & 1023), w1, uint32_t(addr) & ~3u}, d, n);
    }
    void write_mem(uint64_t addr, const uint8_t* d, size_t n) {
        need(cfg[4] & 4, "DMA before bus mastering is on");
        need(addr % 4 == 0 && n % 4 == 0, "unaligned write");
        while (n) {
            const size_t k = std::min<uint64_t>(n, 128 - (rng() % 4 ? addr % 128 : 0));          // some cross a 128-byte line
            const size_t m = std::min<uint64_t>(k, 4096 - addr % 4096);
            q.push_back(request(0x40, addr, unsigned(m / 4), 0x01000000u | (m > 4 ? 0xF0 : 0) | 15, d, m));
            ++n_writes;
            addr += m; d += m; n -= m;
        }
    }

    // ---------------------------------------------------------------- NVMe
    uint32_t cc = 0, csts = 0, aqa = 0, intms = 0;
    uint64_t asq = 0, acq = 0;
    struct Sq { uint64_t base = 0; unsigned size = 0, head = 0, tail = 0, cq = 0; };
    struct Cq { uint64_t base = 0; unsigned size = 0, head = 0, tail = 0; bool phase = true, irq = false; };
    std::map<unsigned, Sq> sqs;
    std::map<unsigned, Cq> cqs;
    bool intx_on = false;
    unsigned running = 0;

    uint32_t reg_read(uint32_t o) {
        switch (o) {
        case 0x00: return 63 | 1u << 16 | 10u << 24;           // CAP: 64 entries, contiguous queues, 5 s
        case 0x04: return 1u << 5;                             // NVM command set, 4 KB pages
        case 0x08: return 0x00010400;
        case 0x0C: case 0x10: return intms;
        case 0x14: return cc;
        case 0x1C: return csts;
        case 0x24: return aqa;
        case 0x28: return uint32_t(asq); case 0x2C: return uint32_t(asq >> 32);
        case 0x30: return uint32_t(acq); case 0x34: return uint32_t(acq >> 32);
        default: return 0;
        }
    }
    void reg_write(uint32_t o, uint32_t v) {
        switch (o) {
        case 0x0C: intms |= v; irq(); return;
        case 0x10: intms &= ~v; irq(); return;
        case 0x14:
            if ((v & 1) && !(cc & 1)) {
                sqs.clear(); cqs.clear();
                sqs[0] = {asq, (aqa & 4095) + 1, 0, 0, 0};
                cqs[0] = {acq, (aqa >> 16 & 4095) + 1, 0, 0, true, true};
                csts = 1;
            }
            if (!(v & 1)) { csts &= ~1u; sqs.clear(); cqs.clear(); irq(); }
            if (v >> 14 & 3) csts = (csts & ~12u) | 8; else csts &= ~12u;
            cc = v;
            return;
        case 0x24: aqa = v; return;
        case 0x28: asq = (asq & ~0xFFFFFFFFull) | v; return;
        case 0x2C: asq = (asq & 0xFFFFFFFFull) | uint64_t(v) << 32; return;
        case 0x30: acq = (acq & ~0xFFFFFFFFull) | v; return;
        case 0x34: acq = (acq & 0xFFFFFFFFull) | uint64_t(v) << 32; return;
        default: break;
        }
        if (o >= 0x1000) {                                     // doorbells
            const unsigned i = (o - 0x1000) / 4, id = i / 2;
            if (i & 1) { auto c = cqs.find(id); need(c != cqs.end() && v < c->second.size, "bad completion queue doorbell"); c->second.head = v; irq(); }
            else { auto s = sqs.find(id); need(s != sqs.end() && v < s->second.size, "bad submission queue doorbell"); s->second.tail = v; }
        }
    }
    void irq() {                                               // INTx follows the queues; MSI is sent per completion
        bool on = false;
        for (auto& [id, c] : cqs) on |= c.irq && c.head != c.tail;
        if (cfg[MSI + 2] & 1) on = false;
        on = on && !(intms & 1) && !(cfg[5] & 4);
        if (on != intx_on) { intx_on = on; q.push_back(make({0x34000000u, 0x01000000u | (on ? 0x20u : 0x24u), 0, 0})); }
    }
    void finish(unsigned sq, unsigned cid, unsigned status = 0, uint32_t dw0 = 0) {
        --running; ++n_cmds;
        auto s = sqs.find(sq);
        if (s == sqs.end()) return;
        Cq& c = cqs.at(s->second.cq);
        need((c.tail + 1) % c.size != c.head, "completion queue overrun");
        const uint32_t e[4] = {dw0, 0, uint32_t(sq) << 16 | s->second.head, uint32_t(status) << 17 | uint32_t(c.phase) << 16 | cid};
        write_mem(c.base + 16 * c.tail, reinterpret_cast<const uint8_t*>(e), 16);
        if (++c.tail == c.size) { c.tail = 0; c.phase = !c.phase; }
        if (c.irq && (cfg[MSI + 2] & 1)) {
            const uint64_t a = uint64_t(cfg32(MSI + 8)) << 32 | cfg32(MSI + 4);
            const uint32_t d = cfg32(MSI + 12) & 0xFFFF;
            write_mem(a, reinterpret_cast<const uint8_t*>(&d), 4);
        }
        irq();
    }
    // the pages of a transfer of n bytes
    using Pages = std::vector<std::pair<uint64_t, size_t>>;
    void pages(uint64_t p1, uint64_t p2, size_t n, std::function<void(Pages)> cb) {
        Pages v;
        const size_t first = std::min<size_t>(n, 4096 - p1 % 4096);
        v.push_back({p1, first});
        n -= first;
        if (n == 0) { cb(v); return; }
        if (n <= 4096) { v.push_back({p2, n}); cb(v); return; }
        const size_t entries = (n + 4095) / 4096;
        need(p2 % 4096 + entries * 8 <= 4096, "PRP list longer than a page: not supported here");
        read_mem(p2, entries * 8, [v, n, cb](Bytes l) mutable {
            for (size_t i = 0; n; ++i) { uint64_t a; std::memcpy(&a, &(*l)[8 * i], 8); const size_t k = std::min<size_t>(n, 4096); v.push_back({a, k}); n -= k; }
            cb(v);
        });
    }
    void to_host(uint64_t p1, uint64_t p2, Bytes d, std::function<void()> cb) {
        pages(p1, p2, d->size(), [this, d, cb](Pages v) { size_t at = 0; for (auto& [a, n] : v) { write_mem(a, d->data() + at, n); at += n; } cb(); });
    }
    void serve() {
        start_reads();
        if (!(csts & 1) || q.size() > 64) return;
        for (auto& [id, s] : sqs)
            while (s.head != s.tail && running < 8) {
                ++running;
                const unsigned sq = id;
                const uint64_t a = s.base + 64 * s.head;
                s.head = (s.head + 1) % s.size;
                read_mem(a, 64, [this, sq](Bytes c) { command(sq, *c); });
            }
    }
    void command(unsigned sq, const std::vector<uint8_t>& c) {
        uint32_t w[16]; std::memcpy(w, c.data(), 64);
        const unsigned op = w[0] & 255, cid = w[0] >> 16;
        const uint64_t p1 = uint64_t(w[7]) << 32 | w[6], p2 = uint64_t(w[9]) << 32 | w[8];
        if (sq != 0) {
            if (op == 0) { finish(sq, cid); return; }          // flush
            const uint64_t lba = uint64_t(w[11]) << 32 | w[10];
            const size_t n = ((w[12] & 0xFFFF) + 1) * 512;
            if (op != 1 && op != 2) { finish(sq, cid, 1); return; }
            if (w[1] != 1 || lba * 512 + n > disk.size()) { finish(sq, cid, 0x80); return; }
            if (op == 2) {
                auto d = std::make_shared<std::vector<uint8_t>>(disk.begin() + long(lba * 512), disk.begin() + long(lba * 512 + n));
                to_host(p1, p2, d, [this, sq, cid] { finish(sq, cid); });
            } else
                pages(p1, p2, n, [this, sq, cid, lba](Pages v) {
                    auto left = std::make_shared<size_t>(v.size());
                    size_t at = lba * 512;
                    for (auto& [a, k] : v) {
                        read_mem(a, k, [this, at, left, sq, cid](Bytes d) { std::copy(d->begin(), d->end(), disk.begin() + long(at)); if (--*left == 0) { finish(sq, cid, refused ? 4 : 0); refused = false; } });
                        at += k;
                    }
                });
            return;
        }
        auto page = std::make_shared<std::vector<uint8_t>>(4096);
        auto put32 = [&](size_t o, uint32_t v) { std::memcpy(&(*page)[o], &v, 4); };
        auto text = [&](size_t o, size_t n, const char* s) { std::memset(&(*page)[o], ' ', n); std::memcpy(&(*page)[o], s, std::strlen(s)); };
        switch (op) {
        case 0x06:                                             // Identify
            if ((w[10] & 255) == 1) {
                put32(0, 0x1AF41B36);
                text(4, 20, "BRIAN0001"); text(24, 40, "Simulated NVMe drive"); text(64, 8, "1.0");
                (*page)[77] = 5;                               // transfers up to 128 KB
                put32(80, 0x00010400);
                put32(96, 0);
                (*page)[111] = 1;                              // I/O controller
                (*page)[512] = 0x66; (*page)[513] = 0x44;
                put32(516, 1);                                 // one namespace
            } else if ((w[10] & 255) == 0 && w[1] == 1) {
                const uint64_t n = disk.size() / 512;
                for (size_t o : {0, 8, 16}) std::memcpy(&(*page)[o], &n, 8);
                (*page)[130] = 9;                              // 512-byte blocks
            } else if ((w[10] & 255) == 2) { if (w[1] < 1) put32(0, 1); }
            else if ((w[10] & 255) == 3) { (*page)[0] = 2; (*page)[1] = 16; (*page)[4] = 0xB0; }     // an NGUID
            else if ((w[10] & 255) != 0) { finish(0, cid, 2); return; }
            to_host(p1, p2, page, [this, cid] { finish(0, cid); });
            return;
        case 0x05:                                             // create completion queue
            cqs[w[10] & 0xFFFF] = {p1, (w[10] >> 16) + 1, 0, 0, true, bool(w[11] >> 1 & 1)};
            finish(0, cid); return;
        case 0x01:                                             // create submission queue
            if (!cqs.count(w[11] >> 16)) { finish(0, cid, 0x100); return; }
            sqs[w[10] & 0xFFFF] = {p1, (w[10] >> 16) + 1, 0, 0, w[11] >> 16};
            finish(0, cid); return;
        case 0x00: sqs.erase(w[10] & 0xFFFF); finish(0, cid); return;
        case 0x04: cqs.erase(w[10] & 0xFFFF); irq(); finish(0, cid); return;
        case 0x09: case 0x0A: finish(0, cid); return;     // features; one queue pair
        case 0x02: page->resize(std::min<size_t>(4096, ((w[10] >> 16) + 1) * 4)); to_host(p1, p2, page, [this, cid] { finish(0, cid); }); return;
        case 0x0C: --running; return;                          // an asynchronous event request stays open
        default: finish(0, cid, 1); return;
        }
    }
};
