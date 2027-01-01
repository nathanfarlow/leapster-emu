#pragma once
#include <algorithm>
#include <array>
#include <utility>

#include "bits.h"

namespace leapster {

enum Region { dram, sram, csn, unmapped, timeout, csn_regs, sdram_regs, peripheral_regs, audio_regs, power_regs };

constexpr Region region(u32 at) {
    constexpr Region page[]{peripheral_regs, csn_regs,        audio_regs, peripheral_regs, audio_regs, unmapped,
                            unmapped,        unmapped,        audio_regs, unmapped,        sdram_regs, power_regs,
                            peripheral_regs, peripheral_regs, unmapped,   unmapped};
    if (at >> 26 == 0x0F) return dram;
    if (at >> 18 == 0xC0) return sram;
    if (at >> 30 || at < 0x80000 || (at >= 0x0C000000 && at < 0x28000000)) return csn;
    if (at >> 18 == 0x3F) return timeout;
    if (at >> 16 != 0x0180) return unmapped;
    if (at >> 12 == 0x0180D && (at >> 8 & 15) - 5 < 2) return audio_regs;
    if (at >> 12 == 0x0180B && at & 0xF00) return unmapped;
    return page[at >> 12 & 15];
}

enum class Access { fetch, cached, uncached };

struct Cost { u32 core, fixed; };

struct Cache {
    static constexpr u32 valid = 1u << 28, dirty = 1u << 29;
    std::array<std::array<u32, 4>, 512> line{};
    std::array<u8, 512> victim{};
    bool hits_advance = true;

    static u32 set(u32 at) { return at >> 4 & 511; }

    static u32 tag(u32 at) { return at >> 4 | valid; }

    u32 *find(u32 at) {
        for (u32 &l : line[set(at)])
            if ((l & ~dirty) == tag(at)) return &l;
        return nullptr;
    }

    bool has(u32 at) { return find(at); }

    bool fill(u32 at) { return std::exchange(line[set(at)][victim[set(at)]++ & 3], tag(at)) & dirty; }

    void hit(u32 at) { victim[set(at)] += hits_advance; }

    void mark_dirty(u32 at) { *find(at) |= dirty; }

    void drop(u32 at) {
        if (u32 *l = find(at)) *l = 0;
    }

    void clear() { line = {}, victim = {}; }

    void clean() {
        for (auto &ways : line)
            for (u32 &l : ways) l &= ~dirty;
    }
};

struct Timing {
    bool measured{true};
    Cache code, data;
    u32 asked{};
    const u32 *divider{}, *chip_select[12]{}, *sdram_config{};

    u32 shift() const { return divider ? std::min(*divider, 5u) : 0; }

    u32 chip(u32 n) const { return chip_select[n] ? *chip_select[n] : 0x56; }

    u32 field() const { return sdram_config ? *sdram_config & 15 : 2; }

    u32 scaled(u32 clocks) const { return clocks * std::array{24u, 18u, 12u, 6u, 36u, 8u, 24u, 24u}[field() & 7] / 12; }

    u32 sdram(u32 clocks) const { return fixed(scaled(clocks) + (field() & 8 ? 3 : 0)); }

    static constexpr Cost uncached_load[]{{10, 50}, {5, 41}, {8, 12}, {4, 0}, {256, 0},
                                          {7, 11},  {7, 17}, {6, 34}, {6, 40}};
    static constexpr Cost uncached_store[]{{0, 24}, {0, 26}, {6, 0}, {259, 0}, {5, 4}, {2, 5}, {0, 24}, {0, 30}};
    static constexpr Cost fill_first[]{{10, 43}, {11, 12}, {7, 0}};
    static constexpr Cost fill_line[]{{9, 68}, {12, 15}, {19, 0}};
    static constexpr Cost code_line[]{{9, 73}, {11, 63}, {12, 13}, {12, 158}};
    static constexpr u32 read_end = 21, fill_end = 2, fill_request = 3, store_end = 38, store_pace = 30, port_free = 19,
                         fill_unit_free = 22, landed = 20, row_open = 27, bank_busy = 55, open_saving = 5,
                         sdram_phase = 1;
    static constexpr u32 store_interval = 6;
    static constexpr u32 write_back = 48;
    static constexpr u32 slow_tick = 2930, slow_ticks = 7;
    static constexpr u32 load_use = 3;

    std::array<u64, 4> busy{};
    u64 sdram_end{}, fill_unit{};

    struct Queue {
        std::array<u64, 8> free{};
        u64 end{};
        u32 posted{}, unpaired{~0u};

        u64 slot() const { return *std::min_element(free.begin(), free.end()); }
    };

    std::array<Queue, 4> queue{};
    u64 last_store{}, last_load{}, load_issued{};

    struct Pending {
        u32 line{~0u};
        u64 done{};
        bool queued{};
    };

    std::array<Pending, 2> pending{};

    struct Overtake { u64 request{}, end{}, busy{}, fill_unit{}; } overtake{};

    u32 entered{~0u};
    u64 slow_free{}, slow_hold{};

  private:
    template <class M>
    friend struct Cpu;

    u32 fixed(u32 clocks) const { return clocks >> shift(); }

    u32 edge(u64 at) const { return shift() ? 0 : u32((3 - at % 3) % 3); }

    u32 bridge_edge(u64 at) const { return shift() ? 0 : u32((6 - at % 6) % 6); }

    u32 cycles(Cost c, Region r) const { return c.core + (r == dram ? sdram(c.fixed) : fixed(c.fixed)); }

    static u32 select(u32 at) {
        if (at >> 30) return at >> 30 == 3 ? 2 + (at >> 29 & 1) : (at >> 30) - 1;
        const u32 n = at < 0x80000 ? 0 : (at >> 26) + 1;
        return n + (n >= 6);
    }

    u32 strobes(u32 at, u32 n) const {
        const u32 word = chip(select(at)), w = bits(word, 4, 2), r = bits(word, 6, 5) == 0;
        n <<= !bit(word, 1);
        return 3 * n * ((w || r ? w : 4) + 1) + 3 * r * (n - 1);
    }

    u32 cycles(const Cost *table, u32 at, u32 n, bool fill = true) const {
        const Region r = region(at);
        return cycles(table[fill ? std::min(r, unmapped) : r], r) + (r == csn ? fixed(strobes(at, n)) : 0);
    }

    u32 fill_cycles(const Cost *table, u32 at, u32 n) const {
        const Region r = region(at);
        return cycles(table[std::min(r, unmapped) - 1], r) + (r == csn ? fixed(strobes(at, n)) : 0);
    }

    static u32 port_of(Region r) { return r == sram || r >= csn_regs ? 1 : std::min(r, unmapped); }

    u32 fetch(u32 at, u32 len, u64 now) {
        if (!measured) return 0;
        u64 done = now;
        if ((at & ~15u) != entered && code.has(at)) code.hit(at);
        entered = at & ~15u;
        for (u32 line = at & ~15u; line < at + len + 4; line += 16)
            if (!code.has(line)) code.fill(line), asked = line, done = code_fill(line, done);
        if (at & 8 && !code.has(at + 16)) asked = (at + 16) & ~15u;
        return u32(done - now);
    }

    u64 code_fill(u32 at, u64 request) {
        const Region r = region(at);
        if (r == dram) {
            const bool overtook = overtakes(request);
            bool open;
            const u64 grant = sdram_grant(request, open),
                      done = grant + cycles(code_line, at, 8) - (open ? sdram(open_saving) : 0);
            sdram_burst(done, false);
            if (overtook) refill();
            return done;
        }
        u64 grant = std::max(request, busy[port_of(r)]);
        if (r == csn) grant += edge(grant + code_line[csn].core);
        return busy[port_of(r)] = grant + cycles(code_line, at, 8);
    }

    u64 sdram_grant(u64 request, bool &open) {
        u64 grant = std::max(request, busy[dram]);
        open = grant <= sdram_end + sdram(row_open);
        if (!open && grant < sdram_end + sdram(bank_busy)) grant = sdram_end + sdram(bank_busy);
        return grant + edge(grant + sdram_phase);
    }

    void sdram_burst(u64 d, bool fill) {
        sdram_end = d - sdram(fill ? fill_end : read_end);
        busy[dram] = sdram_end + sdram(port_free);
    }

    bool overtakes(u64 request) {
        if (request >= overtake.request) return false;
        sdram_end = overtake.end, busy[dram] = overtake.busy, fill_unit = overtake.fill_unit;
        return true;
    }

    void refill() {
        const u64 request = std::exchange(overtake.request, 0);
        sdram_read(request, true), pending[1].done = sdram_end + sdram(landed);
    }

    u64 sdram_read(u64 request, bool fill) {
        const bool overtook = !fill && overtakes(request);
        bool open;
        const u64 grant = sdram_grant(request, open);
        const u64 d = grant + cycles(uncached_load[dram], dram) - (open ? sdram(open_saving) : 0) + load_use;
        sdram_burst(d, fill);
        if (fill) fill_unit = sdram_end + sdram(fill_unit_free);
        if (overtook) refill();
        return d - load_use;
    }

    Pending *filling(u32 at, u64 now) {
        for (Pending &f : pending)
            if (f.line == (at & ~15u) && f.done > now) return &f;
        return nullptr;
    }

    u64 admit(u64 now, bool store, bool uncached, u32 at) {
        if (!measured) return now;
        const Region r = region(at);
        if (store && uncached) {
            const Queue &q = queue[port_of(r)];
            const bool idle = r == dram && q.end <= now;
            const u64 behind = last_load > now && last_store > load_issued ? last_load : 0;
            return std::max({now, last_store + store_interval, idle ? 0 : q.slot(), behind, slow_hold});
        }
        if (!uncached) {
            if (const Pending *f = filling(at, now)) return f->queued ? f->done : now;
            return data.has(at) ? now : std::max(now, pending[0].done);
        }
        u64 until = std::max(now, last_load);
        for (const Queue &q : queue)
            if (q.slot() > now) until = std::max(until, q.slot());
        return until;
    }

    u64 access(u32 at, bool store, bool uncached, u64 now) {
        if (!measured) return now;
        const Region r = region(at);
        if (r == power_regs) {
            const u64 tick = fixed(slow_tick), start = std::max(now, slow_free),
                      edge = (start + tick - 1) / tick * tick;
            const u64 done = edge + slow_ticks * tick;
            slow_free = done + tick;
            if (store) {
                slow_hold = done, busy.fill(done), last_store = now;
                return now;
            }
            last_load = done, load_issued = now;
            return done;
        }
        const bool posting = store && uncached;
        if (posting) {
            Queue &q = queue[port_of(r)];
            const bool idle = r == dram && q.end <= now;
            last_store = now;
            const u32 pace = r == dram ? sdram(store_pace) : cycles(uncached_store[r - 1], r);
            if (r == dram)
                sdram_end = q.end = std::max(q.end + pace, now + sdram(store_end)),
                busy[dram] = std::max(busy[dram], q.end);
            else q.end = std::max(q.end, now) + pace, busy[port_of(r)] = q.end;
            u64 *slot = idle ? nullptr : std::min_element(q.free.begin(), q.free.end());
            if (++q.posted & 1) {
                if (slot) *slot = q.end + pace + sdram(landed);
                q.unpaired = slot ? u32(slot - q.free.data()) : ~0u;
            } else {
                if (slot) *slot = q.end + sdram(landed);
                if (q.unpaired != ~0u) q.free[q.unpaired] = q.end + sdram(landed);
            }
            return now;
        }
        if (!uncached) {
            if (Pending *f = filling(at, now)) {
                f->queued = true;
                if (store) data.mark_dirty(at);
                return store ? now : f->done;
            }
            if (data.has(at)) {
                data.hit(at);
                if (store) data.mark_dirty(at);
                if (store) return now;
                return std::max(now, pending[1].done);
            }
        }
        const bool fill = !uncached;
        u64 grant = std::max(now, fill ? fill_unit : 0);
        u64 done;
        if (r == dram) {
            if (fill) overtake = {now + fill_request, sdram_end, busy[dram], fill_unit};
            done = sdram_read(grant + (fill ? fill_request : 0), fill);
        } else {
            grant = std::max(grant, busy[port_of(r)]);
            if (r == csn) grant += edge(grant + (fill ? fill_first[csn - 1].core : uncached_load[csn].core));
            if (!fill && (r == sram || r == peripheral_regs || r == audio_regs))
                grant += bridge_edge(grant + uncached_load[r].core);
            done = grant + (fill ? fill_cycles(fill_first, at, 2) : cycles(uncached_load, at, 2, false));
            busy[port_of(r)] = fill ? grant + fill_cycles(fill_line, at, 8) : done;
        }
        if (!fill && r != unmapped) last_load = done, load_issued = now;
        if (fill) {
            pending[0] = pending[1];
            pending[1] = {at & ~15u, r == dram ? sdram_end + sdram(landed) : busy[port_of(r)], false};
            if (data.fill(at)) {
                busy[port_of(r)] += fixed(write_back);
                if (r == dram) sdram_end += fixed(write_back);
            }
            if (store) {
                data.mark_dirty(at);
                return now;
            }
        }
        return done;
    }
};

}  // namespace leapster
