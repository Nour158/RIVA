#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
struct SafetyGate {
    static constexpr uint64_t watchdog_ms = 1000, command_ms = 400;
    bool armed = false, fault = false, linked = false, has_heartbeat = false;
    bool has_command = false, manual_mode = false, reversible = true;
    bool unsafe_input = false;
    uint64_t heartbeat_at = 0, command_at = 0;
    double left = 0, right = 0, limit = 0.65;
    void neutral() { left = right = 0; has_command = false; }
    void disarm() { armed = false; neutral(); }
    void trip() { fault = true; disarm(); }
    void connect() {
        if (linked && armed) trip();
        disarm(); linked = true; has_heartbeat = false; manual_mode = false;
    }
    void disconnect() {
        if (armed) trip();
        disarm(); linked = false; has_heartbeat = false;
    }
    bool heartbeat_ok(uint64_t now) const {
        return linked && has_heartbeat && now >= heartbeat_at &&
               now - heartbeat_at < watchdog_ms;
    }
    void tick(uint64_t now, bool unsafe) {
        unsafe_input = unsafe;
        if (unsafe || (armed && !heartbeat_ok(now))) trip();
        if (!armed || fault) neutral();
        else if (has_command && (now < command_at || now - command_at >= command_ms))
            neutral();
    }
    bool heartbeat(uint64_t now) {
        if (!linked) return false;
        tick(now, unsafe_input); // check old deadline before accepting refresh
        heartbeat_at = now; has_heartbeat = true; return true;
    }
    bool arm(uint64_t now) {
        tick(now, unsafe_input);
        if (fault || unsafe_input || !heartbeat_ok(now)) return false;
        if (!armed) { neutral(); armed = true; }
        return true;
    }
    bool reset(uint64_t now) {
        if (armed || unsafe_input || !heartbeat_ok(now)) return false;
        fault = false; disarm(); return true;
    }
    void set_manual(bool enabled) {
        if (manual_mode != enabled) { neutral(); manual_mode = enabled; }
    }
    bool request(uint64_t now, double l, double r, bool from_manual) {
        tick(now, unsafe_input);
        if (!armed || fault || from_manual != manual_mode ||
            !std::isfinite(l) || !std::isfinite(r) ||
            std::abs(l) > 1 || std::abs(r) > 1 ||
            (!reversible && (l < 0 || r < 0))) return false;
        left = std::clamp(l, -limit, limit);
        right = std::clamp(r, -limit, limit);
        command_at = now; has_command = true; return true;
    }
};
int main() {
    SafetyGate g;
    g.connect();
    assert(!g.arm(0));                         // no heartbeat
    assert(g.heartbeat(0) && g.arm(0));
    assert(!g.request(0, 1.1, 0, false));      // invalid range
    assert(g.request(0, 1.0, -1.0, false));
    assert(g.left == .65 && g.right == -.65);
    g.tick(400, false);                       // lease expires
    assert(g.left == 0 && g.right == 0 && g.armed);
    g.set_manual(true);
    assert(!g.request(400, .2, .2, false));    // autonomy blocked
    assert(g.request(400, .2, .2, true));
    g.tick(450, true);                        // critical input
    assert(g.fault && !g.armed && g.left == 0);
    assert(!g.reset(450));                    // fault still present
    g.tick(460, false);
    assert(g.reset(460) && !g.armed);
    assert(!g.request(460, .2, .2, true));     // explicit rearm needed
    assert(g.arm(460));
    g.tick(1000, false);                      // watchdog latch
    assert(g.fault && !g.armed);
    g.disconnect();
    g.connect();
    assert(!g.arm(1000));
    assert(g.heartbeat(1000) && g.reset(1000) && g.arm(1000));
    g.reversible = false;
    assert(!g.request(1000, -.1, .1, false));
    g.disarm();
    assert(g.left == 0 && g.right == 0);
    std::cout << "Native C++ safety-gate assertions passed (host simulation).\n";
}
