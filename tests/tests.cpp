#include <cstdio>
#include <functional>
#include "ecc/controller.hpp"
#include "sim_drive.hpp"

using namespace ecc;

static int failures = 0;
#define CHECK(c) \
    do { if (!(c)) { ++failures; std::printf("  FAIL line %d: %s\n", __LINE__, #c); } } while (0)

struct Rig {
    SimDrive sim;
    ModbusMaster bus{sim};
    Drive drive{bus, 1};
    Controller ctl;
    Inputs in;
    Outputs out;
    uint32_t t;
    explicit Rig(ControllerConfig c = {}, uint32_t t0 = 0) : ctl(drive, c), t(t0) {
        in.estopOk = in.guardClosed = true;
        sim.step(t0);
    }
    void run(uint32_t ms) {
        for (uint32_t i = 0; i < ms; ++i) {
            ++t;
            sim.step(t);
            out = ctl.update(in, t);
            sim.powered = out.contactor;
        }
    }
    void press(bool Inputs::*b) { in.*b = true; run(50); in.*b = false; run(50); }
    void toRunning() { run(100); press(&Inputs::start); run(3000); CHECK(ctl.state() == State::Running); }
    bool is(State s, Alarm a) const { return ctl.state() == s && ctl.alarm() == a; }
};

static void crcVector() {
    const uint8_t f[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A};  // on the wire: C5 CD
    CHECK(crc16(f, 6) == 0xCDC5);
}
static void modbusException() {
    SimDrive s; ModbusMaster m(s);
    m.readHolding(1, 0x0100, 1, 0);
    for (uint32_t t = 0; t < 50; ++t) { s.step(t); m.poll(t); }
    CHECK(m.status() == ModbusMaster::Status::Failed);
    CHECK(m.error() == MbError::Exception && m.exceptionCode() == 2);
    CHECK(m.retryCount() == 0);
}
static void modbusTimeout() {
    SimDrive s; ModbusMaster m(s); s.cableCut = true;
    m.readHolding(1, reg::Status, 1, 0);
    CHECK(!m.readHolding(1, reg::Status, 1, 0));  // busy
    uint32_t t = 0;
    while (m.poll(t) == ModbusMaster::Status::Busy && t < 5000) s.step(++t);
    CHECK(m.error() == MbError::Timeout && t == 300 && m.retryCount() == 2);
}
static void normalCycle() {
    Rig r; r.toRunning();
    r.press(&Inputs::stop); CHECK(r.ctl.state() == State::Stopping);
    r.run(3000); CHECK(r.is(State::Idle, Alarm::None)); CHECK(r.sim.freq() == 0);
}
static void noisyLineKeepsRunning() {
    Rig r; r.toRunning(); r.sim.corruptRate = 0.2; r.run(20000);
    CHECK(r.is(State::Running, Alarm::None)); CHECK(r.bus.retryCount() > 0);
}
static void cableCutStopsBothSides() {
    Rig r; r.toRunning(); r.sim.cableCut = true; r.run(1200);
    CHECK(r.is(State::Fault, Alarm::CommsLost));
    r.run(3000); CHECK(r.sim.freq() == 0);
    r.press(&Inputs::reset); r.run(2000); CHECK(r.ctl.state() == State::Fault);
    r.sim.cableCut = false; r.run(500); CHECK(r.ctl.state() == State::Fault);  // no self-reset
    r.press(&Inputs::reset); CHECK(r.is(State::Idle, Alarm::None));
    r.run(2000); CHECK(r.sim.freq() == 0);  // no self-restart
}
static void estop() {
    Rig r; r.toRunning(); r.in.estopOk = false; r.run(1);
    CHECK(r.is(State::Fault, Alarm::EStop)); CHECK(!r.out.contactor);
    r.run(3000); CHECK(r.ctl.alarm() == Alarm::EStop);  // first cause kept over CommsLost
    r.in.estopOk = true; r.run(1000); CHECK(r.ctl.state() == State::Fault);
    r.press(&Inputs::reset); CHECK(r.ctl.state() == State::Idle);
}
static void guard() {
    Rig r; r.in.guardClosed = false; r.run(100); CHECK(r.ctl.state() == State::Idle);
    r.press(&Inputs::start); CHECK(r.ctl.state() == State::Idle);
    r.in.guardClosed = true; r.toRunning();
    r.in.guardClosed = false; r.run(1); CHECK(r.is(State::Fault, Alarm::GuardOpen));
}
static void heldButtons() {
    Rig r; r.in.start = true; r.run(3000); CHECK(r.ctl.state() == State::Idle);  // held at boot
    r.in.start = false; r.run(10); r.toRunning();
    r.in.start = true; r.press(&Inputs::stop); r.run(4000);
    CHECK(r.ctl.state() == State::Idle);  // still held: no restart
}
static void overCurrentDebounce() {
    Rig r; r.toRunning();
    r.sim.extraCurrent = 60; r.run(300); r.sim.extraCurrent = 0; r.run(1000);
    CHECK(r.ctl.state() == State::Running);
    r.sim.extraCurrent = 60; r.run(1000); CHECK(r.is(State::Fault, Alarm::OverCurrent));
}
static void jamGivesStartTimeout() {
    Rig r; r.sim.jammed = true; r.run(100); r.press(&Inputs::start); r.run(8100);
    CHECK(r.is(State::Fault, Alarm::StartTimeout));
}
static void driveFaultReset() {
    Rig r; r.toRunning(); r.sim.trip(7); r.run(200);
    CHECK(r.is(State::Fault, Alarm::DriveFault)); CHECK(r.drive.status().faultCode == 7);
    r.run(3000); r.press(&Inputs::reset); r.run(200); CHECK(r.is(State::Idle, Alarm::None));
}
static void clockWrap() {  // millis() overflows after 49.7 days
    Rig r({}, 0xFFFFFFFFu - 2000); r.toRunning(); r.run(3000);
    CHECK(r.t < 100000); CHECK(r.is(State::Running, Alarm::None));
}

int main() {
    const struct { const char* n; std::function<void()> f; } all[] = {
        {"crc vector", crcVector}, {"modbus exception", modbusException},
        {"modbus timeout and retry", modbusTimeout}, {"normal cycle", normalCycle},
        {"noisy line keeps running", noisyLineKeepsRunning},
        {"cable cut stops both sides", cableCutStopsBothSides}, {"e-stop", estop},
        {"guard interlock", guard}, {"held buttons", heldButtons},
        {"over-current debounce", overCurrentDebounce},
        {"jam gives start timeout", jamGivesStartTimeout},
        {"drive fault reset", driveFaultReset}, {"clock wrap", clockWrap}};
    for (auto& c : all) {
        const int before = failures;
        c.f();
        std::printf("[%s] %s\n", failures == before ? "ok" : "FAILED", c.n);
    }
    return failures ? 1 : 0;
}
