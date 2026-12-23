// Runs one scripted shift on the simulated drive and prints every state change.
#include <cstdio>
#include "ecc/controller.hpp"
#include "sim_drive.hpp"

using namespace ecc;

int main() {
    SimDrive sim;
    ModbusMaster bus(sim);
    Drive drive(bus, 1);
    Controller ctl(drive, {});
    Inputs in;
    in.estopOk = in.guardClosed = true;

    std::printf("%8s  %-9s %-13s %7s  %s\n", "t(ms)", "state", "alarm", "Hz", "event");
    State last = State::Idle;
    for (uint32_t t = 0; t <= 24000; ++t) {
        const char* ev = "";
        in.start = in.stop = in.reset = false;
        switch (t) {
            case 500: in.start = true; ev = "press START"; break;
            case 4000: sim.corruptRate = 0.2; ev = "20% of replies corrupted"; break;
            case 7000: sim.corruptRate = 0; ev = "line clean again"; break;
            case 8000: sim.cableCut = true; ev = "RS485 cable cut"; break;
            case 12000: sim.cableCut = false; ev = "cable repaired"; break;
            case 13000: in.reset = true; ev = "press RESET"; break;
            case 14000: in.start = true; ev = "press START"; break;
            case 18000: in.guardClosed = false; ev = "guard opened"; break;
            case 19000: in.reset = true; ev = "press RESET (guard still open)"; break;
            case 21000: in.guardClosed = true; ev = "guard closed"; break;
            case 22000: in.reset = true; ev = "press RESET"; break;
        }
        sim.step(t);
        ctl.update(in, t);
        if (*ev || ctl.state() != last)
            std::printf("%8u  %-9s %-13s %7.2f  %s\n", unsigned(t), toString(ctl.state()),
                        toString(ctl.alarm()), sim.freq() / 100, ev);
        last = ctl.state();
    }
    std::printf("Modbus retries: %u\n", unsigned(bus.retryCount()));
}
