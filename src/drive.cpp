#include "ecc/drive.hpp"

namespace ecc {

void Drive::update(uint32_t now) {
    if (!started_) {
        started_ = true;
        lastOk_ = now;
    }
    const auto s = bus_.poll(now);
    if (s == ModbusMaster::Status::Busy) return;

    if (s == ModbusMaster::Status::Done && step_ == Step::Status) {
        const auto& r = bus_.registers();
        st_.running = r[0] & 1;
        st_.fault = r[0] & 2;
        st_.outFreq = r[1];
        st_.current = r[2];
        st_.faultCode = r[3];
        lastOk_ = now;
    }
    if (s != ModbusMaster::Status::Idle) {
        bus_.release();
        step_ = step_ == Step::Setpoint  ? Step::Command
                : step_ == Step::Command ? Step::Status
                                         : Step::Setpoint;
    }

    switch (step_) {
        case Step::Setpoint:
            bus_.writeSingle(slave_, reg::Setpoint, setpoint_, now);
            break;
        case Step::Command: {
            const uint16_t cmd = resetPending_ ? 2 : (run_ ? 1 : 0);
            resetPending_ = false;
            bus_.writeSingle(slave_, reg::Command, cmd, now);
            break;
        }
        case Step::Status:
            bus_.readHolding(slave_, reg::Status, 4, now);
            break;
    }
}

}  // namespace ecc
