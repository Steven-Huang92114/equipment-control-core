#include "ecc/controller.hpp"

namespace ecc {

const char* toString(State s) {
    switch (s) {
        case State::Idle: return "IDLE";
        case State::Starting: return "STARTING";
        case State::Running: return "RUNNING";
        case State::Stopping: return "STOPPING";
        case State::Fault: return "FAULT";
    }
    return "?";
}

const char* toString(Alarm a) {
    switch (a) {
        case Alarm::None: return "-";
        case Alarm::EStop: return "E_STOP";
        case Alarm::GuardOpen: return "GUARD_OPEN";
        case Alarm::CommsLost: return "COMMS_LOST";
        case Alarm::DriveFault: return "DRIVE_FAULT";
        case Alarm::OverCurrent: return "OVER_CURRENT";
        case Alarm::StartTimeout: return "START_TIMEOUT";
        case Alarm::StopTimeout: return "STOP_TIMEOUT";
    }
    return "?";
}

void Controller::enter(State s, uint32_t now) {
    state_ = s;
    enteredAt_ = now;
}

void Controller::trip(Alarm a, uint32_t now) {
    alarm_ = a;
    resetting_ = false;
    drive_.stop();
    enter(State::Fault, now);
}

Alarm Controller::activeAlarm(const Inputs& in, uint32_t now) {
    if (!in.estopOk) return Alarm::EStop;
    // An open guard only matters while the machine may be moving.
    if (!in.guardClosed && state_ != State::Idle) return Alarm::GuardOpen;
    if (drive_.commsLost(now)) return Alarm::CommsLost;
    if (drive_.status().fault) return Alarm::DriveFault;

    // Starting current is normal, so the limit applies at speed only.
    const bool high = state_ == State::Running && drive_.status().current > cfg_.currentLimit;
    if (high && !over_) overSince_ = now;
    over_ = high;
    if (over_ && now - overSince_ >= cfg_.overCurrentMs) return Alarm::OverCurrent;
    return Alarm::None;
}

Outputs Controller::update(const Inputs& in, uint32_t now) {
    drive_.update(now);

    const bool startEdge = in.start && !prev_.start;
    const bool stopEdge = in.stop && !prev_.stop;
    const bool resetEdge = in.reset && !prev_.reset;
    prev_ = in;

    const Alarm active = activeAlarm(in, now);
    const uint32_t elapsed = now - enteredAt_;
    const DriveStatus& d = drive_.status();

    if (state_ != State::Fault && active != Alarm::None) {
        trip(active, now);
    } else {
        switch (state_) {
            case State::Idle:
                if (startEdge && !in.stop && in.guardClosed && cfg_.setpoint > 0) {
                    drive_.run(cfg_.setpoint);
                    enter(State::Starting, now);
                }
                break;
            case State::Starting:
                if (stopEdge) {
                    drive_.stop();
                    enter(State::Stopping, now);
                } else if (d.running && d.outFreq + cfg_.atSpeedBand >= cfg_.setpoint) {
                    enter(State::Running, now);
                } else if (elapsed >= cfg_.startTimeoutMs) {
                    trip(Alarm::StartTimeout, now);
                }
                break;
            case State::Running:
                if (stopEdge) {
                    drive_.stop();
                    enter(State::Stopping, now);
                }
                break;
            case State::Stopping:
                if (!d.running && d.outFreq == 0) enter(State::Idle, now);
                else if (elapsed >= cfg_.stopTimeoutMs) trip(Alarm::StopTimeout, now);
                break;
            case State::Fault:
                if (resetEdge) {
                    resetting_ = true;
                    resetAt_ = now;
                    if (d.fault) drive_.resetFault();
                }
                // Leave only when every cause is gone and the motor stands still.
                // Always to Idle: the machine never restarts by itself.
                if (resetting_ && active == Alarm::None && !d.running && d.outFreq == 0) {
                    alarm_ = Alarm::None;
                    resetting_ = false;
                    enter(State::Idle, now);
                } else if (resetting_ && now - resetAt_ >= cfg_.resetWindowMs) {
                    resetting_ = false;  // refused; the operator has to press again
                }
                break;
        }
    }

    Outputs out;
    out.alarmLamp = state_ == State::Fault;
    // Only the E-stop drops the supply. Other trips keep the drive powered so it
    // can ramp down and still report its status.
    out.contactor = in.estopOk;
    return out;
}

}  // namespace ecc
