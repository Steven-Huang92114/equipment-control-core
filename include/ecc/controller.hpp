#pragma once
#include "ecc/drive.hpp"

namespace ecc {

enum class State { Idle, Starting, Running, Stopping, Fault };
enum class Alarm { None, EStop, GuardOpen, CommsLost, DriveFault, OverCurrent, StartTimeout, StopTimeout };

const char* toString(State s);
const char* toString(Alarm a);

struct Inputs {
    bool start = false;  // push buttons, acted on at the rising edge
    bool stop = false;
    bool reset = false;
    bool estopOk = false;  // fail-safe: a broken wire reads as "not OK"
    bool guardClosed = false;
};

struct Outputs {
    bool contactor = false;  // supply to the drive
    bool alarmLamp = false;
};

struct ControllerConfig {
    uint16_t setpoint = 5000;  // 0.01 Hz
    uint16_t atSpeedBand = 50;
    uint16_t currentLimit = 80;  // 0.1 A
    uint32_t overCurrentMs = 500;
    uint32_t startTimeoutMs = 8000;
    uint32_t stopTimeoutMs = 8000;
    uint32_t resetWindowMs = 1500;
};

/// Start/stop sequence, interlocks and latched first-out alarm for one motor.
class Controller {
public:
    Controller(Drive& drive, ControllerConfig cfg) : drive_(drive), cfg_(cfg) {}

    Outputs update(const Inputs& in, uint32_t now);
    State state() const { return state_; }
    Alarm alarm() const { return alarm_; }  ///< first cause; kept until reset

private:
    Alarm activeAlarm(const Inputs& in, uint32_t now);
    void enter(State s, uint32_t now);
    void trip(Alarm a, uint32_t now);

    Drive& drive_;
    ControllerConfig cfg_;
    State state_ = State::Idle;
    Alarm alarm_ = Alarm::None;
    uint32_t enteredAt_ = 0;
    bool over_ = false;
    uint32_t overSince_ = 0;
    bool resetting_ = false;
    uint32_t resetAt_ = 0;
    Inputs prev_{true, true, true, false, false};  // a button held at boot is not an edge
};

}  // namespace ecc
