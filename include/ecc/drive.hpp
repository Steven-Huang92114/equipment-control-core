#pragma once
#include "ecc/modbus.hpp"

namespace ecc {

/// Example register map. Real drives differ: adapt this to the drive's manual.
namespace reg {
constexpr uint16_t Command = 0x0000;   // 0 stop, 1 run, 2 fault reset
constexpr uint16_t Setpoint = 0x0001;  // 0.01 Hz
constexpr uint16_t Status = 0x0010;    // bit0 running, bit1 fault
constexpr uint16_t OutFreq = 0x0011;   // 0.01 Hz
constexpr uint16_t Current = 0x0012;   // 0.1 A
constexpr uint16_t FaultCode = 0x0013;
}  // namespace reg

struct DriveStatus {
    bool running = false;
    bool fault = false;
    uint16_t outFreq = 0;
    uint16_t current = 0;
    uint16_t faultCode = 0;
};

/// Keeps a variable-frequency drive in the wanted state over Modbus.
/// Each cycle writes command and setpoint, then reads status, so a drive that
/// rebooted or missed a frame is corrected on the next cycle.
class Drive {
public:
    Drive(ModbusMaster& bus, uint8_t slave, uint32_t lostAfterMs = 800)
        : bus_(bus), slave_(slave), lostAfterMs_(lostAfterMs) {}

    void run(uint16_t setpoint) { setpoint_ = setpoint; run_ = true; }
    void stop() { run_ = false; }
    void resetFault() { resetPending_ = true; }

    void update(uint32_t now);
    bool commsLost(uint32_t now) const { return started_ && now - lastOk_ > lostAfterMs_; }
    const DriveStatus& status() const { return st_; }

private:
    enum class Step { Setpoint, Command, Status };

    ModbusMaster& bus_;
    uint8_t slave_;
    uint32_t lostAfterMs_;
    Step step_ = Step::Setpoint;
    bool started_ = false;
    uint32_t lastOk_ = 0;  // last status read that succeeded
    uint16_t setpoint_ = 0;
    bool run_ = false;
    bool resetPending_ = false;
    DriveStatus st_;
};

}  // namespace ecc
