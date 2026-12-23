#pragma once
#include <deque>
#include <random>
#include "ecc/drive.hpp"

/// Simulated drive + RS485 line: answers Modbus frames, ramps, and can misbehave.
class SimDrive : public ecc::ITransport {
public:
    explicit SimDrive(uint8_t slave = 1, unsigned seed = 1) : slave_(slave), rng_(seed) {}

    // fault injection
    bool cableCut = false;
    double corruptRate = 0.0;  // chance that a reply has one flipped bit
    bool jammed = false;       // shaft cannot accelerate
    uint16_t extraCurrent = 0;
    bool powered = true;

    void trip(uint16_t code) { fault_ = code; run_ = false; }
    double freq() const { return freq_; }

    void write(const ecc::Bytes& f) override {
        if (cableCut || !powered || !ecc::crcOk(f) || f[0] != slave_) return;
        lastFrame_ = now_;
        const uint16_t a = f[2] << 8 | f[3], v = f[4] << 8 | f[5];
        ecc::Bytes r;
        if (f[1] == 0x06 && a <= ecc::reg::Setpoint) {
            if (a == ecc::reg::Setpoint) setpoint_ = v;
            else if (v == 2) fault_ = 0;
            else run_ = v == 1 && !fault_;
            r.assign(f.begin(), f.end() - 2);
        } else if (f[1] == 0x03 && a >= ecc::reg::Status && a + v <= ecc::reg::FaultCode + 1) {
            r = {slave_, 0x03, uint8_t(v * 2)};
            for (uint16_t i = 0; i < v; ++i) {
                const uint16_t x = value(a + i);
                r.push_back(x >> 8);
                r.push_back(x & 0xFF);
            }
        } else {
            r = {slave_, uint8_t(f[1] | 0x80), 0x02};
        }
        ecc::appendCrc(r);
        if (std::uniform_real_distribution<>(0, 1)(rng_) < corruptRate)
            r[rng_() % r.size()] ^= uint8_t(1u << (rng_() % 8));
        for (uint8_t b : r) rx_.push_back({now_ + 5, b});  // 5 ms turnaround
    }

    bool read(uint8_t& out) override {
        if (rx_.empty() || rx_.front().at > now_) return false;
        out = rx_.front().b;
        rx_.pop_front();
        return true;
    }

    void step(uint32_t now) {
        const double dt = (now - now_) / 1000.0;
        now_ = now;
        if (!powered) { run_ = false; rx_.clear(); }
        // Drive-side watchdog: with no valid frame for 1 s the drive stops itself.
        if (now_ - lastFrame_ > 1000) run_ = false;
        const double target = run_ ? setpoint_ : 0;
        const double ramp = 2500 * dt;  // 25 Hz/s
        if (freq_ < target && !jammed) freq_ = std::min(target, freq_ + ramp);
        if (freq_ > target) freq_ = std::max(target, freq_ - ramp);
    }

private:
    struct Timed { uint32_t at; uint8_t b; };
    uint16_t value(uint16_t a) const {
        switch (a) {
            case ecc::reg::Status: return (run_ || freq_ > 0 ? 1 : 0) | (fault_ ? 2 : 0);
            case ecc::reg::OutFreq: return uint16_t(freq_);
            case ecc::reg::Current: return freq_ > 0 ? uint16_t(40 + extraCurrent) : 0;
            default: return fault_;
        }
    }
    uint8_t slave_;
    std::mt19937 rng_;
    std::deque<Timed> rx_;
    uint32_t now_ = 0, lastFrame_ = 0;
    bool run_ = false;
    uint16_t setpoint_ = 0, fault_ = 0;
    double freq_ = 0;
};
