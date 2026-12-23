#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ecc {

using Bytes = std::vector<uint8_t>;

/// Byte-level link (UART/RS485 on hardware, an in-memory bus in simulation).
class ITransport {
public:
    virtual ~ITransport() = default;
    virtual void write(const Bytes& data) = 0;
    virtual bool read(uint8_t& out) = 0;  ///< false when nothing is waiting
};

uint16_t crc16(const uint8_t* data, size_t len);
void appendCrc(Bytes& frame);
bool crcOk(const Bytes& frame);

enum class MbError { None, Timeout, BadCrc, BadReply, Exception };

/// Non-blocking Modbus RTU master: one request at a time, call poll() every loop.
class ModbusMaster {
public:
    enum class Status { Idle, Busy, Done, Failed };
    struct Config {
        uint32_t timeoutMs = 100;
        uint8_t retries = 2;  ///< extra attempts after the first one
    };

    explicit ModbusMaster(ITransport& link) : link_(link) {}
    ModbusMaster(ITransport& link, Config cfg) : link_(link), cfg_(cfg) {}

    bool readHolding(uint8_t slave, uint16_t addr, uint16_t count, uint32_t now);
    bool writeSingle(uint8_t slave, uint16_t addr, uint16_t value, uint32_t now);
    Status poll(uint32_t now);
    void release();  ///< Done/Failed -> Idle

    Status status() const { return status_; }
    MbError error() const { return error_; }
    uint8_t exceptionCode() const { return exception_; }
    const std::vector<uint16_t>& registers() const { return regs_; }
    uint32_t retryCount() const { return retryCount_; }

private:
    bool begin(Bytes req, size_t replyLen, uint32_t now);
    void send(uint32_t now);
    void attemptFailed(MbError e, uint32_t now);
    void parse(uint32_t now);

    ITransport& link_;
    Config cfg_{};
    Status status_ = Status::Idle;
    MbError error_ = MbError::None;
    uint8_t exception_ = 0;
    Bytes req_, rx_;
    size_t replyLen_ = 0;
    uint32_t sentAt_ = 0;
    uint8_t attempt_ = 0;
    uint32_t retryCount_ = 0;
    std::vector<uint16_t> regs_;
};

}  // namespace ecc
