#include "ecc/modbus.hpp"

namespace ecc {

uint16_t crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

void appendCrc(Bytes& f) {
    const uint16_t c = crc16(f.data(), f.size());
    f.push_back(c & 0xFF);  // Modbus RTU sends the CRC low byte first
    f.push_back(c >> 8);
}

bool crcOk(const Bytes& f) {
    if (f.size() < 4) return false;
    const uint16_t c = crc16(f.data(), f.size() - 2);
    return f[f.size() - 2] == (c & 0xFF) && f[f.size() - 1] == (c >> 8);
}

namespace {
Bytes makeRequest(uint8_t slave, uint8_t fc, uint16_t a, uint16_t b) {
    Bytes f{slave, fc, uint8_t(a >> 8), uint8_t(a), uint8_t(b >> 8), uint8_t(b)};
    appendCrc(f);
    return f;
}
}  // namespace

bool ModbusMaster::readHolding(uint8_t s, uint16_t addr, uint16_t n, uint32_t now) {
    if (n == 0 || n > 125) return false;
    return begin(makeRequest(s, 0x03, addr, n), 5 + 2 * size_t(n), now);
}

bool ModbusMaster::writeSingle(uint8_t s, uint16_t addr, uint16_t v, uint32_t now) {
    return begin(makeRequest(s, 0x06, addr, v), 8, now);
}

bool ModbusMaster::begin(Bytes req, size_t replyLen, uint32_t now) {
    if (status_ != Status::Idle) return false;
    req_ = std::move(req);
    replyLen_ = replyLen;
    attempt_ = 0;
    exception_ = 0;
    error_ = MbError::None;
    regs_.clear();
    status_ = Status::Busy;
    send(now);
    return true;
}

void ModbusMaster::send(uint32_t now) {
    uint8_t stale;
    while (link_.read(stale)) {}  // drop leftovers of a late or broken reply
    rx_.clear();
    link_.write(req_);
    sentAt_ = now;
}

void ModbusMaster::attemptFailed(MbError e, uint32_t now) {
    error_ = e;
    if (attempt_ < cfg_.retries) {
        ++attempt_;
        ++retryCount_;
        send(now);
    } else {
        status_ = Status::Failed;
    }
}

ModbusMaster::Status ModbusMaster::poll(uint32_t now) {
    if (status_ != Status::Busy) return status_;
    uint8_t b;
    while (link_.read(b)) {
        rx_.push_back(b);
        const size_t want = (rx_.size() >= 2 && (rx_[1] & 0x80)) ? 5 : replyLen_;
        if (rx_.size() >= want) {
            parse(now);
            return status_;
        }
    }
    if (now - sentAt_ >= cfg_.timeoutMs) attemptFailed(MbError::Timeout, now);
    return status_;
}

void ModbusMaster::parse(uint32_t now) {
    if (!crcOk(rx_)) return attemptFailed(MbError::BadCrc, now);
    if (rx_[0] != req_[0]) return attemptFailed(MbError::BadReply, now);
    if (rx_[1] == (req_[1] | 0x80)) {  // the slave understood and refused: no retry
        exception_ = rx_[2];
        error_ = MbError::Exception;
        status_ = Status::Failed;
        return;
    }
    if (rx_[1] != req_[1]) return attemptFailed(MbError::BadReply, now);
    if (rx_[1] == 0x03) {
        if (rx_[2] != replyLen_ - 5) return attemptFailed(MbError::BadReply, now);
        for (size_t i = 3; i + 3 < rx_.size(); i += 2)
            regs_.push_back(uint16_t(rx_[i] << 8 | rx_[i + 1]));
    } else if (rx_ != req_) {  // FC06 must echo the request
        return attemptFailed(MbError::BadReply, now);
    }
    error_ = MbError::None;
    status_ = Status::Done;
}

void ModbusMaster::release() {
    if (status_ != Status::Busy) status_ = Status::Idle;
}

}  // namespace ecc
