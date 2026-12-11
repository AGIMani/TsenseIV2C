#pragma once

#include "a3/A3Export.h"

#include <cstddef>
#include <cstdint>
#include <string>

namespace a3 {

/** Ok 整段写完。Unwritten 一个字节都没写出。Failed 是硬错误，或已经写出一部分但没写完。 */
enum class SendStatus : int { Ok = 1, Unwritten = 0, Failed = -1 };

class A3_API ITransport {
public:
    virtual ~ITransport() = default;
    virtual bool open() = 0;
    virtual void close() = 0;
    virtual bool send(const uint8_t *p, size_t n) = 0;
    /** 默认把 send() 的成败映射成 Ok / Failed。USB 实现会另外返回 Unwritten。 */
    virtual SendStatus sendFrame(const uint8_t *p, size_t n) {
        return send(p, n) ? SendStatus::Ok : SendStatus::Failed;
    }
    /** 唤醒卡在 sendFrame() 里的等待。默认不做任何事。 */
    virtual void cancelIo() {}
    /** timeout_ms=0 为非阻塞。返回读到的字节数；超时或失败返回 0，对端关闭后 isOpen() 为 false。 */
    virtual size_t recv(uint8_t *p, size_t n, int timeout_ms) = 0;
    virtual bool isOpen() const = 0;
    virtual std::string name() const = 0;
};

A3_API bool ensureWinsock();

} // namespace a3
