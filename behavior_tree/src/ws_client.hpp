// Minimal, non-blocking WebSocket client (RFC 6455) over POSIX sockets.
// Zero third-party dependencies. Used by BridgePickAt / BridgePlaceAt to talk to arm_web_bridge.py.
#pragma once
#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace spark_bt {

inline std::string ws_base64(const std::string& in) {
    static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    int val = 0, bits = -6;
    for (unsigned char c : in) {
        val = (val << 8) + c;
        bits += 8;
        while (bits >= 0) {
            out.push_back(tbl[(val >> bits) & 0x3F]);
            bits -= 6;
        }
    }
    if (bits > -6) out.push_back(tbl[((val << 8) >> (bits + 8)) & 0x3F]);
    while (out.size() % 4) out.push_back('=');
    return out;
}

class WsClient {
public:
    int fd_ = -1;
    std::string buf_;   // unparsed bytes
    std::string msg_;   // fragmented message accumulator

    WsClient() = default;
    ~WsClient() { close_fd(); }

    void close_fd() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        buf_.clear();
        msg_.clear();
    }

    bool connected() const { return fd_ >= 0; }

    bool connect_ws(const std::string& host, int port, int timeout_ms = 2000) {
        close_fd();
        struct addrinfo hints{}, *res = nullptr;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_family = AF_INET;
        std::string port_s = std::to_string(port);
        if (::getaddrinfo(host.c_str(), port_s.c_str(), &hints, &res) != 0 || !res) {
            return false;
        }
        fd_ = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
        if (fd_ < 0) {
            ::freeaddrinfo(res);
            return false;
        }
        ::fcntl(fd_, F_SETFL, O_NONBLOCK);
        int rc = ::connect(fd_, res->ai_addr, res->ai_addrlen);
        ::freeaddrinfo(res);
        if (rc != 0 && errno != EINPROGRESS) {
            close_fd();
            return false;
        }
        struct pollfd pfd{fd_, POLLOUT, 0};
        if (::poll(&pfd, 1, timeout_ms) <= 0 || !(pfd.revents & POLLOUT)) {
            close_fd();
            return false;
        }
        int err = 0;
        socklen_t len = sizeof(err);
        ::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &err, &len);
        if (err != 0) {
            close_fd();
            return false;
        }

        const std::string key = ws_base64("0123456789abcdef");  // exactly 16 bytes per RFC 6455
        std::string req = "GET / HTTP/1.1\r\nHost: " + host + ":" + port_s +
                          "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: " + key +
                          "\r\nSec-WebSocket-Version: 13\r\n\r\n";
        if (!send_raw_all(req, timeout_ms)) {
            close_fd();
            return false;
        }
        // Read HTTP header until \r\n\r\n
        std::string hdr;
        std::vector<char> tmp(2048);
        uint64_t deadline = now_ms() + timeout_ms;
        while (hdr.find("\r\n\r\n") == std::string::npos) {
            int left = static_cast<int>(deadline > now_ms() ? deadline - now_ms() : 0);
            if (left <= 0) { close_fd(); return false; }
            struct pollfd rp{fd_, POLLIN, 0};
            int pr = ::poll(&rp, 1, left);
            if (pr <= 0 || !(rp.revents & (POLLIN | POLLHUP))) { close_fd(); return false; }
            ssize_t n = ::recv(fd_, tmp.data(), tmp.size(), 0);
            if (n <= 0) { close_fd(); return false; }
            hdr.append(tmp.data(), static_cast<size_t>(n));
        }
        if (hdr.find("101") == std::string::npos) {
            close_fd();
            return false;
        }
        size_t endpos = hdr.find("\r\n\r\n") + 4;
        if (endpos < hdr.size()) {
            buf_.append(hdr.data() + endpos, hdr.size() - endpos);
        }
        return true;
    }

    bool send_text(const std::string& s) {
        if (fd_ < 0) return false;
        std::vector<uint8_t> frame;
        uint64_t n = s.size();
        frame.push_back(0x81);  // FIN + text
        if (n < 126) {
            frame.push_back(0x80 | static_cast<uint8_t>(n));
        } else if (n < 65536) {
            frame.push_back(0x80 | 126);
            frame.push_back(static_cast<uint8_t>((n >> 8) & 0xFF));
            frame.push_back(static_cast<uint8_t>(n & 0xFF));
        } else {
            frame.push_back(0x80 | 127);
            for (int i = 7; i >= 0; --i) frame.push_back(static_cast<uint8_t>((n >> (8 * i)) & 0xFF));
        }
        uint8_t mask[4] = {0x12, 0x34, 0x56, 0x78};
        for (int i = 0; i < 4; ++i) frame.push_back(mask[i]);
        for (size_t i = 0; i < n; ++i) frame.push_back(static_cast<uint8_t>(s[i]) ^ mask[i % 4]);
        return write_all(frame.data(), frame.size(), 1500);
    }

    // Non-blocking pump; returns true and fills out_msg when a full text message is available.
    bool poll_text(std::string& out_msg, int budget_ms = 0) {
        if (fd_ < 0) return false;
        // Try parse existing buffer first
        if (parse_one(out_msg)) return true;
        uint64_t end = now_ms() + budget_ms;
        while (true) {
            int left = 0;
            if (budget_ms > 0) {
                left = static_cast<int>(end > now_ms() ? end - now_ms() : 0);
                if (left <= 0) return false;
            }
            struct pollfd pfd{fd_, POLLIN, 0};
            int pr = ::poll(&pfd, 1, left);
            if (pr <= 0) return false;
            if (pfd.revents & (POLLERR | POLLNVAL)) { close_fd(); return false; }
            if (pfd.revents & POLLHUP) {
                // drain remaining before close
            }
            uint8_t tmp[16384];
            ssize_t n = ::recv(fd_, tmp, sizeof(tmp), 0);
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return false;
            if (n <= 0) { close_fd(); return false; }
            buf_.append(reinterpret_cast<char*>(tmp), static_cast<size_t>(n));
            if (parse_one(out_msg)) return true;
            if (budget_ms == 0) return false;
        }
    }

    static uint64_t now_ms() {
        struct timespec ts;
        ::clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<uint64_t>(ts.tv_sec) * 1000ULL + static_cast<uint64_t>(ts.tv_nsec) / 1000000ULL;
    }

private:
    uint64_t now_monotonic() const { return now_ms(); }

    bool send_raw_all(const std::string& s, int timeout_ms) {
        return write_all(reinterpret_cast<const uint8_t*>(s.data()), s.size(), timeout_ms);
    }

    bool write_all(const uint8_t* data, size_t len, int timeout_ms) {
        size_t off = 0;
        uint64_t end = now_ms() + timeout_ms;
        while (off < len) {
            ssize_t n = ::send(fd_, data + off, len - off, MSG_NOSIGNAL);
            if (n > 0) { off += static_cast<size_t>(n); continue; }
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                int left = static_cast<int>(end > now_ms() ? end - now_ms() : 0);
                if (left <= 0) return false;
                struct pollfd pfd{fd_, POLLOUT, 0};
                if (::poll(&pfd, 1, left) <= 0) return false;
                continue;
            }
            return false;
        }
        return true;
    }

    bool send_pong(const std::vector<uint8_t>& payload) {
        std::vector<uint8_t> f;
        f.push_back(0x8A);
        f.push_back(0x80 | static_cast<uint8_t>(payload.size()));
        uint8_t m[4] = {0x11, 0x22, 0x33, 0x44};
        for (int i = 0; i < 4; ++i) f.push_back(m[i]);
        for (size_t i = 0; i < payload.size(); ++i) f.push_back(payload[i] ^ m[i % 4]);
        return write_all(f.data(), f.size(), 500);
    }

    bool parse_one(std::string& out_msg) {
        while (true) {
            if (buf_.size() < 2) return false;
            const uint8_t* p = reinterpret_cast<const uint8_t*>(buf_.data());
            uint8_t fin = (p[0] & 0x80) ? 1 : 0;
            uint8_t op = p[0] & 0x0F;
            bool masked = (p[1] & 0x80) != 0;
            uint64_t plen = p[1] & 0x7F;
            size_t hdr = 2;
            if (plen == 126) {
                if (buf_.size() < 4) return false;
                plen = (static_cast<uint64_t>(p[2]) << 8) | p[3];
                hdr = 4;
            } else if (plen == 127) {
                if (buf_.size() < 10) return false;
                plen = 0;
                for (int i = 0; i < 8; ++i) plen = (plen << 8) | p[2 + i];
                hdr = 10;
            }
            size_t moff = hdr;
            if (masked) hdr += 4;
            if (plen > 16 * 1024 * 1024) { close_fd(); return false; }
            if (buf_.size() < hdr + plen) return false;

            std::vector<uint8_t> payload(plen);
            for (size_t i = 0; i < plen; ++i) {
                uint8_t b = static_cast<uint8_t>(buf_[hdr + i]);
                payload[i] = masked ? (b ^ static_cast<uint8_t>(buf_[moff + (i % 4)])) : b;
            }
            buf_.erase(0, hdr + plen);

            if (op == 0x8) { close_fd(); return false; }       // close
            if (op == 0x9) { send_pong(payload); continue; }   // ping -> pong
            if (op == 0xA) { continue; }                       // pong
            if (op == 0x1 || op == 0x2) {
                msg_.assign(reinterpret_cast<const char*>(payload.data()), payload.size());
            } else if (op == 0x0) {
                msg_.append(reinterpret_cast<const char*>(payload.data()), payload.size());
            }
            if (fin) {
                out_msg = msg_;
                msg_.clear();
                return true;
            }
        }
    }
};

}  // namespace spark_bt
