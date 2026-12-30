#pragma once
// Text lines or bytes from a file, stdin, a TCP connection or a serial port.

#include "serial_port_common.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace libgnss_apps {

class LineSource {
public:
    LineSource() = default;
    LineSource(const LineSource&) = delete;
    LineSource& operator=(const LineSource&) = delete;
    ~LineSource() { closeFd(); }

    /// "-" (stdin), tcp://host:port, serial://<device>?baud=<n>, or a file.
    bool open(const std::string& source) {
        source_ = source;
#ifndef _WIN32
        if (source == "-") {
            fd_ = STDIN_FILENO;
            live_ = true;
        } else if (isTcp()) {
            fd_ = connectTcp();
            live_ = true;
        } else if (source.rfind("serial://", 0) == 0 || source.rfind("/dev/", 0) == 0) {
            fd_ = ::open(resolveSerialPath(source).c_str(), O_RDONLY | O_NOCTTY);
            struct stat about {};
            live_ = fd_ < 0 || ::fstat(fd_, &about) != 0 || !S_ISREG(about.st_mode);  // /dev/shm has files
            if (fd_ >= 0 && ::isatty(fd_) != 0 && !configureSerialPort(fd_, parseSerialBaud(source))) {
                closeFd();
            }
        } else {
            fd_ = ::open(source.c_str(), O_RDONLY);
        }
        return fd_ >= 0;
#else
        if (source == "-") {
            live_ = true;
            return true;
        }
        file_.open(source, std::ios::binary);
        return static_cast<bool>(file_);
#endif
    }

    bool isTcp() const { return source_.rfind("tcp://", 0) == 0; }
    /// Not a file.
    bool live() const { return live_; }
    const std::string& source() const { return source_; }

    /// tcp:// only: connect again after an end or `stall_timeout_ms` (0: never) of silence.
    void setReconnect(bool enabled, int delay_ms) {
        reconnect_ = enabled && isTcp();
        delay_ms_ = delay_ms;
    }
    void setStallTimeoutMs(int timeout_ms) { stall_timeout_ms_ = timeout_ms; }

    /// From any thread: read() returns false soon.
    void requestAbort() { abort_.store(true); }

    /// The lines that have arrived, without their ends; waits for one. False at the end.
    bool read(std::vector<std::string>* lines) {
        lines->clear();
#ifndef _WIN32
        std::string bytes;
        while (lines->empty()) {
            if (readBytes(&bytes)) {
                split(bytes.data(), bytes.size(), lines);
            } else if (partial_.empty() || abort_.load()) {
                return false;
            } else {
                lines->push_back(std::exchange(partial_, {}));  // the last line may lack its end
            }
        }
        return true;
#else
        std::string line;
        if (abort_.load() || !std::getline(source_ == "-" ? std::cin : file_, line)) {
            return false;
        }
        lines->push_back(line);
        return true;
#endif
    }

    /// What has arrived, as it is; waits for something. False at the end. Not together with read().
    bool readBytes(std::string* bytes) {
        bytes->resize(4096);
#ifndef _WIN32
        while (!abort_.load()) {
            if (fd_ < 0 || !waitForData()) {
                if (abort_.load() || !connectAgain()) {
                    return false;
                }
                continue;
            }
            const ssize_t count = ::read(fd_, bytes->data(), bytes->size());
            if (count < 0 && errno == EINTR) {
                continue;
            }
            if (count > 0) {
                bytes->resize(static_cast<std::size_t>(count));
                return true;
            }
            if (!reconnect_) {
                return false;
            }
            closeFd();
        }
        return false;
#else
        std::istream& in = source_ == "-" ? std::cin : file_;
        in.read(bytes->data(), static_cast<std::streamsize>(bytes->size()));
        bytes->resize(static_cast<std::size_t>(in.gcount()));
        return !abort_.load() && !bytes->empty();
#endif
    }

private:
    void split(const char* data, std::size_t size, std::vector<std::string>* lines) {
        constexpr std::size_t kLongestLine = 4096;
        for (std::size_t i = 0; i < size; ++i) {
            if (data[i] == '\n') {
                lines->push_back(std::exchange(partial_, {}));
            } else if (partial_.size() < kLongestLine) {
                partial_.push_back(data[i]);
            }
        }
    }

    void closeFd() {
#ifndef _WIN32
        if (fd_ > STDIN_FILENO) {
            ::close(fd_);
        }
#endif
        fd_ = -1;
    }

#ifndef _WIN32
    /// False when aborted or silent for too long.
    bool waitForData() {
        const auto begin = std::chrono::steady_clock::now();
        while (!abort_.load()) {
            pollfd p{fd_, POLLIN, 0};
            if (::poll(&p, 1, 50) > 0) {
                return true;
            }
            if (live_ && stall_timeout_ms_ > 0 &&
                std::chrono::steady_clock::now() - begin >= std::chrono::milliseconds(stall_timeout_ms_)) {
                return false;
            }
        }
        return false;
    }

    bool connectAgain() {
        if (!reconnect_) {
            return false;
        }
        closeFd();
        partial_.clear();
        for (int slept = 0; slept < delay_ms_ && !abort_.load(); slept += 50) {
            std::this_thread::sleep_for(std::chrono::milliseconds(std::min(50, delay_ms_ - slept)));
        }
        fd_ = connectTcp();
        return true;
    }

    int connectTcp() const {
        const std::string address = source_.substr(6);
        const std::size_t colon = address.rfind(':');
        if (colon == std::string::npos) {
            return -1;
        }
        addrinfo hints{};
        hints.ai_socktype = SOCK_STREAM;
        addrinfo* found = nullptr;
        if (::getaddrinfo(address.substr(0, colon).c_str(), address.substr(colon + 1).c_str(), &hints, &found) != 0) {
            return -1;
        }
        int fd = -1;
        for (const addrinfo* a = found; a != nullptr && fd < 0; a = a->ai_next) {
            fd = ::socket(a->ai_family, a->ai_socktype, a->ai_protocol);
            if (fd >= 0 && ::connect(fd, a->ai_addr, a->ai_addrlen) != 0) {
                ::close(fd);
                fd = -1;
            }
        }
        ::freeaddrinfo(found);
        return fd;
    }
#else
    std::ifstream file_;
#endif

    std::string source_;
    std::string partial_;
    int fd_ = -1;
    bool live_ = false;
    bool reconnect_ = false;
    int delay_ms_ = 2000;
    int stall_timeout_ms_ = 0;
    std::atomic<bool> abort_{false};
};

}  // namespace libgnss_apps
