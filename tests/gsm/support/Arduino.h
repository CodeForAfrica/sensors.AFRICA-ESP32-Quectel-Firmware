#pragma once

// Minimal host adapter for the GSM services. Time advances only through delay().
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

constexpr int LOW = 0, HIGH = 1, OUTPUT = 1, SERIAL_8N1 = 0;
constexpr int OUTPUT_OPEN_DRAIN = 3;
namespace host {
inline unsigned long now = 0;
struct PinWrite { int pin; int level; unsigned long time; };
inline std::vector<PinWrite> pins;
inline std::vector<std::pair<int, int>> modes;
}
inline unsigned long millis() { return host::now; }
inline void delay(unsigned long ms) { host::now += ms; }
inline void pinMode(int pin, int mode) { host::modes.emplace_back(pin, mode); }
inline void digitalWrite(int pin, int level) { host::pins.push_back({pin, level, millis()}); }

class String {
    std::string value_;
public:
    String() = default;
    String(const char *s) : value_(s ? s : "") {}
    String(std::string s) : value_(std::move(s)) {}
    const char *c_str() const { return value_.c_str(); }
    size_t length() const { return value_.size(); }
    char charAt(size_t n) const { return n < length() ? value_[n] : '\0'; }
    char operator[](size_t n) const { return charAt(n); }
    String &operator+=(char c) { value_ += c; return *this; }
    bool operator==(const char *s) const { return value_ == s; }
    bool startsWith(const char *s) const { return value_.rfind(s, 0) == 0; }
    int indexOf(const char *s, size_t from = 0) const {
        auto n = value_.find(s, from); return n == std::string::npos ? -1 : static_cast<int>(n);
    }
    int indexOf(char c, size_t from = 0) const {
        auto n = value_.find(c, from); return n == std::string::npos ? -1 : static_cast<int>(n);
    }
    String substring(size_t from, size_t to = std::string::npos) const {
        if (from > to) std::swap(from, to);
        if (from >= length()) return "";
        return value_.substr(from, std::min(to, length()) - from);
    }
    void trim() {
        auto space = [](unsigned char c) { return std::isspace(c); };
        value_.erase(value_.begin(), std::find_if_not(value_.begin(), value_.end(), space));
        value_.erase(std::find_if_not(value_.rbegin(), value_.rend(), space).base(), value_.end());
    }
    void replace(const char *from, const char *to) {
        const size_t n = std::strlen(from);
        if (!n) return;
        for (size_t p = 0; (p = value_.find(from, p)) != std::string::npos; p += std::strlen(to))
            value_.replace(p, n, to);
    }
};

class Stream {
public:
    virtual ~Stream() = default;
    virtual int available() { return 0; }
    virtual int read() { return -1; }
    virtual size_t write(const uint8_t *, size_t n) { return n; }
    size_t print(const char *s) { return write(reinterpret_cast<const uint8_t *>(s), std::strlen(s)); }
    size_t print(char *s) { return print(static_cast<const char *>(s)); }
    size_t print(const String &s) { return print(s.c_str()); }
    template<class T> size_t print(T n) { return print(std::to_string(n).c_str()); }
    size_t println() { return print("\r\n"); }
    template<class T> size_t println(const T &v) { return print(v) + println(); }
};

class HardwareSerial : public Stream {
public:
    void begin(uint32_t, int = SERIAL_8N1, int = -1, int = -1) {}
};
