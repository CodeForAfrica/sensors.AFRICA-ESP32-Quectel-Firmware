#ifdef GSM_HOST_TEST
#include "QuectelModem.h"
#include <iostream>
#include <stdexcept>

static void check(bool condition, const char *message) {
    if (!condition) throw std::runtime_error(message);
}

class ModemSerial : public HardwareSerial {
    std::string pending_, reply_;
    size_t position_ = 0;
public:
    std::vector<std::string> commands;
    std::function<std::string(const std::string &)> respond;
    unsigned long responseAt = 0;
    size_t write(const uint8_t *data, size_t length) override {
        for (size_t i = 0; i < length; ++i) {
            const char c = static_cast<char>(data[i]);
            if (c == '\r') continue;
            if (c != '\n') { pending_ += c; continue; }
            commands.push_back(pending_);
            reply_ = respond(pending_);
            position_ = 0;
            pending_.clear();
        }
        return length;
    }
    int available() override { return millis() >= responseAt && position_ < reply_.size(); }
    int read() override { return available() ? static_cast<unsigned char>(reply_[position_++]) : -1; }
    size_t count(const std::string &command) const {
        return std::count(commands.begin(), commands.end(), command);
    }
};

static size_t resetPulses() {
    return std::count_if(host::pins.begin(), host::pins.end(), [](const host::PinWrite &p) {
        return p.pin == 42 && p.level == HIGH;
    });
}
static std::string normalReply(const std::string &command) {
    if (command == "AT+QCCID") return "\r\n+QCCID: 12345678901234567890\r\nOK\r\n";
    return "\r\nOK\r\n";
}
struct Fixture {
    ModemSerial serial;
    Stream logger;
    gsm::AtClient at{serial, logger};
    gsm::SerialConfig config;
    Fixture() {
        host::now = 0;
        host::pins.clear();
        host::modes.clear();
        config.resetPin = 42;
        config.powerKeyPin = 16;
        serial.respond = normalReply;
    }
};

int main() {
    try {
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            modem.state().gprsConnected = true;
            modem.failures().mqttStatus = gsm::MqttConnectionStatus::Connected;
            modem.failures().mqttPublishFailures = 3;
            std::strcpy(modem.state().simPin, "1234");
            check(modem.beginSerial(f.serial) && modem.initialize(), "normal startup failed");
            check(std::none_of(host::pins.begin(), host::pins.end(), [](const host::PinWrite &p) {
                return p.pin == 16 || (p.pin == 42 && p.level == HIGH);
            }), "responsive modem must not assert PWRKEY or RESET_N");
            check(f.serial.count("AT+CFUN=1,1") == 1, "normal startup must use CFUN once");
            check(f.serial.commands[2] == "AT", "must probe after CFUN before configuration");
            check(!modem.state().gprsConnected && modem.state().simAvailable, "stale modem state");
            check(modem.failures().mqttStatus == gsm::MqttConnectionStatus::Disconnected, "stale MQTT state");
            check(modem.failures().mqttPublishFailures == 3 && std::string(modem.state().simPin) == "1234", "lost settings/counters");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &cmd) { return cmd == "AT+CFUN=1,1" ? "ERROR\r\n" : normalReply(cmd); };
            check(modem.initialize() && resetPulses() == 1, "CFUN rejection must recover once");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &cmd) { return resetPulses() ? normalReply(cmd) : ""; };
            check(!modem.beginSerial(f.serial), "unresponsive initial modem unexpectedly ready");
            check(modem.initialize() && resetPulses() == 1, "failed initial probe must still allow recovery");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.at.invalidateSession();
            check(!modem.beginSerial(f.serial) && f.serial.commands.empty(), "desynchronized startup sent bytes");
            check(modem.initialize() && resetPulses() == 1, "binary session recovery failed");
            check(f.serial.count("AT+CFUN=1,1") == 0, "CFUN must never enter binary mode");
        }
        {
            Fixture f; f.config.resetPin = -1; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &) { return "ERROR\r\n"; };
            check(!modem.initialize() && !modem.state().connected && host::pins.empty(), "missing reset pin must fail");
            check(modem.state().initError.length() > 0, "missing recovery diagnostic");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &) { return ""; };
            check(!modem.initialize() && resetPulses() == 1, "dead modem must stop after one reset");
            check(!f.at.synchronized() && !modem.state().connected, "dead modem must remain unavailable");
            check(f.serial.count("AT+QCCID") == 0, "dead modem received SIM configuration");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &cmd) { return cmd == "AT+QCCID" ? "ERROR\r\n" : normalReply(cmd); };
            check(!modem.initialize() && resetPulses() == 0, "missing SIM must not hardware reset");
            check(!modem.state().simAvailable && !modem.state().simUsable, "missing SIM left stale state");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &cmd) { return cmd == "ATE0" ? "ERROR\r\n" : normalReply(cmd); };
            check(!modem.initialize() && resetPulses() == 0, "configuration rejection must not hardware reset");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [&](const std::string &cmd) {
                if (cmd == "AT+CFUN=1,1") f.serial.responseAt = millis() + 14000;
                return normalReply(cmd);
            };
            check(modem.initialize() && resetPulses() == 0, "CFUN must allow documented 15 second response");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &cmd) {
                return cmd == "AT+CFUN=1,1" || resetPulses() ? normalReply(cmd) : "";
            };
            check(modem.initialize() && resetPulses() == 1, "CFUN OK without reboot readiness must recover");
        }
        {
            Fixture f; gsm::QuectelModem modem(f.at, f.logger, f.config);
            f.serial.respond = [](const std::string &cmd) {
                const bool powered = std::any_of(host::pins.begin(), host::pins.end(), [](const host::PinWrite &p) {
                    return p.pin == 16 && p.level == HIGH;
                });
                return powered ? normalReply(cmd) : "";
            };
            check(modem.beginSerial(f.serial) && modem.initialize(), "cold power-on failed");
            std::vector<host::PinWrite> power;
            for (const auto &p : host::pins) if (p.pin == 16) power.push_back(p);
            check(power.size() == 4 && power[0].level == LOW && power[1].level == LOW &&
                  power[2].level == HIGH && power[3].level == HIGH &&
                  power[1].time - power[0].time == 1000 &&
                  power[2].time - power[1].time == 500 &&
                  power[3].time - power[2].time == 2500, "incorrect board PWRKEY waveform");
            check(resetPulses() == 0, "cold startup must not hardware reset");
            check(std::all_of(host::modes.begin(), host::modes.end(), [](const auto &p) {
                return p.second == OUTPUT;
            }), "board control GPIOs must use normal OUTPUT mode");
        }
        {
            Fixture f; f.config.resetPulseMs = 1;
            gsm::QuectelModem modem(f.at, f.logger, f.config);
            check(modem.hardwareReset(f.config.resetSequence), "board reset failed");
            auto asserted = std::find_if(host::pins.begin(), host::pins.end(), [](const host::PinWrite &p) {
                return p.pin == 42 && p.level == HIGH;
            });
            check(asserted != host::pins.end() && (asserted + 1) != host::pins.end() &&
                  (asserted + 1)->level == LOW && (asserted + 1)->time - asserted->time == 100,
                  "reset must assert HIGH >=100 ms and return LOW");
            check(millis() - (asserted + 1)->time == f.config.resetWarmupMs,
                  "reset warmup must occur after releasing reset");
        }
        {
            Fixture f; f.config.resetPin = -1; gsm::QuectelModem modem(f.at, f.logger, f.config);
            check(modem.initialize() && host::pins.empty(), "software reset must work without RESET wiring");
            f.at.invalidateSession();
            f.serial.commands.clear();
            check(!modem.initialize() && f.serial.commands.empty(), "unsafe recovery without RESET wiring");
        }
        {
            Fixture f; f.config.resetPulseMs = 500; f.config.resetWarmupMs = 30000;
            gsm::QuectelModem modem(f.at, f.logger, f.config);
            check(modem.hardwareReset(f.config.resetSequence), "wide reset duration failed");
            check(host::pins.size() == 4 && host::pins[2].level == HIGH && host::pins[3].level == LOW,
                  "reset must use LOW-HIGH-LOW at the board GPIO");
            check(host::pins[3].time - host::pins[2].time == 500,
                  "reset pulse must not truncate to uint8_t");
            check(millis() - host::pins[3].time == 30000,
                  "30-second boot wait must be separate from the reset pulse");
        }
        {
            Fixture f; f.config.debugEnabled = true;
            gsm::QuectelModem modem(f.at, f.logger, f.config);
            check(modem.hardwareReset(gsm::ResetSequence::HighLowHigh), "alternate waveform failed");
            check(host::pins.size() == 4 && host::pins[0].level == HIGH &&
                  host::pins[1].level == HIGH && host::pins[2].level == LOW &&
                  host::pins[3].level == HIGH, "alternate reset must end GPIO HIGH");
            check(host::pins[3].time - host::pins[2].time == 120 &&
                  millis() - host::pins[3].time == 30000, "alternate pulse/warmup changed");
            check(f.serial.count("AT+CFUN=1,1") == 0, "hardware reset must not send CFUN");
        }
        std::cout << "15 modem startup/reset regression scenarios passed\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
#endif
