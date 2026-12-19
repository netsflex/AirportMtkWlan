#pragma once

#include "MtkBtIds.hpp"

namespace MtkBtRecovery {

// USB bus numbers can change across boots. The board supplies the PCI
// controller's complete ACPI path and the number of a directly attached port.
struct Target {
    char controller[256] = {};
    uint32_t port = 0;

    bool configure(const char *path, size_t length, uint32_t number) {
        static constexpr char prefix[] = "IOACPIPlane:/";
        if (!path || !length || length > sizeof(controller) || !number || number > 255)
            return false;
        if (!path[length - 1]) --length;
        if (length < sizeof(prefix) || length >= sizeof(controller)) return false;
        for (size_t i = 0; i < length; ++i) {
            if (path[i] < 0x21 || path[i] > 0x7e ||
                (i < sizeof(prefix) - 1 && path[i] != prefix[i]))
                return false;
        }
        for (size_t i = 0; i < length; ++i) controller[i] = path[i];
        controller[length] = 0;
        port = number;
        return true;
    }
};

// These identifiers are valid only for the current attachment.
struct Attachment {
    uint64_t hostId = 0;
    uint64_t portId = 0;
    uint32_t location = 0;

    bool valid() const {
        return hostId && portId && location && location != UINT32_MAX;
    }
    bool operator==(const Attachment &other) const {
        return hostId == other.hostId && portId == other.portId && location == other.location;
    }
};

struct Observation {
    Attachment port;
    uint32_t failures = 0;
    bool ambiguous = false;
    bool occupied = false;
    bool present = false;
    bool otherController = false;
    bool firmwareRecovery = false;
    bool missingStats = false;

    void device(bool atPort, bool known) {
        occupied |= atPort;
        present |= atPort && known;
        otherController |= !atPort && known;
    }
};

struct Recovery {
    enum class Step { Idle, Inspect, Confirm, Verify };
    enum class Action { Stop, Recheck, Pulse };

    Step step = Step::Idle;
    Attachment port;
    uint32_t failures = 0;
    const char *status = "disabled";

    void start() {
        step = Step::Inspect;
        status = "waiting";
    }

    Action stop(const char *reason) {
        step = Step::Idle;
        status = reason;
        return Action::Stop;
    }

    Action observe(const Observation &usb) {
        if (step == Step::Idle) return Action::Stop;
        if (usb.ambiguous || !usb.port.valid()) return stop("port-unconfirmed");
        if (step != Step::Inspect && !(usb.port == port)) return stop("port-changed");
        if (usb.present) return stop(step == Step::Verify ? "usb-reappeared" : "usb-present");
        if (usb.firmwareRecovery) return stop("firmware-recovery");
        if (usb.occupied) return stop("port-occupied");
        if (usb.otherController) return stop("other-bt-present");
        if (step == Step::Verify) return stop("usb-still-absent");
        if (usb.missingStats) return stop("no-port-statistics");
        if (!usb.failures) return stop("no-address-failure");

        // Require two consistent observations. A changing counter can mean
        // the USB stack is still enumerating the device.
        if (step == Step::Inspect) {
            port = usb.port;
            failures = usb.failures;
            step = Step::Confirm;
            status = "confirming";
            return Action::Recheck;
        }
        if (usb.failures != failures) return stop("enumeration-active");
        step = Step::Verify;
        status = "waiting-for-usb";
        return Action::Pulse;
    }
};

} // namespace MtkBtRecovery
