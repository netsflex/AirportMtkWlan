#pragma once

#include "MtkBtIds.hpp"

namespace MtkBtRecovery {

// A board may explicitly associate one internal USB port with a PCI function.
// USB observations can veto recovery, but cannot select a different target.
struct Observation {
    uint64_t portId = 0;
    uint32_t failures = 0;
    bool ambiguous = false;
    bool occupied = false;
    bool present = false;
    bool otherController = false;
    bool firmwareRecovery = false;
    bool missingStats = false;

    void port(uint64_t id, uint32_t addressFailures, bool hasChild) {
        if (!id || portId) ambiguous = true;
        portId = id;
        failures = addressFailures;
        occupied |= hasChild;
    }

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
    uint64_t portId = 0;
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
        if (usb.ambiguous || !usb.portId) return stop("port-unconfirmed");
        if (step != Step::Inspect && usb.portId != portId) return stop("port-changed");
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
            portId = usb.portId;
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
