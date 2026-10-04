#pragma once
// PinAlertThread: when ALERT_PIN is shorted to GND, broadcast a text message on the primary channel.
//
// Enable by adding to build_flags (platformio.ini / variant):
//   -D ALERT_PIN=27
//   -D ALERT_MESSAGE=\"SOS\"          (optional, default below; avoid spaces inside the macro, or edit the default here)
//
// Optional tuning (all have defaults):
//   -D ALERT_DEBOUNCE_MS=80          pin must stay shorted this long to count
//   -D ALERT_BOOT_HOLDOFF_MS=10000   ignore the pin this long after boot
//   -D ALERT_COOLDOWN_MS=30000       minimum time between two alerts (protects airtime)
//   -D ALERT_ACTIVE_LEVEL=LOW        level that means "pressed"
//   -D ALERT_CHANNEL=0               channel index to send on (0 = primary)

#include "configuration.h"

#ifdef ALERT_PIN

#include "MeshService.h"
#include "concurrency/OSThread.h"
#include "mesh/Router.h"
#include <string.h>

#ifndef ALERT_MESSAGE
#define ALERT_MESSAGE "ALERT"
#endif
#ifndef ALERT_DEBOUNCE_MS
#define ALERT_DEBOUNCE_MS 80
#endif
#ifndef ALERT_BOOT_HOLDOFF_MS
#define ALERT_BOOT_HOLDOFF_MS 10000
#endif
#ifndef ALERT_COOLDOWN_MS
#define ALERT_COOLDOWN_MS 30000
#endif
#ifndef ALERT_ACTIVE_LEVEL
#define ALERT_ACTIVE_LEVEL LOW
#endif
#ifndef ALERT_CHANNEL
#define ALERT_CHANNEL 0
#endif

class PinAlertThread : public concurrency::OSThread
{
  public:
    PinAlertThread() : OSThread("PinAlert")
    {
        // Internal pull-up. GPIO 34/35/36/39 on ESP32 have none: use an external 10k to 3.3V there.
        pinMode(ALERT_PIN, INPUT_PULLUP);
        lastChangeMs = millis();
        LOG_INFO("PinAlert: watching GPIO %d", (int)ALERT_PIN);
    }

  protected:
    int32_t runOnce() override
    {
        const uint32_t now = millis();

        // Boot holdoff: a floating or just-powered pin must not trigger anything.
        if (now < ALERT_BOOT_HOLDOFF_MS)
            return POLL_MS;

        const bool active = (digitalRead(ALERT_PIN) == ALERT_ACTIVE_LEVEL);

        // Debounce: the raw level must be unchanged for ALERT_DEBOUNCE_MS before we accept it.
        if (active != rawActive) {
            rawActive = active;
            lastChangeMs = now;
            return POLL_MS;
        }
        if ((now - lastChangeMs) < ALERT_DEBOUNCE_MS)
            return POLL_MS;

        if (!active) {
            // Pin is idle and stable: (re)arm. A pin that is already shorted at boot never fires,
            // it has to be seen idle first.
            armed = true;
            return POLL_MS;
        }

        // Pin is shorted and stable.
        if (armed) {
            armed = false; // one alert per press; must release before the next one
            if (!sentOnce || (now - lastSentMs) >= ALERT_COOLDOWN_MS) {
                if (sendAlert()) {
                    sentOnce = true;
                    lastSentMs = now;
                }
            } else {
                LOG_INFO("PinAlert: press ignored, cooldown active");
            }
        }
        return POLL_MS;
    }

  private:
    static constexpr int32_t POLL_MS = 20;

    bool rawActive = false;
    bool armed = false;
    bool sentOnce = false;
    uint32_t lastChangeMs = 0;
    uint32_t lastSentMs = 0;

    bool sendAlert()
    {
        if (!router || !service) {
            LOG_WARN("PinAlert: router/service not ready");
            return false;
        }

        meshtastic_MeshPacket *p = router->allocForSending(); // defaults: broadcast from this node, unique id
        if (!p) {
            LOG_WARN("PinAlert: packet alloc failed");
            return false;
        }

        p->to = NODENUM_BROADCAST;
        p->channel = ALERT_CHANNEL; // 0 = primary channel
        p->want_ack = false;
        p->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;

        const char *msg = ALERT_MESSAGE;
        size_t len = strnlen(msg, meshtastic_Constants_DATA_PAYLOAD_LEN);
        p->decoded.payload.size = len;
        memcpy(p->decoded.payload.bytes, msg, len);

        service->sendToMesh(p, RX_SRC_LOCAL, true); // true: also forward to the connected phone, like a normal sent text
        LOG_INFO("PinAlert: sent '%s' on channel %d", msg, (int)ALERT_CHANNEL);
        return true;
    }
};

#endif // ALERT_PIN
