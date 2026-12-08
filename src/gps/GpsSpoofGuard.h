#pragma once
#include <math.h>
#include <stdint.h>

// GPS spoofing quarantine for receivers without a spoof flag (u-blox 6).
// Tune the constants for your deployment.
class GpsSpoofGuard
{
  public:
    enum Verdict { ACCEPT, HOLD, TRIP };

    // Allowed area: set HOME_RADIUS_M > 0 to reject every fix farther than that from home (degrees * 1e7).
    // Strongest option for a stationary node, and works from the first fix after boot.
    static constexpr int32_t HOME_LAT = 0, HOME_LON = 0;
    static constexpr double HOME_RADIUS_M = 0; // 0 = disabled; e.g. 5000

    // Excluded circle (degrees * 1e7): any fix inside it is treated as spoofed, including the very first one after boot.
    // Default: 100 km around Lima. Set DENY_RADIUS_M = 0 to disable.
    static constexpr int32_t DENY_LAT = -120464000, DENY_LON = -770428000;
    static constexpr double DENY_RADIUS_M = 100000;

    static constexpr double MAX_SPEED_MPS = 60.0;  // limit for movement and for reported speed; raise for aircraft
    static constexpr double SLACK_M = 2000.0;
    static constexpr uint32_t MAX_TRAVEL_S = 3600; // movement allowance stops growing after this
    static constexpr uint8_t MIN_SATS = 5;
    static constexpr uint32_t MAX_PDOP_X100 = 300;
    static constexpr uint32_t CLEAN_FIXES = 30;
    static constexpr uint64_t BACKOFF_MIN_MS = 5 * 60 * 1000, BACKOFF_MAX_MS = 20 * 60 * 1000;
    static constexpr uint64_t TIME_TRUST_MS = 10 * 1000;

    Verdict check(int32_t lat, int32_t lon, uint64_t nowMs, uint32_t sats, uint32_t pdopX100, double speedKmph)
    {
        if (quarantined(nowMs))
            return HOLD;
        if (outsideHome(lat, lon) || denied(lat, lon) || jumped(lat, lon, nowMs) || speedKmph > MAX_SPEED_MPS * 3.6) {
            until = nowMs + backoff;
            backoff = backoff * 2 > BACKOFF_MAX_MS ? BACKOFF_MAX_MS : backoff * 2;
            clean = 0;
            trusted = false;
            return TRIP;
        }
        if (sats < MIN_SATS || pdopX100 > MAX_PDOP_X100) { // weak fix: not trusted, not an alarm
            clean = 0;
            return HOLD;
        }
        if (clean < CLEAN_FIXES && ++clean < CLEAN_FIXES)
            return HOLD;
        refLat = lat;
        refLon = lon;
        refMs = nowMs;
        haveRef = trusted = true;
        backoff = BACKOFF_MIN_MS;
        return ACCEPT;
    }
    bool quarantined(uint64_t nowMs) const { return nowMs < until; }
    uint64_t remainingMs(uint64_t nowMs) const { return quarantined(nowMs) ? until - nowMs : 0; }
    bool timeTrusted(uint64_t nowMs) const { return trusted && nowMs - refMs <= TIME_TRUST_MS; }

  private:
    static double distM(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2)
    {
        const double rad = 3.14159265358979323846 / 180.0 / 1e7;
        double dLon = (double)lon2 - lon1;
        if (dLon > 1.8e9)
            dLon -= 3.6e9;
        if (dLon < -1.8e9)
            dLon += 3.6e9;
        const double x = dLon * rad * cos(((double)lat1 + lat2) / 2 * rad);
        const double y = ((double)lat2 - lat1) * rad;
        return sqrt(x * x + y * y) * 6371000.0;
    }
    static bool outsideHome(int32_t lat, int32_t lon)
    {
        return HOME_RADIUS_M > 0 && distM(HOME_LAT, HOME_LON, lat, lon) > HOME_RADIUS_M;
    }
    static bool denied(int32_t lat, int32_t lon) { return DENY_RADIUS_M > 0 && distM(DENY_LAT, DENY_LON, lat, lon) <= DENY_RADIUS_M; }
    bool jumped(int32_t lat, int32_t lon, uint64_t nowMs) const
    {
        if (!haveRef)
            return false;
        double secs = (nowMs - refMs) / 1000.0;
        if (secs > MAX_TRAVEL_S)
            secs = MAX_TRAVEL_S;
        return distM(refLat, refLon, lat, lon) > SLACK_M + MAX_SPEED_MPS * secs;
    }
    int32_t refLat = 0, refLon = 0;
    uint64_t refMs = 0, until = 0, backoff = BACKOFF_MIN_MS;
    uint32_t clean = 0;
    bool haveRef = false, trusted = false;
};
