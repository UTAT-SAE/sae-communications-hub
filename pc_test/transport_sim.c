/*
 * transport_sim.c  (TEST ONLY)
 *
 * Implements transport.h with a fake PX4 and a fake clock, so the mission
 * manager can be tested on a laptop in under a second:
 *   - answers the mission upload like PX4 (MISSION_REQUEST_INT / MISSION_ACK)
 *   - answers commands with COMMAND_ACK
 *   - "flies" the uploaded mission: climbs on TAKEOFF, flies to and descends
 *     on LAND, then auto-disarms 2 s after touchdown (like COM_DISARM_LAND)
 *   - streams HEARTBEAT, GPS_RAW_INT, GLOBAL_POSITION_INT and ATTITUDE
 *
 * It's a rough model, not a replacement for PX4 SITL.
 */
#include "transport.h"
#include "sim.h"

#include <common/mavlink.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SIM_SYSID   1
#define SIM_COMPID  1
#define EARTH_R     6371000.0
#define ORIGIN_LAT  43.6629     /* somewhere near UofT */
#define ORIGIN_LON  -79.3957

static uint32_t now_ms;

/* bytes from the fake PX4 to the STM code */
static uint8_t q[32768];
static int qh, qt;

typedef struct {
    uint16_t cmd;
    double   n, e;   /* metres from origin */
    float    alt;
} sim_item_t;

static struct {
    int        scenario;
    int        armed;
    double     n, e, alt;
    float      yaw, roll;
    int        crashed;
    int        running;
    int        current;
    sim_item_t items[16];
    int        count;
    int        up_next;
    int        dropped_count;
    uint32_t   disarm_at;
    uint32_t   last_hb, last_fast;
    sim_result_t res;
} s;

/* ---- lat/lon <-> metres -------------------------------------------------- */
static int32_t to_lat(double n) { return (int32_t)lround((ORIGIN_LAT + n / EARTH_R * 180.0 / M_PI) * 1e7); }
static int32_t to_lon(double e) { return (int32_t)lround((ORIGIN_LON + e / (EARTH_R * cos(ORIGIN_LAT * M_PI / 180.0)) * 180.0 / M_PI) * 1e7); }
static double  from_lat(int32_t lat) { return (lat * 1e-7 - ORIGIN_LAT) * M_PI / 180.0 * EARTH_R; }
static double  from_lon(int32_t lon) { return (lon * 1e-7 - ORIGIN_LON) * M_PI / 180.0 * EARTH_R * cos(ORIGIN_LAT * M_PI / 180.0); }

/* ---- sending from the fake PX4 ------------------------------------------- */
static void sim_out(mavlink_message_t *m)
{
    uint8_t b[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(b, m);
    for (uint16_t i = 0; i < len; i++) {
        int next = (qh + 1) % (int)sizeof(q);
        if (next == qt) return;   /* full */
        q[qh] = b[i];
        qh = next;
    }
}

static void sim_send_request(uint16_t seq)
{
    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack(SIM_SYSID, SIM_COMPID, &m, 1, 191,
                                         seq, MAV_MISSION_TYPE_MISSION);
    sim_out(&m);
}

static void sim_reached(int seq)
{
    mavlink_message_t m;
    mavlink_msg_mission_item_reached_pack(SIM_SYSID, SIM_COMPID, &m, (uint16_t)seq);
    sim_out(&m);
}

/* touch down: record where, stop the mission, auto-disarm 2 s later */
static void sim_touchdown(int reached)
{
    s.alt = 0;
    s.running = 0;
    if (s.res.landings < 4) {
        s.res.land_n[s.res.landings] = s.n;
        s.res.land_e[s.res.landings] = s.e;
    }
    s.res.landings++;
    if (reached) {
        sim_reached(s.current);
        s.current++;
    }
    s.disarm_at = now_ms + 2000;   /* COM_DISARM_LAND */
}

static void sim_ack(uint16_t cmd, uint8_t result)
{
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(SIM_SYSID, SIM_COMPID, &m, cmd, result, 0, 0, 1, 191);
    sim_out(&m);
}

/* ---- the fake PX4 reacting to the STM ------------------------------------ */
static void sim_handle(const mavlink_message_t *m)
{
    switch (m->msgid) {

    case MAVLINK_MSG_ID_MISSION_COUNT: {
        mavlink_mission_count_t c;
        mavlink_msg_mission_count_decode(m, &c);
        if (s.scenario == SCEN_NORMAL && !s.dropped_count) {
            s.dropped_count = 1;          /* pretend the first one got lost */
            return;
        }
        s.count = c.count > 16 ? 16 : c.count;
        s.up_next = 0;
        sim_send_request(0);
        break;
    }

    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t it;
        mavlink_msg_mission_item_int_decode(m, &it);
        if (it.seq != s.up_next) return;
        s.items[it.seq].cmd = it.command;
        s.items[it.seq].n   = from_lat(it.x);
        s.items[it.seq].e   = from_lon(it.y);
        s.items[it.seq].alt = it.z;
        s.up_next++;
        if (s.up_next < s.count) {
            sim_send_request((uint16_t)s.up_next);
        } else {
            mavlink_message_t a;
            mavlink_msg_mission_ack_pack(SIM_SYSID, SIM_COMPID, &a, 1, 191,
                                         MAV_MISSION_ACCEPTED,
                                         MAV_MISSION_TYPE_MISSION, 0);
            sim_out(&a);
            s.res.uploads_ok++;
            s.current = 0;
        }
        break;
    }

    case MAVLINK_MSG_ID_MISSION_SET_CURRENT: {
        mavlink_mission_set_current_t sc;
        mavlink_msg_mission_set_current_decode(m, &sc);
        if (sc.seq < s.count) s.current = sc.seq;   /* confirmed via MISSION_CURRENT */
        break;
    }

    case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t c;
        mavlink_msg_command_long_decode(m, &c);
        uint8_t result = MAV_RESULT_ACCEPTED;
        switch (c.command) {
        case MAV_CMD_COMPONENT_ARM_DISARM:
            if (c.param1 == 1.0f) {
                if (!s.armed) {
                    s.res.arm_count++;
                    if (s.res.arm_count == 1) s.res.first_arm_ms = now_ms;
                }
                s.armed = 1;
                s.disarm_at = 0;
            } else {
                s.armed = 0;
            }
            break;
        case MAV_CMD_DO_SET_MISSION_CURRENT:
            s.current = (int)c.param1;
            break;
        case MAV_CMD_MISSION_START:
            if (!s.armed) {
                result = MAV_RESULT_DENIED;
            } else {
                s.running = 1;
                s.current = (int)c.param1;
            }
            break;
        default:
            result = MAV_RESULT_UNSUPPORTED;
            break;
        }
        sim_ack(c.command, result);
        break;
    }

    default:
        break;
    }
}

/* ---- public sim functions ------------------------------------------------ */
void sim_reset(int scenario, float yaw_deg)
{
    memset(&s, 0, sizeof(s));
    s.scenario = scenario;
    s.yaw = yaw_deg * (float)M_PI / 180.0f;
    now_ms = 0;
    qh = qt = 0;
}

const sim_result_t *sim_result(void) { return &s.res; }

void sim_step(uint32_t dt_ms)
{
    double dt = dt_ms / 1000.0;
    now_ms += dt_ms;

    if (s.disarm_at && now_ms >= s.disarm_at) {
        s.armed = 0;
        s.disarm_at = 0;
    }

    /* "fly" the mission */
    if (s.running && s.armed && s.current < s.count) {
        sim_item_t *it = &s.items[s.current];

        if (s.scenario == SCEN_CRASH_FLIGHT_1 && s.current == 1 && !s.crashed) {
            s.crashed = 1;               /* falls straight down */
            s.roll = 1.6f;
            sim_touchdown(0);
        } else if (it->cmd == MAV_CMD_NAV_TAKEOFF) {
            s.alt += 2.0 * dt;           /* climb at 2 m/s */
            if (s.alt >= it->alt) {
                s.alt = it->alt;
                sim_reached(s.current);
                s.current++;
            }
        } else if (it->cmd == MAV_CMD_NAV_LAND) {
            double dn = it->n - s.n, de = it->e - s.e;
            double dist = sqrt(dn * dn + de * de);
            double flown = sqrt(s.n * s.n + s.e * s.e);
            if (s.scenario == SCEN_LAND_SHORT && s.current == 1 && flown >= 3.0) {
                s.alt -= 1.0 * dt;       /* failsafe-style land, right here */
                if (s.alt <= 0) sim_touchdown(0);
            } else if (dist > 0.05) {    /* fly there at 3 m/s */
                double step = fmin(3.0 * dt, dist);
                s.n += dn / dist * step;
                s.e += de / dist * step;
            } else {                     /* then descend at 1 m/s */
                s.alt -= 1.0 * dt;
                if (s.alt <= 0) sim_touchdown(1);
            }
        } else {
            s.current++;
        }
    }

    /* telemetry */
    mavlink_message_t m;
    if (now_ms - s.last_hb >= 1000) {
        s.last_hb = now_ms;
        uint8_t mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                       (s.armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
        mavlink_msg_heartbeat_pack(SIM_SYSID, SIM_COMPID, &m, MAV_TYPE_QUADROTOR,
                                   MAV_AUTOPILOT_PX4, mode, 0,
                                   s.armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
        sim_out(&m);
    }
    if (now_ms - s.last_fast >= 100) {
        s.last_fast = now_ms;
        uint8_t fix = (s.scenario == SCEN_NO_GPS) ? GPS_FIX_TYPE_NO_FIX : GPS_FIX_TYPE_3D_FIX;
        mavlink_msg_gps_raw_int_pack(SIM_SYSID, SIM_COMPID, &m, (uint64_t)now_ms * 1000u,
                                     fix, to_lat(s.n), to_lon(s.e), 100000, 80, 120,
                                     0, UINT16_MAX, 12, 0, 0, 0, 0, 0, 0);
        sim_out(&m);
        mavlink_msg_global_position_int_pack(SIM_SYSID, SIM_COMPID, &m, now_ms,
                                             to_lat(s.n), to_lon(s.e), 100000,
                                             (int32_t)(s.alt * 1000.0), 0, 0, 0, UINT16_MAX);
        sim_out(&m);
        mavlink_msg_attitude_pack(SIM_SYSID, SIM_COMPID, &m, now_ms,
                                  s.roll, 0.0f, s.yaw, 0, 0, 0);
        sim_out(&m);
        if (s.count > 0) {
            mavlink_msg_mission_current_pack(SIM_SYSID, SIM_COMPID, &m,
                                             (uint16_t)s.current, (uint16_t)s.count,
                                             0, 0, 0, 0, 0);
            sim_out(&m);
        }
    }
}

/* ---- transport.h --------------------------------------------------------- */
int transport_init(void) { return 0; }

int transport_send(const uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        mavlink_message_t m;
        mavlink_status_t st;
        if (mavlink_parse_char(MAVLINK_COMM_1, buf[i], &m, &st)) {
            sim_handle(&m);
        }
    }
    return len;
}

int transport_read(uint8_t *buf, int max)
{
    int n = 0;
    while (qt != qh && n < max) {
        buf[n++] = q[qt];
        qt = (qt + 1) % (int)sizeof(q);
    }
    return n;
}

uint32_t transport_millis(void) { return now_ms; }

void transport_log(const char *fmt, ...)
{
    va_list args;
    printf("  [%6.1f s] ", now_ms / 1000.0);
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
    printf("\n");
}
