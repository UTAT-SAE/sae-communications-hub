/*
 * mission_manager.c
 *
 * The STM32 is the mission manager. After it's plugged in, nobody touches
 * anything:
 *
 *   1. Wait START_DELAY_MS so people can back away from the drone
 *      (countdown in QGC: 30, 25, 20, 15, 10, 5, 4, 3, 2, 1)
 *   2. Wait for PX4: heartbeat, 3D GPS fix, position and heading
 *   3. Build the mission from where the drone is sitting and which way its
 *      nose points, and upload it (MISSION_COUNT -> MISSION_ITEM_INT)
 *   4. Flight 1: arm + start   -> takeoff, fly LEG_DISTANCE_M forward, land
 *   5. Check flight 1 really happened (see below), then the payload state:
 *      the drone is landed and payload_step() can send its MAVLink messages
 *   6. Flight 2: arm + start from item 2 -> takeoff, fly back, land at start
 *   7. Done. Never arms again.
 *
 * Before EACH arm there's a 5 s "ARMING IN 5..4..3..2..1" warning in QGC,
 * so nobody is near the props when they start.
 *
 * Why two arms: PX4 disarms by itself a couple of seconds after landing
 * (COM_DISARM_LAND), which ends the mission. So for flight 2 the STM re-arms
 * and restarts the mission from item 2, the same way mission_resume.c does.
 *
 * Arming rules (from Grant):
 *   - ARM is only sent in two states: ST_ARM_1 (start of the mission, after
 *     the delay) and ST_ARM_2 (after the first landing).
 *   - Each arming state can only be entered once, and only from the state
 *     right before it. If that's ever broken, we abort instead of arming.
 *   - ST_ARM_2 is only reached if flight 1 is confirmed:
 *       the drone was seen in the air, PX4 reported reaching the first LAND
 *       item, it's disarmed, and it's within LANDING_TOLERANCE_M of the
 *       forward point.
 *   - ST_DONE and ST_ABORT are one-way: once there, the STM never arms again
 *     until it's power-cycled.
 *   - If we abort right after arming (e.g. PX4 rejects MISSION_START), the
 *     drone is still on the ground and armed, so we send DISARM. We never
 *     disarm in the air.
 *   - Every command waits for a COMMAND_ACK (timeout + retries). If one is
 *     rejected, we stop instead of carrying on.
 *
 * Mission that gets uploaded (positions are worked out at upload time):
 *   seq 0  NAV_TAKEOFF  at the start point
 *   seq 1  NAV_LAND     LEG_DISTANCE_M in front of the start point
 *   seq 2  NAV_TAKEOFF  at that forward point
 *   seq 3  NAV_LAND     back at the start point
 */
#include "mission_manager.h"
#include "transport.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <common/mavlink.h>   /* MAVLink C library (c_library_v2) */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ======================================================================== */
/* ---- Settings: change these -------------------------------------------- */
/* ======================================================================== */

#define START_DELAY_MS      30000u  /* wait after plug-in before doing anything */
#define ARM_COUNTDOWN_MS    5000u   /* "ARMING IN 5..1" warning before each arm */
#define LEG_DISTANCE_M      10.0    /* how far forward flight 1 goes (m)        */
#define TAKEOFF_ALT_M       1.0f    /* takeoff height (m); 1 m for testing     */

/* 1 = keep the nose pointing "forward" the whole time, so flight 2 really
 *     flies backwards and the drone ends up facing the same way it started.
 * 0 = let PX4 choose (it usually turns to face where it's going). */
#define HOLD_HEADING        1

/* Payload state (between the two flights). payload_step() runs here. */
#define PAYLOAD_WAIT_MS     10000u  /* minimum time on the ground before flight 2 */

/* Checks */
#define LANDING_TOLERANCE_M 4.0     /* flight 1 must land this close to the
                                       forward point (GPS error ~1-3 m)       */
#define LINK_TIMEOUT_MS     3000u   /* no PX4 heartbeat this long = lost link  */
#define AIRBORNE_ALT_M      (TAKEOFF_ALT_M * 0.5f)  /* "we're flying" height  */
#define TAKEOFF_TIMEOUT_MS  15000u  /* must be airborne this soon after start  */
#define FLIGHT_TIMEOUT_MS   120000u /* each flight must end (disarm) by then   */

/* MAVLink IDs (same as mission_resume.c) */
#define MY_SYSID            1     /* same system as the Cube (set by the FC)  */
#define MY_COMPID           191   /* companion computer component ID         */
#define TARGET_SYSID        1     /* the Cube / PX4                          */
#define TARGET_COMPID       1     /* the autopilot component                 */

#define HEARTBEAT_PERIOD_MS 1000u
#define ACK_TIMEOUT_MS      3000u /* wait this long for a COMMAND_ACK        */
#define MAX_RETRIES         3     /* resend a command this many times        */
#define UPLOAD_TIMEOUT_MS   1500u /* no mission request this long = resend   */
#define UPLOAD_MAX_RETRIES  5

#define EARTH_RADIUS_M      6371000.0

/* ======================================================================== */
/* ---- State ------------------------------------------------------------- */
/* ======================================================================== */

typedef enum {
    ST_WAIT_DELAY,      /* start delay (people backing away)         */
    ST_WAIT_READY,      /* waiting for PX4 + GPS fix + position      */
    ST_UPLOAD,          /* uploading the mission                     */
    ST_COUNTDOWN_1,     /* "ARMING IN 5..1" before flight 1          */
    ST_ARM_1,           /* arming for flight 1                       */
    ST_START_1,         /* MISSION_START from item 0                 */
    ST_FLIGHT_1,        /* flying forward; wait for land + disarm    */
    ST_PAYLOAD,         /* landed: payload_step() sends its messages */
    ST_SET_CURRENT_2,   /* MISSION_SET_CURRENT = 2, wait for confirm */
    ST_COUNTDOWN_2,     /* "ARMING IN 5..1" before flight 2          */
    ST_ARM_2,           /* arming for flight 2                       */
    ST_START_2,         /* MISSION_START from item 2                 */
    ST_FLIGHT_2,        /* flying back; wait for land + disarm       */
    ST_DONE,            /* finished. Never arms again.               */
    ST_ABORT            /* something went wrong. Never arms again.   */
} state_t;

static state_t  state;
static uint32_t state_start_ms;
static uint32_t boot_ms;
static uint32_t last_heartbeat_ms;
static uint32_t last_wait_log_ms;
static int      last_countdown;  /* last number announced (-1 = none)       */
static int      has_armed;      /* have we sent ARM yet?                    */
static int      arms_sent;      /* how many times we've started an ARM      */
static int      flight1_ok;     /* flight 1 confirmed (see top of file)     */
static int      flight1_advanced; /* PX4 got past the first LAND in flight 1 */
static uint32_t set_current_sent_ms;
static int      airborne;       /* seen the drone in the air this flight?   */
static int      disarm_on_abort; /* we armed it and it's still on the ground */

/* What PX4 is telling us */
static struct {
    int      connected;
    uint32_t last_hb_ms;
    int      armed;
    uint8_t  system_status;     /* MAV_STATE                                */
    uint8_t  gps_fix;           /* GPS_FIX_TYPE (3 = 3D fix)                */
    int      have_pos;
    int32_t  lat, lon;          /* degE7                                    */
    float    rel_alt_m;         /* height above home                        */
    int      have_att;
    float    roll, pitch, yaw;  /* rad; yaw is clockwise from north         */
    int      seq_reached;       /* highest MISSION_ITEM_REACHED (-1 = none) */
    int      seq_current;       /* latest MISSION_CURRENT seq (-1 = none)   */
} px4;

/* Command + ACK bookkeeping */
static int      cmd_pending;
static uint16_t pending_cmd;
static float    pending_p[7];
static int      ack_result;     /* -1 = no ACK yet, else MAV_RESULT         */
static uint32_t cmd_sent_ms;
static int      retries;

/* Mission upload bookkeeping */
typedef enum { UP_IDLE, UP_ACTIVE, UP_OK, UP_FAILED } upload_t;
static upload_t up;
static uint32_t up_last_ms;
static int      up_retries;

/* The mission itself */
typedef struct {
    uint16_t command;           /* MAV_CMD_NAV_TAKEOFF / MAV_CMD_NAV_LAND   */
    int32_t  lat, lon;          /* degE7                                    */
    float    alt;               /* m above home                             */
} item_t;

#define MISSION_LEN         4
#define FLIGHT2_FIRST_ITEM  2
static item_t mission[MISSION_LEN];
static float  heading_deg;      /* nose direction at upload, 0..360        */

/* ======================================================================== */
/* ---- Helpers ------------------------------------------------------------ */
/* ======================================================================== */

/* Logging: prints to the USB serial monitor AND shows up in QGroundControl
 * (STATUSTEXT, max 50 characters). No %f: STM32 printf has no floats. */
static void say_sev(uint8_t severity, const char *fmt, ...);
#define say(...) say_sev(MAV_SEVERITY_INFO, __VA_ARGS__)

static void set_state(state_t s)
{
    state = s;
    state_start_ms = transport_millis();
    airborne = 0;
    last_countdown = -1;
}

static void abort_mission(const char *reason)
{
    /* Aborting between our ARM and takeoff = armed on the ground: disarm it */
    disarm_on_abort = (state == ST_ARM_1 || state == ST_START_1 ||
                       state == ST_ARM_2 || state == ST_START_2);
    cmd_pending = 0;
    say_sev(MAV_SEVERITY_WARNING, "ABORT: %s. Will not arm again.", reason);
    set_state(ST_ABORT);
}

static void send_message(const mavlink_message_t *msg)
{
    static uint8_t buf[MAVLINK_MAX_PACKET_LEN];   /* static saves stack */
    uint16_t len = mavlink_msg_to_send_buffer(buf, msg);
    transport_send(buf, len);
}

static void say_sev(uint8_t severity, const char *fmt, ...)
{
    char text[100];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);

    transport_log("%s", text);                 /* USB serial monitor */

    char qgc[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = {0};
    size_t n = strlen(text);                   /* QGC gets the first 50 chars */
    if (n > sizeof(qgc)) n = sizeof(qgc);
    memcpy(qgc, text, n);
    mavlink_message_t msg;
    mavlink_msg_statustext_pack(MY_SYSID, MY_COMPID, &msg, severity, qgc, 0, 0);
    send_message(&msg);
}

/* Jump to a mission item (same as mission_resume.c). No ACK for this one:
 * PX4 confirms by reporting the new item in MISSION_CURRENT. */
static void send_set_current(uint16_t seq)
{
    mavlink_message_t msg;
    mavlink_msg_mission_set_current_pack(MY_SYSID, MY_COMPID, &msg,
                                         TARGET_SYSID, TARGET_COMPID, seq);
    send_message(&msg);
    set_current_sent_ms = transport_millis();
}

/* "I'm a device and I'm alive" */
static void send_heartbeat(void)
{
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(MY_SYSID, MY_COMPID, &msg,
                               MAV_TYPE_ONBOARD_CONTROLLER,
                               MAV_AUTOPILOT_INVALID,
                               0, 0, MAV_STATE_ACTIVE);
    send_message(&msg);
}

/* ---- Commands (COMMAND_LONG + wait for COMMAND_ACK) --------------------- */

static void send_command(uint16_t cmd, const float p[7])
{
    mavlink_message_t msg;
    mavlink_msg_command_long_pack(MY_SYSID, MY_COMPID, &msg,
                                  TARGET_SYSID, TARGET_COMPID,
                                  cmd, 0,                 /* confirmation */
                                  p[0], p[1], p[2], p[3], p[4], p[5], p[6]);
    send_message(&msg);
    cmd_sent_ms = transport_millis();
}

/*
 * Send a command and wait for its ACK, without blocking.
 * Returns  1 = accepted, -1 = failed, 0 = still waiting (call again).
 */
static int command_step(const char *name, uint16_t cmd, const float p[7])
{
    if (!cmd_pending) {
        for (int i = 0; i < 7; i++) {
            pending_p[i] = p[i];
        }
        pending_cmd = cmd;
        ack_result  = -1;
        retries     = 0;
        cmd_pending = 1;
        send_command(cmd, pending_p);
        return 0;
    }

    if (ack_result >= 0) {
        if (ack_result == MAV_RESULT_IN_PROGRESS) {   /* PX4 still working */
            ack_result = -1;
            return 0;
        }
        cmd_pending = 0;
        if (ack_result == MAV_RESULT_ACCEPTED) {
            say("%s: accepted", name);
            return 1;
        }
        say("%s: rejected (result %d)", name, ack_result);
        return -1;
    }

    if (transport_millis() - cmd_sent_ms > ACK_TIMEOUT_MS) {
        if (++retries > MAX_RETRIES) {
            cmd_pending = 0;
            say("%s: no reply", name);
            return -1;
        }
        say("%s: no reply, retrying", name);
        send_command(pending_cmd, pending_p);
    }
    return 0;
}

/* ---- Working out the "forward" point ------------------------------------ */

/* Move a lat/lon (degE7) by north_m / east_m metres. Fine for short hops. */
static void offset_position(int32_t lat, int32_t lon,
                            double north_m, double east_m,
                            int32_t *out_lat, int32_t *out_lon)
{
    double lat_rad  = (lat * 1e-7) * M_PI / 180.0;
    double dlat_deg = (north_m / EARTH_RADIUS_M) * 180.0 / M_PI;
    double dlon_deg = (east_m / (EARTH_RADIUS_M * cos(lat_rad))) * 180.0 / M_PI;

    *out_lat = lat + (int32_t)lround(dlat_deg * 1e7);
    *out_lon = lon + (int32_t)lround(dlon_deg * 1e7);
}

/* Build the 4-item mission from where the drone is right now */
static void build_mission(void)
{
    int32_t home_lat = px4.lat;
    int32_t home_lon = px4.lon;

    /* "forward" = the way the nose points (yaw from ATTITUDE) */
    double north = LEG_DISTANCE_M * cos(px4.yaw);
    double east  = LEG_DISTANCE_M * sin(px4.yaw);

    int32_t fwd_lat, fwd_lon;
    offset_position(home_lat, home_lon, north, east, &fwd_lat, &fwd_lon);

    heading_deg = px4.yaw * 180.0f / (float)M_PI;
    if (heading_deg < 0.0f) {
        heading_deg += 360.0f;
    }

    mission[0] = (item_t){ MAV_CMD_NAV_TAKEOFF, home_lat, home_lon, TAKEOFF_ALT_M };
    mission[1] = (item_t){ MAV_CMD_NAV_LAND,    fwd_lat,  fwd_lon,  0.0f };
    mission[2] = (item_t){ MAV_CMD_NAV_TAKEOFF, fwd_lat,  fwd_lon,  TAKEOFF_ALT_M };
    mission[3] = (item_t){ MAV_CMD_NAV_LAND,    home_lat, home_lon, 0.0f };

    say("Mission built: heading %d deg", (int)lroundf(heading_deg));
    say("Home %ld,%ld fwd %ld,%ld", (long)home_lat, (long)home_lon,
        (long)fwd_lat, (long)fwd_lon);
}

/* ---- Mission upload ----------------------------------------------------- */
/*
 *   STM -> MISSION_COUNT(4)
 *   PX4 -> MISSION_REQUEST_INT(seq)   STM -> MISSION_ITEM_INT(seq)   (x4)
 *   PX4 -> MISSION_ACK(ACCEPTED)
 *
 * We answer whatever seq PX4 asks for, so its own re-requests just work.
 */

static void send_mission_count(void)
{
    mavlink_message_t msg;
    mavlink_msg_mission_count_pack(MY_SYSID, MY_COMPID, &msg,
                                   TARGET_SYSID, TARGET_COMPID,
                                   MISSION_LEN, MAV_MISSION_TYPE_MISSION,
                                   0);                    /* opaque_id */
    send_message(&msg);
    up_last_ms = transport_millis();
}

static void send_mission_item(uint16_t seq)
{
    const item_t *it = &mission[seq];
    float yaw = HOLD_HEADING ? heading_deg : NAN;

    /* NAV_TAKEOFF: p1 = pitch (planes only), p4 = yaw
     * NAV_LAND:    p1 = abort alt, p2 = precision land (0 = off), p4 = yaw
     * In MISSION_ITEM_INT, x/y are lat/lon in degE7 and z is metres.
     * MAV_FRAME_GLOBAL_RELATIVE_ALT = altitude above home. */
    mavlink_message_t msg;
    mavlink_msg_mission_item_int_pack(MY_SYSID, MY_COMPID, &msg,
                                      TARGET_SYSID, TARGET_COMPID,
                                      seq,
                                      MAV_FRAME_GLOBAL_RELATIVE_ALT,
                                      it->command,
                                      seq == 0,            /* current      */
                                      1,                   /* autocontinue */
                                      0.0f, 0.0f, 0.0f, yaw,
                                      it->lat, it->lon, it->alt,
                                      MAV_MISSION_TYPE_MISSION);
    send_message(&msg);
    up_last_ms = transport_millis();
}

/* Returns 1 = PX4 accepted the mission, -1 = failed, 0 = still uploading */
static int upload_step(void)
{
    switch (up) {
    case UP_IDLE:
        say("Uploading mission (%d items)", MISSION_LEN);
        up = UP_ACTIVE;
        up_retries = 0;
        send_mission_count();
        return 0;

    case UP_ACTIVE:
        if (transport_millis() - up_last_ms > UPLOAD_TIMEOUT_MS) {
            if (++up_retries > UPLOAD_MAX_RETRIES) {
                up = UP_FAILED;
                say("Upload: PX4 stopped answering");
                return -1;
            }
            say("Upload: no request from PX4, starting again");
            send_mission_count();
        }
        return 0;

    case UP_OK:
        return 1;

    case UP_FAILED:
    default:
        return -1;
    }
}

/* ---- Countdowns ---------------------------------------------------------- */
/*
 * Announces whole seconds left as WARNING messages in QGC:
 *   every 5 s (30, 25, ... 10), then every second for the last 5 (5..1).
 * Returns 1 when the time is up.
 */
static int countdown_step(uint32_t elapsed, uint32_t total_ms, const char *what)
{
    if (elapsed >= total_ms) {
        return 1;
    }
    int secs = (int)((total_ms - elapsed + 999u) / 1000u);   /* round up */
    if (secs != last_countdown && (secs % 5 == 0 || secs <= 5)) {
        say_sev(MAV_SEVERITY_WARNING, "%s %d", what, secs);
    }
    last_countdown = secs;
    return 0;
}

/* ---- Flight monitoring -------------------------------------------------- */
/* Returns 1 = landed and disarmed, 0 = still going, -1 = problem (aborted) */
static int flight_step(uint32_t elapsed)
{
    if (!airborne && px4.armed && px4.rel_alt_m > AIRBORNE_ALT_M) {
        airborne = 1;
        say("Airborne");
    }

    if (!airborne) {
        if (!px4.armed && elapsed > 3000u) {
            abort_mission("disarmed before taking off");
            return -1;
        }
        if (elapsed > TAKEOFF_TIMEOUT_MS) {
            abort_mission("did not take off in time");
            return -1;
        }
        return 0;
    }

    if (!px4.armed) {
        say("Landed and disarmed");
        return 1;
    }
    if (elapsed > FLIGHT_TIMEOUT_MS) {
        abort_mission("flight took too long");
        return -1;
    }
    return 0;
}

/* ---- Did flight 1 really happen? ---------------------------------------- */
/* Called once, right after flight 1 lands and disarms. All must be true. */
static int flight1_confirmed(void)
{
    /* 1. PX4 got through the first LAND item (seq 1) during flight 1:
     *    MISSION_ITEM_REACHED >= 1 or MISSION_CURRENT >= 2 (latched) */
    int advanced = flight1_advanced;

    /* 2. The drone is sitting at the forward point */
    double lat_rad = (px4.lat * 1e-7) * M_PI / 180.0;
    double dn = (px4.lat - mission[1].lat) * 1e-7 * M_PI / 180.0 * EARTH_RADIUS_M;
    double de = (px4.lon - mission[1].lon) * 1e-7 * M_PI / 180.0 * EARTH_RADIUS_M
                * cos(lat_rad);
    double dist = sqrt(dn * dn + de * de);

    say("F1 check: air=%d adv=%d disarmed=%d dist=%dcm",
        airborne, advanced, !px4.armed, (int)lround(dist * 100.0));

    return airborne && advanced && !px4.armed && dist <= LANDING_TOLERANCE_M;
}

/* ---- Payload state ------------------------------------------------------ */
/*
 * Runs over and over while the drone is landed between the two flights.
 * PUT THE PAYLOAD MAVLINK MESSAGES HERE (Grant). Use send_message(), or
 * command_step() if you want to wait for a COMMAND_ACK.
 * Return 1 when the payload is done, 0 to keep going.
 * Flight 2 starts once this returns 1 AND PAYLOAD_WAIT_MS has passed.
 */
static int payload_step(uint32_t elapsed)
{
    (void)elapsed;
    return 1;   /* TODO (Grant): payload messages */
}

/* ======================================================================== */
/* ---- Receiving ---------------------------------------------------------- */
/* ======================================================================== */

static int from_px4(const mavlink_message_t *msg)
{
    return msg->sysid == TARGET_SYSID && msg->compid == TARGET_COMPID;
}

static void handle_message(const mavlink_message_t *msg)
{
    if (!from_px4(msg)) {
        return;   /* ignore other devices (GCS, cameras, ...) */
    }

    switch (msg->msgid) {

    case MAVLINK_MSG_ID_HEARTBEAT: {
        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(msg, &hb);
        px4.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        px4.system_status = hb.system_status;
        px4.last_hb_ms = transport_millis();
        if (!px4.connected) {
            px4.connected = 1;
            say("Connected to PX4");
        }
        break;
    }

    case MAVLINK_MSG_ID_COMMAND_ACK: {
        mavlink_command_ack_t ack;
        mavlink_msg_command_ack_decode(msg, &ack);
        if (cmd_pending && ack.command == pending_cmd) {
            ack_result = ack.result;
        }
        break;
    }

    case MAVLINK_MSG_ID_GPS_RAW_INT: {
        mavlink_gps_raw_int_t gps;
        mavlink_msg_gps_raw_int_decode(msg, &gps);
        px4.gps_fix = gps.fix_type;
        break;
    }

    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
        mavlink_global_position_int_t pos;
        mavlink_msg_global_position_int_decode(msg, &pos);
        px4.lat = pos.lat;
        px4.lon = pos.lon;
        px4.rel_alt_m = pos.relative_alt / 1000.0f;   /* mm -> m */
        px4.have_pos = 1;
        break;
    }

    case MAVLINK_MSG_ID_ATTITUDE: {
        mavlink_attitude_t att;
        mavlink_msg_attitude_decode(msg, &att);
        px4.roll  = att.roll;
        px4.pitch = att.pitch;
        px4.yaw   = att.yaw;
        px4.have_att = 1;
        break;
    }

    case MAVLINK_MSG_ID_MISSION_ITEM_REACHED: {
        mavlink_mission_item_reached_t reached;
        mavlink_msg_mission_item_reached_decode(msg, &reached);
        if ((int)reached.seq > px4.seq_reached) {
            px4.seq_reached = reached.seq;
            say("PX4 reached mission item %d", reached.seq);
        }
        if (state == ST_FLIGHT_1 && reached.seq >= 1) {
            flight1_advanced = 1;
        }
        break;
    }

    case MAVLINK_MSG_ID_MISSION_CURRENT: {
        mavlink_mission_current_t cur;
        mavlink_msg_mission_current_decode(msg, &cur);
        px4.seq_current = cur.seq;
        if (state == ST_FLIGHT_1 && cur.seq >= FLIGHT2_FIRST_ITEM) {
            flight1_advanced = 1;
        }
        break;
    }

    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
        mavlink_mission_request_int_t req;
        mavlink_msg_mission_request_int_decode(msg, &req);
        if (up == UP_ACTIVE && req.mission_type == MAV_MISSION_TYPE_MISSION &&
            req.seq < MISSION_LEN) {
            send_mission_item(req.seq);
        }
        break;
    }

    case MAVLINK_MSG_ID_MISSION_REQUEST: {   /* older form; answer the same way */
        mavlink_mission_request_t req;
        mavlink_msg_mission_request_decode(msg, &req);
        if (up == UP_ACTIVE && req.mission_type == MAV_MISSION_TYPE_MISSION &&
            req.seq < MISSION_LEN) {
            send_mission_item(req.seq);
        }
        break;
    }

    case MAVLINK_MSG_ID_MISSION_ACK: {
        mavlink_mission_ack_t ack;
        mavlink_msg_mission_ack_decode(msg, &ack);
        if (up == UP_ACTIVE && ack.mission_type == MAV_MISSION_TYPE_MISSION) {
            if (ack.type == MAV_MISSION_ACCEPTED) {
                up = UP_OK;
                say("Upload: accepted");
            } else {
                up = UP_FAILED;
                say("Upload: rejected (MAV_MISSION_RESULT %d)", ack.type);
            }
        }
        break;
    }

    default:
        break;
    }
}

/* ======================================================================== */
/* ---- Public functions --------------------------------------------------- */
/* ======================================================================== */

void mission_manager_init(void)
{
    px4.connected = 0;
    px4.last_hb_ms = 0;
    px4.armed = 0;
    px4.system_status = 0;
    px4.gps_fix = 0;
    px4.have_pos = 0;
    px4.have_att = 0;
    px4.roll = px4.pitch = px4.yaw = 0.0f;
    px4.rel_alt_m = 0.0f;
    px4.seq_reached = -1;
    px4.seq_current = -1;

    cmd_pending = 0;
    ack_result  = -1;
    up          = UP_IDLE;
    has_armed   = 0;
    arms_sent   = 0;
    flight1_ok  = 0;
    flight1_advanced = 0;
    last_heartbeat_ms = 0;
    last_wait_log_ms  = 0;
    last_countdown    = -1;
    disarm_on_abort   = 0;

    boot_ms = transport_millis();
    set_state(ST_WAIT_DELAY);
    say("Mission manager started");
}

int mission_manager_status(void)
{
    if (state == ST_DONE)  return 1;
    if (state == ST_ABORT) return -1;
    return 0;
}

void mission_manager_update(void)
{
    /* 1. Feed every received byte into the MAVLink parser */
    static uint8_t buf[256];
    int n;
    while ((n = transport_read(buf, sizeof(buf))) > 0) {
        for (int i = 0; i < n; i++) {
            mavlink_message_t msg;
            mavlink_status_t status;
            if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                handle_message(&msg);
            }
        }
    }

    /* 2. Heartbeat once a second */
    uint32_t now = transport_millis();
    if (now - last_heartbeat_ms >= HEARTBEAT_PERIOD_MS) {
        send_heartbeat();
        last_heartbeat_ms = now;
    }

    /* Before we've armed, losing PX4 just means "wait for it again" */
    if (!has_armed && px4.connected && now - px4.last_hb_ms > LINK_TIMEOUT_MS) {
        px4.connected = 0;
        say("Lost PX4 heartbeat, waiting...");
    }

    /* 3. Mission logic */
    uint32_t elapsed = now - state_start_ms;
    int r;

    switch (state) {

    case ST_WAIT_DELAY:
        if (countdown_step(now - boot_ms, START_DELAY_MS, "Mission starts in (s):")) {
            say("Start delay over");
            set_state(ST_WAIT_READY);
        }
        break;

    case ST_WAIT_READY:
        if (px4.connected && px4.gps_fix >= GPS_FIX_TYPE_3D_FIX &&
            px4.have_pos && !(px4.lat == 0 && px4.lon == 0) &&  /* 0,0 = no real position */
            px4.have_att && !px4.armed) {
            build_mission();
            set_state(ST_UPLOAD);
        } else if (now - last_wait_log_ms >= 5000u) {
            say("Wait: link=%d fix=%d pos=%d att=%d armed=%d",
                px4.connected, px4.gps_fix,
                px4.have_pos && !(px4.lat == 0 && px4.lon == 0),
                px4.have_att, px4.armed);
            last_wait_log_ms = now;
        }
        break;

    case ST_UPLOAD:
        r = upload_step();
        if (r == 1)      set_state(ST_COUNTDOWN_1);
        else if (r < 0)  abort_mission("mission upload failed");
        break;

    case ST_COUNTDOWN_1:
        if (countdown_step(elapsed, ARM_COUNTDOWN_MS, "STAND CLEAR - ARMING IN")) {
            say_sev(MAV_SEVERITY_WARNING, "ARMING NOW (flight 1)");
            set_state(ST_ARM_1);
        }
        break;

    case ST_ARM_1: {
        const float p[7] = { 1, 0, 0, 0, 0, 0, 0 };   /* p1 = 1: arm */
        if (!cmd_pending) {                 /* about to send a new ARM */
            if (arms_sent != 0) {           /* only ever the first arm */
                abort_mission("arming 1 not allowed here");
                break;
            }
            arms_sent = 1;
        }
        has_armed = 1;
        r = command_step("Arm (flight 1)", MAV_CMD_COMPONENT_ARM_DISARM, p);
        if (r == 1)      set_state(ST_START_1);
        else if (r < 0)  abort_mission("arming rejected");
        break;
    }

    case ST_START_1: {
        const float p[7] = { 0, 0, 0, 0, 0, 0, 0 };   /* from item 0 */
        r = command_step("Start mission (flight 1)", MAV_CMD_MISSION_START, p);
        if (r == 1)      set_state(ST_FLIGHT_1);
        else if (r < 0)  abort_mission("mission start rejected");
        break;
    }

    case ST_FLIGHT_1:
        if (flight_step(elapsed) == 1) {
            if (flight1_confirmed()) {
                flight1_ok = 1;
                say("Flight 1 confirmed");
                set_state(ST_PAYLOAD);
            } else {
                abort_mission("flight 1 not confirmed");
            }
        }
        break;

    case ST_PAYLOAD:
        if (payload_step(elapsed) == 1 && elapsed >= PAYLOAD_WAIT_MS) {
            px4.seq_current = -1;            /* force a fresh confirmation */
            send_set_current(FLIGHT2_FIRST_ITEM);
            set_state(ST_SET_CURRENT_2);
        }
        break;

    case ST_SET_CURRENT_2:
        if (px4.seq_current == FLIGHT2_FIRST_ITEM) {
            say("Set current item: now at item %d", FLIGHT2_FIRST_ITEM);
            set_state(ST_COUNTDOWN_2);
        } else if (elapsed > 5000u) {
            abort_mission("set current item timed out");
        } else if (now - set_current_sent_ms >= 500u) {
            send_set_current(FLIGHT2_FIRST_ITEM);  /* resend until confirmed */
        }
        break;

    case ST_COUNTDOWN_2:
        if (countdown_step(elapsed, ARM_COUNTDOWN_MS, "STAND CLEAR - ARMING IN")) {
            say_sev(MAV_SEVERITY_WARNING, "ARMING NOW (flight 2)");
            set_state(ST_ARM_2);
        }
        break;

    case ST_ARM_2: {
        const float p[7] = { 1, 0, 0, 0, 0, 0, 0 };
        if (!cmd_pending) {                 /* about to send a new ARM */
            if (arms_sent != 1 || !flight1_ok) {
                abort_mission("arming 2 not allowed here");
                break;
            }
            arms_sent = 2;
        }
        r = command_step("Arm (flight 2)", MAV_CMD_COMPONENT_ARM_DISARM, p);
        if (r == 1)      set_state(ST_START_2);
        else if (r < 0)  abort_mission("arming rejected");
        break;
    }

    case ST_START_2: {
        const float p[7] = { FLIGHT2_FIRST_ITEM, 0, 0, 0, 0, 0, 0 };
        r = command_step("Start mission (flight 2)", MAV_CMD_MISSION_START, p);
        if (r == 1)      set_state(ST_FLIGHT_2);
        else if (r < 0)  abort_mission("mission start rejected");
        break;
    }

    case ST_FLIGHT_2:
        if (flight_step(elapsed) == 1) {
            say("Mission complete. Will not arm again.");
            set_state(ST_DONE);
        }
        break;

    case ST_ABORT:
        /* Only disarms (never arms), and only if still on the ground */
        if (disarm_on_abort && px4.armed && px4.rel_alt_m < AIRBORNE_ALT_M) {
            const float p[7] = { 0, 0, 0, 0, 0, 0, 0 };   /* p1 = 0: disarm */
            r = command_step("Disarm (abort)", MAV_CMD_COMPONENT_ARM_DISARM, p);
            if (r != 0) {
                disarm_on_abort = 0;   /* done (or PX4 said no); stop trying */
            }
        }
        break;

    case ST_DONE:
        break;   /* finished; keep sending heartbeats only */
    }
}
