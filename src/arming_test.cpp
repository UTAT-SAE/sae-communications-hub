#include "arming_test.h"
#include "transport.h"
#include <stdarg.h>
#include <stdio.h>

#define MAVLINK_COMM_NUM_BUFFERS 1
#include <common/mavlink.h>   /* MAVLink C library (c_library_v2) */

/* ---- Settings ----------------------------------------------------------- */
#define MY_SYSID            1     /* same system as the Cube                 */
#define MY_COMPID           191   /* companion computer component ID         */
#define TARGET_SYSID        1     /* the Cube / PX4                          */
#define TARGET_COMPID       1     /* the autopilot component                 */

#define PREFLIGHT_DELAY_MS  3000  /* wait after connect before arming        */
#define ARM_HOLD_MS         3000  /* stay armed this long, then disarm       */
#define CONFIRM_TIMEOUT_MS  3000  /* max wait for HEARTBEAT armed bit flip   */

#define HEARTBEAT_PERIOD_MS 1000  /* send our heartbeat once a second        */
#define ACK_TIMEOUT_MS      3000  /* wait this long for a COMMAND_ACK        */
#define MAX_RETRIES         3     /* resend a command this many times        */

/* ---- State machine ------------------------------------------------------ */
typedef enum {
    ST_PREFLIGHT,          /* connected; verify disarmed & wait briefly */
    ST_ARM,                /* send ARM command & wait for ACK           */
    ST_CONFIRM_ARMED,      /* wait for HEARTBEAT armed bit = 1          */
    ST_ARMED_HOLD,         /* hold briefly (no throttle/mission cmds)   */
    ST_DISARM,             /* send DISARM command & wait for ACK        */
    ST_CONFIRM_DISARMED,   /* wait for HEARTBEAT armed bit = 0          */
    ST_DONE,               /* test passed                               */
    ST_FAILED              /* test failed; disarm if still armed        */
} state_t;

static state_t  state;
static uint32_t state_start_ms;
static uint32_t last_heartbeat_ms;

static int autopilot_armed;        /* armed flag from the Cube's heartbeat */
static int connected;              /* have we heard from the Cube yet?     */

static int      cmd_pending;       /* waiting for an ACK?                  */
static uint16_t pending_cmd;       /* which command we're waiting on       */
static int      ack_result;        /* -1 = no ACK yet, else MAV_RESULT     */
static uint32_t cmd_sent_ms;
static int      retries;

/* ---- Sending ------------------------------------------------------------ */
static void send_message(const mavlink_message_t *msg)
{
    static uint8_t tx_buf[MAVLINK_MAX_PACKET_LEN]; /* static saves stack */
    uint16_t len = mavlink_msg_to_send_buffer(tx_buf, msg);
    transport_send(tx_buf, len);
}

static void log_to_qgc(uint8_t severity, const char *fmt, ...)
{
    char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = {0};
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);

    transport_log("%s", text);

    mavlink_message_t msg;
    mavlink_msg_statustext_pack(MY_SYSID, MY_COMPID, &msg,
                                severity, text, 0, 0);
    send_message(&msg);
}

static void set_state(state_t s)
{
    state = s;
    state_start_ms = transport_millis();
    cmd_pending = 0; /* clear any stale command state on transition */
    ack_result  = -1;

    if (s == ST_FAILED) {
        log_to_qgc(MAV_SEVERITY_ERROR, "TEST FAILED: stopping");
    }
}

static void send_heartbeat(void)
{
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(MY_SYSID, MY_COMPID, &msg,
                               MAV_TYPE_ONBOARD_CONTROLLER,
                               MAV_AUTOPILOT_INVALID,
                               0, 0, MAV_STATE_ACTIVE);
    send_message(&msg);
}

static void send_command(uint16_t cmd, uint8_t confirmation, float p1, float p2)
{
    mavlink_message_t msg;
    mavlink_msg_command_long_pack(MY_SYSID, MY_COMPID, &msg,
                                  TARGET_SYSID, TARGET_COMPID,
                                  cmd, confirmation,
                                  p1, p2, 0, 0, 0, 0, 0);
    send_message(&msg);
    pending_cmd = cmd;
    ack_result  = -1;
    cmd_sent_ms = transport_millis();
}

/* Send a command and wait for its ACK. 1 = accepted, -1 = failed, 0 = waiting */
static int command_step(const char *name, uint16_t cmd, float p1, float p2)
{
    if (!cmd_pending) {
        retries = 0;
        send_command(cmd, 0, p1, p2);
        cmd_pending = 1;
        return 0;
    }

    if (ack_result >= 0) {
        if (ack_result == MAV_RESULT_IN_PROGRESS) {
            ack_result = -1;
            cmd_sent_ms = transport_millis();
            return 0;
        }
        cmd_pending = 0;
        if (ack_result == MAV_RESULT_ACCEPTED) {
            log_to_qgc(MAV_SEVERITY_INFO, "%s: accepted", name);
            return 1;
        }
        log_to_qgc(MAV_SEVERITY_ERROR, "%s: rejected (result %d)", name, ack_result);
        return -1;
    }

    if (transport_millis() - cmd_sent_ms > ACK_TIMEOUT_MS) {
        if (++retries > MAX_RETRIES) {
            cmd_pending = 0;
            log_to_qgc(MAV_SEVERITY_ERROR, "%s: no reply", name);
            return -1;
        }
        transport_log("%s: no reply, retrying (%d/%d)", name, retries, MAX_RETRIES);
        send_command(cmd, (uint8_t)retries, p1, p2);
    }
    return 0;
}

/* ---- Receiving ---------------------------------------------------------- */
static void handle_message(const mavlink_message_t *msg)
{
    if (msg->sysid != TARGET_SYSID || msg->compid != TARGET_COMPID) {
        return;
    }

    switch (msg->msgid) {

    case MAVLINK_MSG_ID_HEARTBEAT: {
        mavlink_heartbeat_t hb;
        mavlink_msg_heartbeat_decode(msg, &hb);
        autopilot_armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        if (!connected) {
            connected = 1;
            state_start_ms = transport_millis();
            log_to_qgc(MAV_SEVERITY_INFO, "Connected to PX4, starting safe arm test");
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

    default:
        break;
    }
}

/* ---- Public functions --------------------------------------------------- */
void mission_resume_init_test(void)
{
    autopilot_armed   = 0;
    connected         = 0;
    cmd_pending       = 0;
    ack_result        = -1;
    retries           = 0;
    last_heartbeat_ms = 0;
    set_state(ST_PREFLIGHT);
}

void mission_resume_update_test(void)
{
    /* 1. Feed every received byte into the MAVLink parser */
    static uint8_t rx_buf[256];
    static mavlink_message_t msg;
    static mavlink_status_t status;

    int n;
    while ((n = transport_read(rx_buf, sizeof(rx_buf))) > 0) {
        for (int i = 0; i < n; i++) {
            if (mavlink_parse_char(MAVLINK_COMM_0, rx_buf[i], &msg, &status)) {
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

    if (!connected) {
        return;
    }

    /* 3. Safe bench test state machine */
    int r;
    switch (state) {

    case ST_PREFLIGHT:
        if (autopilot_armed) {
            log_to_qgc(MAV_SEVERITY_WARNING, "Already armed; disarming first");
            set_state(ST_DISARM);
        } else if (now - state_start_ms >= PREFLIGHT_DELAY_MS) {
            log_to_qgc(MAV_SEVERITY_INFO, "Preflight OK, requesting ARM");
            set_state(ST_ARM);
        }
        break;

    case ST_ARM:
        /* p1 = 1 (arm), p2 = 0 (respect all PX4 pre-arm checks, never force) */
        r = command_step("Arm", MAV_CMD_COMPONENT_ARM_DISARM, 1, 0);
        if (r == 1)      set_state(ST_CONFIRM_ARMED);
        else if (r < 0)  set_state(ST_FAILED);
        break;

    case ST_CONFIRM_ARMED:
        if (autopilot_armed) {
            log_to_qgc(MAV_SEVERITY_INFO, "Confirmed ARMED, holding %d ms", ARM_HOLD_MS);
            set_state(ST_ARMED_HOLD);
        } else if (now - state_start_ms > CONFIRM_TIMEOUT_MS) {
            log_to_qgc(MAV_SEVERITY_ERROR, "Arm ACK received, but HB stayed disarmed");
            set_state(ST_FAILED);
        }
        break;

    case ST_ARMED_HOLD:
        /* Never send MISSION_START, throttle, or actuator commands here */
        if (!autopilot_armed) {
            log_to_qgc(MAV_SEVERITY_WARNING, "Disarmed unexpectedly during hold");
            set_state(ST_FAILED);
        } else if (now - state_start_ms >= ARM_HOLD_MS) {
            log_to_qgc(MAV_SEVERITY_INFO, "Hold complete, requesting DISARM");
            set_state(ST_DISARM);
        }
        break;

    case ST_DISARM:
        r = command_step("Disarm", MAV_CMD_COMPONENT_ARM_DISARM, 0, 0);
        if (r == 1)      set_state(ST_CONFIRM_DISARMED);
        else if (r < 0)  set_state(ST_FAILED);
        break;

    case ST_CONFIRM_DISARMED:
        if (!autopilot_armed) {
            log_to_qgc(MAV_SEVERITY_INFO, "TEST PASSED: Confirmed DISARMED");
            set_state(ST_DONE);
        } else if (now - state_start_ms > CONFIRM_TIMEOUT_MS) {
            log_to_qgc(MAV_SEVERITY_ERROR, "Disarm ACK received, but HB stayed armed");
            set_state(ST_FAILED);
        }
        break;

    case ST_FAILED:
        /* Safety net: if we failed while armed, keep trying to disarm */
        if (autopilot_armed) {
            command_step("Failsafe Disarm", MAV_CMD_COMPONENT_ARM_DISARM, 0, 0);
        }
        break;

    case ST_DONE:
        break;
    }
}