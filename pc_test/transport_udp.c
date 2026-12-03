/*
 * transport_udp.c  (LAPTOP TEST VERSION)
 *
 * Talks to PX4 SITL over UDP on port 14540, exactly like the Python
 * scripts did with mavlink_connection('udpin:0.0.0.0:14540').
 * Linux / WSL only.
 */
#include "transport.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define LOCAL_PORT 14540

static int sock = -1;
static struct sockaddr_in peer;   /* PX4's address, learned from its packets */
static int have_peer = 0;

int transport_init(void)
{
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("socket");
        return -1;
    }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(LOCAL_PORT);

    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind (is another script already using port 14540?)");
        return -1;
    }

    fcntl(sock, F_SETFL, O_NONBLOCK);   /* reads return right away */
    return 0;
}

int transport_send(const uint8_t *buf, uint16_t len)
{
    if (!have_peer) {
        return 0;   /* don't know where PX4 is until it sends us something */
    }
    return (int)sendto(sock, buf, len, 0, (struct sockaddr *)&peer, sizeof(peer));
}

/*
 * One UDP packet can hold several MAVLink messages (up to ~1500 bytes), so we
 * receive whole packets into our own buffer and hand them out in pieces.
 */
static uint8_t  rx_packet[2048];
static int      rx_len = 0;
static int      rx_pos = 0;

int transport_read(uint8_t *buf, int max)
{
    if (rx_pos >= rx_len) {
        struct sockaddr_in from;
        socklen_t from_len = sizeof(from);
        ssize_t n = recvfrom(sock, rx_packet, sizeof(rx_packet), 0,
                             (struct sockaddr *)&from, &from_len);
        if (n <= 0) {
            return 0;
        }
        peer = from;        /* reply to whoever is talking to us */
        have_peer = 1;
        rx_len = (int)n;
        rx_pos = 0;
    }

    int count = rx_len - rx_pos;
    if (count > max) {
        count = max;
    }
    memcpy(buf, rx_packet + rx_pos, (size_t)count);
    rx_pos += count;
    return count;
}

uint32_t transport_millis(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u);
}

void transport_log(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
    printf("\n");
    fflush(stdout);
}
