/* UART link between the two MCUs, 921600 baud.
 * Frame: type, sequence, length, payload, CRC-16 (low byte first); COBS encoded, with a zero byte after each frame. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TC_LINK_BAUD 921600
#define TC_LINK_VERSION 3
#define TC_LINK_MAX_PAYLOAD 32
#define TC_LINK_MAX_FRAME (TC_LINK_MAX_PAYLOAD + 5 + 2)     /* encoded, with the zero */

enum tc_link_type { TC_LINK_HELLO = 1, TC_LINK_OBSTACLE = 2, TC_LINK_VISION_STATUS = 3, TC_LINK_GAS = 4, TC_LINK_POSTURE = 5 };

struct tc_link_message {
    uint8_t type, seq;
    union {
        struct { uint16_t version; bool answer; } hello;            /* answer: please send yours too */
        struct { bool seen, clear; uint16_t mm; } obstacle;         /* struct tc_obstacle */
        struct { bool camera_ok, depth_ok, network_ok; uint8_t camera_fps, depth_fps; } status;
        struct { uint8_t state; uint16_t ppm; } gas;                /* enum tc_gas_state */
        struct { float rx, ry, height; } posture;                   /* from the main MCU, only while it knows its tilt: struct tc_posture */
    } u;
};

/* Bytes written, 0 if this cannot be sent: an unknown type, or a posture that is not a number. */
size_t tc_link_encode(const struct tc_link_message *m, uint8_t out[TC_LINK_MAX_FRAME]);

struct tc_link_decoder { uint8_t buf[TC_LINK_MAX_FRAME]; size_t len; bool overrun; uint32_t good, bad; };
/* Feed one received byte. True when it completed a valid message. */
bool tc_link_decode(struct tc_link_decoder *d, uint8_t byte, struct tc_link_message *out);
