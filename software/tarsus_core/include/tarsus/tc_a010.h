/* MaixSense A010 depth sensor: its serial packets.
 * Packet, from Sipeed's driver (MaixSense_ROS, frame_struct.h): 00 FF, length (2, low byte first, counts the 16 byte
 * header and the pixels), 16 byte header, pixels, checksum (sum of all bytes before it), DD. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TC_A010_MAX_PIXELS 10000
#define TC_A010_HEAD 20
#define TC_A010_PACKET (TC_A010_HEAD + TC_A010_MAX_PIXELS + 2)

struct tc_a010 {            /* a packet being received */
    uint8_t *buf;           /* TC_A010_PACKET bytes; may be replaced after each complete frame */
    size_t len;
    uint32_t good, bad;
};
/* Pixel 0 is taken as no echo and 255 as beyond range. Sipeed does not document either: ASSUMED, check on the sensor. */
struct tc_a010_frame { const uint8_t *pixels; uint16_t rows, cols, id; uint8_t error; };

/* Takes bytes from *data. True when a frame is complete: it points into a->buf until the next call.
 * *used says how many bytes were taken; call again with the rest. */
bool tc_a010_feed(struct tc_a010 *a, const uint8_t *data, size_t n, size_t *used, struct tc_a010_frame *out);

int tc_a010_baud_code(int32_t baud);    /* for AT+BAUD=, -1 if not possible */
