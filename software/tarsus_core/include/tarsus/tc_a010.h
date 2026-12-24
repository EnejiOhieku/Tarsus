/* MaixSense A010 depth sensor: its serial packets, and the obstacle distance.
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
struct tc_a010_frame { const uint8_t *pixels; uint16_t rows, cols, id; uint8_t error; };

/* Takes bytes from *data. True when a frame is complete: it points into a->buf until the next call.
 * *used says how many bytes were taken; call again with the rest. */
bool tc_a010_feed(struct tc_a010 *a, const uint8_t *data, size_t n, size_t *used, struct tc_a010_frame *out);

struct tc_region { int top, bottom, left, right; int min_pixels; };     /* percent; pixels counted at 100 x 100 */

/* Nearest distance in mm that at least min_pixels pixels agree on. False: nothing within range.
 * The robot's own front legs are left out: closer than 120 mm, only the middle of the picture counts.
 * Pixel 0 (no echo) and 255 (beyond range) are ignored. Sipeed does not document either: ASSUMED, check on the sensor. */
bool tc_a010_nearest(const struct tc_a010_frame *f, const struct tc_region *r, int unit_mm, uint16_t *mm);

int tc_a010_baud_code(int32_t baud);    /* for AT+BAUD=, -1 if not possible */
