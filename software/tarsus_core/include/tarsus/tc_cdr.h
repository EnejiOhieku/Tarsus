/* Reading and writing ROS 2 messages (CDR, little-endian). Both check every access: a bad length clears ok and
 * later calls do nothing, so callers only test ok once at the end. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct tc_writer { uint8_t *buf; size_t cap, len; bool ok; };
struct tc_reader { const uint8_t *buf; size_t cap, len; bool ok; };

void tc_write_begin(struct tc_writer *w, uint8_t *buf, size_t cap);
void tc_write_u8(struct tc_writer *w, uint8_t v);
void tc_write_u16(struct tc_writer *w, uint16_t v);
void tc_write_u32(struct tc_writer *w, uint32_t v);
void tc_write_u64(struct tc_writer *w, uint64_t v);
void tc_write_f32(struct tc_writer *w, float v);
void tc_write_f64(struct tc_writer *w, double v);
void tc_write_str(struct tc_writer *w, const char *s);
void tc_write_strn(struct tc_writer *w, const char *s, size_t n);
size_t tc_write_end(const struct tc_writer *w);         /* bytes written, 0 if it did not fit */

void tc_read_begin(struct tc_reader *r, const uint8_t *buf, size_t len);
uint8_t tc_read_u8(struct tc_reader *r);
uint32_t tc_read_u32(struct tc_reader *r);
uint64_t tc_read_u64(struct tc_reader *r);
float tc_read_f32(struct tc_reader *r);
double tc_read_f64(struct tc_reader *r);
/* Points into the message; not terminated. n is its length without the terminator. */
const char *tc_read_str(struct tc_reader *r, size_t *n);
/* A sequence length, refused if the rest of the message cannot hold that many elements of the given size. */
uint32_t tc_read_count(struct tc_reader *r, size_t element);
void tc_read_skip(struct tc_reader *r, size_t n, size_t align);
