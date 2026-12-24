/* A small ROS 2 node on zenoh-pico, in the key format of rmw_zenoh. Plain C and POSIX, so the same file runs on a computer.
 * One node per program. Open and close from one task; publish from any. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* locator: "tcp/192.168.1.5:7447", or empty to look for a router by multicast. */
bool ros_open(const char *locator, int domain, const char *node);
/* False once the router is gone: call ros_close, then open again. */
bool ros_alive(void);
void ros_close(void);

/* type as in tc_ros_types.h. Returns a handle, or -1. */
int ros_advertise(const char *topic, const char *type);
/* Sends head and body as one message, without copying body. Blocks until it is handed to the network. */
bool ros_publish(int publisher, const uint8_t *head, size_t head_size, const uint8_t *body, size_t body_size);

typedef size_t (*ros_service_fn)(const uint8_t *request, size_t size, uint8_t *response, size_t capacity, void *arg);
bool ros_serve(const char *service, const char *type, ros_service_fn fn, void *arg);
