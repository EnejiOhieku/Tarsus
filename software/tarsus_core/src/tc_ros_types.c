#include "tarsus/tc_ros_types.h"
#include <stddef.h>
#include <string.h>

const char *tc_ros_type_hash(const char *type)
{
#define X(name, t, hash) {t, hash},
    static const struct { const char *type, *hash; } all[] = {TC_ROS_TYPES(X)};
#undef X
    for (size_t i = 0; i < sizeof all / sizeof *all; i++) if (strcmp(all[i].type, type) == 0) return all[i].hash;
    return NULL;
}
