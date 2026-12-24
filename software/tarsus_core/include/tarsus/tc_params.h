/* Parameters: one table describes each name, type, range and place in a config struct. The ROS 2 parameter
 * services and storage are both built on it. */
#pragma once
#include "tarsus/tc_cdr.h"

enum tc_param_type { TC_PARAM_NONE, TC_PARAM_BOOL, TC_PARAM_INT, TC_PARAM_DOUBLE, TC_PARAM_STRING, TC_PARAM_DOUBLE_ARRAY = 8 };    /* the ROS numbers */

struct tc_param {
    const char *name;
    uint8_t type;
    uint8_t count;                  /* DOUBLE_ARRAY: elements. STRING: size of the char array */
    uint16_t offset;                /* in the config struct: bool, int32_t, float, float[], char[], or int32_t for a choice */
    float min, max;                 /* allowed range, in the unit shown to people */
    float unit;                     /* stored value = shown value * unit; 0 means 1 */
    const char *const *choices;     /* STRING only: allowed words, NULL ended; stored as the word's index + first */
    uint8_t first;
    const char *text;
};

struct tc_param_table {
    const struct tc_param *param;
    int count;
    void *config, *backup;          /* backup: same size, used to undo a refused change */
    size_t size;
    /* May refuse a combination of values. Called with config already changed; it is undone on false. */
    bool (*check)(const void *config, const char **why);
};

enum tc_param_service { TC_PARAM_LIST, TC_PARAM_GET, TC_PARAM_GET_TYPES, TC_PARAM_DESCRIBE, TC_PARAM_SET, TC_PARAM_SET_ATOMICALLY, TC_PARAM_SERVICES };

/* ROS service "~/<name>", e.g. "get_parameters", and its type, e.g. "GetParameters". */
extern const char *const tc_param_service_names[TC_PARAM_SERVICES];
extern const char *const tc_param_service_types[TC_PARAM_SERVICES];

/* Answers one request. 0 if the request is broken or the answer does not fit. *changed is set if a value changed. */
size_t tc_param_serve(struct tc_param_table *t, enum tc_param_service s, const uint8_t *req, size_t len, uint8_t *resp, size_t cap, bool *changed);

/* For storage: one parameter as a SetParameters request, and back. */
size_t tc_param_export(const struct tc_param_table *t, int index, uint8_t *buf, size_t cap);
bool tc_param_import(struct tc_param_table *t, const uint8_t *buf, size_t len);
int tc_param_find(const struct tc_param_table *t, const char *name, size_t n);
