#pragma once

#include <glib.h>

typedef enum {
    JSON_NULL,
    JSON_BOOL,
    JSON_NUMBER,
    JSON_STRING,
    JSON_ARRAY,
    JSON_OBJECT,
} JsonType;

typedef struct JsonValue JsonValue;

struct JsonValue {
    JsonType type;
    gboolean boolean;
    double number;
    char *string;
    GPtrArray *items; /* JsonValue *: array elements, or object member values */
    GPtrArray *keys;  /* char *: object member names, parallel to items */
};

JsonValue *json_parse(const char *text, GError **error);
void json_free(JsonValue *value);

/* Returns NULL when `object` is not an object or has no such member. */
const JsonValue *json_member(const JsonValue *object, const char *key);
