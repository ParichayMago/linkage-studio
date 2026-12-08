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
/* Parses the file at `path`. Errors begin with the path. */
JsonValue *json_parse_file(const char *path, GError **error);
void json_free(JsonValue *value);

/* For building a value to write. Arrays and objects start empty. */
JsonValue *json_new(JsonType type);
JsonValue *json_new_number(double number);
JsonValue *json_new_string(const char *string);
/* Both take ownership of `item` and return it, for adding to in turn. */
JsonValue *json_append(JsonValue *array, JsonValue *item);
JsonValue *json_set(JsonValue *object, const char *key, JsonValue *item);

/* The value as text that json_parse reads back the same, numbers to the
   last bit. An array or object of plain values takes one line; one that
   holds others gives each its own line. A number that is not finite, which
   JSON cannot hold, is written as null. */
char *json_write(const JsonValue *value);

/* Returns NULL when `object` is not an object or has no such member. */
const JsonValue *json_member(const JsonValue *object, const char *key);
