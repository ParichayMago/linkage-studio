#include "json.h"

#include <math.h>
#include <string.h>

#define MAX_DEPTH 64

typedef struct {
    const char *start;
    const char *p;
    int depth;
} Parser;

static JsonValue *parse_value(Parser *ps, GError **error);

static void fail(const Parser *ps, GError **error, const char *message)
{
    int line = 1, column = 1;
    for (const char *c = ps->start; c < ps->p; c++) {
        if (*c == '\n') {
            line++;
            column = 1;
        } else {
            column++;
        }
    }
    g_set_error(error, g_quark_from_static_string("json"), 0,
                "line %d, column %d: %s", line, column, message);
}

static void skip_whitespace(Parser *ps)
{
    while (*ps->p == ' ' || *ps->p == '\t' || *ps->p == '\n' || *ps->p == '\r')
        ps->p++;
}

JsonValue *json_new(JsonType type)
{
    JsonValue *value = g_new0(JsonValue, 1);
    value->type = type;
    if (type == JSON_ARRAY || type == JSON_OBJECT)
        value->items = g_ptr_array_new_with_free_func((GDestroyNotify)json_free);
    if (type == JSON_OBJECT)
        value->keys = g_ptr_array_new_with_free_func(g_free);
    return value;
}

static gboolean parse_hex4(Parser *ps, guint *unit)
{
    guint result = 0;
    for (int i = 0; i < 4; i++) {
        int digit = g_ascii_xdigit_value(ps->p[i]);
        if (digit < 0)
            return FALSE;
        result = result * 16 + (guint)digit;
    }
    ps->p += 4;
    *unit = result;
    return TRUE;
}

static gboolean parse_escape(Parser *ps, GString *out, GError **error)
{
    char c = *ps->p++;
    switch (c) {
    case '"':
    case '\\':
    case '/':
        g_string_append_c(out, c);
        return TRUE;
    case 'b':
        g_string_append_c(out, '\b');
        return TRUE;
    case 'f':
        g_string_append_c(out, '\f');
        return TRUE;
    case 'n':
        g_string_append_c(out, '\n');
        return TRUE;
    case 'r':
        g_string_append_c(out, '\r');
        return TRUE;
    case 't':
        g_string_append_c(out, '\t');
        return TRUE;
    case 'u': {
        guint unit;
        if (!parse_hex4(ps, &unit)) {
            fail(ps, error, "\\u must be followed by four hex digits");
            return FALSE;
        }
        gunichar code = unit;
        if (unit >= 0xD800 && unit <= 0xDBFF) {
            guint low;
            if (ps->p[0] != '\\' || ps->p[1] != 'u') {
                fail(ps, error, "unpaired surrogate in string");
                return FALSE;
            }
            ps->p += 2;
            if (!parse_hex4(ps, &low) || low < 0xDC00 || low > 0xDFFF) {
                fail(ps, error, "unpaired surrogate in string");
                return FALSE;
            }
            code = 0x10000 + ((unit - 0xD800) << 10) + (low - 0xDC00);
        } else if (unit >= 0xDC00 && unit <= 0xDFFF) {
            fail(ps, error, "unpaired surrogate in string");
            return FALSE;
        } else if (unit == 0) {
            fail(ps, error, "\\u0000 is not supported");
            return FALSE;
        }
        g_string_append_unichar(out, code);
        return TRUE;
    }
    default:
        ps->p--;
        fail(ps, error, "invalid escape in string");
        return FALSE;
    }
}

static char *parse_string(Parser *ps, GError **error)
{
    if (*ps->p != '"') {
        fail(ps, error, "expected a string");
        return NULL;
    }
    ps->p++;

    GString *out = g_string_new(NULL);
    for (;;) {
        unsigned char c = (unsigned char)*ps->p;
        if (c == '"') {
            ps->p++;
            return g_string_free(out, FALSE);
        }
        if (c < 0x20) {
            fail(ps, error, c == 0 ? "unterminated string"
                                   : "control character in string");
            break;
        }
        ps->p++;
        if (c == '\\') {
            if (!parse_escape(ps, out, error))
                break;
        } else {
            g_string_append_c(out, (char)c);
        }
    }
    g_string_free(out, TRUE);
    return NULL;
}

static gboolean skip_digits(Parser *ps)
{
    const char *first = ps->p;
    while (g_ascii_isdigit(*ps->p))
        ps->p++;
    return ps->p > first;
}

static JsonValue *parse_number(Parser *ps, GError **error)
{
    const char *first = ps->p;
    gboolean ok;

    if (*ps->p == '-')
        ps->p++;
    if (*ps->p == '0') {
        ps->p++;
        ok = TRUE;
    } else {
        ok = skip_digits(ps);
    }
    if (ok && *ps->p == '.') {
        ps->p++;
        ok = skip_digits(ps);
    }
    if (ok && (*ps->p == 'e' || *ps->p == 'E')) {
        ps->p++;
        if (*ps->p == '+' || *ps->p == '-')
            ps->p++;
        ok = skip_digits(ps);
    }
    if (!ok) {
        fail(ps, error, "invalid number");
        return NULL;
    }

    char *text = g_strndup(first, (gsize)(ps->p - first));
    JsonValue *value = json_new(JSON_NUMBER);
    value->number = g_ascii_strtod(text, NULL);
    g_free(text);
    return value;
}

static JsonValue *parse_array(Parser *ps, GError **error)
{
    JsonValue *array = json_new(JSON_ARRAY);
    ps->p++;
    skip_whitespace(ps);
    if (*ps->p == ']') {
        ps->p++;
        return array;
    }
    for (;;) {
        JsonValue *item = parse_value(ps, error);
        if (!item)
            break;
        g_ptr_array_add(array->items, item);
        skip_whitespace(ps);
        if (*ps->p == ',') {
            ps->p++;
        } else if (*ps->p == ']') {
            ps->p++;
            return array;
        } else {
            fail(ps, error, "expected ',' or ']'");
            break;
        }
    }
    json_free(array);
    return NULL;
}

static JsonValue *parse_object(Parser *ps, GError **error)
{
    JsonValue *object = json_new(JSON_OBJECT);
    ps->p++;
    skip_whitespace(ps);
    if (*ps->p == '}') {
        ps->p++;
        return object;
    }
    for (;;) {
        skip_whitespace(ps);
        char *key = parse_string(ps, error);
        if (!key)
            break;
        g_ptr_array_add(object->keys, key);
        skip_whitespace(ps);
        if (*ps->p != ':') {
            fail(ps, error, "expected ':'");
            break;
        }
        ps->p++;
        JsonValue *member = parse_value(ps, error);
        if (!member)
            break;
        g_ptr_array_add(object->items, member);
        skip_whitespace(ps);
        if (*ps->p == ',') {
            ps->p++;
        } else if (*ps->p == '}') {
            ps->p++;
            return object;
        } else {
            fail(ps, error, "expected ',' or '}'");
            break;
        }
    }
    json_free(object);
    return NULL;
}

static JsonValue *parse_literal(Parser *ps, GError **error)
{
    static const struct {
        const char *text;
        JsonType type;
        gboolean boolean;
    } literals[] = {
        {"true", JSON_BOOL, TRUE},
        {"false", JSON_BOOL, FALSE},
        {"null", JSON_NULL, FALSE},
    };

    for (gsize i = 0; i < G_N_ELEMENTS(literals); i++) {
        gsize length = strlen(literals[i].text);
        if (strncmp(ps->p, literals[i].text, length) == 0) {
            ps->p += length;
            JsonValue *value = json_new(literals[i].type);
            value->boolean = literals[i].boolean;
            return value;
        }
    }
    fail(ps, error, *ps->p ? "unexpected character" : "unexpected end of input");
    return NULL;
}

static JsonValue *parse_value(Parser *ps, GError **error)
{
    JsonValue *value;

    skip_whitespace(ps);
    if (ps->depth >= MAX_DEPTH) {
        fail(ps, error, "nesting is too deep");
        return NULL;
    }
    ps->depth++;
    if (*ps->p == '{') {
        value = parse_object(ps, error);
    } else if (*ps->p == '[') {
        value = parse_array(ps, error);
    } else if (*ps->p == '"') {
        char *string = parse_string(ps, error);
        value = string ? json_new(JSON_STRING) : NULL;
        if (value)
            value->string = string;
    } else if (*ps->p == '-' || g_ascii_isdigit(*ps->p)) {
        value = parse_number(ps, error);
    } else {
        value = parse_literal(ps, error);
    }
    ps->depth--;
    return value;
}

JsonValue *json_parse(const char *text, GError **error)
{
    Parser ps = {text, text, 0};

    if (!g_utf8_validate(text, -1, NULL)) {
        g_set_error_literal(error, g_quark_from_static_string("json"), 0,
                            "input is not valid UTF-8");
        return NULL;
    }

    JsonValue *value = parse_value(&ps, error);
    if (!value)
        return NULL;
    skip_whitespace(&ps);
    if (*ps.p != '\0') {
        fail(&ps, error, "unexpected content after the JSON value");
        json_free(value);
        return NULL;
    }
    return value;
}

JsonValue *json_parse_file(const char *path, GError **error)
{
    char *text;
    gsize length;

    if (!g_file_get_contents(path, &text, &length, error))
        return NULL;
    if (strlen(text) != length) {
        g_set_error(error, g_quark_from_static_string("json"), 0,
                    "%s: file contains a NUL byte", path);
        g_free(text);
        return NULL;
    }

    JsonValue *root = json_parse(text, error);
    g_free(text);
    if (!root)
        g_prefix_error(error, "%s: ", path);
    return root;
}

JsonValue *json_new_number(double number)
{
    JsonValue *value = json_new(JSON_NUMBER);
    value->number = number;
    return value;
}

JsonValue *json_new_string(const char *string)
{
    JsonValue *value = json_new(JSON_STRING);
    value->string = g_strdup(string);
    return value;
}

JsonValue *json_append(JsonValue *array, JsonValue *item)
{
    g_ptr_array_add(array->items, item);
    return item;
}

JsonValue *json_set(JsonValue *object, const char *key, JsonValue *item)
{
    g_ptr_array_add(object->keys, g_strdup(key));
    g_ptr_array_add(object->items, item);
    return item;
}

static void write_string(GString *out, const char *string)
{
    g_string_append_c(out, '"');
    for (const char *c = string; *c; c++) {
        if (*c == '"' || *c == '\\')
            g_string_append_printf(out, "\\%c", *c);
        else if ((unsigned char)*c < 0x20)
            g_string_append_printf(out, "\\u%04x", (unsigned)*c);
        else
            g_string_append_c(out, *c);
    }
    g_string_append_c(out, '"');
}

/* With the fewest digits that give the same number when read back. */
static void write_number(GString *out, double number)
{
    char text[G_ASCII_DTOSTR_BUF_SIZE];

    if (!isfinite(number)) {
        g_string_append(out, "null");
        return;
    }
    for (int digits = 15; digits <= 17; digits++) {
        char format[8];
        g_snprintf(format, sizeof format, "%%.%dg", digits);
        g_ascii_formatd(text, sizeof text, format, number);
        if (g_ascii_strtod(text, NULL) == number)
            break;
    }
    g_string_append(out, text);
}

static gboolean holds_containers(const JsonValue *value)
{
    for (guint i = 0; i < value->items->len; i++) {
        JsonType type = ((const JsonValue *)g_ptr_array_index(value->items, i))->type;
        if (type == JSON_ARRAY || type == JSON_OBJECT)
            return TRUE;
    }
    return FALSE;
}

static void write_value(GString *out, const JsonValue *value, int depth)
{
    switch (value->type) {
    case JSON_NULL:
        g_string_append(out, "null");
        return;
    case JSON_BOOL:
        g_string_append(out, value->boolean ? "true" : "false");
        return;
    case JSON_NUMBER:
        write_number(out, value->number);
        return;
    case JSON_STRING:
        write_string(out, value->string);
        return;
    case JSON_ARRAY:
    case JSON_OBJECT:
        break;
    }

    gboolean object = value->type == JSON_OBJECT, lines = holds_containers(value);
    g_string_append_c(out, object ? '{' : '[');
    for (guint i = 0; i < value->items->len; i++) {
        if (i)
            g_string_append(out, lines ? "," : ", ");
        if (lines)
            g_string_append_printf(out, "\n%*s", 2 * (depth + 1), "");
        if (object) {
            write_string(out, g_ptr_array_index(value->keys, i));
            g_string_append(out, ": ");
        }
        write_value(out, g_ptr_array_index(value->items, i), depth + 1);
    }
    if (lines)
        g_string_append_printf(out, "\n%*s", 2 * depth, "");
    g_string_append_c(out, object ? '}' : ']');
}

char *json_write(const JsonValue *value)
{
    GString *out = g_string_new(NULL);
    write_value(out, value, 0);
    g_string_append_c(out, '\n');
    return g_string_free(out, FALSE);
}

void json_free(JsonValue *value)
{
    if (!value)
        return;
    g_free(value->string);
    if (value->items)
        g_ptr_array_free(value->items, TRUE);
    if (value->keys)
        g_ptr_array_free(value->keys, TRUE);
    g_free(value);
}

const JsonValue *json_member(const JsonValue *object, const char *key)
{
    if (!object || object->type != JSON_OBJECT)
        return NULL;
    /* An object that failed mid-member is freed, never returned, so keys and
       items always have equal length here. */
    for (guint i = 0; i < object->keys->len; i++) {
        if (strcmp(g_ptr_array_index(object->keys, i), key) == 0)
            return g_ptr_array_index(object->items, i);
    }
    return NULL;
}
