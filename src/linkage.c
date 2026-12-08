#include "linkage.h"

#include <math.h>
#include <string.h>

#include "json.h"

static void set_error(GError **error, const char *format, ...) G_GNUC_PRINTF(2, 3);

static void set_error(GError **error, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    char *message = g_strdup_vprintf(format, args);
    va_end(args);
    g_set_error_literal(error, g_quark_from_static_string("linkage"), 0, message);
    g_free(message);
}

static void clear_joint(gpointer data)
{
    g_free(((Joint *)data)->name);
}

static gboolean find_joint(const Linkage *linkage, const JsonValue *name, guint *index)
{
    if (name->type != JSON_STRING)
        return FALSE;
    for (guint i = 0; i < linkage->joints->len; i++) {
        if (strcmp(g_array_index(linkage->joints, Joint, i).name, name->string) == 0) {
            *index = i;
            return TRUE;
        }
    }
    return FALSE;
}

static gboolean read_joints(Linkage *linkage, const JsonValue *joints, GError **error)
{
    if (!joints || joints->type != JSON_OBJECT || joints->items->len == 0) {
        set_error(error, "\"joints\" must be a non-empty object of name: [x, y]");
        return FALSE;
    }
    for (guint i = 0; i < joints->items->len; i++) {
        const char *name = g_ptr_array_index(joints->keys, i);
        const JsonValue *position = g_ptr_array_index(joints->items, i);
        const JsonValue *x, *y;

        if (position->type != JSON_ARRAY || position->items->len != 2 ||
            (x = g_ptr_array_index(position->items, 0))->type != JSON_NUMBER ||
            (y = g_ptr_array_index(position->items, 1))->type != JSON_NUMBER ||
            !isfinite(x->number) || !isfinite(y->number)) {
            set_error(error, "joint \"%s\" must be [x, y] with finite numbers", name);
            return FALSE;
        }
        for (guint j = 0; j < linkage->joints->len; j++) {
            if (strcmp(g_array_index(linkage->joints, Joint, j).name, name) == 0) {
                set_error(error, "joint \"%s\" is defined more than once", name);
                return FALSE;
            }
        }
        Joint joint = {g_strdup(name), x->number, y->number, FALSE};
        g_array_append_val(linkage->joints, joint);
    }
    return TRUE;
}

static gboolean read_fixed(Linkage *linkage, const JsonValue *fixed, GError **error)
{
    if (!fixed)
        return TRUE;
    if (fixed->type != JSON_ARRAY) {
        set_error(error, "\"fixed\" must be an array of joint names");
        return FALSE;
    }
    for (guint i = 0; i < fixed->items->len; i++) {
        guint index;
        if (!find_joint(linkage, g_ptr_array_index(fixed->items, i), &index)) {
            set_error(error, "\"fixed\" entry %u does not name a joint", i + 1);
            return FALSE;
        }
        g_array_index(linkage->joints, Joint, index).fixed = TRUE;
    }
    return TRUE;
}

static gboolean read_links(Linkage *linkage, const JsonValue *links, GError **error)
{
    if (!links)
        return TRUE;
    if (links->type != JSON_ARRAY) {
        set_error(error, "\"links\" must be an array of [joint, joint] pairs");
        return FALSE;
    }
    for (guint i = 0; i < links->items->len; i++) {
        const JsonValue *pair = g_ptr_array_index(links->items, i);
        Link link;

        if (pair->type != JSON_ARRAY || pair->items->len != 2 ||
            !find_joint(linkage, g_ptr_array_index(pair->items, 0), &link.a) ||
            !find_joint(linkage, g_ptr_array_index(pair->items, 1), &link.b)) {
            set_error(error, "link %u must be a pair of joint names", i + 1);
            return FALSE;
        }
        g_array_append_val(linkage->links, link);
    }
    return TRUE;
}

static gboolean read_driver(Linkage *linkage, const JsonValue *driver, GError **error)
{
    if (!driver)
        return TRUE;
    if (driver->type != JSON_ARRAY || driver->items->len != 2 ||
        !find_joint(linkage, g_ptr_array_index(driver->items, 0), &linkage->driver.a) ||
        !find_joint(linkage, g_ptr_array_index(driver->items, 1), &linkage->driver.b)) {
        set_error(error, "\"driver\" must be a pair of joint names");
        return FALSE;
    }
    linkage->has_driver = TRUE;
    return TRUE;
}

Linkage *linkage_load(const char *path, GError **error)
{
    char *text;
    gsize length;

    if (!g_file_get_contents(path, &text, &length, error))
        return NULL;
    if (strlen(text) != length) {
        set_error(error, "%s: file contains a NUL byte", path);
        g_free(text);
        return NULL;
    }

    JsonValue *root = json_parse(text, error);
    g_free(text);
    if (!root) {
        g_prefix_error(error, "%s: ", path);
        return NULL;
    }

    Linkage *linkage = g_new0(Linkage, 1);
    linkage->joints = g_array_new(FALSE, FALSE, sizeof(Joint));
    g_array_set_clear_func(linkage->joints, clear_joint);
    linkage->links = g_array_new(FALSE, FALSE, sizeof(Link));

    const JsonValue *units = json_member(root, "units");
    gboolean ok = TRUE;
    if (root->type != JSON_OBJECT) {
        set_error(error, "top level must be an object");
        ok = FALSE;
    } else if (units && units->type != JSON_STRING) {
        set_error(error, "\"units\" must be a string");
        ok = FALSE;
    }
    ok = ok && read_joints(linkage, json_member(root, "joints"), error) &&
         read_fixed(linkage, json_member(root, "fixed"), error) &&
         read_links(linkage, json_member(root, "links"), error) &&
         read_driver(linkage, json_member(root, "driver"), error);

    if (ok) {
        linkage->units = units ? g_strdup(units->string) : NULL;
    } else {
        g_prefix_error(error, "%s: ", path);
        linkage_free(linkage);
        linkage = NULL;
    }
    json_free(root);
    return linkage;
}

void linkage_free(Linkage *linkage)
{
    if (!linkage)
        return;
    g_free(linkage->units);
    g_array_free(linkage->joints, TRUE);
    g_array_free(linkage->links, TRUE);
    g_free(linkage);
}

Bounds linkage_bounds(const Linkage *linkage)
{
    Bounds bounds = {INFINITY, INFINITY, -INFINITY, -INFINITY};
    for (guint i = 0; i < linkage->joints->len; i++) {
        const Joint *joint = &g_array_index(linkage->joints, Joint, i);
        bounds.min_x = fmin(bounds.min_x, joint->x);
        bounds.min_y = fmin(bounds.min_y, joint->y);
        bounds.max_x = fmax(bounds.max_x, joint->x);
        bounds.max_y = fmax(bounds.max_y, joint->y);
    }
    return bounds;
}
