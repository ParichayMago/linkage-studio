#include "linkage.h"

#include <math.h>
#include <string.h>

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

static gboolean read_turns(Linkage *linkage, const JsonValue *turns, GError **error)
{
    if (!turns)
        return TRUE;
    if (turns->type != JSON_ARRAY) {
        set_error(error, "\"counterclockwise\" must be an array of [joint, joint, joint] triples");
        return FALSE;
    }
    for (guint i = 0; i < turns->items->len; i++) {
        const JsonValue *triple = g_ptr_array_index(turns->items, i);
        Turn turn;

        if (triple->type != JSON_ARRAY || triple->items->len != 3 ||
            !find_joint(linkage, g_ptr_array_index(triple->items, 0), &turn.a) ||
            !find_joint(linkage, g_ptr_array_index(triple->items, 1), &turn.b) ||
            !find_joint(linkage, g_ptr_array_index(triple->items, 2), &turn.c)) {
            set_error(error, "\"counterclockwise\" entry %u must be three joint names", i + 1);
            return FALSE;
        }
        g_array_append_val(linkage->turns, turn);
    }
    return TRUE;
}

static gboolean read_lengths(Linkage *linkage, const JsonValue *lengths, GError **error)
{
    if (!lengths)
        return TRUE;
    gboolean ok = lengths->type == JSON_ARRAY && lengths->items->len == linkage->links->len;
    for (guint i = 0; ok && i < lengths->items->len; i++) {
        const JsonValue *length = g_ptr_array_index(lengths->items, i);
        ok = length->type == JSON_NUMBER && isfinite(length->number) && length->number >= 0;
        if (ok)
            g_array_append_val(linkage->lengths, length->number);
    }
    if (!ok)
        set_error(error, "\"lengths\" must be an array of one length for each link");
    return ok;
}

Linkage *linkage_from_json(const JsonValue *root, GError **error)
{
    Linkage *linkage = g_new0(Linkage, 1);
    linkage->joints = g_array_new(FALSE, FALSE, sizeof(Joint));
    g_array_set_clear_func(linkage->joints, clear_joint);
    linkage->links = g_array_new(FALSE, FALSE, sizeof(Link));
    linkage->turns = g_array_new(FALSE, FALSE, sizeof(Turn));
    linkage->lengths = g_array_new(FALSE, FALSE, sizeof(double));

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
         read_lengths(linkage, json_member(root, "lengths"), error) &&
         read_driver(linkage, json_member(root, "driver"), error) &&
         read_turns(linkage, json_member(root, "counterclockwise"), error);

    if (ok) {
        linkage->units = units ? g_strdup(units->string) : NULL;
    } else {
        linkage_free(linkage);
        linkage = NULL;
    }
    return linkage;
}

Linkage *linkage_load(const char *path, GError **error)
{
    JsonValue *root = json_parse_file(path, error);
    if (!root)
        return NULL;

    Linkage *linkage = linkage_from_json(root, error);
    if (!linkage)
        g_prefix_error(error, "%s: ", path);
    json_free(root);
    return linkage;
}

static JsonValue *joint_names(const Linkage *linkage, const guint *joints, guint count)
{
    JsonValue *names = json_new(JSON_ARRAY);
    for (guint i = 0; i < count; i++)
        json_append(names, json_new_string(g_array_index(linkage->joints, Joint, joints[i]).name));
    return names;
}

JsonValue *linkage_to_json(const Linkage *linkage)
{
    JsonValue *root = json_new(JSON_OBJECT);
    if (linkage->units)
        json_set(root, "units", json_new_string(linkage->units));

    JsonValue *joints = json_set(root, "joints", json_new(JSON_OBJECT));
    JsonValue *fixed = json_set(root, "fixed", json_new(JSON_ARRAY));
    for (guint i = 0; i < linkage->joints->len; i++) {
        const Joint *joint = &g_array_index(linkage->joints, Joint, i);
        JsonValue *position = json_set(joints, joint->name, json_new(JSON_ARRAY));
        json_append(position, json_new_number(joint->x));
        json_append(position, json_new_number(joint->y));
        if (joint->fixed)
            json_append(fixed, json_new_string(joint->name));
    }

    JsonValue *links = json_set(root, "links", json_new(JSON_ARRAY));
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        json_append(links, joint_names(linkage, (guint[]){link->a, link->b}, 2));
    }
    if (linkage->lengths->len) {
        JsonValue *lengths = json_set(root, "lengths", json_new(JSON_ARRAY));
        for (guint i = 0; i < linkage->lengths->len; i++)
            json_append(lengths, json_new_number(g_array_index(linkage->lengths, double, i)));
    }
    if (linkage->has_driver)
        json_set(root, "driver",
                 joint_names(linkage, (guint[]){linkage->driver.a, linkage->driver.b}, 2));

    if (linkage->turns->len) {
        JsonValue *turns = json_set(root, "counterclockwise", json_new(JSON_ARRAY));
        for (guint i = 0; i < linkage->turns->len; i++) {
            const Turn *turn = &g_array_index(linkage->turns, Turn, i);
            json_append(turns, joint_names(linkage, (guint[]){turn->a, turn->b, turn->c}, 3));
        }
    }
    return root;
}

void linkage_free(Linkage *linkage)
{
    if (!linkage)
        return;
    g_free(linkage->units);
    g_array_free(linkage->joints, TRUE);
    g_array_free(linkage->links, TRUE);
    g_array_free(linkage->turns, TRUE);
    g_array_free(linkage->lengths, TRUE);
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
