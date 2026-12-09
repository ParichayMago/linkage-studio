#include "document.h"

#include <math.h>

#define DEGREE (G_PI / 180)

static void clear_point(gpointer data)
{
    SavedPoint *point = data;
    g_free(point->color);
    if (point->path)
        g_array_free(point->path, TRUE);
}

static SavedTraces *new_saved_traces(void)
{
    SavedTraces *saved = g_new0(SavedTraces, 1);
    saved->points = g_array_new(FALSE, FALSE, sizeof(SavedPoint));
    saved->curves = g_array_new(FALSE, FALSE, sizeof(SavedPoint));
    g_array_set_clear_func(saved->points, clear_point);
    g_array_set_clear_func(saved->curves, clear_point);
    return saved;
}

/* What a trace holds of its point, with a copy of the colour name. */
static SavedPoint save_point(const Trace *trace, const char *color)
{
    guint length;
    const Point *path = trace_path(trace, &length);
    SavedPoint point = {trace_along(trace), g_strdup(color),
                        g_array_sized_new(FALSE, FALSE, sizeof(Point), length)};
    g_array_append_vals(point.path, path, length);
    return point;
}

SavedTraces *saved_traces_new(Trace *const *traces, const char *const *colors, guint count,
                              double crank_angle)
{
    SavedTraces *saved = new_saved_traces();
    TraceAngles angles = trace_angles(traces[0]);

    saved->crank = crank_angle;
    /* The crank may be a rounding error past an end of the path, as when it
       is back against a limit: the path covers where it is all the same. */
    saved->drawn_low = fmin(angles.low, crank_angle);
    saved->drawn_high = fmax(angles.high, crank_angle);
    if (angles.high - angles.low >= TRACE_FULL_TURN) {
        /* A path that has closed covers every angle, and the crank may be
           turns away from the ones it was drawn at: half a turn each way
           from where the crank is says as much. */
        saved->drawn_low = crank_angle - G_PI;
        saved->drawn_high = crank_angle + G_PI;
    }
    saved->visited_low = angles.visited_low;
    saved->visited_high = angles.visited_high;

    guint length;
    const LinkPose *poses = trace_poses(traces[0], &length);
    saved->poses = g_array_sized_new(FALSE, FALSE, sizeof(LinkPose), length);
    g_array_append_vals(saved->poses, poses, length);
    for (guint i = 0; i < count; i++) {
        SavedPoint point = save_point(traces[i], colors[i]);
        g_array_append_val(saved->points, point);
    }
    return saved;
}

void saved_traces_add_curve(SavedTraces *saved, const Trace *curve)
{
    SavedPoint point = save_point(curve, NULL);
    g_array_append_val(saved->curves, point);
}

void saved_traces_free(SavedTraces *saved)
{
    if (!saved)
        return;
    g_array_free(saved->points, TRUE);
    g_array_free(saved->curves, TRUE);
    if (saved->poses)
        g_array_free(saved->poses, TRUE);
    g_free(saved);
}

void saved_traces_restore(const SavedTraces *saved, Trace *const *traces, Kinematics *kinematics)
{
    /* From the file's count of the crank's angle to the kinematics' own. */
    double shift = kinematics_crank_angle(kinematics) - saved->crank;

    double low = saved->drawn_low + shift, high = saved->drawn_high + shift;

    for (guint i = 0; i < saved->points->len; i++) {
        trace_move(traces[i], g_array_index(saved->points, SavedPoint, i).along);
        if (saved->poses)
            trace_set_poses(traces[i], (const LinkPose *)saved->poses->data, saved->poses->len,
                            low, high);
    }
    if (!saved->poses)
        kinematics_revisit(kinematics, low, high);
    for (guint i = 0; i < saved->points->len; i++)
        trace_set_visited(traces[i], saved->visited_low + shift, saved->visited_high + shift);
}

static void set_error(GError **error, const char *format, ...) G_GNUC_PRINTF(2, 3);

static void set_error(GError **error, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    char *message = g_strdup_vprintf(format, args);
    va_end(args);
    g_set_error_literal(error, g_quark_from_static_string("document"), 0, message);
    g_free(message);
}

static gboolean read_number(const JsonValue *value, double *number)
{
    if (!value || value->type != JSON_NUMBER || !isfinite(value->number))
        return FALSE;
    *number = value->number;
    return TRUE;
}

/* Reads a pair of crank angles in degrees, the lower first, into radians. */
static gboolean read_angles(const JsonValue *pair, double *low, double *high)
{
    if (!pair || pair->type != JSON_ARRAY || pair->items->len != 2 ||
        !read_number(g_ptr_array_index(pair->items, 0), low) ||
        !read_number(g_ptr_array_index(pair->items, 1), high) || *low > *high)
        return FALSE;
    *low *= DEGREE;
    *high *= DEGREE;
    return TRUE;
}

/* Whether the crank is among the angles the paths cover, which are
   stretched to it when it is a rounding error past an end of them: a trace
   leaves its path as it is there, and files have been written that way. */
static gboolean take_in_crank(double *low, double *high, double crank)
{
    if (crank < *low - TRACE_NEW_GROUND || crank > *high + TRACE_NEW_GROUND)
        return FALSE;
    *low = fmin(*low, crank);
    *high = fmax(*high, crank);
    return TRUE;
}

/* Reads how far along the link a traced point or a curve is. */
static gboolean read_along(const JsonValue *item, double *along)
{
    return read_number(json_member(item, "along"), along) && *along >= 0 && *along <= 1;
}

/* Reads how the link lay at each crank angle the paths cover, which a file
   need not say. */
static gboolean read_poses(const JsonValue *ends, GArray **poses, GError **error)
{
    if (!ends)
        return TRUE;
    gboolean ok = ends->type == JSON_ARRAY && ends->items->len > 0;
    GArray *read = g_array_new(FALSE, FALSE, sizeof(LinkPose));
    for (guint i = 0; ok && i < ends->items->len; i++) {
        const JsonValue *item = g_ptr_array_index(ends->items, i);
        LinkPose pose;
        ok = item->type == JSON_ARRAY && item->items->len == 4 &&
             read_number(g_ptr_array_index(item->items, 0), &pose.a.x) &&
             read_number(g_ptr_array_index(item->items, 1), &pose.a.y) &&
             read_number(g_ptr_array_index(item->items, 2), &pose.b.x) &&
             read_number(g_ptr_array_index(item->items, 3), &pose.b.y);
        if (ok)
            g_array_append_val(read, pose);
    }
    if (!ok) {
        set_error(error, "\"ends\" in \"traces\" must be a non-empty array of [x, y, x, y], "
                         "where the two ends of the link were at each crank angle");
        g_array_free(read, TRUE);
        return FALSE;
    }
    *poses = read;
    return TRUE;
}

/* Reads the curves dropped on the link, which a file need not have. */
static gboolean read_curves(const JsonValue *curves, GArray *saved, GError **error)
{
    if (!curves)
        return TRUE;
    if (curves->type != JSON_ARRAY) {
        set_error(error, "\"curves\" in \"traces\" must be an array of dropped curves");
        return FALSE;
    }
    for (guint i = 0; i < curves->items->len; i++) {
        SavedPoint curve = {0};
        if (!read_along(g_ptr_array_index(curves->items, i), &curve.along)) {
            set_error(error, "dropped curve %u must give \"along\", from 0 to 1", i + 1);
            return FALSE;
        }
        g_array_append_val(saved, curve);
    }
    return TRUE;
}

static SavedTraces *read_traces(const JsonValue *traces, GError **error)
{
    SavedTraces *saved = new_saved_traces();
    const JsonValue *points = json_member(traces, "points");

    if (traces->type != JSON_OBJECT) {
        set_error(error, "\"traces\" must be an object");
    } else if (!read_number(json_member(traces, "crank"), &saved->crank)) {
        set_error(error, "\"traces\" must give \"crank\", the crank's angle in degrees");
    } else if (!read_angles(json_member(traces, "drawn"), &saved->drawn_low, &saved->drawn_high) ||
               !take_in_crank(&saved->drawn_low, &saved->drawn_high, saved->crank * DEGREE)) {
        set_error(error, "\"traces\" must give \"drawn\", the crank angles [from, to] in degrees "
                         "that the paths cover, with \"crank\" among them");
    } else if (!read_angles(json_member(traces, "visited"), &saved->visited_low,
                            &saved->visited_high)) {
        set_error(error, "\"traces\" must give \"visited\", the crank angles [from, to] in "
                         "degrees that the crank has been turned to");
    } else if (!points || points->type != JSON_ARRAY || points->items->len == 0) {
        set_error(error, "\"traces\" must give \"points\", a non-empty array of traced points");
    } else {
        for (guint i = 0; i < points->items->len; i++) {
            const JsonValue *item = g_ptr_array_index(points->items, i);
            const JsonValue *color = json_member(item, "color");
            SavedPoint point = {0};

            if (!read_along(item, &point.along)) {
                set_error(error, "traced point %u must give \"along\", from 0 to 1", i + 1);
                break;
            }
            if (!color || color->type != JSON_STRING) {
                set_error(error, "traced point %u must give \"color\", the name of one", i + 1);
                break;
            }
            point.color = g_strdup(color->string);
            g_array_append_val(saved->points, point);
        }
        if (saved->points->len == points->items->len &&
            read_poses(json_member(traces, "ends"), &saved->poses, error) &&
            read_curves(json_member(traces, "curves"), saved->curves, error)) {
            saved->crank *= DEGREE;
            return saved;
        }
    }
    saved_traces_free(saved);
    return NULL;
}

Linkage *document_load(const char *path, SavedTraces **traces, GError **error)
{
    JsonValue *root = json_parse_file(path, error);
    if (!root)
        return NULL;

    Linkage *linkage = linkage_from_json(root, error);
    const JsonValue *member = json_member(root, "traces");
    *traces = NULL;
    if (linkage && member && !(*traces = read_traces(member, error))) {
        linkage_free(linkage);
        linkage = NULL;
    }
    if (!linkage)
        g_prefix_error(error, "%s: ", path);
    json_free(root);
    return linkage;
}

static JsonValue *angles_to_json(double low, double high)
{
    JsonValue *pair = json_new(JSON_ARRAY);
    json_append(pair, json_new_number(low / DEGREE));
    json_append(pair, json_new_number(high / DEGREE));
    return pair;
}

static JsonValue *path_to_json(const GArray *path)
{
    JsonValue *pairs = json_new(JSON_ARRAY);
    for (guint i = 0; path && i < path->len; i++) {
        const Point *at = &g_array_index(path, Point, i);
        JsonValue *pair = json_append(pairs, json_new(JSON_ARRAY));
        json_append(pair, json_new_number(at->x));
        json_append(pair, json_new_number(at->y));
    }
    return pairs;
}

static JsonValue *traces_to_json(const SavedTraces *saved)
{
    JsonValue *traces = json_new(JSON_OBJECT);
    /* Counted so that the crank is within half a turn of +x, as the viewer
       shows it, however many turns it has made. */
    double turns = 2 * G_PI * round(saved->crank / (2 * G_PI));

    json_set(traces, "crank", json_new_number((saved->crank - turns) / DEGREE));
    json_set(traces, "drawn",
             angles_to_json(saved->drawn_low - turns, saved->drawn_high - turns));
    json_set(traces, "visited",
             angles_to_json(saved->visited_low - turns, saved->visited_high - turns));

    if (saved->poses) {
        JsonValue *ends = json_set(traces, "ends", json_new(JSON_ARRAY));
        for (guint i = 0; i < saved->poses->len; i++) {
            const LinkPose *pose = &g_array_index(saved->poses, LinkPose, i);
            JsonValue *item = json_append(ends, json_new(JSON_ARRAY));
            json_append(item, json_new_number(pose->a.x));
            json_append(item, json_new_number(pose->a.y));
            json_append(item, json_new_number(pose->b.x));
            json_append(item, json_new_number(pose->b.y));
        }
    }

    JsonValue *points = json_set(traces, "points", json_new(JSON_ARRAY));
    for (guint i = 0; i < saved->points->len; i++) {
        const SavedPoint *point = &g_array_index(saved->points, SavedPoint, i);
        JsonValue *item = json_append(points, json_new(JSON_OBJECT));

        json_set(item, "along", json_new_number(point->along));
        json_set(item, "color", json_new_string(point->color));
        json_set(item, "path", path_to_json(point->path));
    }
    if (saved->curves->len) {
        JsonValue *curves = json_set(traces, "curves", json_new(JSON_ARRAY));
        for (guint i = 0; i < saved->curves->len; i++) {
            const SavedPoint *curve = &g_array_index(saved->curves, SavedPoint, i);
            JsonValue *item = json_append(curves, json_new(JSON_OBJECT));

            json_set(item, "along", json_new_number(curve->along));
            json_set(item, "path", path_to_json(curve->path));
        }
    }
    return traces;
}

gboolean document_save(const char *path, const Linkage *linkage, const SavedTraces *traces,
                       GError **error)
{
    JsonValue *root = linkage_to_json(linkage);
    if (traces)
        json_set(root, "traces", traces_to_json(traces));

    char *text = json_write(root);
    gboolean saved = g_file_set_contents(path, text, -1, error);
    g_free(text);
    json_free(root);
    return saved;
}
