#include "trace.h"

#include <math.h>

struct Trace {
    const Linkage *linkage;
    guint a, b;
    double along;
    /* The link is recorded rather than the point, so that the path of any
       point along it can be drawn over the crank angles already visited. */
    GArray *poses;    /* LinkPose, in crank-angle order */
    GArray *path;     /* Point: the traced point at each of `poses` */
    double low, high; /* crank angles at the two ends of `poses` */
    /* The crank angles visited. The same as low and high until
       trace_restart, after which the path may cover less. */
    double visited_low, visited_high;
};

static LinkPose current_pose(const Trace *trace)
{
    const Joint *a = &g_array_index(trace->linkage->joints, Joint, trace->a);
    const Joint *b = &g_array_index(trace->linkage->joints, Joint, trace->b);
    LinkPose pose = {{a->x, a->y}, {b->x, b->y}};
    return pose;
}

static Point point_on(const Trace *trace, LinkPose pose)
{
    /* Written so that a point at an end of the link is on the joint there
       exactly, with no rounding. */
    double along = trace->along;
    Point point = {pose.a.x * (1 - along) + pose.b.x * along,
                   pose.a.y * (1 - along) + pose.b.y * along};
    return point;
}

/* Begins the path afresh at the current pose. */
static void start_path(Trace *trace, double crank_angle)
{
    LinkPose pose = current_pose(trace);
    Point point = point_on(trace, pose);

    g_array_set_size(trace->poses, 0);
    g_array_set_size(trace->path, 0);
    g_array_append_val(trace->poses, pose);
    g_array_append_val(trace->path, point);
    trace->low = trace->high = crank_angle;
}

void trace_clear(Trace *trace, double crank_angle)
{
    trace->visited_low = trace->visited_high = crank_angle;
    start_path(trace, crank_angle);
}

Trace *trace_new(const Linkage *linkage, guint a, guint b, double along, double crank_angle)
{
    Trace *trace = g_new0(Trace, 1);
    trace->linkage = linkage;
    trace->a = a;
    trace->b = b;
    trace->along = along;
    trace->poses = g_array_new(FALSE, FALSE, sizeof(LinkPose));
    trace->path = g_array_new(FALSE, FALSE, sizeof(Point));
    trace_clear(trace, crank_angle);
    return trace;
}

gboolean trace_restart(Trace *trace, double crank_angle, double *low, double *high)
{
    start_path(trace, crank_angle);

    if (trace->visited_high - trace->visited_low >= TRACE_FULL_TURN) {
        /* Every angle has been visited: this one, and half a turn each way. */
        trace->visited_low = crank_angle - G_PI;
        trace->visited_high = crank_angle + G_PI;
    } else if (crank_angle < trace->visited_low - TRACE_NEW_GROUND ||
               crank_angle > trace->visited_high + TRACE_NEW_GROUND) {
        return FALSE;
    }
    *low = trace->visited_low;
    *high = trace->visited_high;
    return TRUE;
}

TraceAngles trace_angles(const Trace *trace)
{
    TraceAngles angles = {trace->low, trace->high, trace->visited_low, trace->visited_high};
    return angles;
}

const LinkPose *trace_poses(const Trace *trace, guint *count)
{
    *count = trace->poses->len;
    return (const LinkPose *)trace->poses->data;
}

void trace_set_poses(Trace *trace, const LinkPose *poses, guint count, double low, double high)
{
    g_array_set_size(trace->poses, 0);
    g_array_append_vals(trace->poses, poses, count);
    g_array_set_size(trace->path, count);
    trace->low = low;
    trace->high = high;
    trace_move(trace, trace->along);
}

void trace_set_visited(Trace *trace, double low, double high)
{
    trace->visited_low = low;
    trace->visited_high = high;
}

void trace_free(Trace *trace)
{
    if (!trace)
        return;
    g_array_free(trace->poses, TRUE);
    g_array_free(trace->path, TRUE);
    g_free(trace);
}

double trace_along(const Trace *trace)
{
    return trace->along;
}

double trace_snap_to_ends(double along, double reach)
{
    reach = fmin(reach, 0.25);
    if (along <= reach)
        return 0;
    if (along >= 1 - reach)
        return 1;
    return along;
}

Trace *trace_copy(const Trace *trace, double along)
{
    Trace *copy = g_new(Trace, 1);
    *copy = *trace;
    copy->poses = g_array_copy(trace->poses);
    copy->path = g_array_copy(trace->path);
    trace_move(copy, along);
    return copy;
}

void trace_move(Trace *trace, double along)
{
    trace->along = along;
    for (guint i = 0; i < trace->poses->len; i++)
        g_array_index(trace->path, Point, i) =
            point_on(trace, g_array_index(trace->poses, LinkPose, i));
}

Point trace_point(const Trace *trace)
{
    return point_on(trace, current_pose(trace));
}

void trace_record(Trace *trace, double crank_angle)
{
    /* After a full turn the curve has closed on itself. */
    if (trace->high - trace->low >= TRACE_FULL_TURN)
        return;

    LinkPose pose = current_pose(trace);
    Point point = point_on(trace, pose);
    if (crank_angle > trace->high + TRACE_NEW_GROUND) {
        g_array_append_val(trace->poses, pose);
        g_array_append_val(trace->path, point);
        trace->high = crank_angle;
    } else if (crank_angle < trace->low - TRACE_NEW_GROUND) {
        g_array_prepend_val(trace->poses, pose);
        g_array_prepend_val(trace->path, point);
        trace->low = crank_angle;
    }

    /* Beyond what was visited before, everything on the path has been
       visited now. */
    if (crank_angle > trace->visited_high + TRACE_NEW_GROUND ||
        crank_angle < trace->visited_low - TRACE_NEW_GROUND) {
        trace->visited_low = fmin(trace->visited_low, trace->low);
        trace->visited_high = fmax(trace->visited_high, trace->high);
    }
}

const Point *trace_path(const Trace *trace, guint *count)
{
    *count = trace->path->len;
    return (const Point *)trace->path->data;
}
