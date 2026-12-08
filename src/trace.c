#include "trace.h"

/* Radians of crank. Coming back to an end of the path can land a rounding
   error past it, which is not new ground. */
#define NEW_GROUND 1e-9

/* Where the link's two joints were at one crank angle. */
typedef struct {
    Point a, b;
} LinkPose;

struct Trace {
    const Linkage *linkage;
    guint a, b;
    double along;
    /* The link is recorded rather than the point, so that the path of any
       point along it can be drawn over the crank angles already visited. */
    GArray *poses;    /* LinkPose, in crank-angle order */
    GArray *path;     /* Point: the traced point at each of `poses` */
    double low, high; /* crank angles at the two ends of `poses` */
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
    Point point = {pose.a.x + (pose.b.x - pose.a.x) * trace->along,
                   pose.a.y + (pose.b.y - pose.a.y) * trace->along};
    return point;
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
    trace->low = trace->high = crank_angle;

    LinkPose pose = current_pose(trace);
    Point point = point_on(trace, pose);
    g_array_append_val(trace->poses, pose);
    g_array_append_val(trace->path, point);
    return trace;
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
    if (trace->high - trace->low >= 2 * G_PI)
        return;

    LinkPose pose = current_pose(trace);
    Point point = point_on(trace, pose);
    if (crank_angle > trace->high + NEW_GROUND) {
        g_array_append_val(trace->poses, pose);
        g_array_append_val(trace->path, point);
        trace->high = crank_angle;
    } else if (crank_angle < trace->low - NEW_GROUND) {
        g_array_prepend_val(trace->poses, pose);
        g_array_prepend_val(trace->path, point);
        trace->low = crank_angle;
    }
}

const Point *trace_path(const Trace *trace, guint *count)
{
    *count = trace->path->len;
    return (const Point *)trace->path->data;
}
