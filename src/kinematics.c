#include "kinematics.h"

#include <math.h>

/* Largest crank movement solved in one go: a quarter of a degree. Small
   steps keep a narrow unreachable range from being stepped over, and give
   watchers enough poses to draw a smooth path from. */
#define STEP (G_PI / 720)

/* A joint held by links to two joints placed before it. */
typedef struct {
    guint joint, a, b;
    double length_a, length_b;
    double side; /* +1 when the joint is left of a->b, -1 when right */
} Dyad;

struct Kinematics {
    Linkage *linkage;
    guint pivot, end;
    double radius, angle;
    GArray *dyads;    /* in the order they must be solved */
    double *lengths;  /* length of each link as loaded */
    double tolerance; /* how far a link may be from its length */
    Point *candidate; /* per joint: the pose being tried */
    Bounds reach;
    KinematicsPoseFunc watcher;
    gpointer watcher_data;
};

static Joint *joint_at(const Linkage *linkage, guint index)
{
    return &g_array_index(linkage->joints, Joint, index);
}

static void set_error(GError **error, const char *format, ...) G_GNUC_PRINTF(2, 3);

static void set_error(GError **error, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    char *message = g_strdup_vprintf(format, args);
    va_end(args);
    g_set_error_literal(error, g_quark_from_static_string("kinematics"), 0, message);
    g_free(message);
}

/* Finds two distinct placed joints linked to `joint`. */
static gboolean find_holders(const Linkage *linkage, const gboolean *placed, guint joint,
                             guint *first, guint *second)
{
    gboolean have_first = FALSE;
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        guint other;
        if (link->a == joint)
            other = link->b;
        else if (link->b == joint)
            other = link->a;
        else
            continue;
        if (other == joint || !placed[other])
            continue;
        if (!have_first) {
            *first = other;
            have_first = TRUE;
        } else if (other != *first) {
            *second = other;
            return TRUE;
        }
    }
    return FALSE;
}

/* Orders the moving joints so each follows the two joints that hold it. */
static gboolean plan_dyads(Kinematics *k, GError **error)
{
    const Linkage *linkage = k->linkage;
    guint count = linkage->joints->len;
    gboolean *placed = g_new(gboolean, count);
    for (guint i = 0; i < count; i++)
        placed[i] = joint_at(linkage, i)->fixed || i == k->end;

    gboolean progress = TRUE;
    while (progress) {
        progress = FALSE;
        for (guint i = 0; i < count; i++) {
            Dyad dyad = {.joint = i};
            if (placed[i] || !find_holders(linkage, placed, i, &dyad.a, &dyad.b))
                continue;
            const Joint *joint = joint_at(linkage, i);
            const Joint *a = joint_at(linkage, dyad.a), *b = joint_at(linkage, dyad.b);
            double cross = (b->x - a->x) * (joint->y - a->y) - (b->y - a->y) * (joint->x - a->x);
            dyad.length_a = hypot(joint->x - a->x, joint->y - a->y);
            dyad.length_b = hypot(joint->x - b->x, joint->y - b->y);
            dyad.side = cross < 0 ? -1 : 1;
            g_array_append_val(k->dyads, dyad);
            placed[i] = TRUE;
            progress = TRUE;
        }
    }

    gboolean complete = TRUE;
    for (guint i = 0; i < count && complete; i++) {
        if (!placed[i]) {
            set_error(error, "joint \"%s\" is not held by links to two joints the driver places",
                      joint_at(linkage, i)->name);
            complete = FALSE;
        }
    }
    g_free(placed);
    return complete;
}

/* Works out the pose for a crank angle into k->candidate. Fails when the
   links cannot reach it. */
static gboolean solve(Kinematics *k, double angle)
{
    const Linkage *linkage = k->linkage;
    Point *pose = k->candidate;

    for (guint i = 0; i < linkage->joints->len; i++) {
        pose[i].x = joint_at(linkage, i)->x;
        pose[i].y = joint_at(linkage, i)->y;
    }
    pose[k->end].x = pose[k->pivot].x + k->radius * cos(angle);
    pose[k->end].y = pose[k->pivot].y + k->radius * sin(angle);

    for (guint i = 0; i < k->dyads->len; i++) {
        const Dyad *dyad = &g_array_index(k->dyads, Dyad, i);
        Point a = pose[dyad->a], b = pose[dyad->b];
        double dx = b.x - a.x, dy = b.y - a.y;
        double distance = hypot(dx, dy);
        if (distance == 0)
            return FALSE;

        /* The joint is where the circles around a and b cross: `along` from
           a towards b, then `height` out to the joint's side. */
        double along = (dyad->length_a * dyad->length_a - dyad->length_b * dyad->length_b +
                        distance * distance) / (2 * distance);
        double height_squared = dyad->length_a * dyad->length_a - along * along;
        if (height_squared < -k->tolerance * k->tolerance)
            return FALSE;
        double height = dyad->side * sqrt(fmax(height_squared, 0));
        pose[dyad->joint].x = a.x + (along * dx - height * dy) / distance;
        pose[dyad->joint].y = a.y + (along * dy + height * dx) / distance;
    }

    /* Links the dyads did not use, such as a brace that makes the linkage
       rigid, must keep their length too. */
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        double length = hypot(pose[link->a].x - pose[link->b].x, pose[link->a].y - pose[link->b].y);
        if (fabs(length - k->lengths[i]) > k->tolerance)
            return FALSE;
    }
    return TRUE;
}

static void commit(Kinematics *k, double angle)
{
    for (guint i = 0; i < k->linkage->joints->len; i++) {
        joint_at(k->linkage, i)->x = k->candidate[i].x;
        joint_at(k->linkage, i)->y = k->candidate[i].y;
    }
    k->angle = angle;
    if (k->watcher)
        k->watcher(angle, k->watcher_data);
}

double kinematics_turn_crank(Kinematics *k, double delta)
{
    double start = k->angle;
    int steps = (int)ceil(fabs(delta) / STEP);

    for (int i = 1; i <= steps; i++) {
        double angle = start + delta * i / steps;
        if (solve(k, angle)) {
            commit(k, angle);
            continue;
        }
        /* The limit is between the last pose and this one; close in on it. */
        double reachable = k->angle, unreachable = angle;
        for (int j = 0; j < 40; j++) {
            double middle = (reachable + unreachable) / 2;
            if (solve(k, middle))
                reachable = middle;
            else
                unreachable = middle;
        }
        if (solve(k, reachable))
            commit(k, reachable);
        break;
    }
    return k->angle - start;
}

static void include_pose(Kinematics *k)
{
    Bounds pose = linkage_bounds(k->linkage);
    k->reach.min_x = fmin(k->reach.min_x, pose.min_x);
    k->reach.min_y = fmin(k->reach.min_y, pose.min_y);
    k->reach.max_x = fmax(k->reach.max_x, pose.max_x);
    k->reach.max_y = fmax(k->reach.max_y, pose.max_y);
}

/* Turns the crank one way until it stops or comes full circle, growing the
   reach around every pose on the way. Returns whether it came full circle. */
static gboolean sweep(Kinematics *k, double direction)
{
    int full_circle = (int)lround(2 * G_PI / STEP);
    for (int i = 0; i < full_circle; i++) {
        double turned = kinematics_turn_crank(k, direction * STEP);
        include_pose(k);
        if (fabs(turned) < STEP / 2)
            return FALSE;
    }
    return TRUE;
}

static void measure_reach(Kinematics *k)
{
    guint count = k->linkage->joints->len;
    double home_angle = k->angle;
    Point *home = g_new(Point, count);
    for (guint i = 0; i < count; i++) {
        home[i].x = joint_at(k->linkage, i)->x;
        home[i].y = joint_at(k->linkage, i)->y;
    }

    k->reach = linkage_bounds(k->linkage);
    for (int direction = 1; direction >= -1; direction -= 2) {
        gboolean full_circle = sweep(k, direction);
        for (guint i = 0; i < count; i++) {
            joint_at(k->linkage, i)->x = home[i].x;
            joint_at(k->linkage, i)->y = home[i].y;
        }
        k->angle = home_angle;
        if (full_circle)
            break;
    }
    g_free(home);
}

Kinematics *kinematics_new(Linkage *linkage, GError **error)
{
    if (!linkage->has_driver) {
        set_error(error, "the file names no driver link");
        return NULL;
    }

    guint pivot = linkage->driver.a, end = linkage->driver.b;
    if (!joint_at(linkage, pivot)->fixed) {
        pivot = linkage->driver.b;
        end = linkage->driver.a;
    }
    const Joint *pivot_joint = joint_at(linkage, pivot), *end_joint = joint_at(linkage, end);
    if (!pivot_joint->fixed || end_joint->fixed) {
        set_error(error, "the driver link must join one fixed joint and one moving joint");
        return NULL;
    }
    double radius = hypot(end_joint->x - pivot_joint->x, end_joint->y - pivot_joint->y);
    if (radius == 0) {
        set_error(error, "the driver link has no length");
        return NULL;
    }

    Kinematics *k = g_new0(Kinematics, 1);
    k->linkage = linkage;
    k->pivot = pivot;
    k->end = end;
    k->radius = radius;
    k->angle = atan2(end_joint->y - pivot_joint->y, end_joint->x - pivot_joint->x);
    k->dyads = g_array_new(FALSE, FALSE, sizeof(Dyad));
    k->lengths = g_new(double, linkage->links->len);
    k->candidate = g_new(Point, linkage->joints->len);

    double longest = radius;
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        const Joint *a = joint_at(linkage, link->a), *b = joint_at(linkage, link->b);
        k->lengths[i] = hypot(a->x - b->x, a->y - b->y);
        longest = fmax(longest, k->lengths[i]);
    }
    k->tolerance = 1e-6 * longest;

    if (!plan_dyads(k, error)) {
        kinematics_free(k);
        return NULL;
    }
    measure_reach(k);
    return k;
}

void kinematics_free(Kinematics *k)
{
    if (!k)
        return;
    g_array_free(k->dyads, TRUE);
    g_free(k->lengths);
    g_free(k->candidate);
    g_free(k);
}

guint kinematics_crank_pivot(const Kinematics *k)
{
    return k->pivot;
}

guint kinematics_crank_end(const Kinematics *k)
{
    return k->end;
}

double kinematics_crank_angle(const Kinematics *k)
{
    return k->angle;
}

Bounds kinematics_reach(const Kinematics *k)
{
    return k->reach;
}

gboolean kinematics_coupler(const Kinematics *k, Link *coupler)
{
    const Linkage *linkage = k->linkage;
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        guint other;
        if (link->a == k->end)
            other = link->b;
        else if (link->b == k->end)
            other = link->a;
        else
            continue;
        if (other != k->end && !joint_at(linkage, other)->fixed) {
            coupler->a = k->end;
            coupler->b = other;
            return TRUE;
        }
    }
    return FALSE;
}

void kinematics_watch(Kinematics *k, KinematicsPoseFunc func, gpointer user_data)
{
    k->watcher = func;
    k->watcher_data = user_data;
}
