#include "kinematics.h"

#include <math.h>
#include <string.h>

/* Largest crank movement solved in one go: a quarter of a degree. Small
   steps keep a narrow unreachable range from being stepped over, and give
   watchers enough poses to draw a smooth path from. */
#define STEP (G_PI / 720)

/* A joint held by links to two joints placed before it. */
typedef struct {
    guint joint, a, b;
    guint link_a, link_b; /* the links that hold it to a and to b */
    double side;          /* +1 when the joint is left of a->b, -1 when right */
} Dyad;

struct Kinematics {
    Linkage *linkage;
    guint pivot, end;
    gboolean has_crank_link; /* the driver is one of the linkage's links */
    guint crank_link;        /* which one; it sets the radius */
    double radius, angle;
    /* Where the crank was last turned to. A change of lengths can leave the
       crank short of this angle; later changes still aim for it. */
    double wanted;
    GArray *dyads;    /* in the order they must be solved */
    double *lengths;  /* length of each link */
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

/* Finds two distinct placed joints linked to `joint`, and the links to them. */
static gboolean find_holders(const Linkage *linkage, const gboolean *placed, guint joint,
                             guint *first, guint *first_link, guint *second, guint *second_link)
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
            *first_link = i;
            have_first = TRUE;
        } else if (other != *first) {
            *second = other;
            *second_link = i;
            return TRUE;
        }
    }
    return FALSE;
}

/* The side of its holders that the file puts a dyad's joint on, or
   `otherwise` when the file does not say. */
static double side_on_file(const Linkage *linkage, const Dyad *dyad, double otherwise)
{
    for (guint i = 0; i < linkage->turns->len; i++) {
        const Turn *turn = &g_array_index(linkage->turns, Turn, i);
        if (turn->c != dyad->joint)
            continue;
        if (turn->a == dyad->a && turn->b == dyad->b)
            return 1;
        if (turn->a == dyad->b && turn->b == dyad->a)
            return -1;
    }
    return otherwise;
}

/* Sets down the side each dyad's joint is on, which it keeps from now on,
   for a file to hold. */
static void note_sides(Kinematics *k)
{
    GArray *turns = k->linkage->turns;
    g_array_set_size(turns, 0);
    for (guint i = 0; i < k->dyads->len; i++) {
        const Dyad *dyad = &g_array_index(k->dyads, Dyad, i);
        Turn turn = {dyad->a, dyad->b, dyad->joint};
        if (dyad->side < 0) {
            turn.a = dyad->b;
            turn.b = dyad->a;
        }
        g_array_append_val(turns, turn);
    }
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
            if (placed[i] ||
                !find_holders(linkage, placed, i, &dyad.a, &dyad.link_a, &dyad.b, &dyad.link_b))
                continue;
            const Joint *joint = joint_at(linkage, i);
            const Joint *a = joint_at(linkage, dyad.a), *b = joint_at(linkage, dyad.b);
            double cross = (b->x - a->x) * (joint->y - a->y) - (b->y - a->y) * (joint->x - a->x);
            dyad.side = cross < 0 ? -1 : 1;
            /* On the line from a to b, as near as the links are held to
               their lengths, the sign is only rounding: the file may say. */
            if (fabs(cross) <= k->tolerance * hypot(b->x - a->x, b->y - a->y))
                dyad.side = side_on_file(linkage, &dyad, dyad.side);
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
        double length_a = k->lengths[dyad->link_a], length_b = k->lengths[dyad->link_b];
        double along = (length_a * length_a - length_b * length_b + distance * distance) /
                       (2 * distance);
        double height_squared = length_a * length_a - along * along;
        /* Written so that lengths too large to work with, which come out as
           not-a-number, count as out of reach. */
        if (!(height_squared >= -k->tolerance * k->tolerance))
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
        if (!(fabs(length - k->lengths[i]) <= k->tolerance))
            return FALSE;
    }
    return TRUE;
}

/* Moves the linkage into the pose in k->candidate, solved for `angle`. */
static void place(Kinematics *k, double angle)
{
    for (guint i = 0; i < k->linkage->joints->len; i++) {
        joint_at(k->linkage, i)->x = k->candidate[i].x;
        joint_at(k->linkage, i)->y = k->candidate[i].y;
    }
    k->angle = angle;
}

static void commit(Kinematics *k, double angle)
{
    place(k, angle);
    if (k->watcher)
        k->watcher(angle, k->watcher_data);
}

/* Closes in on the last crank angle the links allow between one they do and
   one they do not. */
static double last_reachable(Kinematics *k, double reachable, double unreachable)
{
    for (int i = 0; i < 40; i++) {
        double middle = (reachable + unreachable) / 2;
        if (solve(k, middle))
            reachable = middle;
        else
            unreachable = middle;
    }
    return reachable;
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
        /* The limit is between the last pose and this one. */
        double limit = last_reachable(k, k->angle, angle);
        if (solve(k, limit))
            commit(k, limit);
        break;
    }
    k->wanted = k->angle;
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

/* Where the linkage is, for putting it back after moving it about. */
typedef struct {
    Point *joints;
    double angle, wanted;
} Home;

static Home leave_home(const Kinematics *k)
{
    guint count = k->linkage->joints->len;
    Home home = {g_new(Point, count), k->angle, k->wanted};
    for (guint i = 0; i < count; i++) {
        home.joints[i].x = joint_at(k->linkage, i)->x;
        home.joints[i].y = joint_at(k->linkage, i)->y;
    }
    return home;
}

static void go_home(Kinematics *k, const Home *home)
{
    for (guint i = 0; i < k->linkage->joints->len; i++) {
        joint_at(k->linkage, i)->x = home->joints[i].x;
        joint_at(k->linkage, i)->y = home->joints[i].y;
    }
    k->angle = home->angle;
    k->wanted = home->wanted;
}

/* Measures the reach from the present pose, unseen by the watcher. */
static void measure_reach(Kinematics *k)
{
    Home home = leave_home(k);
    KinematicsPoseFunc watcher = k->watcher;

    k->watcher = NULL;
    k->reach = linkage_bounds(k->linkage);
    for (int direction = 1; direction >= -1; direction -= 2) {
        gboolean full_circle = sweep(k, direction);
        go_home(k, &home);
        if (full_circle)
            break;
    }
    k->watcher = watcher;
    g_free(home.joints);
}

static void set_tolerance(Kinematics *k)
{
    double longest = k->radius;
    for (guint i = 0; i < k->linkage->links->len; i++)
        longest = fmax(longest, k->lengths[i]);
    k->tolerance = 1e-6 * longest;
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
    k->angle = k->wanted = atan2(end_joint->y - pivot_joint->y, end_joint->x - pivot_joint->x);
    k->dyads = g_array_new(FALSE, FALSE, sizeof(Dyad));
    k->lengths = g_new(double, linkage->links->len);
    k->candidate = g_new(Point, linkage->joints->len);

    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        const Joint *a = joint_at(linkage, link->a), *b = joint_at(linkage, link->b);
        k->lengths[i] = hypot(a->x - b->x, a->y - b->y);
        if (!k->has_crank_link && ((link->a == pivot && link->b == end) ||
                                   (link->a == end && link->b == pivot))) {
            k->has_crank_link = TRUE;
            k->crank_link = i;
        }
    }
    set_tolerance(k);

    if (!plan_dyads(k, error)) {
        kinematics_free(k);
        return NULL;
    }
    note_sides(k);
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

double kinematics_length(const Kinematics *k, guint link)
{
    return k->lengths[link];
}

/* How many links hold a fixed joint to other fixed joints. */
static guint frame_links_at(const Linkage *linkage, guint joint)
{
    guint count = 0;
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        if (link->a != link->b && (link->a == joint || link->b == joint) &&
            joint_at(linkage, link->a)->fixed && joint_at(linkage, link->b)->fixed)
            count++;
    }
    return count;
}

/* Picks the end of a link between two fixed joints that moves to change the
   link's length: one that no other such link holds where it is, and the
   crank pivot only when the other end will not do. */
static gboolean frame_end_to_move(const Kinematics *k, const Link *link, guint *moved)
{
    gboolean a_free = frame_links_at(k->linkage, link->a) == 1;
    gboolean b_free = frame_links_at(k->linkage, link->b) == 1;
    if (!a_free && !b_free)
        return FALSE;
    *moved = b_free && !(a_free && link->b == k->pivot) ? link->b : link->a;
    return TRUE;
}

gboolean kinematics_can_resize(const Kinematics *k, guint link_index)
{
    const Link *link = &g_array_index(k->linkage->links, Link, link_index);
    guint moved;

    if (link->a == link->b)
        return FALSE;
    if (!joint_at(k->linkage, link->a)->fixed || !joint_at(k->linkage, link->b)->fixed)
        return TRUE;
    /* A fixed joint is moved along the link, which needs a direction. */
    return k->lengths[link_index] > 0 && frame_end_to_move(k, link, &moved);
}

/* Finds the crank angle nearest `wanted` that the links allow, within half
   a turn of it, and leaves its pose in k->candidate. */
static gboolean nearest_pose(Kinematics *k, double wanted, double *angle)
{
    if (solve(k, wanted)) {
        *angle = wanted;
        return TRUE;
    }
    int half_turn = (int)lround(G_PI / STEP);
    for (int i = 1; i <= half_turn; i++) {
        for (int direction = 1; direction >= -1; direction -= 2) {
            double near = wanted + direction * i * STEP;
            if (!solve(k, near))
                continue;
            /* The nearest of all is between this angle and the one before. */
            *angle = last_reachable(k, near, wanted + direction * (i - 1) * STEP);
            return solve(k, *angle);
        }
    }
    return FALSE;
}

gboolean kinematics_set_lengths(Kinematics *k, const double *lengths)
{
    Linkage *linkage = k->linkage;
    guint count = linkage->links->len;
    gboolean changed = FALSE;

    for (guint i = 0; i < count; i++) {
        if (lengths[i] == k->lengths[i])
            continue;
        if (!(lengths[i] > 0) || !isfinite(lengths[i]) || !kinematics_can_resize(k, i))
            return FALSE;
        changed = TRUE;
    }
    if (!changed)
        return TRUE;

    Home home = leave_home(k);
    double *old_lengths = g_new(double, count);
    double old_radius = k->radius, old_tolerance = k->tolerance;
    memcpy(old_lengths, k->lengths, count * sizeof(double));

    for (guint i = 0; i < count; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        guint moved;
        if (lengths[i] != k->lengths[i] && joint_at(linkage, link->a)->fixed &&
            joint_at(linkage, link->b)->fixed && frame_end_to_move(k, link, &moved)) {
            Joint *joint = joint_at(linkage, moved);
            const Joint *anchor = joint_at(linkage, moved == link->a ? link->b : link->a);
            double scale = lengths[i] / k->lengths[i];
            joint->x = anchor->x + (joint->x - anchor->x) * scale;
            joint->y = anchor->y + (joint->y - anchor->y) * scale;
        }
        k->lengths[i] = lengths[i];
    }
    if (k->has_crank_link)
        k->radius = k->lengths[k->crank_link];
    set_tolerance(k);

    double angle;
    gboolean fits = nearest_pose(k, k->wanted, &angle);
    if (fits) {
        place(k, angle);
        measure_reach(k);
    } else {
        go_home(k, &home);
        memcpy(k->lengths, old_lengths, count * sizeof(double));
        k->radius = old_radius;
        k->tolerance = old_tolerance;
    }
    g_free(old_lengths);
    g_free(home.joints);
    return fits;
}

void kinematics_revisit(Kinematics *k, double low, double high)
{
    Home home = leave_home(k);
    const double ends[] = {high, low};

    for (guint i = 0; i < G_N_ELEMENTS(ends); i++) {
        kinematics_turn_crank(k, ends[i] - k->angle);
        go_home(k, &home);
    }
    g_free(home.joints);
}

void kinematics_watch(Kinematics *k, KinematicsPoseFunc func, gpointer user_data)
{
    k->watcher = func;
    k->watcher_data = user_data;
}
