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

/* How working out a pose went: the links were joined, or a step of it could
   not be done. The steps are the dyads in their order and then the links,
   and a pose that got to a later step came closer to being joined. */
typedef struct {
    guint step; /* the step that failed, or JOINED */
    double by;  /* how far out it was: never negative, infinite when it cannot be told */
} Miss;

#define JOINED G_MAXUINT

static Miss miss_at(guint step, double by)
{
    Miss miss = {step, isnan(by) ? INFINITY : by};
    return miss;
}

/* Whether one pose came closer to joining the links than another. */
static gboolean closer(Miss a, Miss b)
{
    return a.step > b.step || (a.step == b.step && a.by < b.by);
}

/* Works out the pose for a crank angle into k->candidate, and says how far
   the links were from reaching it if they cannot. */
static Miss try_pose(Kinematics *k, double angle)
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
            return miss_at(i, INFINITY);

        /* The joint is where the circles around a and b cross: `along` from
           a towards b, then `height` out to the joint's side. */
        double length_a = k->lengths[dyad->link_a], length_b = k->lengths[dyad->link_b];
        double along = (length_a * length_a - length_b * length_b + distance * distance) /
                       (2 * distance);
        double height_squared = length_a * length_a - along * along;
        /* Written so that lengths too large to work with, which come out as
           not-a-number, count as out of reach. */
        if (!(height_squared >= -k->tolerance * k->tolerance))
            return miss_at(i, -height_squared);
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
            return miss_at(k->dyads->len + i, fabs(length - k->lengths[i]));
    }
    return miss_at(JOINED, 0);
}

/* Works out the pose for a crank angle into k->candidate. Fails when the
   links cannot reach it. */
static gboolean solve(Kinematics *k, double angle)
{
    return try_pose(k, angle).step == JOINED;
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
    return k->angle - start;
}

/* Where the linkage is, for putting it back after moving it about. */
typedef struct {
    Point *joints;
    double angle;
} Home;

static Home leave_home(const Kinematics *k)
{
    guint count = k->linkage->joints->len;
    Home home = {g_new(Point, count), k->angle};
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
}

/* Marks round the crank's pivot, a STEP apart and counted from +x: a full
   turn of them. */
#define MARKS 1440

/* The crank angle of a mark, within half a turn of +x however many turns
   the count of it has made, so that the pose there is worked out from the
   same number every time, and comes out the same to the last bit. */
static double mark_angle(int mark)
{
    mark %= MARKS;
    if (mark >= MARKS / 2)
        mark -= MARKS;
    else if (mark < -MARKS / 2)
        mark += MARKS;
    return mark * STEP;
}

/* Grows the reach around the pose in k->candidate. */
static void include_candidate(Kinematics *k)
{
    for (guint i = 0; i < k->linkage->joints->len; i++) {
        k->reach.min_x = fmin(k->reach.min_x, k->candidate[i].x);
        k->reach.min_y = fmin(k->reach.min_y, k->candidate[i].y);
        k->reach.max_x = fmax(k->reach.max_x, k->candidate[i].x);
        k->reach.max_y = fmax(k->reach.max_y, k->candidate[i].y);
    }
}

/* Measures the reach: the poses at the marks the crank can be turned to
   from where it is, and at the limits. Nothing is moved. The pose the
   linkage is in is not one of them, and neither is where the crank started
   from, so the reach is the same wherever in it the linkage is: a linkage
   opened from a file has the reach it had when it was saved, and is drawn
   at the same scale and place. */
static void measure_reach(Kinematics *k)
{
    double crank = remainder(k->angle, 2 * G_PI);
    int below = (int)floor(crank / STEP); /* the mark at the crank or just under it */
    const Bounds nothing = {INFINITY, INFINITY, -INFINITY, -INFINITY};

    k->reach = nothing;
    for (int direction = 1; direction >= -1; direction -= 2) {
        int first = direction > 0 ? below + 1 : below, count = 0;
        while (count < MARKS && solve(k, mark_angle(first + direction * count))) {
            include_candidate(k);
            count++;
        }
        if (count == MARKS)
            break; /* all the way round */

        /* The limit is between the last mark the links allow and the next:
           the last one this way, or the one on the other side of the crank,
           or failing both the crank itself. */
        int last = first + direction * (count - 1);
        double allowed = crank, blocked = first * STEP;
        if (count > 0 || solve(k, mark_angle(last))) {
            allowed = mark_angle(last);
            blocked = allowed + direction * STEP;
        }
        if (solve(k, last_reachable(k, allowed, blocked)))
            include_candidate(k);
    }
    /* Links that can only just be joined may allow nothing but the pose
       they are in. */
    if (k->reach.min_x > k->reach.max_x)
        k->reach = linkage_bounds(k->linkage);
}

static void set_tolerance(Kinematics *k)
{
    double longest = k->radius;
    for (guint i = 0; i < k->linkage->links->len; i++)
        longest = fmax(longest, k->lengths[i]);
    k->tolerance = 1e-6 * longest;
}

/* Takes the lengths the file gives in place of the distances between the
   joints, which are the lengths only as nearly as a pose is held to them. A
   length that is further than that from the distance is left aside: the
   joints say, as they do in a file that gives no lengths. */
static void take_lengths_on_file(Kinematics *k)
{
    const GArray *given = k->linkage->lengths;
    if (given->len != k->linkage->links->len)
        return;
    for (guint i = 0; i < given->len; i++) {
        double length = g_array_index(given, double, i);
        if (fabs(length - k->lengths[i]) <= k->tolerance)
            k->lengths[i] = length;
    }
    if (k->has_crank_link)
        k->radius = k->lengths[k->crank_link];
    set_tolerance(k);
}

/* Sets down the length of each link, for a file to hold. */
static void note_lengths(Kinematics *k)
{
    GArray *lengths = k->linkage->lengths;
    g_array_set_size(lengths, 0);
    g_array_append_vals(lengths, k->lengths, k->linkage->links->len);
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
    take_lengths_on_file(k);

    if (!plan_dyads(k, error)) {
        kinematics_free(k);
        return NULL;
    }
    note_sides(k);
    note_lengths(k);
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

/* Looks for a crank angle the links allow between two they do not, where
   the poses come closest to joining them. The range of angles they allow
   there may be as narrow as a single one, which is all there is when the
   links can only just be joined, stretched out in line. */
static gboolean closest_pose(Kinematics *k, double low, double high, double *angle)
{
    const double ratio = (sqrt(5) - 1) / 2;
    double inner_low = high - ratio * (high - low), inner_high = low + ratio * (high - low);
    Miss at_low = try_pose(k, inner_low), at_high = try_pose(k, inner_high);

    /* Narrowed until the angles left can hardly be told apart. */
    for (int i = 0; i < 48; i++) {
        if (at_low.step == JOINED || at_high.step == JOINED) {
            *angle = at_low.step == JOINED ? inner_low : inner_high;
            return TRUE;
        }
        if (closer(at_low, at_high)) {
            high = inner_high;
            inner_high = inner_low;
            at_high = at_low;
            inner_low = high - ratio * (high - low);
            at_low = try_pose(k, inner_low);
        } else {
            low = inner_low;
            inner_low = inner_high;
            at_low = at_high;
            inner_high = low + ratio * (high - low);
            at_high = try_pose(k, inner_high);
        }
    }
    return FALSE;
}

/* Whether the middle one of three poses a step apart, none of which joins
   the links, comes closest to it: somewhere between the outer two there may
   be angles that do. */
static gboolean dips(Miss before, Miss middle, Miss after)
{
    return !closer(before, middle) && !closer(after, middle) &&
           (closer(middle, before) || closer(middle, after));
}

/* Finds the crank angle nearest `wanted` that the links allow, within half
   a turn of it, and leaves its pose in k->candidate. */
static gboolean nearest_pose(Kinematics *k, double wanted, double *angle)
{
    /* The last pose tried each way round, counter-clockwise and clockwise,
       and the one before it. */
    Miss last[2], before[2];
    last[0] = last[1] = try_pose(k, wanted);
    if (last[0].step == JOINED) {
        *angle = wanted;
        return TRUE;
    }

    int half_turn = (int)lround(G_PI / STEP);
    for (int i = 1; i <= half_turn; i++) {
        Miss now[2];
        for (int way = 0; way < 2; way++) {
            double direction = way == 0 ? 1 : -1;
            double near = wanted + direction * i * STEP;
            now[way] = try_pose(k, near);
            if (now[way].step != JOINED)
                continue;
            /* The nearest of all is between this angle and the one before. */
            *angle = last_reachable(k, near, wanted + direction * (i - 1) * STEP);
            return solve(k, *angle);
        }
        if (i == 1) {
            /* The step before is on the other side of `wanted`. */
            before[0] = now[1];
            before[1] = now[0];
        }

        /* The links may be joined over less than a step, which the angles
           tried step over: between this one and the one two back, if the
           one between came closest. */
        for (int way = 0; way < (i == 1 ? 1 : 2); way++) {
            double direction = way == 0 ? 1 : -1;
            double from = wanted + direction * (i - 2) * STEP, to = wanted + direction * i * STEP;
            double found;
            if (!dips(before[way], last[way], now[way]) ||
                !closest_pose(k, fmin(from, to), fmax(from, to), &found))
                continue;
            *angle = last_reachable(k, found, i == 1 ? wanted : from);
            return solve(k, *angle);
        }
        for (int way = 0; way < 2; way++) {
            before[way] = last[way];
            last[way] = now[way];
        }
    }

    /* Half a turn away the two ways round meet. */
    double far = wanted + half_turn * STEP, found;
    if (dips(before[0], last[0], before[1]) && closest_pose(k, far - STEP, far + STEP, &found)) {
        *angle = last_reachable(k, found, far);
        if (*angle > wanted + G_PI)
            *angle -= 2 * G_PI;
        return solve(k, *angle);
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
    /* From where the crank is, wherever earlier lengths have left it. */
    gboolean fits = nearest_pose(k, k->angle, &angle);
    if (fits) {
        place(k, angle);
        note_lengths(k);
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
