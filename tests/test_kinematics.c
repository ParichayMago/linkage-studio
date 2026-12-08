#include <glib.h>
#include <glib/gstdio.h>
#include <math.h>

#include "kinematics.h"
#include "motor.h"
#include "trace.h"

#define FOUR_BAR "fixtures/four-bar.json"

/* A crank-rocker: the crank A-B is the shortest link and can turn fully. */
#define CRANK_ROCKER \
    "{\"joints\": {\"A\": [0, 0], \"B\": [0, 10], \"C\": [30, 30], \"D\": [40, 0]}," \
    " \"fixed\": [\"A\", \"D\"]," \
    " \"links\": [[\"A\", \"B\"], [\"B\", \"C\"], [\"C\", \"D\"], [\"D\", \"A\"]]," \
    " \"driver\": [\"A\", \"B\"]}"

/* The fixture's four-bar with a brace from B to D, which makes it rigid. */
#define BRACED \
    "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20], \"C\": [65, 30], \"D\": [80, 0]}," \
    " \"fixed\": [\"A\", \"D\"]," \
    " \"links\": [[\"A\", \"B\"], [\"B\", \"C\"], [\"C\", \"D\"], [\"D\", \"A\"], [\"B\", \"D\"]]," \
    " \"driver\": [\"A\", \"B\"]}"

#define NO_DRIVER \
    "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20]}, \"fixed\": [\"A\"], \"links\": [[\"A\", \"B\"]]}"

/* C hangs from B alone, so nothing says where it goes when B moves. */
#define DANGLING \
    "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20], \"C\": [65, 30]}," \
    " \"fixed\": [\"A\"], \"links\": [[\"A\", \"B\"], [\"B\", \"C\"]], \"driver\": [\"A\", \"B\"]}"

static Linkage *load(const char *path)
{
    GError *error = NULL;
    Linkage *linkage = linkage_load(path, &error);
    g_assert_no_error(error);
    g_assert_nonnull(linkage);
    return linkage;
}

static Linkage *load_text(const char *text)
{
    GError *error = NULL;
    char *path = NULL;
    int fd = g_file_open_tmp("linkage-XXXXXX.json", &path, &error);
    g_assert_no_error(error);
    g_close(fd, NULL);
    g_file_set_contents(path, text, -1, &error);
    g_assert_no_error(error);
    Linkage *linkage = load(path);
    g_unlink(path);
    g_free(path);
    return linkage;
}

static Kinematics *drive(Linkage *linkage)
{
    GError *error = NULL;
    Kinematics *kinematics = kinematics_new(linkage, &error);
    g_assert_no_error(error);
    g_assert_nonnull(kinematics);
    return kinematics;
}

static const Joint *joint(const Linkage *linkage, guint index)
{
    return &g_array_index(linkage->joints, Joint, index);
}

static double distance(const Linkage *linkage, guint a, guint b)
{
    return hypot(joint(linkage, a)->x - joint(linkage, b)->x,
                 joint(linkage, a)->y - joint(linkage, b)->y);
}

/* Positive when joint c is left of the line from a to b. */
static double side(const Linkage *linkage, guint a, guint b, guint c)
{
    const Joint *ja = joint(linkage, a), *jb = joint(linkage, b), *jc = joint(linkage, c);
    return (jb->x - ja->x) * (jc->y - ja->y) - (jb->y - ja->y) * (jc->x - ja->x);
}

static double *link_lengths(const Linkage *linkage)
{
    double *lengths = g_new(double, linkage->links->len);
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        lengths[i] = distance(linkage, link->a, link->b);
    }
    return lengths;
}

static void assert_pose_is_valid(const Linkage *linkage, const double *lengths, Bounds reach)
{
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        g_assert_cmpfloat_with_epsilon(distance(linkage, link->a, link->b), lengths[i], 1e-9);
    }
    /* The reach is measured a quarter degree of crank at a time, so a pose between
       two of those can stick out by a hair. */
    Bounds pose = linkage_bounds(linkage);
    g_assert_cmpfloat(pose.min_x, >=, reach.min_x - 0.01);
    g_assert_cmpfloat(pose.min_y, >=, reach.min_y - 0.01);
    g_assert_cmpfloat(pose.max_x, <=, reach.max_x + 0.01);
    g_assert_cmpfloat(pose.max_y, <=, reach.max_y + 0.01);
}

/* Joints of the fixture and the two test four-bars, in file order. */
enum { A, B, C, D };

static void test_loads_at_file_pose(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);

    g_assert_cmpuint(kinematics_crank_pivot(kinematics), ==, A);
    g_assert_cmpuint(kinematics_crank_end(kinematics), ==, B);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), atan2(20, 15), 1e-12);
    g_assert_cmpfloat(joint(linkage, B)->x, ==, 15);
    g_assert_cmpfloat(joint(linkage, B)->y, ==, 20);
    g_assert_cmpfloat(joint(linkage, C)->x, ==, 65);
    g_assert_cmpfloat(joint(linkage, C)->y, ==, 30);

    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_links_keep_their_length(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    double *lengths = link_lengths(linkage);
    Bounds reach = kinematics_reach(kinematics);

    /* Back and forth across the whole range, running into both limits. */
    for (int i = 0; i < 2000; i++) {
        kinematics_turn_crank(kinematics, (i / 500 % 2 ? -1 : 1) * 0.0137);
        assert_pose_is_valid(linkage, lengths, reach);
        g_assert_cmpfloat(joint(linkage, A)->x, ==, 0);
        g_assert_cmpfloat(joint(linkage, A)->y, ==, 0);
        g_assert_cmpfloat(joint(linkage, D)->x, ==, 80);
        g_assert_cmpfloat(joint(linkage, D)->y, ==, 0);
        /* C stays on the side of B->D it was loaded on. */
        g_assert_cmpfloat(side(linkage, B, D, C), >, -1e-3);
    }

    g_free(lengths);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

/* The fixture's four-bar is a triple rocker: the crank stops where B, C and D
   fall in line, at this angle either side of the frame A->D. */
static double crank_limit(const Linkage *linkage)
{
    double ab = distance(linkage, A, B), ad = distance(linkage, A, D);
    double stretched = distance(linkage, B, C) + distance(linkage, C, D);
    return acos((ab * ab + ad * ad - stretched * stretched) / (2 * ab * ad));
}

static void test_stops_at_limits(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);

    double stretched = distance(linkage, B, C) + distance(linkage, C, D);
    double limit = crank_limit(linkage);
    g_assert_cmpfloat(limit, >, G_PI / 2);
    g_assert_cmpfloat(limit, <, G_PI);

    double start = kinematics_crank_angle(kinematics);
    double turned = kinematics_turn_crank(kinematics, 2 * G_PI);
    g_assert_cmpfloat_with_epsilon(turned, limit - start, 1e-6);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, D), stretched, 1e-6);

    g_assert_cmpfloat(kinematics_turn_crank(kinematics, 0.5), ==, 0);

    kinematics_turn_crank(kinematics, -2 * G_PI);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), -limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, D), stretched, 1e-6);

    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_returns_to_start(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);

    g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, 0.3), 0.3, 1e-12);
    g_assert_cmpfloat(fabs(joint(linkage, C)->x - 65), >, 1);
    g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, -0.3), -0.3, 1e-12);
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->x, 15, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->y, 20, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->x, 65, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->y, 30, 1e-9);

    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_crank_rocker_turns_fully(void)
{
    Linkage *linkage = load_text(CRANK_ROCKER);
    Kinematics *kinematics = drive(linkage);
    double *lengths = link_lengths(linkage);
    Bounds reach = kinematics_reach(kinematics);

    for (int i = 0; i < 360; i++) {
        g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, G_PI / 180), G_PI / 180,
                                       1e-12);
        assert_pose_is_valid(linkage, lengths, reach);
    }
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->x, 0, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->y, 10, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->x, 30, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->y, 30, 1e-9);
    /* The crank end went all the way round A. */
    g_assert_cmpfloat_with_epsilon(reach.min_x, -10, 1e-9);
    g_assert_cmpfloat_with_epsilon(reach.min_y, -10, 1e-9);

    g_free(lengths);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_braced_linkage_does_not_move(void)
{
    Linkage *linkage = load_text(BRACED);
    Kinematics *kinematics = drive(linkage);

    /* Only the slack allowed on a link's length is left to move in. */
    for (int i = 0; i < 100; i++) {
        g_assert_cmpfloat(fabs(kinematics_turn_crank(kinematics, i % 2 ? -0.2 : 0.2)), <, 1e-4);
        g_assert_cmpfloat_with_epsilon(joint(linkage, B)->x, 15, 1e-3);
        g_assert_cmpfloat_with_epsilon(joint(linkage, C)->y, 30, 1e-3);
    }

    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void assert_cannot_drive(const char *text)
{
    Linkage *linkage = load_text(text);
    GError *error = NULL;
    g_assert_null(kinematics_new(linkage, &error));
    g_assert_nonnull(error);
    g_clear_error(&error);
    linkage_free(linkage);
}

static void test_rejects_undrivable_linkages(void)
{
    assert_cannot_drive(NO_DRIVER);
    assert_cannot_drive(DANGLING);
}

static void record_pose(double crank_angle, gpointer user_data)
{
    trace_record(user_data, crank_angle);
}

/* Traces the middle of the coupler B-C from the pose the file gives. */
static Trace *trace_coupler(Linkage *linkage, Kinematics *kinematics)
{
    Link coupler;
    g_assert_true(kinematics_coupler(kinematics, &coupler));
    g_assert_cmpuint(coupler.a, ==, B);
    g_assert_cmpuint(coupler.b, ==, C);
    Trace *trace = trace_new(linkage, coupler.a, coupler.b, 0.5, kinematics_crank_angle(kinematics));
    kinematics_watch(kinematics, record_pose, trace);
    return trace;
}

static void assert_point(Point point, double x, double y)
{
    g_assert_cmpfloat_with_epsilon(point.x, x, 1e-9);
    g_assert_cmpfloat_with_epsilon(point.y, y, 1e-9);
}

static void assert_at_coupler_middle(const Linkage *linkage, Point point)
{
    assert_point(point, (joint(linkage, B)->x + joint(linkage, C)->x) / 2,
                 (joint(linkage, B)->y + joint(linkage, C)->y) / 2);
}

static void test_trace_grows_with_new_ground_only(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Trace *trace = trace_coupler(linkage, kinematics);
    const double degree = G_PI / 180;
    guint count;

    const Point *path = trace_path(trace, &count);
    g_assert_cmpuint(count, ==, 1);
    assert_point(path[0], 40, 25);

    /* One long turn leaves a point for every pose on the way, not just the last. */
    kinematics_turn_crank(kinematics, 10 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, 11);
    assert_point(path[0], 40, 25);
    assert_at_coupler_middle(linkage, path[count - 1]);
    assert_at_coupler_middle(linkage, trace_point(trace));
    Point far_end = path[count - 1];

    /* Back over the same ground: nothing new. */
    guint before = count;
    kinematics_turn_crank(kinematics, -10 * degree);
    kinematics_turn_crank(kinematics, 5 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, ==, before);

    /* Past the start the other way: the path grows at its other end. */
    kinematics_turn_crank(kinematics, -15 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, before + 10);
    assert_at_coupler_middle(linkage, path[0]);
    assert_point(path[count - 1], far_end.x, far_end.y);

    /* Once both limits have been reached the path is complete. */
    kinematics_turn_crank(kinematics, 2 * G_PI);
    path = trace_path(trace, &count);
    assert_at_coupler_middle(linkage, path[count - 1]);
    kinematics_turn_crank(kinematics, -2 * G_PI);
    path = trace_path(trace, &count);
    assert_at_coupler_middle(linkage, path[0]);
    before = count;
    kinematics_turn_crank(kinematics, 2 * G_PI);
    kinematics_turn_crank(kinematics, -2 * G_PI);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, ==, before);

    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void record_both(double crank_angle, gpointer user_data)
{
    Trace **traces = user_data;
    trace_record(traces[0], crank_angle);
    trace_record(traces[1], crank_angle);
}

static void test_trace_follows_moved_point(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    /* The first trace gets moved about; the second stays at the middle. */
    Trace *traces[2] = {
        trace_new(linkage, B, C, 0.5, kinematics_crank_angle(kinematics)),
        trace_new(linkage, B, C, 0.5, kinematics_crank_angle(kinematics)),
    };
    Trace *trace = traces[0];
    kinematics_watch(kinematics, record_both, traces);
    const double degree = G_PI / 180;
    guint count, moved_count, middle_count;

    kinematics_turn_crank(kinematics, 10 * degree);
    trace_path(trace, &count);
    g_assert_cmpuint(count, >=, 11);

    /* A quarter of the way from B to C: the path keeps its crank angles and
       becomes the one that point took, from the file pose to this one. */
    trace_move(trace, 0.25);
    g_assert_cmpfloat(trace_along(trace), ==, 0.25);
    const Point *path = trace_path(trace, &moved_count);
    g_assert_cmpuint(moved_count, ==, count);
    assert_point(path[0], 15 * 0.75 + 65 * 0.25, 20 * 0.75 + 30 * 0.25);
    double x = joint(linkage, B)->x * 0.75 + joint(linkage, C)->x * 0.25;
    double y = joint(linkage, B)->y * 0.75 + joint(linkage, C)->y * 0.25;
    assert_point(path[count - 1], x, y);
    assert_point(trace_point(trace), x, y);

    /* Crank angles visited before the move still count as visited. */
    kinematics_turn_crank(kinematics, -5 * degree);
    trace_path(trace, &moved_count);
    g_assert_cmpuint(moved_count, ==, count);

    /* New ground is recorded for the point where it is now. */
    kinematics_turn_crank(kinematics, -10 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, moved_count + 5);
    assert_point(path[0], joint(linkage, B)->x * 0.75 + joint(linkage, C)->x * 0.25,
                 joint(linkage, B)->y * 0.75 + joint(linkage, C)->y * 0.25);
    assert_point(path[count - 1], x, y);

    /* At the coupler's ends the path lies on the crank's circle about A and
       on the rocker's about D. */
    kinematics_turn_crank(kinematics, 2 * G_PI);
    kinematics_turn_crank(kinematics, -2 * G_PI);
    trace_move(trace, 0);
    path = trace_path(trace, &count);
    for (guint i = 0; i < count; i++)
        g_assert_cmpfloat_with_epsilon(hypot(path[i].x, path[i].y), 25, 1e-9);
    trace_move(trace, 1);
    path = trace_path(trace, &count);
    for (guint i = 0; i < count; i++)
        g_assert_cmpfloat_with_epsilon(hypot(path[i].x - 80, path[i].y), distance(linkage, C, D),
                                       1e-9);

    /* Moved back to the middle, it is the path of a point that never left. */
    trace_move(trace, 0.5);
    path = trace_path(trace, &count);
    const Point *middle = trace_path(traces[1], &middle_count);
    g_assert_cmpuint(count, ==, middle_count);
    for (guint i = 0; i < count; i++)
        assert_point(path[i], middle[i].x, middle[i].y);

    trace_free(traces[0]);
    trace_free(traces[1]);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_trace_closes_after_full_turn(void)
{
    Linkage *linkage = load_text(CRANK_ROCKER);
    Kinematics *kinematics = drive(linkage);
    Trace *trace = trace_coupler(linkage, kinematics);
    guint count;

    for (int i = 0; i < 360; i++)
        kinematics_turn_crank(kinematics, G_PI / 180);
    trace_path(trace, &count);
    guint one_turn = count;
    g_assert_cmpuint(one_turn, >=, 361);

    /* Further turns go round the same closed curve. Rounding may leave the
       first turn one point short of closing, which the second supplies. */
    for (int i = 0; i < 720; i++)
        kinematics_turn_crank(kinematics, G_PI / 180);
    const Point *path = trace_path(trace, &count);
    g_assert_cmpuint(count, <=, one_turn + 1);
    /* The last point is back where the first was, give or take a degree of crank. */
    g_assert_cmpfloat(hypot(path[0].x - path[count - 1].x, path[0].y - path[count - 1].y), <, 0.5);

    /* A moved point's path is closed too, and stays complete. */
    guint closed = count;
    trace_move(trace, 0.8);
    for (int i = 0; i < 90; i++)
        kinematics_turn_crank(kinematics, G_PI / 180);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, ==, closed);
    g_assert_cmpfloat(hypot(path[0].x - path[count - 1].x, path[0].y - path[count - 1].y), <, 0.5);

    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

#define FRAME 0.02 /* seconds */

/* Runs the motor a frame at a time until the run ends, and returns how many
   seconds that took, or -1 when it is still running after `timeout`. */
static double run_motor(Motor *motor, double timeout)
{
    motor_start(motor);
    for (int frame = 1; frame * FRAME <= timeout; frame++) {
        if (!motor_advance(motor, FRAME))
            return frame * FRAME;
    }
    return -1;
}

static void test_motor_runs_from_limit_to_limit(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Motor *motor = motor_new(kinematics, 1);
    double limit = crank_limit(linkage);
    double start = kinematics_crank_angle(kinematics);

    /* Counter-clockwise first, at one radian a second, up to the limit. */
    double seconds = run_motor(motor, 60);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(seconds, limit - start, FRAME);

    /* Each further run goes back to the other limit. */
    seconds = run_motor(motor, 60);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), -limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(seconds, 2 * limit, FRAME);
    seconds = run_motor(motor, 60);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(seconds, 2 * limit, FRAME);

    motor_free(motor);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_motor_turns_back_when_started_at_limit(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Motor *motor = motor_new(kinematics, 1);
    double limit = crank_limit(linkage);

    /* Moved by hand to the limit the motor was about to run towards. */
    kinematics_turn_crank(kinematics, 2 * G_PI);
    double seconds = run_motor(motor, 60);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), -limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(seconds, 2 * limit, 2 * FRAME);

    motor_free(motor);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_motor_carries_on_after_interruption(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Motor *motor = motor_new(kinematics, 1);
    double start = kinematics_crank_angle(kinematics);

    motor_start(motor);
    for (int i = 0; i < 10; i++)
        g_assert_true(motor_advance(motor, FRAME));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), start + 0.2, 1e-9);

    /* Switched off there and on again: same way as before. */
    motor_start(motor);
    for (int i = 0; i < 5; i++)
        g_assert_true(motor_advance(motor, FRAME));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), start + 0.3, 1e-9);

    motor_free(motor);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_motor_gives_up_on_rigid_linkage(void)
{
    Linkage *linkage = load_text(BRACED);
    Kinematics *kinematics = drive(linkage);
    Motor *motor = motor_new(kinematics, 1);

    /* One frame against each way of turning, then the run is over. */
    g_assert_cmpfloat_with_epsilon(run_motor(motor, 60), 2 * FRAME, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->x, 15, 1e-3);
    g_assert_cmpfloat_with_epsilon(run_motor(motor, 60), 2 * FRAME, 1e-9);

    motor_free(motor);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_motor_keeps_turning_a_full_crank(void)
{
    Linkage *linkage = load_text(CRANK_ROCKER);
    Kinematics *kinematics = drive(linkage);
    Motor *motor = motor_new(kinematics, 1);
    double start = kinematics_crank_angle(kinematics);

    /* Twenty seconds is more than three turns; nothing stops it. */
    g_assert_cmpfloat(run_motor(motor, 20), ==, -1);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), start + 20, 1e-6);

    motor_free(motor);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    g_test_add_func("/kinematics/loads-at-file-pose", test_loads_at_file_pose);
    g_test_add_func("/kinematics/links-keep-their-length", test_links_keep_their_length);
    g_test_add_func("/kinematics/stops-at-limits", test_stops_at_limits);
    g_test_add_func("/kinematics/returns-to-start", test_returns_to_start);
    g_test_add_func("/kinematics/crank-rocker-turns-fully", test_crank_rocker_turns_fully);
    g_test_add_func("/kinematics/braced-linkage-does-not-move", test_braced_linkage_does_not_move);
    g_test_add_func("/kinematics/rejects-undrivable-linkages", test_rejects_undrivable_linkages);
    g_test_add_func("/trace/grows-with-new-ground-only", test_trace_grows_with_new_ground_only);
    g_test_add_func("/trace/follows-moved-point", test_trace_follows_moved_point);
    g_test_add_func("/trace/closes-after-full-turn", test_trace_closes_after_full_turn);
    g_test_add_func("/motor/runs-from-limit-to-limit", test_motor_runs_from_limit_to_limit);
    g_test_add_func("/motor/turns-back-when-started-at-limit", test_motor_turns_back_when_started_at_limit);
    g_test_add_func("/motor/carries-on-after-interruption", test_motor_carries_on_after_interruption);
    g_test_add_func("/motor/gives-up-on-rigid-linkage", test_motor_gives_up_on_rigid_linkage);
    g_test_add_func("/motor/keeps-turning-a-full-crank", test_motor_keeps_turning_a_full_crank);
    return g_test_run();
}
