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

/* The fixture's four-bar with a third ground pivot E, held to D alone, and a
   link from a joint to itself. */
#define FRAME_CHAIN \
    "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20], \"C\": [65, 30], \"D\": [80, 0]," \
    " \"E\": [80, -30]}," \
    " \"fixed\": [\"A\", \"D\", \"E\"]," \
    " \"links\": [[\"A\", \"B\"], [\"B\", \"C\"], [\"C\", \"D\"], [\"D\", \"A\"]," \
    " [\"D\", \"E\"], [\"B\", \"B\"]]," \
    " \"driver\": [\"A\", \"B\"]}"

/* The same with E held to A as well, so that the three pivots brace each other. */
#define FRAME_TRIANGLE \
    "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20], \"C\": [65, 30], \"D\": [80, 0]," \
    " \"E\": [80, -30]}," \
    " \"fixed\": [\"A\", \"D\", \"E\"]," \
    " \"links\": [[\"A\", \"B\"], [\"B\", \"C\"], [\"C\", \"D\"], [\"D\", \"A\"]," \
    " [\"D\", \"E\"], [\"E\", \"A\"]]," \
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

static void assert_point(Point point, double x, double y)
{
    g_assert_cmpfloat_with_epsilon(point.x, x, 1e-9);
    g_assert_cmpfloat_with_epsilon(point.y, y, 1e-9);
}

static void assert_joint_at(const Linkage *linkage, guint index, double x, double y)
{
    assert_point((Point){joint(linkage, index)->x, joint(linkage, index)->y}, x, y);
}

/* Links of the fixture and of the linkages made from it, in file order. */
enum { AB, BC, CD, DA, DE };

static double *current_lengths(const Linkage *linkage, const Kinematics *kinematics)
{
    double *lengths = g_new(double, linkage->links->len);
    for (guint i = 0; i < linkage->links->len; i++)
        lengths[i] = kinematics_length(kinematics, i);
    return lengths;
}

/* Changes the length of one link and leaves the others as they are. */
static gboolean resize(const Linkage *linkage, Kinematics *kinematics, guint link, double length)
{
    double *lengths = current_lengths(linkage, kinematics);
    lengths[link] = length;
    gboolean fits = kinematics_set_lengths(kinematics, lengths);
    g_free(lengths);
    return fits;
}

static Point *joint_positions(const Linkage *linkage)
{
    Point *positions = g_new(Point, linkage->joints->len);
    for (guint i = 0; i < linkage->joints->len; i++)
        positions[i] = (Point){joint(linkage, i)->x, joint(linkage, i)->y};
    return positions;
}

/* Turns the crank as far as it goes each way and back, checking every pose. */
static void check_every_pose(const Linkage *linkage, Kinematics *kinematics)
{
    double *lengths = current_lengths(linkage, kinematics);
    Bounds reach = kinematics_reach(kinematics);
    double start = kinematics_crank_angle(kinematics);
    const double turns[] = {2 * G_PI, -4 * G_PI};

    for (guint i = 0; i < G_N_ELEMENTS(turns); i++) {
        for (int step = 0; step < 720; step++) {
            kinematics_turn_crank(kinematics, turns[i] / 720);
            assert_pose_is_valid(linkage, lengths, reach);
        }
    }
    kinematics_turn_crank(kinematics, start - kinematics_crank_angle(kinematics));
    g_free(lengths);
}

static void count_pose(double crank_angle, gpointer user_data)
{
    (void)crank_angle;
    (*(guint *)user_data)++;
}

static void test_lengths_resize_links(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    double angle = kinematics_crank_angle(kinematics);
    guint watched = 0;
    kinematics_watch(kinematics, count_pose, &watched);

    g_assert_cmpfloat_with_epsilon(kinematics_length(kinematics, AB), 25, 1e-12);
    g_assert_cmpfloat_with_epsilon(kinematics_length(kinematics, BC), sqrt(2600), 1e-12);
    for (guint i = 0; i < linkage->links->len; i++)
        g_assert_true(kinematics_can_resize(kinematics, i));

    /* The same lengths again change nothing. */
    double *lengths = current_lengths(linkage, kinematics);
    g_assert_true(kinematics_set_lengths(kinematics, lengths));
    g_assert_cmpfloat(joint(linkage, C)->x, ==, 65);
    g_assert_cmpfloat(joint(linkage, C)->y, ==, 30);

    /* The coupler and the rocker together: the crank stays where it is and
       C goes to where the new links meet, on the side it was on. */
    lengths[BC] = 60;
    lengths[CD] = 40;
    g_assert_true(kinematics_set_lengths(kinematics, lengths));
    g_free(lengths);
    g_assert_cmpfloat(kinematics_length(kinematics, BC), ==, 60);
    g_assert_cmpfloat(kinematics_length(kinematics, CD), ==, 40);
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, angle);
    assert_joint_at(linkage, B, 15, 20);
    g_assert_cmpfloat(joint(linkage, D)->x, ==, 80);
    g_assert_cmpfloat(joint(linkage, D)->y, ==, 0);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 60, 1e-9);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), 40, 1e-9);
    g_assert_cmpfloat(side(linkage, B, D, C), >, 0);
    check_every_pose(linkage, kinematics);

    /* The crank: its end stays on the same line out of the pivot. */
    kinematics_turn_crank(kinematics, angle - kinematics_crank_angle(kinematics));
    g_assert_true(resize(linkage, kinematics, AB, 15));
    assert_joint_at(linkage, B, 9, 12);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 60, 1e-9);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), 40, 1e-9);
    check_every_pose(linkage, kinematics);

    /* The reach is that of the new linkage: its crank is now short enough
       to go all the way round, so the reach takes in the crank's circle. */
    Bounds reach = kinematics_reach(kinematics);
    g_assert_cmpfloat_with_epsilon(reach.min_x, -15, 1e-3);
    g_assert_cmpfloat_with_epsilon(reach.min_y, -15, 1e-3);
    g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, 2 * G_PI), 2 * G_PI, 1e-12);

    /* Changing lengths is not a move for the watcher to follow. */
    watched = 0;
    g_assert_true(resize(linkage, kinematics, BC, 61));
    g_assert_cmpuint(watched, ==, 0);

    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_lengths_reject_what_cannot_be(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    kinematics_turn_crank(kinematics, 0.2);
    double angle = kinematics_crank_angle(kinematics);
    double *lengths = current_lengths(linkage, kinematics);
    Point *positions = joint_positions(linkage);
    Bounds reach = kinematics_reach(kinematics);

    /* Not lengths; too short to reach from B to D at any crank angle; too
       long to fold between them; and too large to work with at all. */
    const double bad[] = {0, -3, NAN, INFINITY, 5, 200, 1e200, 1e300};
    for (guint i = 0; i < G_N_ELEMENTS(bad); i++) {
        g_assert_false(resize(linkage, kinematics, BC, bad[i]));

        double *after = current_lengths(linkage, kinematics);
        Point *positions_after = joint_positions(linkage);
        Bounds reach_after = kinematics_reach(kinematics);
        g_assert_cmpmem(after, linkage->links->len * sizeof(double), lengths,
                        linkage->links->len * sizeof(double));
        g_assert_cmpmem(positions_after, linkage->joints->len * sizeof(Point), positions,
                        linkage->joints->len * sizeof(Point));
        g_assert_cmpmem(&reach_after, sizeof reach_after, &reach, sizeof reach);
        g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, angle);
        g_free(after);
        g_free(positions_after);
    }
    /* A bad length spoils the good ones given with it. */
    double *mixed = current_lengths(linkage, kinematics);
    mixed[CD] = 40;
    mixed[BC] = 0;
    g_assert_false(kinematics_set_lengths(kinematics, mixed));
    g_assert_cmpfloat(kinematics_length(kinematics, CD), ==, lengths[CD]);
    g_free(mixed);

    /* The linkage still works as it did. */
    check_every_pose(linkage, kinematics);

    g_free(lengths);
    g_free(positions);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_lengths_keep_crank_as_near_as_they_can(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    double angle = kinematics_crank_angle(kinematics);
    double bc = kinematics_length(kinematics, BC), cd = kinematics_length(kinematics, CD);

    /* A coupler of 30 cannot reach from B to C with the crank at the file's
       53 degrees. The crank comes down to where it first can: B, C and D in
       line. */
    g_assert_true(resize(linkage, kinematics, BC, 30));
    double limit = acos((25 * 25 + 80 * 80 - (30 + cd) * (30 + cd)) / (2 * 25 * 80));
    g_assert_cmpfloat(limit, <, angle);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(distance(linkage, A, B), 25, 1e-9);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 30, 1e-4);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), cd, 1e-4);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, D), 30 + cd, 1e-6);

    /* It has not forgotten where it was put: lengths that fit there again
       bring it back, whatever was tried in between. */
    g_assert_true(resize(linkage, kinematics, BC, 45));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, angle);
    Point *by_way_of_30 = joint_positions(linkage);
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, angle);
    assert_joint_at(linkage, B, 15, 20);
    assert_joint_at(linkage, C, 65, 30);
    g_assert_true(resize(linkage, kinematics, BC, 45));
    Point *direct = joint_positions(linkage);
    g_assert_cmpmem(by_way_of_30, linkage->joints->len * sizeof(Point), direct,
                    linkage->joints->len * sizeof(Point));
    g_free(by_way_of_30);
    g_free(direct);

    /* Turning the crank by hand puts it somewhere new to stay. */
    g_assert_true(resize(linkage, kinematics, BC, 30));
    g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, -0.1), -0.1, 1e-12);
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit - 0.1, 1e-6);

    /* Going over old ground again is not turning it by hand. */
    guint watched = 0;
    kinematics_watch(kinematics, count_pose, &watched);
    double turned_to = kinematics_crank_angle(kinematics);
    g_assert_true(resize(linkage, kinematics, BC, 24));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), <, turned_to - 0.1);
    Point *before = joint_positions(linkage);
    double at = kinematics_crank_angle(kinematics);
    kinematics_revisit(kinematics, at - 0.2, at + 0.2);
    Point *after = joint_positions(linkage);
    g_assert_cmpmem(after, linkage->joints->len * sizeof(Point), before,
                    linkage->joints->len * sizeof(Point));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, at);
    /* Down 0.2 at a pose every quarter degree; up, the links stop it at once. */
    g_assert_cmpuint(watched, >=, 45);
    g_assert_cmpuint(watched, <=, 49);
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, turned_to);
    g_free(before);
    g_free(after);

    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_lengths_move_fixed_joints(void)
{
    /* The frame of the fixture: D moves along the frame and the crank pivot
       stays. */
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    double angle = kinematics_crank_angle(kinematics);
    double cd = kinematics_length(kinematics, CD);
    g_assert_true(resize(linkage, kinematics, DA, 90));
    g_assert_cmpfloat(kinematics_length(kinematics, DA), ==, 90);
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, angle);
    assert_joint_at(linkage, A, 0, 0);
    assert_joint_at(linkage, B, 15, 20);
    assert_joint_at(linkage, D, 90, 0);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), cd, 1e-9);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), sqrt(2600), 1e-9);
    check_every_pose(linkage, kinematics);
    /* Too far apart for the other three links to span. */
    g_assert_false(resize(linkage, kinematics, DA, 120));
    assert_joint_at(linkage, D, 90, 0);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* D is held by E as well, so the frame D-A moves A, crank and all, and
       D-E moves E. A link from a joint to itself has no length to change. */
    linkage = load_text(FRAME_CHAIN);
    kinematics = drive(linkage);
    enum { E = 4, BB = 5 };
    g_assert_true(kinematics_can_resize(kinematics, DA));
    g_assert_true(kinematics_can_resize(kinematics, DE));
    g_assert_false(kinematics_can_resize(kinematics, BB));
    g_assert_false(resize(linkage, kinematics, BB, 1));
    g_assert_true(resize(linkage, kinematics, DA, 70));
    assert_joint_at(linkage, A, 10, 0);
    assert_joint_at(linkage, B, 25, 20);
    assert_joint_at(linkage, D, 80, 0);
    assert_joint_at(linkage, E, 80, -30);
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, angle);
    g_assert_true(resize(linkage, kinematics, DE, 45));
    assert_joint_at(linkage, D, 80, 0);
    assert_joint_at(linkage, E, 80, -45);
    check_every_pose(linkage, kinematics);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* Three pivots that brace each other: no side can change alone. */
    linkage = load_text(FRAME_TRIANGLE);
    kinematics = drive(linkage);
    enum { EA = 5 };
    g_assert_false(kinematics_can_resize(kinematics, DA));
    g_assert_false(kinematics_can_resize(kinematics, DE));
    g_assert_false(kinematics_can_resize(kinematics, EA));
    g_assert_true(kinematics_can_resize(kinematics, BC));
    g_assert_false(resize(linkage, kinematics, DA, 70));
    assert_joint_at(linkage, D, 80, 0);
    g_assert_true(resize(linkage, kinematics, BC, 60));
    kinematics_free(kinematics);
    linkage_free(linkage);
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

/* What the viewer does after a change of lengths. Returns whether the crank
   is among the angles visited, and sets `low` and `high` to them if so. */
static gboolean redraw_trace(Trace *trace, Kinematics *kinematics, double *low, double *high)
{
    if (!trace_restart(trace, kinematics_crank_angle(kinematics), low, high))
        return FALSE;
    kinematics_revisit(kinematics, *low, *high);
    return TRUE;
}

static void test_trace_is_redrawn_for_new_lengths(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Trace *trace = trace_coupler(linkage, kinematics);
    const double degree = G_PI / 180;
    double start = kinematics_crank_angle(kinematics), bc = kinematics_length(kinematics, BC);
    double low, high;
    guint count, visited_count, again;

    kinematics_turn_crank(kinematics, 20 * degree);
    kinematics_turn_crank(kinematics, -40 * degree);
    trace_path(trace, &visited_count);
    g_assert_cmpuint(visited_count, >=, 161);

    /* A longer coupler: the path is the new linkage's over the same crank
       angles, from the low end of them to the high. */
    g_assert_true(resize(linkage, kinematics, BC, 60));
    g_assert_true(redraw_trace(trace, kinematics, &low, &high));
    g_assert_cmpfloat_with_epsilon(low, start - 20 * degree, 1e-12);
    g_assert_cmpfloat_with_epsilon(high, start + 20 * degree, 1e-12);
    const Point *path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, visited_count - 2);
    g_assert_cmpuint(count, <=, visited_count + 2);
    assert_at_coupler_middle(linkage, path[0]);
    Point low_end = path[0], high_end = path[count - 1];
    kinematics_turn_crank(kinematics, 40 * degree);
    assert_at_coupler_middle(linkage, high_end);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 60, 1e-9);
    g_assert_cmpfloat(hypot(high_end.x - low_end.x, high_end.y - low_end.y), >, 5);
    /* All of it old ground. */
    path = trace_path(trace, &again);
    g_assert_cmpuint(again, ==, count);
    kinematics_turn_crank(kinematics, -40 * degree);

    /* A coupler that stops the crank partway through those angles: the path
       covers what can be reached of them, which ends at the crank. */
    g_assert_true(resize(linkage, kinematics, BC, 36));
    g_assert_true(redraw_trace(trace, kinematics, &low, &high));
    path = trace_path(trace, &count);
    assert_at_coupler_middle(linkage, path[0]);
    kinematics_turn_crank(kinematics, 40 * degree);
    double limit = kinematics_crank_angle(kinematics);
    g_assert_cmpfloat(limit, >, low + 5 * degree);
    g_assert_cmpfloat(limit, <, high - 5 * degree);
    path = trace_path(trace, &again);
    g_assert_cmpuint(again, ==, count);
    g_assert_cmpfloat_with_epsilon(count, (limit - low) / (degree / 4), 3);
    assert_at_coupler_middle(linkage, path[count - 1]);
    kinematics_turn_crank(kinematics, low - limit);

    /* The rest comes back with a coupler that reaches it. */
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_true(redraw_trace(trace, kinematics, &low, &high));
    g_assert_cmpfloat_with_epsilon(low, start - 20 * degree, 1e-9);
    g_assert_cmpfloat_with_epsilon(high, start + 20 * degree, 1e-9);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, visited_count - 2);
    g_assert_cmpuint(count, <=, visited_count + 2);
    assert_at_coupler_middle(linkage, path[0]);
    g_assert_cmpfloat(hypot(path[0].x - low_end.x, path[0].y - low_end.y), >, 1);
    high_end = path[count - 1];
    kinematics_turn_crank(kinematics, 40 * degree);
    assert_at_coupler_middle(linkage, high_end);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), bc, 1e-9);

    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* Lengths that leave the crank outside the angles visited: the path
       starts where the crank is, and grows from there as it is turned. */
    linkage = load(FOUR_BAR);
    kinematics = drive(linkage);
    trace = trace_coupler(linkage, kinematics);
    g_assert_true(resize(linkage, kinematics, BC, 30));
    g_assert_false(redraw_trace(trace, kinematics, &low, &high));
    limit = kinematics_crank_angle(kinematics);
    g_assert_cmpfloat(limit, <, start - 5 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, ==, 1);
    assert_at_coupler_middle(linkage, path[0]);
    kinematics_turn_crank(kinematics, -5 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, 21);
    assert_at_coupler_middle(linkage, path[0]);
    /* Visited now: from there up to where the crank began. */
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_true(redraw_trace(trace, kinematics, &low, &high));
    g_assert_cmpfloat_with_epsilon(low, limit - 5 * degree, 1e-9);
    g_assert_cmpfloat(high, ==, start);

    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* A curve that has closed stays closed, whatever turn the crank is on. */
    linkage = load_text(CRANK_ROCKER);
    kinematics = drive(linkage);
    trace = trace_coupler(linkage, kinematics);
    kinematics_turn_crank(kinematics, 5 * G_PI);
    g_assert_true(resize(linkage, kinematics, BC, 38));
    g_assert_true(redraw_trace(trace, kinematics, &low, &high));
    g_assert_cmpfloat_with_epsilon(high - low, 2 * G_PI, 1e-9);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, 1440);
    g_assert_cmpuint(count, <=, 1442);
    g_assert_cmpfloat(hypot(path[0].x - path[count - 1].x, path[0].y - path[count - 1].y), <, 0.1);
    /* It runs from half a turn behind the crank to half a turn ahead, so a
       quarter turn ahead is three quarters of the way along it. */
    Point ahead = path[count * 3 / 4];
    kinematics_turn_crank(kinematics, G_PI / 2);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 38, 1e-9);
    g_assert_cmpfloat_with_epsilon(ahead.x, (joint(linkage, B)->x + joint(linkage, C)->x) / 2, 0.1);
    g_assert_cmpfloat_with_epsilon(ahead.y, (joint(linkage, B)->y + joint(linkage, C)->y) / 2, 0.1);
    g_assert_cmpfloat(hypot(ahead.x - path[0].x, ahead.y - path[0].y), >, 1);

    trace_free(trace);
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

static void test_trace_clear_forgets_what_was_visited(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Trace *trace = trace_coupler(linkage, kinematics);
    const double degree = G_PI / 180;
    double low, high;
    guint count;

    kinematics_turn_crank(kinematics, 20 * degree);
    kinematics_turn_crank(kinematics, -30 * degree);
    trace_path(trace, &count);
    g_assert_cmpuint(count, >=, 121);

    /* Nothing is left but where the point is now. */
    double cleared_at = kinematics_crank_angle(kinematics);
    trace_clear(trace, cleared_at);
    const Point *path = trace_path(trace, &count);
    g_assert_cmpuint(count, ==, 1);
    assert_at_coupler_middle(linkage, path[0]);

    /* Neither a moved point nor new lengths bring the old path back. */
    trace_move(trace, 0.25);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, ==, 1);
    assert_point(path[0], trace_point(trace).x, trace_point(trace).y);
    g_assert_true(resize(linkage, kinematics, CD, kinematics_length(kinematics, CD) + 1));
    g_assert_true(redraw_trace(trace, kinematics, &low, &high));
    g_assert_cmpfloat(low, ==, cleared_at);
    g_assert_cmpfloat(high, ==, cleared_at);
    trace_path(trace, &count);
    g_assert_cmpuint(count, ==, 1);

    /* Ground that was old before is new again, and only it is drawn. */
    kinematics_turn_crank(kinematics, 5 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, 21);
    g_assert_cmpuint(count, <=, 23);
    assert_point(path[count - 1], trace_point(trace).x, trace_point(trace).y);

    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* A closed curve opens again, and is drawn as the crank goes round. */
    linkage = load_text(CRANK_ROCKER);
    kinematics = drive(linkage);
    trace = trace_coupler(linkage, kinematics);
    kinematics_turn_crank(kinematics, 3 * G_PI);
    trace_clear(trace, kinematics_crank_angle(kinematics));
    kinematics_turn_crank(kinematics, 90 * degree);
    path = trace_path(trace, &count);
    g_assert_cmpuint(count, >=, 361);
    g_assert_cmpuint(count, <=, 363);
    assert_at_coupler_middle(linkage, path[count - 1]);

    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_trace_snaps_to_ends(void)
{
    /* Within reach of an end, the end; elsewhere, where it was asked. */
    g_assert_cmpfloat(trace_snap_to_ends(0.02, 0.03), ==, 0);
    g_assert_cmpfloat(trace_snap_to_ends(0.98, 0.03), ==, 1);
    g_assert_cmpfloat(trace_snap_to_ends(0, 0.03), ==, 0);
    g_assert_cmpfloat(trace_snap_to_ends(1, 0.03), ==, 1);
    g_assert_cmpfloat(trace_snap_to_ends(0.04, 0.03), ==, 0.04);
    g_assert_cmpfloat(trace_snap_to_ends(0.96, 0.03), ==, 0.96);
    g_assert_cmpfloat(trace_snap_to_ends(0.5, 0.03), ==, 0.5);
    g_assert_cmpfloat(trace_snap_to_ends(0.02, 0), ==, 0.02);

    /* A link so short that all of it is within reach keeps its middle half. */
    g_assert_cmpfloat(trace_snap_to_ends(0.2, 3), ==, 0);
    g_assert_cmpfloat(trace_snap_to_ends(0.3, 3), ==, 0.3);
    g_assert_cmpfloat(trace_snap_to_ends(0.5, 3), ==, 0.5);
    g_assert_cmpfloat(trace_snap_to_ends(0.7, 3), ==, 0.7);
    g_assert_cmpfloat(trace_snap_to_ends(0.8, 3), ==, 1);

    /* A point on an end is where the joint is, to the last bit, in every
       pose. */
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Trace *trace = trace_coupler(linkage, kinematics);

    for (guint end = 0; end < 2; end++) {
        const Joint *at = joint(linkage, end ? C : B);
        trace_move(trace, end);
        /* Down from the file's pose, then back up through it and beyond. */
        for (int i = 0; i < (end ? 600 : 300); i++) {
            kinematics_turn_crank(kinematics, (end ? 0.1 : -0.1) * G_PI / 180);
            g_assert_cmpfloat(trace_point(trace).x, ==, at->x);
            g_assert_cmpfloat(trace_point(trace).y, ==, at->y);
        }
        guint count;
        const Point *path = trace_path(trace, &count);
        const Point *newest = &path[end ? count - 1 : 0];
        g_assert_cmpfloat(newest->x, ==, at->x);
        g_assert_cmpfloat(newest->y, ==, at->y);
    }

    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

/* Two points of one coupler, as the viewer traces them: one going over of
   the crank angles visited redraws both paths. */
static void test_trace_pair_is_redrawn_together(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Trace *traces[2] = {
        trace_new(linkage, B, C, 0.5, kinematics_crank_angle(kinematics)),
        trace_new(linkage, B, C, 0.75, kinematics_crank_angle(kinematics)),
    };
    kinematics_watch(kinematics, record_both, traces);
    const double degree = G_PI / 180;
    double low[2], high[2];
    guint count[2];

    kinematics_turn_crank(kinematics, 20 * degree);
    kinematics_turn_crank(kinematics, -30 * degree);
    trace_move(traces[0], 0.1);

    g_assert_true(resize(linkage, kinematics, BC, 60));
    for (guint i = 0; i < 2; i++)
        g_assert_true(trace_restart(traces[i], kinematics_crank_angle(kinematics), &low[i],
                                    &high[i]));
    g_assert_cmpfloat(low[0], ==, low[1]);
    g_assert_cmpfloat(high[0], ==, high[1]);
    kinematics_revisit(kinematics, low[0], high[0]);

    /* Each path is its own point's, at the same crank angles as the other. */
    const Point *near = trace_path(traces[0], &count[0]);
    const Point *far = trace_path(traces[1], &count[1]);
    g_assert_cmpuint(count[0], >=, 119);
    g_assert_cmpuint(count[0], ==, count[1]);
    for (guint i = 0; i < count[0]; i++) {
        /* 0.1 and 0.75 of the way along a coupler 60 long. */
        g_assert_cmpfloat_with_epsilon(hypot(far[i].x - near[i].x, far[i].y - near[i].y), 39, 1e-9);
    }
    g_assert_cmpfloat(hypot(near[0].x - near[count[0] - 1].x, near[0].y - near[count[0] - 1].y),
                      >, 5);

    /* Clearing one leaves the other. */
    trace_clear(traces[0], kinematics_crank_angle(kinematics));
    trace_path(traces[0], &count[0]);
    g_assert_cmpuint(count[0], ==, 1);
    guint kept;
    trace_path(traces[1], &kept);
    g_assert_cmpuint(kept, ==, count[1]);

    trace_free(traces[0]);
    trace_free(traces[1]);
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
    g_test_add_func("/lengths/resize-links", test_lengths_resize_links);
    g_test_add_func("/lengths/reject-what-cannot-be", test_lengths_reject_what_cannot_be);
    g_test_add_func("/lengths/keep-crank-as-near-as-they-can",
                    test_lengths_keep_crank_as_near_as_they_can);
    g_test_add_func("/lengths/move-fixed-joints", test_lengths_move_fixed_joints);
    g_test_add_func("/trace/grows-with-new-ground-only", test_trace_grows_with_new_ground_only);
    g_test_add_func("/trace/follows-moved-point", test_trace_follows_moved_point);
    g_test_add_func("/trace/is-redrawn-for-new-lengths", test_trace_is_redrawn_for_new_lengths);
    g_test_add_func("/trace/closes-after-full-turn", test_trace_closes_after_full_turn);
    g_test_add_func("/trace/clear-forgets-what-was-visited",
                    test_trace_clear_forgets_what_was_visited);
    g_test_add_func("/trace/snaps-to-ends", test_trace_snaps_to_ends);
    g_test_add_func("/trace/pair-is-redrawn-together", test_trace_pair_is_redrawn_together);
    g_test_add_func("/motor/runs-from-limit-to-limit", test_motor_runs_from_limit_to_limit);
    g_test_add_func("/motor/turns-back-when-started-at-limit", test_motor_turns_back_when_started_at_limit);
    g_test_add_func("/motor/carries-on-after-interruption", test_motor_carries_on_after_interruption);
    g_test_add_func("/motor/gives-up-on-rigid-linkage", test_motor_gives_up_on_rigid_linkage);
    g_test_add_func("/motor/keeps-turning-a-full-crank", test_motor_keeps_turning_a_full_crank);
    return g_test_run();
}
