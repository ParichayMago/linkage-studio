#include <glib.h>
#include <glib/gstdio.h>
#include <math.h>

#include "document.h"
#include "kinematics.h"
#include "length_text.h"
#include "motor.h"
#include "trace.h"

#define FOUR_BAR "fixtures/four-bar.json"
#define CRANK_ROCKER_FIXTURE "fixtures/crank-rocker.json"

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

/* The crank-rocker fixture has the four-bar fixture's frame and crank, with
   a coupler and a rocker that let the crank go all the way round where the
   four-bar's stop it. */
static void test_crank_rocker_fixture_turns_fully(void)
{
    enum { AB, BC, CD, DA };
    Linkage *linkage = load(CRANK_ROCKER_FIXTURE), *four_bar = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage), *stopped = drive(four_bar);
    double *lengths = link_lengths(linkage);
    Bounds reach = kinematics_reach(kinematics);

    g_assert_cmpfloat_with_epsilon(lengths[AB], kinematics_length(stopped, AB), 1e-12);
    g_assert_cmpfloat_with_epsilon(lengths[DA], kinematics_length(stopped, DA), 1e-12);
    g_assert_cmpfloat_with_epsilon(lengths[BC], 53, 1e-12);
    g_assert_cmpfloat_with_epsilon(lengths[CD], 68, 1e-12);

    /* Two turns one way and two turns back. */
    for (int i = 0; i < 1440; i++) {
        double step = (i < 720 ? 1 : -1) * G_PI / 180;
        g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, step), step, 1e-12);
        assert_pose_is_valid(linkage, lengths, reach);
    }
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->x, 20, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->y, 15, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->x, 48, 1e-9);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->y, 60, 1e-9);

    g_assert_cmpfloat(kinematics_turn_crank(stopped, 2 * G_PI), <, 2 * G_PI - 0.1);

    g_free(lengths);
    kinematics_free(stopped);
    kinematics_free(kinematics);
    linkage_free(four_bar);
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

static void test_lengths_are_solved_from_where_the_crank_is(void)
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

    /* That is where the crank is now. Lengths that fit there leave it
       there and are solved from there: it does not go back to where it was
       before the coupler of 30 moved it, though they would fit there too. */
    double moved_to = kinematics_crank_angle(kinematics);
    g_assert_true(resize(linkage, kinematics, BC, 45));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, moved_to);
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, moved_to);
    assert_joint_at(linkage, B, 25 * cos(moved_to), 25 * sin(moved_to));
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), bc, 1e-9);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), cd, 1e-9);
    g_assert_cmpfloat(side(linkage, B, D, C), >, 0);

    /* The file's lengths, then, with the crank elsewhere than the file has
       it; and a linkage that had not been by way of 30 is still at the
       file's angle with the same lengths. */
    Linkage *untouched = load(FOUR_BAR);
    Kinematics *direct = drive(untouched);
    g_assert_true(resize(untouched, direct, BC, 45));
    g_assert_true(resize(untouched, direct, BC, bc));
    g_assert_cmpfloat(kinematics_crank_angle(direct), ==, angle);
    assert_joint_at(untouched, B, 15, 20);
    assert_joint_at(untouched, C, 65, 30);
    kinematics_free(direct);
    linkage_free(untouched);

    /* A length that does not fit changes nothing, the crank's angle
       included. */
    g_assert_false(resize(linkage, kinematics, BC, 500));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, moved_to);

    /* Turned by hand, it is solved from where the hand left it. */
    g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, -0.1), -0.1, 1e-12);
    g_assert_true(resize(linkage, kinematics, BC, 45));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), moved_to - 0.1, 1e-12);
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), moved_to - 0.1, 1e-12);

    /* Going over old ground again leaves it where it is. */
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
    /* So the next lengths are solved from there too, and not from an end
       of the ground gone over. */
    g_assert_true(resize(linkage, kinematics, BC, bc));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, at);
    g_free(before);
    g_free(after);

    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_lengths_find_where_the_links_only_just_join(void)
{
    /* The fixture's crank-rocker with a rocker of 2: the coupler and the
       rocker reach from B to D only stretched out in line, and only with
       the crank lying along the frame, which no angle a quarter degree at a
       time from the file's 36.87 degrees comes to. */
    Linkage *linkage = load(CRANK_ROCKER_FIXTURE);
    Kinematics *kinematics = drive(linkage);
    g_assert_true(resize(linkage, kinematics, CD, 2));
    g_assert_cmpfloat(kinematics_length(kinematics, CD), ==, 2);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), 0, 1e-4);
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->x, 25, 1e-3);
    g_assert_cmpfloat_with_epsilon(joint(linkage, B)->y, 0, 1e-3);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->x, 78, 1e-3);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->y, 0, 1e-3);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 53, 1e-4);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), 2, 1e-4);

    /* It is held there: the reach is that one pose, and the crank does not
       turn. */
    Bounds reach = kinematics_reach(kinematics);
    g_assert_cmpfloat_with_epsilon(reach.min_x, 0, 1e-3);
    g_assert_cmpfloat_with_epsilon(reach.max_x, 80, 1e-3);
    g_assert_cmpfloat_with_epsilon(reach.min_y, 0, 1e-3);
    g_assert_cmpfloat_with_epsilon(reach.max_y, 0, 1e-3);
    g_assert_cmpfloat(fabs(kinematics_turn_crank(kinematics, 0.2)), <, 1e-4);
    g_assert_cmpfloat(fabs(kinematics_turn_crank(kinematics, -0.2)), <, 1e-4);

    /* A longer rocker is solved from there, and frees the crank. */
    double held_at = kinematics_crank_angle(kinematics);
    g_assert_true(resize(linkage, kinematics, CD, 2.5));
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, held_at);
    g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, 0.05), 0.05, 1e-12);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 53, 1e-9);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), 2.5, 1e-9);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* The longest rocker there can be, with the crank the other way out. */
    linkage = load(CRANK_ROCKER_FIXTURE);
    kinematics = drive(linkage);
    g_assert_true(resize(linkage, kinematics, CD, 158));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), G_PI, 1e-4);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->x, -78, 1e-3);
    g_assert_cmpfloat_with_epsilon(joint(linkage, C)->y, 0, 1e-3);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* A rocker a hair longer than 2 lets the crank move a tenth of a degree
       either side of the frame: less than the quarter degree between the
       angles tried, and found all the same, at the end nearest the crank. */
    linkage = load(CRANK_ROCKER_FIXTURE);
    kinematics = drive(linkage);
    g_assert_true(resize(linkage, kinematics, CD, 2.00005));
    double end = kinematics_crank_angle(kinematics);
    g_assert_cmpfloat(end, >, 0.05 * G_PI / 180);
    g_assert_cmpfloat(end, <, 0.125 * G_PI / 180);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), 53, 1e-4);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), 2.00005, 1e-4);
    g_assert_cmpfloat(fabs(kinematics_turn_crank(kinematics, 0.2)), <, 1e-6);
    g_assert_cmpfloat_with_epsilon(kinematics_turn_crank(kinematics, -0.2), -2 * end, 1e-6);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* A hair shorter than 2 will not reach at any angle, and changes nothing. */
    linkage = load(CRANK_ROCKER_FIXTURE);
    kinematics = drive(linkage);
    double angle = kinematics_crank_angle(kinematics);
    g_assert_false(resize(linkage, kinematics, CD, 1.999));
    g_assert_cmpfloat(kinematics_length(kinematics, CD), ==, 68);
    g_assert_cmpfloat(kinematics_crank_angle(kinematics), ==, angle);
    g_assert_cmpfloat(joint(linkage, C)->x, ==, 48);
    g_assert_cmpfloat(joint(linkage, C)->y, ==, 60);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* A brace leaves a linkage one pose, so a new length for the brace can
       only be met at one crank angle either side of the frame. */
    const guint brace = 4;
    linkage = load_text(BRACED);
    kinematics = drive(linkage);
    double bc = kinematics_length(kinematics, BC), cd = kinematics_length(kinematics, CD);
    g_assert_true(resize(linkage, kinematics, brace, 70));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics),
                                   acos((25 * 25 + 80 * 80 - 70 * 70) / (2.0 * 25 * 80)), 1e-5);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, D), 70, 1e-4);
    g_assert_cmpfloat_with_epsilon(distance(linkage, B, C), bc, 1e-4);
    g_assert_cmpfloat_with_epsilon(distance(linkage, C, D), cd, 1e-4);
    g_assert_cmpfloat(side(linkage, B, D, C), >, 0);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void assert_step(const char *text, double drawn, double step, const char *expected)
{
    char *stepped = length_step(text, drawn, step);
    g_assert_cmpstr(stepped, ==, expected);
    g_free(stepped);
}

static void test_lengths_step_the_text_of_a_field(void)
{
    const double drawn = sqrt(2600); /* the four-bar's coupler, shown as 50.99 */

    /* A tenth at a time, and one at a time: the decimal places typed stay,
       and a whole number gets the one a tenth needs. */
    assert_step("50.99", drawn, LENGTH_STEP, "51.09");
    assert_step("50.99", drawn, -LENGTH_STEP, "50.89");
    assert_step("50.99", drawn, LENGTH_BIG_STEP, "51.99");
    assert_step("50.99", drawn, -LENGTH_BIG_STEP, "49.99");
    assert_step("25", drawn, LENGTH_STEP, "25.1");
    assert_step("25", drawn, -LENGTH_STEP, "24.9");
    assert_step("25", drawn, LENGTH_BIG_STEP, "26");
    assert_step("1.005", drawn, LENGTH_STEP, "1.105");
    assert_step(" 7 ", drawn, LENGTH_BIG_STEP, "8");
    assert_step("1.", drawn, LENGTH_STEP, "1.1");

    /* No zeros are left on the end, and tenths add up without drifting. */
    assert_step("24.9", drawn, LENGTH_STEP, "25");
    assert_step("9.95", drawn, LENGTH_STEP, "10.05");
    char *text = g_strdup("0.1");
    for (int i = 0; i < 1000; i++) {
        char *next = length_step(text, drawn, LENGTH_STEP);
        g_free(text);
        text = next;
    }
    g_assert_cmpstr(text, ==, "100.1");
    for (int i = 0; i < 1000; i++) {
        char *next = length_step(text, drawn, -LENGTH_STEP);
        g_free(text);
        text = next;
    }
    g_assert_cmpstr(text, ==, "0.1");
    g_free(text);

    /* A field that holds no length steps from the one drawn, as it is
       shown. */
    assert_step("", drawn, LENGTH_STEP, "51.09");
    assert_step("abc", drawn, -LENGTH_BIG_STEP, "49.99");
    assert_step("0.", drawn, LENGTH_STEP, "51.09");
    assert_step("-3", 80, LENGTH_BIG_STEP, "81");

    /* A step that would leave nothing above zero is not taken. */
    assert_step("0.1", drawn, -LENGTH_STEP, NULL);
    assert_step("1", drawn, -LENGTH_BIG_STEP, NULL);
    assert_step("0.5", drawn, -LENGTH_BIG_STEP, NULL);
    assert_step("0.05", drawn, -LENGTH_STEP, NULL);
    assert_step("0.2", drawn, -LENGTH_STEP, "0.1");
    assert_step("1.1", drawn, -LENGTH_BIG_STEP, "0.1");
    assert_step("", 0.1, -LENGTH_STEP, NULL);
    /* Up from a length too short to show as anything but 0. */
    assert_step("", 1e-14, LENGTH_STEP, "0.1");

    /* What a step gives reads back as the length it shows. */
    double length;
    char *stepped = length_step("50.99", drawn, LENGTH_STEP);
    g_assert_true(length_parse(stepped, &length));
    g_assert_cmpfloat(length, ==, 51.09);
    g_free(stepped);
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

/* Records in each of an array of traces that ends with NULL. */
static void record_each(double crank_angle, gpointer user_data)
{
    for (Trace **trace = user_data; *trace; trace++)
        trace_record(*trace, crank_angle);
}

static void assert_same_path(const Trace *trace, const Trace *other)
{
    guint count, other_count;
    const Point *path = trace_path(trace, &count);
    const Point *other_path = trace_path(other, &other_count);
    g_assert_cmpuint(count, ==, other_count);
    for (guint i = 0; i < count; i++) {
        g_assert_cmpfloat(path[i].x, ==, other_path[i].x);
        g_assert_cmpfloat(path[i].y, ==, other_path[i].y);
    }
}

/* A copy is the trace of another point of the link, as if that point had
   been traced all along. */
static void test_trace_copy_has_been_everywhere(void)
{
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    /* The first gets copied; the second is where the copy goes, from the
       start. */
    Trace *traces[4] = {
        trace_new(linkage, B, C, 0.5, kinematics_crank_angle(kinematics)),
        trace_new(linkage, B, C, 0.25, kinematics_crank_angle(kinematics)),
        NULL,
        NULL,
    };
    const double degree = G_PI / 180;
    guint count, before;

    kinematics_watch(kinematics, record_each, traces);
    kinematics_turn_crank(kinematics, 10 * degree);
    kinematics_turn_crank(kinematics, -25 * degree);
    trace_path(traces[0], &before);

    Trace *copy = traces[2] = trace_copy(traces[0], 0.25);
    g_assert_cmpfloat(trace_along(copy), ==, 0.25);
    assert_same_path(copy, traces[1]);
    assert_point(trace_point(copy), trace_point(traces[1]).x, trace_point(traces[1]).y);

    /* The one copied is as it was. */
    g_assert_cmpfloat(trace_along(traces[0]), ==, 0.5);
    const Point *path = trace_path(traces[0], &count);
    g_assert_cmpuint(count, ==, before);
    assert_at_coupler_middle(linkage, path[0]);

    /* From here on the copy is recorded like any other: old ground adds
       nothing, and new ground at either end does. */
    kinematics_turn_crank(kinematics, 10 * degree);
    trace_path(copy, &count);
    g_assert_cmpuint(count, ==, before);
    kinematics_turn_crank(kinematics, 40 * degree);
    kinematics_turn_crank(kinematics, -60 * degree);
    trace_path(copy, &count);
    g_assert_cmpuint(count, >=, before + 60);
    assert_same_path(copy, traces[1]);
    TraceAngles angles = trace_angles(copy), other = trace_angles(traces[1]);
    g_assert_cmpfloat(angles.low, ==, other.low);
    g_assert_cmpfloat(angles.high, ==, other.high);
    g_assert_cmpfloat(angles.visited_low, ==, other.visited_low);
    g_assert_cmpfloat(angles.visited_high, ==, other.visited_high);

    /* The two are moved, cleared and freed apart. */
    trace_move(copy, 0.75);
    path = trace_path(traces[0], &count);
    assert_at_coupler_middle(linkage, path[0]);
    trace_clear(traces[0], kinematics_crank_angle(kinematics));
    trace_free(traces[0]);
    trace_move(copy, 0.25);
    assert_same_path(copy, traces[1]);

    trace_free(copy);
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

/* Two points of one coupler: one going over of the crank angles visited
   redraws both paths. */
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

static void test_json_writes_what_it_reads(void)
{
    const double numbers[] = {0, 65, -20.5, 0.1, 1.0 / 3, 50.99019513592785, 1e-300, 6.02e23, -1e-7};
    const char *name = "a \"quoted\" back\\slash\ttab \303\251";
    JsonValue *root = json_new(JSON_OBJECT);
    JsonValue *list = json_set(root, "numbers", json_new(JSON_ARRAY));
    for (guint i = 0; i < G_N_ELEMENTS(numbers); i++)
        json_append(list, json_new_number(numbers[i]));
    json_set(root, name, json_new_string(name));
    JsonValue *nested = json_set(root, "nested", json_new(JSON_ARRAY));
    json_append(json_append(nested, json_new(JSON_ARRAY)), json_new_number(1));
    json_append(nested, json_new(JSON_OBJECT));
    json_set(root, "empty", json_new(JSON_ARRAY));

    char *text = json_write(root);
    GError *error = NULL;
    JsonValue *read = json_parse(text, &error);
    g_assert_no_error(error);
    const JsonValue *read_list = json_member(read, "numbers");
    g_assert_cmpuint(read_list->items->len, ==, G_N_ELEMENTS(numbers));
    for (guint i = 0; i < G_N_ELEMENTS(numbers); i++)
        g_assert_cmpfloat(((JsonValue *)g_ptr_array_index(read_list->items, i))->number, ==,
                          numbers[i]);
    g_assert_cmpstr(json_member(read, name)->string, ==, name);
    g_assert_cmpuint(json_member(read, "nested")->items->len, ==, 2);
    g_assert_cmpuint(json_member(read, "empty")->items->len, ==, 0);
    json_free(read);
    json_free(root);
    g_free(text);

    /* Plain values share a line; arrays and objects get one each. A number
       has no more digits than it needs. */
    root = json_new(JSON_OBJECT);
    JsonValue *joints = json_set(root, "joints", json_new(JSON_OBJECT));
    JsonValue *position = json_set(joints, "A", json_new(JSON_ARRAY));
    json_append(position, json_new_number(0.1));
    json_append(position, json_new_number(-20));
    json_append(json_set(root, "fixed", json_new(JSON_ARRAY)), json_new_string("A"));
    json_append(json_set(root, "bad", json_new(JSON_ARRAY)), json_new_number(NAN));
    text = json_write(root);
    g_assert_cmpstr(text, ==,
                    "{\n"
                    "  \"joints\": {\n"
                    "    \"A\": [0.1, -20]\n"
                    "  },\n"
                    "  \"fixed\": [\"A\"],\n"
                    "  \"bad\": [null]\n"
                    "}\n");
    json_free(root);
    g_free(text);
}

static char *temporary_path(void)
{
    GError *error = NULL;
    char *path = NULL;
    int fd = g_file_open_tmp("linkage-XXXXXX.json", &path, &error);
    g_assert_no_error(error);
    g_close(fd, NULL);
    return path;
}

/* Saves a linkage and its traces, and reads the file back. */
static Linkage *save_and_load(const Linkage *linkage, const SavedTraces *traces, SavedTraces **read)
{
    GError *error = NULL;
    char *path = temporary_path();
    g_assert_true(document_save(path, linkage, traces, &error));
    g_assert_no_error(error);
    Linkage *loaded = document_load(path, read, &error);
    g_assert_no_error(error);
    g_assert_nonnull(loaded);
    g_unlink(path);
    g_free(path);
    return loaded;
}

/* How far a point is from the nearest part of a path. */
static double distance_to_path(Point point, const Point *path, guint count)
{
    double nearest = hypot(point.x - path[0].x, point.y - path[0].y);
    for (guint i = 0; i + 1 < count; i++) {
        double dx = path[i + 1].x - path[i].x, dy = path[i + 1].y - path[i].y;
        double along = 0;
        if (dx != 0 || dy != 0)
            along = CLAMP(((point.x - path[i].x) * dx + (point.y - path[i].y) * dy) /
                              (dx * dx + dy * dy), 0, 1);
        nearest = fmin(nearest, hypot(point.x - (path[i].x + along * dx),
                                      point.y - (path[i].y + along * dy)));
    }
    return nearest;
}

/* Two paths that lie along each other: no point of either is further than
   `apart` from the other. */
static void assert_curves_within(const Trace *trace, const Trace *other, double apart)
{
    guint count, other_count;
    const Point *path = trace_path(trace, &count);
    const Point *other_path = trace_path(other, &other_count);

    for (guint i = 0; i < count; i++)
        g_assert_cmpfloat(distance_to_path(path[i], other_path, other_count), <, apart);
    for (guint i = 0; i < other_count; i++)
        g_assert_cmpfloat(distance_to_path(other_path[i], path, count), <, apart);
}

/* Two paths that are the same curve, each sampled at its own crank angles
   a quarter of a degree apart or less: no point of either is further than
   `apart` from the other, and the ends are the same. */
static void assert_same_curve(const Trace *trace, const Trace *other, double apart)
{
    guint count, other_count;
    const Point *path = trace_path(trace, &count);
    const Point *other_path = trace_path(other, &other_count);

    /* A path that has closed may start anywhere on its curve. */
    TraceAngles angles = trace_angles(trace);
    if (angles.high - angles.low < TRACE_FULL_TURN) {
        assert_point(path[0], other_path[0].x, other_path[0].y);
        assert_point(path[count - 1], other_path[other_count - 1].x,
                     other_path[other_count - 1].y);
    }
    assert_curves_within(trace, other, apart);
}

static void assert_same_angles(const Trace *trace, double crank, const Trace *other,
                               double other_crank)
{
    TraceAngles angles = trace_angles(trace), others = trace_angles(other);
    g_assert_cmpfloat_with_epsilon(angles.low - crank, others.low - other_crank, 1e-9);
    g_assert_cmpfloat_with_epsilon(angles.high - crank, others.high - other_crank, 1e-9);
    g_assert_cmpfloat_with_epsilon(angles.visited_low - crank, others.visited_low - other_crank,
                                   1e-9);
    g_assert_cmpfloat_with_epsilon(angles.visited_high - crank, others.visited_high - other_crank,
                                   1e-9);
}

/* A linkage with two traces on its coupler B-C, as a file may hold them. */
typedef struct {
    Linkage *linkage;
    Kinematics *kinematics;
    Trace *traces[2];
} Traced;

static Traced traced_new(Linkage *linkage)
{
    Traced traced = {linkage, drive(linkage), {NULL, NULL}};
    for (guint i = 0; i < 2; i++)
        traced.traces[i] = trace_new(linkage, B, C, i ? 1.0 / 3 : 0.5,
                                     kinematics_crank_angle(traced.kinematics));
    return traced;
}

static void traced_free(Traced *traced)
{
    trace_free(traced->traces[0]);
    trace_free(traced->traces[1]);
    kinematics_free(traced->kinematics);
    linkage_free(traced->linkage);
}

/* Saves what is traced and opens the file as the viewer does. Without
   `ends`, the file is one that does not say how the link lay, as files were
   once written, and its paths are drawn again. */
static void traced_reopen_as(const Traced *traced, Traced *reopened, gboolean ends)
{
    static const char *const colors[] = {"teal", "brown"};
    SavedTraces *saved = saved_traces_new(traced->traces, colors, 2,
                                          kinematics_crank_angle(traced->kinematics));
    SavedTraces *read;
    if (!ends)
        g_clear_pointer(&saved->poses, g_array_unref);
    *reopened = traced_new(save_and_load(traced->linkage, saved, &read));

    g_assert_nonnull(read);
    g_assert_true(ends ? read->poses != NULL : read->poses == NULL);
    g_assert_cmpuint(read->points->len, ==, 2);
    for (guint i = 0; i < 2; i++) {
        const SavedPoint *point = &g_array_index(read->points, SavedPoint, i);
        g_assert_cmpstr(point->color, ==, colors[i]);
        g_assert_cmpfloat(point->along, ==, trace_along(traced->traces[i]));
    }
    kinematics_watch(reopened->kinematics, record_both, reopened->traces);
    saved_traces_restore(read, reopened->traces, reopened->kinematics);
    saved_traces_free(read);
    saved_traces_free(saved);
}

/* The same path, point for point and to the last bit. */
static void assert_very_path(const Trace *trace, const Trace *other)
{
    guint count, other_count;
    const Point *path = trace_path(trace, &count);
    const Point *other_path = trace_path(other, &other_count);

    g_assert_cmpuint(count, ==, other_count);
    for (guint i = 0; i < count; i++) {
        g_assert_cmpfloat(path[i].x, ==, other_path[i].x);
        g_assert_cmpfloat(path[i].y, ==, other_path[i].y);
    }
}

/* Saves what is traced and opens the file as the viewer does, which brings
   the paths back as they were. */
static void traced_reopen(const Traced *traced, Traced *reopened)
{
    traced_reopen_as(traced, reopened, TRUE);
    for (guint i = 0; i < 2; i++)
        assert_very_path(traced->traces[i], reopened->traces[i]);
}

/* The same joints in the same places, or to the last bit when `epsilon` is 0. */
static void assert_same_pose(const Linkage *linkage, const Linkage *other, double epsilon)
{
    g_assert_cmpuint(linkage->joints->len, ==, other->joints->len);
    for (guint i = 0; i < linkage->joints->len; i++) {
        g_assert_cmpstr(joint(linkage, i)->name, ==, joint(other, i)->name);
        g_assert_true(joint(linkage, i)->fixed == joint(other, i)->fixed);
        g_assert_cmpfloat(fabs(joint(linkage, i)->x - joint(other, i)->x), <=, epsilon);
        g_assert_cmpfloat(fabs(joint(linkage, i)->y - joint(other, i)->y), <=, epsilon);
    }
}

static void assert_reopened_like(Traced *traced, Traced *reopened, double apart)
{
    double crank = kinematics_crank_angle(traced->kinematics);
    double reopened_crank = kinematics_crank_angle(reopened->kinematics);

    /* The pose to the last bit, and the crank at its angle, less any turns
       it had made. */
    assert_same_pose(traced->linkage, reopened->linkage, 0);
    g_assert_cmpfloat_with_epsilon(remainder(crank - reopened_crank, 2 * G_PI), 0, 1e-12);
    /* And the reach, so that it is drawn at the same scale and place. */
    Bounds reach = kinematics_reach(traced->kinematics);
    Bounds reopened_reach = kinematics_reach(reopened->kinematics);
    g_assert_cmpmem(&reopened_reach, sizeof reopened_reach, &reach, sizeof reach);
    g_assert_cmpfloat(fabs(reopened_crank), <=, G_PI);
    for (guint i = 0; i < 2; i++) {
        g_assert_cmpfloat(trace_along(reopened->traces[i]), ==, trace_along(traced->traces[i]));
        assert_same_curve(traced->traces[i], reopened->traces[i], apart);
        TraceAngles angles = trace_angles(traced->traces[i]);
        if (angles.high - angles.low < TRACE_FULL_TURN)
            assert_same_angles(traced->traces[i], crank, reopened->traces[i], reopened_crank);
    }
}

static void test_document_brings_back_linkage_and_paths(void)
{
    const double degree = G_PI / 180;
    Traced traced = traced_new(load(FOUR_BAR));
    kinematics_watch(traced.kinematics, record_both, traced.traces);

    /* Other lengths, a point moved, and paths over 50 degrees of crank that
       the crank is in the middle of. */
    g_assert_true(resize(traced.linkage, traced.kinematics, BC, 52));
    g_assert_true(resize(traced.linkage, traced.kinematics, DA, 78.25));
    for (guint i = 0; i < 2; i++) {
        double low, high;
        g_assert_true(redraw_trace(traced.traces[i], traced.kinematics, &low, &high));
    }
    kinematics_turn_crank(traced.kinematics, 20 * degree);
    kinematics_turn_crank(traced.kinematics, -50 * degree);
    kinematics_turn_crank(traced.kinematics, 17.3 * degree);
    trace_move(traced.traces[1], 0.9);

    Traced reopened;
    traced_reopen(&traced, &reopened);
    assert_reopened_like(&traced, &reopened, 1e-3);
    g_assert_cmpstr(reopened.linkage->units, ==, "mm");
    g_assert_cmpuint(reopened.linkage->links->len, ==, traced.linkage->links->len);
    for (guint i = 0; i < traced.linkage->links->len; i++) {
        const Link *link = &g_array_index(traced.linkage->links, Link, i);
        const Link *other = &g_array_index(reopened.linkage->links, Link, i);
        g_assert_true(link->a == other->a && link->b == other->b);
        g_assert_cmpfloat(kinematics_length(reopened.kinematics, i), ==,
                          kinematics_length(traced.kinematics, i));
    }
    g_assert_true(reopened.linkage->has_driver);
    g_assert_true(reopened.linkage->driver.a == A && reopened.linkage->driver.b == B);

    /* Both go on the same from there: old ground stays old, the paths grow
       alike over new ground, and a moved point redraws the same path. */
    guint before, after;
    trace_path(reopened.traces[0], &before);
    for (guint i = 0; i < 2; i++) {
        Traced *each = i ? &reopened : &traced;
        kinematics_turn_crank(each->kinematics, -10 * degree);
        kinematics_turn_crank(each->kinematics, 25 * degree);
    }
    trace_path(reopened.traces[0], &after);
    g_assert_cmpuint(after, ==, before);
    for (guint i = 0; i < 2; i++) {
        Traced *each = i ? &reopened : &traced;
        kinematics_turn_crank(each->kinematics, 30 * degree);
        trace_move(each->traces[0], 0.2);
    }
    assert_same_pose(traced.linkage, reopened.linkage, 1e-9);
    for (guint i = 0; i < 2; i++)
        assert_same_curve(traced.traces[i], reopened.traces[i], 1e-3);

    /* Saved again as opened, a file says the same. */
    Traced again;
    traced_reopen(&reopened, &again);
    assert_reopened_like(&reopened, &again, 1e-3);

    traced_free(&again);
    traced_free(&reopened);
    traced_free(&traced);
}

static void test_document_keeps_what_was_visited_out_of_reach(void)
{
    const double degree = G_PI / 180;
    Traced traced = traced_new(load(FOUR_BAR));
    kinematics_watch(traced.kinematics, record_both, traced.traces);
    double start = kinematics_crank_angle(traced.kinematics), low, high;

    /* A coupler too short for the crank to stay among the angles visited:
       the paths are of the little ground covered since. */
    kinematics_turn_crank(traced.kinematics, 20 * degree);
    kinematics_turn_crank(traced.kinematics, -20 * degree);
    g_assert_true(resize(traced.linkage, traced.kinematics, BC, 30));
    for (guint i = 0; i < 2; i++)
        g_assert_false(trace_restart(traced.traces[i], kinematics_crank_angle(traced.kinematics),
                                     &low, &high));
    kinematics_turn_crank(traced.kinematics, -3 * degree);
    kinematics_turn_crank(traced.kinematics, 1 * degree);

    Traced reopened;
    traced_reopen(&traced, &reopened);
    assert_reopened_like(&traced, &reopened, 1e-3);
    guint count;
    trace_path(reopened.traces[0], &count);
    g_assert_cmpuint(count, >=, 12);
    g_assert_cmpuint(count, <=, 14);

    /* The coupler as it was: what was visited before comes back. */
    g_assert_true(resize(reopened.linkage, reopened.kinematics, BC, sqrt(2600)));
    double crank = kinematics_crank_angle(reopened.kinematics);
    for (guint i = 0; i < 2; i++)
        g_assert_true(trace_restart(reopened.traces[i], crank, &low, &high));
    g_assert_cmpfloat_with_epsilon(high - crank, start + 20 * degree - crank, 1e-9);
    g_assert_cmpfloat(crank, <, start - 3 * degree);

    traced_free(&reopened);
    traced_free(&traced);
}

/* A linkage saved with its crank against a limit has a joint on the line
   between the two that hold it. The file has to say which side it bends to. */
static void test_document_keeps_side_at_a_limit(void)
{
    const double degree = G_PI / 180;
    /* The fixture, and the same with C below the line from B to D. */
    const char *below =
        "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20], \"C\": [49.34, -13.71], \"D\": [80, 0]},"
        " \"fixed\": [\"A\", \"D\"],"
        " \"links\": [[\"A\", \"B\"], [\"B\", \"C\"], [\"C\", \"D\"], [\"D\", \"A\"]],"
        " \"driver\": [\"A\", \"B\"]}";

    for (int file = 0; file < 2; file++) {
        for (int direction = -1; direction <= 1; direction += 2) {
            Traced traced = traced_new(file ? load_text(below) : load(FOUR_BAR));
            kinematics_watch(traced.kinematics, record_both, traced.traces);
            double side_before = side(traced.linkage, B, D, C);

            kinematics_turn_crank(traced.kinematics, direction * 2 * G_PI);
            g_assert_cmpfloat_with_epsilon(distance(traced.linkage, B, D),
                                           distance(traced.linkage, B, C) +
                                               distance(traced.linkage, C, D), 1e-6);

            /* Against a limit the coupler swings fast, and a quarter of a
               degree of crank is a long step along the path. */
            Traced reopened;
            traced_reopen(&traced, &reopened);
            assert_reopened_like(&traced, &reopened, 0.05);
            for (guint i = 0; i < 2; i++) {
                Traced *each = i ? &reopened : &traced;
                kinematics_turn_crank(each->kinematics, -direction * 40 * degree);
            }
            assert_same_pose(traced.linkage, reopened.linkage, 1e-6);
            g_assert_cmpfloat(side(reopened.linkage, B, D, C) * side_before, >, 0);
            g_assert_cmpfloat(fabs(side(reopened.linkage, B, D, C)), >, 100);

            traced_free(&reopened);
            traced_free(&traced);
        }
    }

    /* Where the joint is clear of the line, the pose says, whatever the
       file does. */
    char *text = g_strdup(below);
    text[strlen(text) - 1] = 0;
    char *contrary = g_strconcat(text, ", \"counterclockwise\": [[\"B\", \"D\", \"C\"]]}", NULL);
    Linkage *linkage = load_text(contrary);
    g_assert_cmpuint(linkage->turns->len, ==, 1);
    Kinematics *kinematics = drive(linkage);
    kinematics_turn_crank(kinematics, 10 * degree);
    g_assert_cmpfloat(side(linkage, B, D, C), <, -100);
    /* And the side it is on is what a file gets. */
    const Turn *turn = &g_array_index(linkage->turns, Turn, 0);
    g_assert_cmpuint(linkage->turns->len, ==, 1);
    g_assert_true(turn->c == C && side(linkage, turn->a, turn->b, C) > 0);
    kinematics_free(kinematics);
    linkage_free(linkage);
    g_free(contrary);
    g_free(text);
}

/* A crank that comes back to an end of its path can be a rounding error
   past it, most of all against a limit, which is found afresh each time the
   crank is turned into it. The path is left as it is there, and a file saved
   then has to open like any other. */
static void test_document_opens_with_crank_just_past_the_path(void)
{
    const double degree = G_PI / 180, hair = 1e-12;

    for (int direction = -1; direction <= 1; direction += 2) {
        Traced traced = traced_new(load(FOUR_BAR));
        kinematics_watch(traced.kinematics, record_both, traced.traces);
        kinematics_turn_crank(traced.kinematics, direction * 20 * degree);
        guint count, after;
        trace_path(traced.traces[0], &count);
        kinematics_turn_crank(traced.kinematics, -direction * 10 * degree);
        kinematics_turn_crank(traced.kinematics, direction * (10 * degree + hair));

        TraceAngles angles = trace_angles(traced.traces[0]);
        double crank = kinematics_crank_angle(traced.kinematics);
        trace_path(traced.traces[0], &after);
        g_assert_cmpuint(after, ==, count);
        g_assert_true(direction > 0 ? crank > angles.high : crank < angles.low);

        SavedTraces *saved = saved_traces_new(traced.traces, (const char *[]){"teal", "brown"}, 2,
                                              crank);
        g_assert_cmpfloat(saved->drawn_low, <=, crank);
        g_assert_cmpfloat(saved->drawn_high, >=, crank);
        g_assert_cmpfloat_with_epsilon(saved->drawn_high - saved->drawn_low, 20 * degree, 2 * hair);
        saved_traces_free(saved);

        Traced reopened;
        traced_reopen(&traced, &reopened);
        assert_reopened_like(&traced, &reopened, 1e-3);
        traced_free(&reopened);
        traced_free(&traced);
    }

    /* Into a limit again and again, from further off each time. */
    Traced traced = traced_new(load(FOUR_BAR));
    kinematics_watch(traced.kinematics, record_both, traced.traces);
    kinematics_turn_crank(traced.kinematics, 2 * G_PI);
    for (int back = 1; back <= 12; back++) {
        kinematics_turn_crank(traced.kinematics, -back * 1.7 * degree);
        kinematics_turn_crank(traced.kinematics, 2 * G_PI);

        /* The pose is the crank's and the path's end is where the limit
           was first found, a hair off: as near as makes no difference. */
        Traced reopened;
        traced_reopen(&traced, &reopened);
        assert_same_pose(traced.linkage, reopened.linkage, 0);
        for (guint i = 0; i < 2; i++) {
            assert_curves_within(traced.traces[i], reopened.traces[i], 0.05);
            assert_same_angles(traced.traces[i], kinematics_crank_angle(traced.kinematics),
                               reopened.traces[i], kinematics_crank_angle(reopened.kinematics));
        }
        traced_free(&reopened);
    }
    traced_free(&traced);

    /* A file written with the crank a rounding error past the path. */
    char *path = temporary_path();
    GError *error = NULL;
    SavedTraces *read = NULL;
    g_assert_true(g_file_set_contents(
        path,
        "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20]},"
        " \"traces\": {\"crank\": 91.72667306907475,"
        " \"drawn\": [-91.72667306907468, 91.7266730690747],"
        " \"visited\": [-91.72667306907468, 91.7266730690747],"
        " \"points\": [{\"along\": 0.5, \"color\": \"green\"}]}}",
        -1, NULL));
    Linkage *linkage = document_load(path, &read, &error);
    g_assert_no_error(error);
    g_assert_nonnull(linkage);
    g_assert_nonnull(read);
    g_assert_cmpfloat(read->drawn_high, ==, read->crank);
    g_assert_cmpfloat_with_epsilon(read->drawn_low - read->crank, -183.45334613814943 * degree,
                                   1e-12);
    saved_traces_free(read);
    linkage_free(linkage);
    g_unlink(path);
    g_free(path);
}

/* Against a limit the links lie in line, and the joints give their lengths
   less closely than the limit depends on them. A file says the lengths, so
   that the linkage it opens to stops where the one saved did, and a curve
   drawn up to a limit ends where the point comes to rest there. */
static void test_document_keeps_lengths_at_a_limit(void)
{
    Traced traced = traced_new(load(FOUR_BAR));
    kinematics_watch(traced.kinematics, record_both, traced.traces);
    kinematics_turn_crank(traced.kinematics, -2 * G_PI);
    kinematics_turn_crank(traced.kinematics, 2 * G_PI);

    /* Opened at one limit, across to the other and saved there, and again. */
    Traced reopened[3];
    for (guint generation = 0; generation < G_N_ELEMENTS(reopened); generation++) {
        Traced *from = generation ? &reopened[generation - 1] : &traced;
        Traced *to = &reopened[generation];
        double direction = generation % 2 ? 1 : -1;

        traced_reopen(from, to);
        assert_reopened_like(from, to, 0.05);
        for (guint i = 0; i < traced.linkage->links->len; i++)
            g_assert_cmpfloat(kinematics_length(to->kinematics, i), ==,
                              kinematics_length(traced.kinematics, i));

        kinematics_turn_crank(traced.kinematics, direction * 2 * G_PI);
        kinematics_turn_crank(to->kinematics, direction * 2 * G_PI);
        assert_same_pose(traced.linkage, to->linkage, 1e-9);
        for (guint i = 0; i < 2; i++) {
            guint count, before;
            const Point *path = trace_path(to->traces[i], &count);
            Point end = direction < 0 ? path[0] : path[count - 1];
            assert_point(trace_point(to->traces[i]), end.x, end.y);
            trace_path(traced.traces[i], &before);
            g_assert_cmpuint(count, <=, before + 1);
            assert_same_curve(traced.traces[i], to->traces[i], 0.05);
        }
    }
    for (guint generation = 0; generation < G_N_ELEMENTS(reopened); generation++)
        traced_free(&reopened[generation]);
    traced_free(&traced);

    /* A length is taken when it is the distance between the link's joints
       as nearly as a pose is held to its lengths, and the joints say when
       it is not: they have been moved since it was written. */
    Linkage *linkage = load_text(
        "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20], \"C\": [65, 30], \"D\": [80, 0]},"
        " \"fixed\": [\"A\", \"D\"],"
        " \"links\": [[\"A\", \"B\"], [\"B\", \"C\"], [\"C\", \"D\"], [\"D\", \"A\"]],"
        " \"lengths\": [25.00000001, 60, 33.5, 80],"
        " \"driver\": [\"A\", \"B\"]}");
    g_assert_cmpuint(linkage->lengths->len, ==, 4);
    Kinematics *kinematics = drive(linkage);
    g_assert_cmpfloat(kinematics_length(kinematics, AB), ==, 25.00000001);
    g_assert_cmpfloat_with_epsilon(kinematics_length(kinematics, BC), distance(linkage, B, C),
                                   1e-12);
    g_assert_cmpfloat_with_epsilon(kinematics_length(kinematics, CD), distance(linkage, C, D),
                                   1e-12);
    g_assert_cmpfloat(kinematics_length(kinematics, DA), ==, 80);
    /* What a file gets is the lengths in use, as they are changed. */
    g_assert_true(resize(linkage, kinematics, CD, 34));
    g_assert_cmpuint(linkage->lengths->len, ==, 4);
    for (guint i = 0; i < 4; i++)
        g_assert_cmpfloat(g_array_index(linkage->lengths, double, i), ==,
                          kinematics_length(kinematics, i));
    g_assert_cmpfloat(g_array_index(linkage->lengths, double, CD), ==, 34);
    g_assert_false(resize(linkage, kinematics, CD, 500));
    g_assert_cmpfloat(g_array_index(linkage->lengths, double, CD), ==, 34);
    kinematics_free(kinematics);
    linkage_free(linkage);

    /* A file written by hand gives none, and one that gives them gives one
       for each link. */
    linkage = load(FOUR_BAR);
    g_assert_cmpuint(linkage->lengths->len, ==, 0);
    linkage_free(linkage);
    static const char *const bad[] = {
        "7",
        "[25, 50.99, 33.54]",
        "[25, 50.99, 33.54, 80, 12]",
        "[25, 50.99, \"long\", 80]",
        "[25, 50.99, -33.54, 80]",
    };
    for (guint i = 0; i < G_N_ELEMENTS(bad); i++) {
        char *text = g_strdup_printf(
            "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20], \"C\": [65, 30], \"D\": [80, 0]},"
            " \"links\": [[\"A\", \"B\"], [\"B\", \"C\"], [\"C\", \"D\"], [\"D\", \"A\"]],"
            " \"lengths\": %s}",
            bad[i]);
        GError *error = NULL;
        JsonValue *root = json_parse(text, &error);
        g_assert_no_error(error);
        g_assert_null(linkage_from_json(root, &error));
        g_assert_nonnull(error);
        g_assert_nonnull(strstr(error->message, "\"lengths\""));
        g_clear_error(&error);
        json_free(root);
        g_free(text);
    }
}

/* The file says how the link lay at each crank angle the paths cover, and
   the paths come back from that as they were: not only the traced points',
   which traced_reopen sees to, but that of any point of the link. */
static void test_document_brings_back_the_very_paths(void)
{
    const double degree = G_PI / 180;
    Traced traced = traced_new(load(FOUR_BAR));
    kinematics_watch(traced.kinematics, record_both, traced.traces);

    /* Turned by fits and starts, so that the path has its points at crank
       angles of no pattern. */
    kinematics_turn_crank(traced.kinematics, 7.31 * degree);
    kinematics_turn_crank(traced.kinematics, -31.93 * degree);
    kinematics_turn_crank(traced.kinematics, 12.117 * degree);
    kinematics_turn_crank(traced.kinematics, 2 * G_PI);
    kinematics_turn_crank(traced.kinematics, -3.3 * degree);

    Traced reopened;
    traced_reopen(&traced, &reopened);
    assert_reopened_like(&traced, &reopened, 1e-9);

    /* How the link lay is the path of its two ends. */
    guint count, poses_count;
    const Point *path = trace_path(reopened.traces[0], &count);
    const LinkPose *poses = trace_poses(reopened.traces[0], &poses_count);
    g_assert_cmpuint(poses_count, ==, count);
    for (guint i = 0; i < count; i++) {
        g_assert_cmpfloat(path[i].x, ==, poses[i].a.x * 0.5 + poses[i].b.x * 0.5);
        g_assert_cmpfloat(path[i].y, ==, poses[i].a.y * 0.5 + poses[i].b.y * 0.5);
    }

    /* A point moved along the link, and a curve dropped on it, have the
       paths they would have had. */
    Trace *curve = trace_copy(traced.traces[1], 0.77);
    Trace *reopened_curve = trace_copy(reopened.traces[1], 0.77);
    assert_very_path(curve, reopened_curve);
    trace_free(reopened_curve);
    trace_free(curve);
    for (guint i = 0; i < 2; i++) {
        Traced *each = i ? &reopened : &traced;
        trace_move(each->traces[0], 0.2);
        trace_move(each->traces[1], 1);
    }
    for (guint i = 0; i < 2; i++)
        assert_very_path(traced.traces[i], reopened.traces[i]);

    /* Old ground stays old, and the paths grow alike over new ground. */
    trace_path(reopened.traces[0], &count);
    for (guint i = 0; i < 2; i++) {
        Traced *each = i ? &reopened : &traced;
        kinematics_turn_crank(each->kinematics, -20 * degree);
        kinematics_turn_crank(each->kinematics, 23.3 * degree);
    }
    guint after;
    trace_path(reopened.traces[0], &after);
    g_assert_cmpuint(after, ==, count);
    for (guint i = 0; i < 2; i++) {
        Traced *each = i ? &reopened : &traced;
        kinematics_turn_crank(each->kinematics, -2 * G_PI);
    }
    for (guint i = 0; i < 2; i++) {
        guint grown, reopened_grown;
        trace_path(traced.traces[i], &grown);
        trace_path(reopened.traces[i], &reopened_grown);
        g_assert_cmpuint(reopened_grown, ==, grown);
        assert_same_curve(traced.traces[i], reopened.traces[i], 1e-9);
    }
    traced_free(&reopened);
    traced_free(&traced);

    /* A path that has closed comes back closed, with the points it had. */
    traced = traced_new(load_text(CRANK_ROCKER));
    kinematics_watch(traced.kinematics, record_both, traced.traces);
    kinematics_turn_crank(traced.kinematics, 123.4 * degree);
    kinematics_turn_crank(traced.kinematics, -5.3 * G_PI);
    traced_reopen(&traced, &reopened);
    TraceAngles angles = trace_angles(reopened.traces[0]);
    g_assert_cmpfloat(angles.high - angles.low, >=, TRACE_FULL_TURN);
    trace_path(reopened.traces[0], &count);
    kinematics_turn_crank(reopened.kinematics, 3 * G_PI);
    trace_path(reopened.traces[0], &after);
    g_assert_cmpuint(after, ==, count);
    assert_very_path(traced.traces[0], reopened.traces[0]);
    traced_free(&reopened);
    traced_free(&traced);
}

/* A file that does not say how the link lay, as one written before files
   did, has its paths drawn again by moving the linkage through the crank
   angles they cover: the same curves, with their points at other angles. */
static void test_document_draws_paths_again_without_ends(void)
{
    const double degree = G_PI / 180;
    Traced traced = traced_new(load(FOUR_BAR));
    kinematics_watch(traced.kinematics, record_both, traced.traces);
    kinematics_turn_crank(traced.kinematics, 20 * degree);
    kinematics_turn_crank(traced.kinematics, -50 * degree);
    kinematics_turn_crank(traced.kinematics, 17.3 * degree);
    trace_move(traced.traces[1], 0.9);

    Traced reopened;
    traced_reopen_as(&traced, &reopened, FALSE);
    assert_reopened_like(&traced, &reopened, 1e-3);
    for (guint i = 0; i < 2; i++) {
        Traced *each = i ? &reopened : &traced;
        kinematics_turn_crank(each->kinematics, 30 * degree);
        trace_move(each->traces[0], 0.2);
    }
    assert_same_pose(traced.linkage, reopened.linkage, 1e-9);
    for (guint i = 0; i < 2; i++)
        assert_same_curve(traced.traces[i], reopened.traces[i], 1e-3);
    traced_free(&reopened);

    /* Up to a limit, where a quarter of a degree of crank is a long step
       along the path. */
    kinematics_turn_crank(traced.kinematics, 2 * G_PI);
    traced_reopen_as(&traced, &reopened, FALSE);
    assert_reopened_like(&traced, &reopened, 0.05);
    traced_free(&reopened);
    traced_free(&traced);

    /* And all the way round. */
    traced = traced_new(load_text(CRANK_ROCKER));
    kinematics_watch(traced.kinematics, record_both, traced.traces);
    kinematics_turn_crank(traced.kinematics, 5.3 * G_PI);
    traced_reopen_as(&traced, &reopened, FALSE);
    assert_reopened_like(&traced, &reopened, 1e-3);
    guint count, again;
    trace_path(reopened.traces[0], &count);
    g_assert_cmpuint(count, >=, 1440);
    g_assert_cmpuint(count, <=, 1444);
    TraceAngles angles = trace_angles(reopened.traces[0]);
    g_assert_cmpfloat(angles.high - angles.low, >=, TRACE_FULL_TURN);
    kinematics_turn_crank(reopened.kinematics, 3 * G_PI);
    trace_path(reopened.traces[0], &again);
    g_assert_cmpuint(again, ==, count);
    traced_free(&reopened);
    traced_free(&traced);
}

/* A linkage opened from a file is drawn at the scale and place its reach
   gives it, so the reach has to be what it was when the file was saved, to
   the last bit, wherever the crank was then and whatever it has been
   through: a point dragged along the coupler in the window goes where the
   same drag put it before. */
static void test_document_keeps_the_reach(void)
{
    const double degree = G_PI / 180;
    static const char *const files[] = {FOUR_BAR, CRANK_ROCKER_FIXTURE};

    for (guint file = 0; file < G_N_ELEMENTS(files); file++) {
        Linkage *linkage = load(files[file]);
        Kinematics *kinematics = drive(linkage);
        Bounds reach = kinematics_reach(kinematics);

        /* The crank's circle is measured at its quarter turns. */
        if (file == 1) {
            g_assert_cmpfloat(reach.min_x, ==, -25);
            g_assert_cmpfloat(reach.min_y, ==, -25);
        }

        /* Here and there in its reach, at a limit, and turns away. */
        static const double turns[] = {0, 17.3, -61.07, 0.001, 360, -360, 733.21, -1444.4};
        for (guint i = 0; i < G_N_ELEMENTS(turns); i++) {
            kinematics_turn_crank(kinematics, turns[i] * degree);
            Bounds moved = kinematics_reach(kinematics);
            g_assert_cmpmem(&moved, sizeof moved, &reach, sizeof reach);

            SavedTraces *read;
            Linkage *loaded = save_and_load(linkage, NULL, &read);
            Kinematics *reopened = drive(loaded);
            Bounds reopened_reach = kinematics_reach(reopened);
            g_assert_cmpmem(&reopened_reach, sizeof reopened_reach, &reach, sizeof reach);
            kinematics_free(reopened);
            linkage_free(loaded);
        }

        /* Other lengths give another reach, and the same one whichever
           pose they are typed in, which a file brings back as well. */
        Bounds other[2];
        for (guint pose = 0; pose < 2; pose++) {
            Linkage *resized = load(files[file]);
            Kinematics *driven = drive(resized);
            kinematics_turn_crank(driven, (pose ? -35.7 : 12.9) * degree);
            g_assert_true(resize(resized, driven, BC, file ? 54.5 : 52));
            other[pose] = kinematics_reach(driven);
            kinematics_turn_crank(driven, 2 * G_PI);

            SavedTraces *read;
            Linkage *loaded = save_and_load(resized, NULL, &read);
            Kinematics *reopened = drive(loaded);
            Bounds reopened_reach = kinematics_reach(reopened);
            g_assert_cmpmem(&reopened_reach, sizeof reopened_reach, &other[pose], sizeof reach);
            kinematics_free(reopened);
            linkage_free(loaded);
            kinematics_free(driven);
            linkage_free(resized);
        }
        g_assert_cmpmem(&other[0], sizeof reach, &other[1], sizeof reach);
        g_assert_true(memcmp(&other[0], &reach, sizeof reach) != 0);
        kinematics_free(kinematics);
        linkage_free(linkage);
    }
}

static void test_document_closed_path_and_no_traces(void)
{
    /* A crank that has gone round, more than once. */
    Traced traced = traced_new(load_text(CRANK_ROCKER));
    kinematics_watch(traced.kinematics, record_both, traced.traces);
    kinematics_turn_crank(traced.kinematics, 5.3 * G_PI);

    Traced reopened;
    traced_reopen(&traced, &reopened);
    assert_reopened_like(&traced, &reopened, 1e-3);
    guint count, again;
    const Point *path = trace_path(reopened.traces[0], &count);
    g_assert_cmpuint(count, >=, 1440);
    g_assert_cmpuint(count, <=, 1442);
    g_assert_cmpfloat(hypot(path[0].x - path[count - 1].x, path[0].y - path[count - 1].y), <, 0.1);
    kinematics_turn_crank(reopened.kinematics, 3 * G_PI);
    trace_path(reopened.traces[0], &again);
    g_assert_cmpuint(again, ==, count);
    traced_free(&reopened);
    traced_free(&traced);

    /* A linkage that cannot be driven has nothing traced, and a file
       written by hand says nothing of traces. */
    Linkage *linkage = load_text(NO_DRIVER);
    SavedTraces *read;
    Linkage *loaded = save_and_load(linkage, NULL, &read);
    g_assert_null(read);
    assert_same_pose(linkage, loaded, 0);
    g_assert_false(loaded->has_driver);
    g_assert_cmpuint(loaded->turns->len, ==, 0);
    g_assert_cmpuint(loaded->lengths->len, ==, 0);
    linkage_free(loaded);
    linkage_free(linkage);

    GError *error = NULL;
    loaded = document_load(FOUR_BAR, &read, &error);
    g_assert_no_error(error);
    g_assert_null(read);
    linkage_free(loaded);
}

/* The curves dropped on the coupler go into the file beside the traced
   point, each with where it is and its path. */
static void test_document_keeps_dropped_curves(void)
{
    static const char *const color = "red";
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Trace *trace = trace_coupler(linkage, kinematics);
    kinematics_turn_crank(kinematics, 20 * G_PI / 180);
    Trace *curves[2] = {trace_copy(trace, 0.125), trace_copy(trace, 1)};

    SavedTraces *saved = saved_traces_new(&trace, &color, 1, kinematics_crank_angle(kinematics));
    g_assert_cmpuint(saved->curves->len, ==, 0);
    for (guint i = 0; i < 2; i++)
        saved_traces_add_curve(saved, curves[i]);

    GError *error = NULL;
    char *path = temporary_path();
    g_assert_true(document_save(path, linkage, saved, &error));
    g_assert_no_error(error);

    /* What is read back is where each curve is: its path is drawn again. */
    SavedTraces *read;
    Linkage *loaded = document_load(path, &read, &error);
    g_assert_no_error(error);
    g_assert_nonnull(read);
    g_assert_cmpuint(read->points->len, ==, 1);
    g_assert_cmpstr(g_array_index(read->points, SavedPoint, 0).color, ==, color);
    g_assert_cmpuint(read->curves->len, ==, 2);
    for (guint i = 0; i < 2; i++) {
        const SavedPoint *curve = &g_array_index(read->curves, SavedPoint, i);
        g_assert_cmpfloat(curve->along, ==, trace_along(curves[i]));
        g_assert_null(curve->color);
        g_assert_null(curve->path);
    }

    /* The file has the paths, for other programs to draw. */
    JsonValue *root = json_parse_file(path, &error);
    g_assert_no_error(error);
    const JsonValue *written = json_member(json_member(root, "traces"), "curves");
    g_assert_nonnull(written);
    g_assert_cmpuint(written->items->len, ==, 2);
    for (guint i = 0; i < 2; i++) {
        const JsonValue *item = g_ptr_array_index(written->items, i);
        const JsonValue *pairs = json_member(item, "path");
        guint count;
        const Point *drawn = trace_path(curves[i], &count);
        g_assert_null(json_member(item, "color"));
        g_assert_nonnull(pairs);
        g_assert_cmpuint(pairs->items->len, ==, count);
        g_assert_cmpuint(count, >=, 21);
        const JsonValue *last = g_ptr_array_index(pairs->items, count - 1);
        const JsonValue *x = g_ptr_array_index(last->items, 0), *y = g_ptr_array_index(last->items, 1);
        g_assert_cmpfloat(x->number, ==, drawn[count - 1].x);
        g_assert_cmpfloat(y->number, ==, drawn[count - 1].y);
    }
    json_free(root);
    saved_traces_free(read);
    saved_traces_free(saved);
    linkage_free(loaded);

    /* With none dropped, the file says nothing of curves. */
    saved = saved_traces_new(&trace, &color, 1, kinematics_crank_angle(kinematics));
    g_assert_true(document_save(path, linkage, saved, &error));
    g_assert_no_error(error);
    root = json_parse_file(path, &error);
    g_assert_no_error(error);
    g_assert_nonnull(json_member(root, "traces"));
    g_assert_null(json_member(json_member(root, "traces"), "curves"));
    json_free(root);
    loaded = document_load(path, &read, &error);
    g_assert_no_error(error);
    g_assert_cmpuint(read->curves->len, ==, 0);
    saved_traces_free(read);
    saved_traces_free(saved);
    linkage_free(loaded);

    g_unlink(path);
    g_free(path);
    for (guint i = 0; i < 2; i++)
        trace_free(curves[i]);
    trace_free(trace);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

static void test_document_rejects_bad_traces(void)
{
    static const char *const bad[] = {
        "[]",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20], \"points\": []}",
        "{\"drawn\": [0, 20], \"visited\": [0, 20], \"points\": [{\"along\": 0.5, \"color\": \"red\"}]}",
        "{\"crank\": 30, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}]}",
        /* further past the path than rounding puts a crank */
        "{\"crank\": 20.000001, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}]}",
        "{\"crank\": 10, \"drawn\": [20, 0], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 1.5, \"color\": \"red\"}]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20], \"points\": [{\"along\": 0.5}]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20], \"points\": [7]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}], \"curves\": 7}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}], \"ends\": 7}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}], \"ends\": []}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}],"
        " \"ends\": [[15, 20, 65, 30], [15, 20, 65]]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}],"
        " \"ends\": [[15, 20, 65, \"30\"]]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}], \"curves\": [{}]}",
        "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [0, 20],"
        " \"points\": [{\"along\": 0.5, \"color\": \"red\"}],"
        " \"curves\": [{\"along\": 0.25}, {\"along\": -0.1}]}",
    };
    char *path = temporary_path();

    for (guint i = 0; i <= G_N_ELEMENTS(bad); i++) {
        /* The last time round, traces that will do. */
        gboolean good = i == G_N_ELEMENTS(bad);
        char *text = g_strdup_printf(
            "{\"joints\": {\"A\": [0, 0], \"B\": [15, 20]}, \"traces\": %s}",
            good ? "{\"crank\": 10, \"drawn\": [0, 20], \"visited\": [-5, 20],"
                   " \"points\": [{\"along\": 0.5, \"color\": \"red\"}],"
                   " \"curves\": [{\"along\": 0.25}]}"
                 : bad[i]);
        GError *error = NULL;
        SavedTraces *read = NULL;
        g_assert_true(g_file_set_contents(path, text, -1, NULL));
        Linkage *linkage = document_load(path, &read, &error);
        if (good) {
            g_assert_no_error(error);
            g_assert_nonnull(read);
            g_assert_cmpfloat_with_epsilon(read->drawn_high - read->crank, 10 * G_PI / 180, 1e-12);
            g_assert_cmpfloat_with_epsilon(read->visited_low - read->crank, -15 * G_PI / 180,
                                           1e-12);
            g_assert_null(g_array_index(read->points, SavedPoint, 0).path);
            g_assert_null(read->poses);
            g_assert_cmpuint(read->curves->len, ==, 1);
            g_assert_cmpfloat(g_array_index(read->curves, SavedPoint, 0).along, ==, 0.25);
        } else {
            g_assert_null(linkage);
            g_assert_null(read);
            g_assert_nonnull(error);
            g_assert_true(g_str_has_prefix(error->message, path));
            g_clear_error(&error);
        }
        saved_traces_free(read);
        linkage_free(linkage);
        g_free(text);
    }
    g_unlink(path);
    g_free(path);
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

static void test_motor_changes_speed_during_a_run(void)
{
    Linkage *linkage = load(CRANK_ROCKER_FIXTURE);
    Kinematics *kinematics = drive(linkage);
    Motor *motor = motor_new(kinematics, 1);
    double start = kinematics_crank_angle(kinematics);

    motor_start(motor);
    for (int i = 0; i < 10; i++)
        g_assert_true(motor_advance(motor, FRAME));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), start + 0.2, 1e-9);

    /* Eight times as fast from the next frame on, the same way round. */
    motor_set_speed(motor, 8);
    for (int i = 0; i < 10; i++)
        g_assert_true(motor_advance(motor, FRAME));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), start + 1.8, 1e-9);

    /* And for the runs after it. */
    motor_start(motor);
    g_assert_true(motor_advance(motor, FRAME));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), start + 1.96, 1e-9);

    motor_free(motor);
    kinematics_free(kinematics);
    linkage_free(linkage);
}

/* With a pause set, a run that the links stop goes on for that long with
   the crank held at the stop, and a run that nothing stops has no pause. */
static void test_motor_pauses_at_a_stop(void)
{
    const double pause = 0.6;
    Linkage *linkage = load(FOUR_BAR);
    Kinematics *kinematics = drive(linkage);
    Motor *motor = motor_new(kinematics, 1);
    double limit = crank_limit(linkage);
    double start = kinematics_crank_angle(kinematics);
    motor_set_stop_pause(motor, pause);

    /* Up to the limit, and on for the pause without moving from it. */
    int stopped_at = 0, frames = 0;
    motor_start(motor);
    g_assert_false(motor_is_stopped(motor));
    for (gboolean running = TRUE; running; frames++) {
        g_assert_cmpint(frames, <, 1000);
        running = motor_advance(motor, FRAME);
        if (motor_is_stopped(motor)) {
            g_assert_true(running);
            if (!stopped_at)
                stopped_at = frames + 1;
            g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit, 1e-6);
        }
    }
    g_assert_cmpint(stopped_at, >, 0);
    g_assert_cmpfloat_with_epsilon(stopped_at * FRAME, limit - start, FRAME);
    g_assert_cmpint(frames - stopped_at, ==, (int)lround(pause / FRAME));
    g_assert_false(motor_is_stopped(motor));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit, 1e-6);

    /* The next run goes back, all the way to the other limit, and pauses
       there in its turn. */
    double seconds = run_motor(motor, 60);
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), -limit, 1e-6);
    g_assert_cmpfloat_with_epsilon(seconds, 2 * limit + pause, FRAME);

    /* A run begun during the pause takes its place: it turns the crank back
       at once. */
    motor_start(motor);
    while (!motor_is_stopped(motor))
        g_assert_true(motor_advance(motor, FRAME));
    g_assert_true(motor_advance(motor, FRAME));
    g_assert_true(motor_is_stopped(motor));
    motor_start(motor);
    g_assert_false(motor_is_stopped(motor));
    g_assert_true(motor_advance(motor, FRAME));
    g_assert_cmpfloat_with_epsilon(kinematics_crank_angle(kinematics), limit - FRAME, 1e-6);

    /* One long frame is the whole pause. */
    while (!motor_is_stopped(motor))
        g_assert_true(motor_advance(motor, FRAME));
    g_assert_false(motor_advance(motor, pause));

    /* A linkage that cannot move at all is stopped from the first, and
       pauses like any other. */
    Linkage *rigid = load_text(BRACED);
    Kinematics *held = drive(rigid);
    Motor *stuck = motor_new(held, 1);
    motor_set_stop_pause(stuck, pause);
    g_assert_cmpfloat_with_epsilon(run_motor(stuck, 60), pause + 2 * FRAME, FRAME);
    motor_free(stuck);
    kinematics_free(held);
    linkage_free(rigid);

    /* A crank that goes all the way round never stops, so never pauses. */
    Linkage *rocker = load(CRANK_ROCKER_FIXTURE);
    Kinematics *turning = drive(rocker);
    Motor *free_motor = motor_new(turning, 1);
    motor_set_stop_pause(free_motor, pause);
    g_assert_cmpfloat(run_motor(free_motor, 20), ==, -1);
    g_assert_false(motor_is_stopped(free_motor));
    motor_free(free_motor);
    kinematics_free(turning);
    linkage_free(rocker);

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
    g_test_add_func("/kinematics/crank-rocker-fixture-turns-fully",
                    test_crank_rocker_fixture_turns_fully);
    g_test_add_func("/kinematics/braced-linkage-does-not-move", test_braced_linkage_does_not_move);
    g_test_add_func("/kinematics/rejects-undrivable-linkages", test_rejects_undrivable_linkages);
    g_test_add_func("/lengths/resize-links", test_lengths_resize_links);
    g_test_add_func("/lengths/reject-what-cannot-be", test_lengths_reject_what_cannot_be);
    g_test_add_func("/lengths/are-solved-from-where-the-crank-is",
                    test_lengths_are_solved_from_where_the_crank_is);
    g_test_add_func("/lengths/find-where-the-links-only-just-join",
                    test_lengths_find_where_the_links_only_just_join);
    g_test_add_func("/lengths/step-the-text-of-a-field", test_lengths_step_the_text_of_a_field);
    g_test_add_func("/lengths/move-fixed-joints", test_lengths_move_fixed_joints);
    g_test_add_func("/trace/grows-with-new-ground-only", test_trace_grows_with_new_ground_only);
    g_test_add_func("/trace/follows-moved-point", test_trace_follows_moved_point);
    g_test_add_func("/trace/is-redrawn-for-new-lengths", test_trace_is_redrawn_for_new_lengths);
    g_test_add_func("/trace/closes-after-full-turn", test_trace_closes_after_full_turn);
    g_test_add_func("/trace/clear-forgets-what-was-visited",
                    test_trace_clear_forgets_what_was_visited);
    g_test_add_func("/trace/snaps-to-ends", test_trace_snaps_to_ends);
    g_test_add_func("/trace/pair-is-redrawn-together", test_trace_pair_is_redrawn_together);
    g_test_add_func("/trace/copy-has-been-everywhere", test_trace_copy_has_been_everywhere);
    g_test_add_func("/document/json-writes-what-it-reads", test_json_writes_what_it_reads);
    g_test_add_func("/document/brings-back-linkage-and-paths",
                    test_document_brings_back_linkage_and_paths);
    g_test_add_func("/document/keeps-what-was-visited-out-of-reach",
                    test_document_keeps_what_was_visited_out_of_reach);
    g_test_add_func("/document/keeps-side-at-a-limit", test_document_keeps_side_at_a_limit);
    g_test_add_func("/document/opens-with-crank-just-past-the-path",
                    test_document_opens_with_crank_just_past_the_path);
    g_test_add_func("/document/keeps-lengths-at-a-limit", test_document_keeps_lengths_at_a_limit);
    g_test_add_func("/document/brings-back-the-very-paths",
                    test_document_brings_back_the_very_paths);
    g_test_add_func("/document/draws-paths-again-without-ends",
                    test_document_draws_paths_again_without_ends);
    g_test_add_func("/document/keeps-the-reach", test_document_keeps_the_reach);
    g_test_add_func("/document/closed-path-and-no-traces", test_document_closed_path_and_no_traces);
    g_test_add_func("/document/keeps-dropped-curves", test_document_keeps_dropped_curves);
    g_test_add_func("/document/rejects-bad-traces", test_document_rejects_bad_traces);
    g_test_add_func("/motor/runs-from-limit-to-limit", test_motor_runs_from_limit_to_limit);
    g_test_add_func("/motor/turns-back-when-started-at-limit", test_motor_turns_back_when_started_at_limit);
    g_test_add_func("/motor/carries-on-after-interruption", test_motor_carries_on_after_interruption);
    g_test_add_func("/motor/changes-speed-during-a-run", test_motor_changes_speed_during_a_run);
    g_test_add_func("/motor/pauses-at-a-stop", test_motor_pauses_at_a_stop);
    g_test_add_func("/motor/gives-up-on-rigid-linkage", test_motor_gives_up_on_rigid_linkage);
    g_test_add_func("/motor/keeps-turning-a-full-crank", test_motor_keeps_turning_a_full_crank);
    return g_test_run();
}
