#include <gtk/gtk.h>
#include <math.h>

#include "kinematics.h"
#include "linkage.h"
#include "motor.h"
#include "trace.h"

#define DEFAULT_FIXTURE "fixtures/four-bar.json"

#define MARGIN 100.0 /* px kept free around the linkage for labels */
#define JOINT_RADIUS 6.0
#define HANDLE_RADIUS 8.0
#define GRAB_RADIUS 16.0 /* px around the crank end that start a drag */
#define LABEL_GAP 14.0
#define GROUND_LABEL_GAP 26.0 /* clears the ground symbol under a fixed joint */
#define TRACE_ALONG 0.5 /* where the traced point starts: halfway along the coupler */
#define TRACE_DOT_RADIUS 5.5
/* px around the traced point that start a drag of it. Smaller than
   GRAB_RADIUS, so that with the point parked on the crank end a press on the
   dot moves the point and a press just outside it still turns the crank. */
#define TRACE_GRAB_RADIUS 10.0

#define RUN_SPEED (G_PI / 4) /* radians of crank per second when it runs itself */
/* Longest time one frame may move the crank for, so that a stalled frame
   does not show as a jump. */
#define MAX_FRAME_SECONDS 0.05

typedef enum {
    DRAG_NONE,
    DRAG_CRANK,
    DRAG_TRACE_POINT,
} Drag;

typedef struct {
    Linkage *linkage;
    Kinematics *kinematics; /* NULL when the linkage cannot be driven */
    Trace *trace;           /* NULL when there is no coupler to trace */
    Link coupler;           /* the link the traced point rides on; valid with trace */
    char *caption;
    Bounds bounds; /* what the view keeps in sight */
    Drag drag;
    /* What is dragged minus where the pointer asked it to be when the drag
       began: an angle for the crank, a fraction of the coupler for the point. */
    double grab_offset;
    double pointer_x, pointer_y; /* where the pointer last was during a drag */

    Motor *motor;          /* runs the crank; NULL when the linkage cannot be driven */
    GtkWidget *area;       /* where the linkage is drawn */
    GtkWidget *run_button; /* the toggle that runs the crank; NULL without a motor */
    guint tick_id;         /* frame callback of a run in progress, else 0 */
    gint64 last_tick;      /* frame time of the run's previous frame, 0 on its first */
} App;

/* Maps linkage coordinates (y up) to widget pixels (y down) at one uniform scale. */
typedef struct {
    double scale, origin_x, origin_y;
} View;

static View fit_view(const Bounds *bounds, double width, double height)
{
    double span_x = bounds->max_x - bounds->min_x, span_y = bounds->max_y - bounds->min_y;
    double scale_x = span_x > 0 ? fmax(width - 2 * MARGIN, 1) / span_x : INFINITY;
    double scale_y = span_y > 0 ? fmax(height - 2 * MARGIN, 1) / span_y : INFINITY;
    double scale = fmin(scale_x, scale_y);
    if (!isfinite(scale))
        scale = 1;

    View view;
    view.scale = scale;
    view.origin_x = width / 2 - (bounds->min_x + bounds->max_x) / 2 * scale;
    view.origin_y = height / 2 + (bounds->min_y + bounds->max_y) / 2 * scale;
    return view;
}

static View widget_view(const App *app, GtkWidget *widget)
{
    return fit_view(&app->bounds, gtk_widget_get_allocated_width(widget),
                    gtk_widget_get_allocated_height(widget));
}

static void point_to_screen(const View *view, Point point, double *x, double *y)
{
    *x = view->origin_x + point.x * view->scale;
    *y = view->origin_y - point.y * view->scale;
}

static void to_screen(const View *view, const Joint *joint, double *x, double *y)
{
    point_to_screen(view, (Point){joint->x, joint->y}, x, y);
}

static const Joint *joint_at(const App *app, guint index)
{
    return &g_array_index(app->linkage->joints, Joint, index);
}

static const Joint *crank_end(const App *app)
{
    return app->kinematics ? joint_at(app, kinematics_crank_end(app->kinematics)) : NULL;
}

static const Joint *crank_pivot(const App *app)
{
    return app->kinematics ? joint_at(app, kinematics_crank_pivot(app->kinematics)) : NULL;
}

static void set_crank_color(cairo_t *cr)
{
    cairo_set_source_rgb(cr, 0.85, 0.37, 0.05);
}

static void draw_links(cairo_t *cr, const App *app, const View *view)
{
    static const double dashes[] = {10, 8};
    const Linkage *linkage = app->linkage;
    const Joint *pivot = crank_pivot(app), *end = crank_end(app);

    cairo_set_line_cap(cr, CAIRO_LINE_CAP_ROUND);
    for (guint i = 0; i < linkage->links->len; i++) {
        const Link *link = &g_array_index(linkage->links, Link, i);
        const Joint *a = joint_at(app, link->a), *b = joint_at(app, link->b);
        double ax, ay, bx, by;
        to_screen(view, a, &ax, &ay);
        to_screen(view, b, &bx, &by);

        cairo_set_line_width(cr, 5);
        cairo_set_dash(cr, NULL, 0, 0);
        if (a->fixed && b->fixed) {
            /* The frame: it joins two ground pivots and never moves. */
            cairo_set_source_rgb(cr, 0.55, 0.55, 0.55);
            cairo_set_line_width(cr, 2);
            cairo_set_dash(cr, dashes, G_N_ELEMENTS(dashes), 0);
        } else if (end && ((a == pivot && b == end) || (a == end && b == pivot))) {
            set_crank_color(cr);
        } else {
            cairo_set_source_rgb(cr, 0.16, 0.42, 0.70);
        }
        cairo_move_to(cr, ax, ay);
        cairo_line_to(cr, bx, by);
        cairo_stroke(cr);
    }
    cairo_set_dash(cr, NULL, 0, 0);
}

static void set_trace_color(cairo_t *cr)
{
    cairo_set_source_rgb(cr, 0.08, 0.58, 0.30);
}

/* The path the traced point has covered so far. */
static void draw_trace_path(cairo_t *cr, const App *app, const View *view)
{
    if (!app->trace)
        return;

    guint count;
    const Point *path = trace_path(app->trace, &count);

    set_trace_color(cr);
    cairo_set_line_width(cr, 2.5);
    cairo_set_line_join(cr, CAIRO_LINE_JOIN_ROUND);
    for (guint i = 0; i < count; i++) {
        double x, y;
        point_to_screen(view, path[i], &x, &y);
        cairo_line_to(cr, x, y);
    }
    cairo_stroke(cr);
}

static void draw_trace_point(cairo_t *cr, const App *app, const View *view)
{
    if (!app->trace)
        return;

    double x, y;
    point_to_screen(view, trace_point(app->trace), &x, &y);
    cairo_arc(cr, x, y, TRACE_DOT_RADIUS, 0, 2 * G_PI);
    set_trace_color(cr);
    cairo_fill_preserve(cr);
    cairo_set_source_rgb(cr, 1, 1, 1);
    cairo_set_line_width(cr, 1.5);
    cairo_stroke(cr);
}

static void draw_ground_symbol(cairo_t *cr, double x, double y)
{
    const double half = 12, drop = 18, hatch = 6;

    cairo_set_source_rgb(cr, 0.2, 0.2, 0.2);
    cairo_set_line_width(cr, 1.5);
    cairo_move_to(cr, x, y);
    cairo_line_to(cr, x - half, y + drop);
    cairo_line_to(cr, x + half, y + drop);
    cairo_close_path(cr);
    cairo_move_to(cr, x - half - 6, y + drop);
    cairo_line_to(cr, x + half + 6, y + drop);
    for (double hx = x - half; hx <= x + half + 6; hx += 6) {
        cairo_move_to(cr, hx, y + drop);
        cairo_line_to(cr, hx - hatch, y + drop + hatch);
    }
    cairo_stroke(cr);
}

static void draw_joints(cairo_t *cr, const App *app, const View *view)
{
    const Joint *handle = crank_end(app);

    for (guint i = 0; i < app->linkage->joints->len; i++) {
        const Joint *joint = joint_at(app, i);
        double x, y;
        to_screen(view, joint, &x, &y);

        if (joint->fixed)
            draw_ground_symbol(cr, x, y);

        cairo_arc(cr, x, y, joint == handle ? HANDLE_RADIUS : JOINT_RADIUS, 0, 2 * G_PI);
        if (joint == handle)
            set_crank_color(cr);
        else if (joint->fixed)
            cairo_set_source_rgb(cr, 0.2, 0.2, 0.2);
        else
            cairo_set_source_rgb(cr, 1, 1, 1);
        cairo_fill_preserve(cr);
        cairo_set_source_rgb(cr, 0.2, 0.2, 0.2);
        cairo_set_line_width(cr, 2);
        cairo_stroke(cr);
    }
}

/* A coordinate to one decimal place, without a trailing ".0". */
static double tidy(double value)
{
    double rounded = round(value * 10) / 10;
    return rounded == 0 ? 0 : rounded; /* never "-0" */
}

static void draw_labels(cairo_t *cr, const App *app, const View *view)
{
    guint count = app->linkage->joints->len;
    double center_x = 0, center_y = 0;
    for (guint i = 0; i < count; i++) {
        double x, y;
        to_screen(view, joint_at(app, i), &x, &y);
        center_x += x / count;
        center_y += y / count;
    }

    cairo_set_source_rgb(cr, 0.1, 0.1, 0.1);
    cairo_select_font_face(cr, "sans-serif", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, 13);

    for (guint i = 0; i < count; i++) {
        const Joint *joint = joint_at(app, i);
        double x, y;
        to_screen(view, joint, &x, &y);

        /* Push each label away from the middle of the linkage so it stays
           clear of the links. */
        double dir_x = x - center_x, dir_y = y - center_y;
        double length = hypot(dir_x, dir_y);
        if (length < 1e-9) {
            dir_x = 0;
            dir_y = -1;
        } else {
            dir_x /= length;
            dir_y /= length;
        }

        char *text = g_strdup_printf("%s (%g, %g)", joint->name, tidy(joint->x), tidy(joint->y));
        cairo_text_extents_t extents;
        cairo_text_extents(cr, text, &extents);
        /* Half-extent of the text box along the push direction, so the whole
           box ends up at least `gap` from the joint. */
        double gap = joint->fixed ? GROUND_LABEL_GAP : LABEL_GAP;
        double reach = (fabs(dir_x) * extents.width + fabs(dir_y) * extents.height) / 2;
        double text_x = x + dir_x * (gap + reach) - extents.width / 2;
        double text_y = y + dir_y * (gap + reach) - extents.height / 2;
        cairo_move_to(cr, text_x - extents.x_bearing, text_y - extents.y_bearing);
        cairo_show_text(cr, text);
        g_free(text);
    }

    cairo_set_source_rgb(cr, 0.4, 0.4, 0.4);
    cairo_move_to(cr, 12, 22);
    cairo_show_text(cr, app->caption);
}

static gboolean on_draw(GtkWidget *widget, cairo_t *cr, gpointer user_data)
{
    const App *app = user_data;
    View view = widget_view(app, widget);

    cairo_set_source_rgb(cr, 1, 1, 1);
    cairo_paint(cr);

    draw_links(cr, app, &view);
    draw_trace_path(cr, app, &view);
    draw_joints(cr, app, &view);
    draw_trace_point(cr, app, &view);
    draw_labels(cr, app, &view);
    return TRUE;
}

static gboolean over_handle(const App *app, GtkWidget *widget, double x, double y)
{
    const Joint *handle = crank_end(app);
    if (!handle)
        return FALSE;
    View view = widget_view(app, widget);
    double handle_x, handle_y;
    to_screen(&view, handle, &handle_x, &handle_y);
    return hypot(x - handle_x, y - handle_y) <= GRAB_RADIUS;
}

/* Direction from the crank pivot to a widget position, as a crank angle.
   Fails on top of the pivot, where there is no direction. */
static gboolean pointer_angle(const App *app, GtkWidget *widget, double x, double y, double *angle)
{
    View view = widget_view(app, widget);
    double pivot_x, pivot_y;
    to_screen(&view, crank_pivot(app), &pivot_x, &pivot_y);
    if (hypot(x - pivot_x, y - pivot_y) < 1)
        return FALSE;
    *angle = atan2(pivot_y - y, x - pivot_x);
    return TRUE;
}

static gboolean over_trace_point(const App *app, GtkWidget *widget, double x, double y)
{
    if (!app->trace)
        return FALSE;
    View view = widget_view(app, widget);
    double point_x, point_y;
    point_to_screen(&view, trace_point(app->trace), &point_x, &point_y);
    return hypot(x - point_x, y - point_y) <= TRACE_GRAB_RADIUS;
}

/* The spot on the coupler's line nearest a widget position, as a fraction of
   the way from the crank end to the coupler's other joint. It is below 0 or
   above 1 beyond the ends. Fails when the coupler is too short on screen. */
static gboolean pointer_along(const App *app, GtkWidget *widget, double x, double y, double *along)
{
    View view = widget_view(app, widget);
    double ax, ay, bx, by;
    to_screen(&view, joint_at(app, app->coupler.a), &ax, &ay);
    to_screen(&view, joint_at(app, app->coupler.b), &bx, &by);
    double length_squared = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
    if (length_squared < 1)
        return FALSE;
    *along = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / length_squared;
    return TRUE;
}

static void update_cursor(const App *app, GtkWidget *widget, double x, double y)
{
    const char *name = NULL;
    if (app->drag != DRAG_NONE)
        name = "grabbing";
    else if (over_trace_point(app, widget, x, y) || over_handle(app, widget, x, y))
        name = "grab";
    GdkCursor *cursor = name ? gdk_cursor_new_from_name(gtk_widget_get_display(widget), name) : NULL;
    gdk_window_set_cursor(gtk_widget_get_window(widget), cursor);
    g_clear_object(&cursor);
}

/* Puts the held traced point where the pointer asks for it. That changes
   when the pointer moves, and also when the crank runs and moves the coupler
   under a pointer that is holding still. */
static void slide_trace_point(App *app, GtkWidget *widget)
{
    double asked;
    if (!pointer_along(app, widget, app->pointer_x, app->pointer_y, &asked))
        return;
    double along = CLAMP(asked + app->grab_offset, 0, 1);
    if (along != trace_along(app->trace)) {
        trace_move(app->trace, along);
        gtk_widget_queue_draw(widget);
    }
}

static gboolean on_button_press(GtkWidget *widget, GdkEventButton *event, gpointer user_data)
{
    App *app = user_data;
    double asked;

    if (event->type != GDK_BUTTON_PRESS || event->button != GDK_BUTTON_PRIMARY ||
        app->drag != DRAG_NONE)
        return FALSE;

    /* The traced point is drawn on top, so it gets the press first. */
    if (over_trace_point(app, widget, event->x, event->y) &&
        pointer_along(app, widget, event->x, event->y, &asked)) {
        app->drag = DRAG_TRACE_POINT;
        app->grab_offset = trace_along(app->trace) - asked;
    } else if (over_handle(app, widget, event->x, event->y) &&
               pointer_angle(app, widget, event->x, event->y, &asked)) {
        /* Taking hold of the crank takes it from the motor. */
        gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(app->run_button), FALSE);
        app->drag = DRAG_CRANK;
        app->grab_offset = kinematics_crank_angle(app->kinematics) - asked;
    } else {
        return FALSE;
    }
    app->pointer_x = event->x;
    app->pointer_y = event->y;
    update_cursor(app, widget, event->x, event->y);
    return TRUE;
}

static gboolean on_button_release(GtkWidget *widget, GdkEventButton *event, gpointer user_data)
{
    App *app = user_data;

    if (event->button != GDK_BUTTON_PRIMARY || app->drag == DRAG_NONE)
        return FALSE;
    app->drag = DRAG_NONE;
    update_cursor(app, widget, event->x, event->y);
    return TRUE;
}

static gboolean on_motion(GtkWidget *widget, GdkEventMotion *event, gpointer user_data)
{
    App *app = user_data;
    double asked;

    if (app->drag == DRAG_NONE) {
        update_cursor(app, widget, event->x, event->y);
        return FALSE;
    }
    app->pointer_x = event->x;
    app->pointer_y = event->y;
    if (app->drag == DRAG_CRANK) {
        if (pointer_angle(app, widget, event->x, event->y, &asked)) {
            /* Take the short way round to where the pointer asks the crank to be. */
            double target = asked + app->grab_offset;
            double delta = remainder(target - kinematics_crank_angle(app->kinematics), 2 * G_PI);
            if (kinematics_turn_crank(app->kinematics, delta) != 0)
                gtk_widget_queue_draw(widget);
        }
    } else {
        slide_trace_point(app, widget);
    }
    return TRUE;
}

/* One frame of the crank running itself. */
static gboolean on_tick(GtkWidget *widget, GdkFrameClock *clock, gpointer user_data)
{
    App *app = user_data;
    gint64 now = gdk_frame_clock_get_frame_time(clock);
    double seconds = app->last_tick ? (now - app->last_tick) / 1e6 : 0;
    app->last_tick = now;

    gboolean running = motor_advance(app->motor, fmin(seconds, MAX_FRAME_SECONDS));
    if (app->drag == DRAG_TRACE_POINT)
        slide_trace_point(app, widget);
    gtk_widget_queue_draw(widget);
    if (running)
        return G_SOURCE_CONTINUE;

    /* Stopped at a limit: this callback ends here, and the toggle pops out. */
    app->tick_id = 0;
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(app->run_button), FALSE);
    return G_SOURCE_REMOVE;
}

static void on_run_toggled(GtkToggleButton *button, gpointer user_data)
{
    App *app = user_data;

    if (gtk_toggle_button_get_active(button)) {
        if (app->drag == DRAG_CRANK)
            app->drag = DRAG_NONE; /* the motor takes the crank from the hand */
        motor_start(app->motor);
        app->last_tick = 0;
        app->tick_id = gtk_widget_add_tick_callback(app->area, on_tick, app, NULL);
    } else if (app->tick_id) {
        gtk_widget_remove_tick_callback(app->area, app->tick_id);
        app->tick_id = 0;
    }
}

static void on_pose(double crank_angle, gpointer user_data)
{
    trace_record(user_data, crank_angle);
}

/* Starts tracing a point of the coupler, when the linkage has one. */
static void start_trace(App *app)
{
    if (!app->kinematics || !kinematics_coupler(app->kinematics, &app->coupler))
        return;
    app->trace = trace_new(app->linkage, app->coupler.a, app->coupler.b, TRACE_ALONG,
                           kinematics_crank_angle(app->kinematics));
    kinematics_watch(app->kinematics, on_pose, app->trace);
}

static char *make_caption(const App *app, const GError *undriven)
{
    GString *caption = g_string_new(NULL);
    if (app->linkage->units)
        g_string_append_printf(caption, "Coordinates in %s. ", app->linkage->units);
    if (app->kinematics && app->trace)
        g_string_append_printf(caption, "Drag %s to turn the crank. The green point draws its path; "
                                        "drag it along the coupler to reshape the path.",
                               crank_end(app)->name);
    else if (app->kinematics)
        g_string_append_printf(caption, "Drag %s to turn the crank.", crank_end(app)->name);
    else
        g_string_append_printf(caption, "Cannot be moved: %s.", undriven->message);
    return g_string_free(caption, FALSE);
}

int main(int argc, char **argv)
{
    gtk_init(&argc, &argv);

    if (argc > 2) {
        g_printerr("usage: %s [linkage.json]\n", argv[0]);
        return 2;
    }
    const char *path = argc == 2 ? argv[1] : DEFAULT_FIXTURE;

    App app = {0};
    GError *error = NULL;
    app.linkage = linkage_load(path, &error);
    if (!app.linkage) {
        g_printerr("%s\n", error->message);
        g_error_free(error);
        return 1;
    }
    app.kinematics = kinematics_new(app.linkage, &error);
    app.bounds = app.kinematics ? kinematics_reach(app.kinematics) : linkage_bounds(app.linkage);
    start_trace(&app);
    app.caption = make_caption(&app, error);
    g_clear_error(&error);

    char *name = g_path_get_basename(path);
    char *title = g_strdup_printf("%s — linkage", name);
    GtkWidget *window = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_title(GTK_WINDOW(window), title);
    gtk_window_set_default_size(GTK_WINDOW(window), 900, 640);
    g_free(title);
    g_free(name);

    GtkWidget *area = app.area = gtk_drawing_area_new();
    GtkWidget *content = gtk_box_new(GTK_ORIENTATION_VERTICAL, 0);
    gtk_container_add(GTK_CONTAINER(window), content);
    g_signal_connect(area, "draw", G_CALLBACK(on_draw), &app);
    if (app.kinematics) {
        app.motor = motor_new(app.kinematics, RUN_SPEED);
        app.run_button = gtk_toggle_button_new_with_mnemonic("_Run crank");
        gtk_widget_set_tooltip_text(app.run_button,
                                    "Turn the crank until it reaches a limit; "
                                    "the next run goes back the other way");
        g_signal_connect(app.run_button, "toggled", G_CALLBACK(on_run_toggled), &app);
        GtkWidget *bar = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 0);
        gtk_container_set_border_width(GTK_CONTAINER(bar), 6);
        gtk_box_pack_start(GTK_BOX(bar), app.run_button, FALSE, FALSE, 0);
        gtk_box_pack_start(GTK_BOX(content), bar, FALSE, FALSE, 0);

        gtk_widget_add_events(area, GDK_BUTTON_PRESS_MASK | GDK_BUTTON_RELEASE_MASK |
                                        GDK_POINTER_MOTION_MASK);
        g_signal_connect(area, "button-press-event", G_CALLBACK(on_button_press), &app);
        g_signal_connect(area, "button-release-event", G_CALLBACK(on_button_release), &app);
        g_signal_connect(area, "motion-notify-event", G_CALLBACK(on_motion), &app);
    }
    gtk_box_pack_start(GTK_BOX(content), area, TRUE, TRUE, 0);
    g_signal_connect(window, "destroy", G_CALLBACK(gtk_main_quit), NULL);

    gtk_widget_show_all(window);
    gtk_main();

    g_free(app.caption);
    motor_free(app.motor);
    trace_free(app.trace);
    kinematics_free(app.kinematics);
    linkage_free(app.linkage);
    return 0;
}
