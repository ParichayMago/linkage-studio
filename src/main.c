#include <gtk/gtk.h>
#include <math.h>

#include "kinematics.h"
#include "linkage.h"
#include "motor.h"
#include "trace.h"

#define DEFAULT_FIXTURE "fixtures/four-bar.json"

/* px kept free around the linkage, for the joints' labels and for the panel
   in the corner, whose two rows are well short of it. */
#define MARGIN 100.0
#define PANEL_INSET 8.0 /* px between the panel and the widget's edges */
#define PANEL_PADDING 7.0
#define PANEL_ROW 17.0 /* px from one row of the panel to the next */
#define PANEL_COLUMN_GAP 14.0
#define CRANK_HEADING "Crank" /* before the crank angle in the panel */
#define PANEL_DOT_RADIUS 4.0  /* the dot that stands for the traced point in the panel */
#define JOINT_RADIUS 6.0
#define HANDLE_RADIUS 8.0
#define GRAB_RADIUS 16.0 /* px around the crank end that start a drag */
#define CRANK_GRAB_RADIUS 10.0 /* px either side of the crank's line that start a drag */
/* px around the crank pivot where the pointer is too close to take hold by:
   a pixel of travel there is a large swing about the pivot. */
#define PIVOT_CLEARANCE 8.0
#define LABEL_GAP 14.0
#define GROUND_HALF_WIDTH 18.0 /* px a ground symbol reaches to each side of its joint */
#define GROUND_DEPTH 24.0      /* px a ground symbol reaches below its joint */
#define GROUND_LABEL_GAP 4.0   /* px kept free between a ground symbol and a label */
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

/* Layout of the panel that gives the crank angle and, in a row above it that
   shows only while the traced point is dragged, that point's coordinates. It
   is measured once, so that it holds every value the linkage can reach
   without changing width. */
typedef struct {
    double width;
    double height;       /* with the crank angle's row alone */
    double number_width; /* each of the point's two columns, x and y */
    double ascent;       /* from the top of a row to its baseline */
} Panel;

typedef struct {
    Linkage *linkage;
    Kinematics *kinematics; /* NULL when the linkage cannot be driven */
    Trace *trace;           /* NULL when there is no coupler to trace */
    Link coupler;           /* the link the traced point rides on; valid with trace */
    char *caption;
    Bounds bounds; /* what the view keeps in sight */
    Panel panel; /* valid when the linkage can be driven; there is none otherwise */
    Drag drag;
    /* What is dragged minus where the pointer asked it to be when the drag
       began: an angle for the crank, a fraction of the coupler for the point. */
    double grab_offset;
    /* A crank drag that began too close to the pivot to set grab_offset; it
       is set, and the crank starts to follow, once the pointer is clear. */
    gboolean grab_pending;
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
    const double hatch = 6, half = GROUND_HALF_WIDTH - hatch, drop = GROUND_DEPTH - hatch;

    cairo_set_source_rgb(cr, 0.2, 0.2, 0.2);
    cairo_set_line_width(cr, 1.5);
    cairo_move_to(cr, x, y);
    cairo_line_to(cr, x - half, y + drop);
    cairo_line_to(cr, x + half, y + drop);
    cairo_close_path(cr);
    cairo_move_to(cr, x - half - hatch, y + drop);
    cairo_line_to(cr, x + half + hatch, y + drop);
    for (double hx = x - half; hx <= x + half + hatch; hx += hatch) {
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

static void set_text_font(cairo_t *cr)
{
    cairo_select_font_face(cr, "sans-serif", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_NORMAL);
    cairo_set_font_size(cr, 13);
}

static double text_width(cairo_t *cr, const char *text)
{
    cairo_text_extents_t extents;
    cairo_text_extents(cr, text, &extents);
    return extents.x_advance;
}

/* Writes a coordinate as the panel shows it: to one decimal place. */
static void format_coordinate(char *text, gsize size, double value)
{
    double rounded = round(value * 10) / 10;
    g_snprintf(text, size, "%.1f", rounded == 0 ? 0 : rounded); /* never "-0.0" */
}

/* Writes a crank angle, given in radians, as the panel shows it: in degrees
   counter-clockwise from +x, above -180 and up to 180 however many turns the
   crank has made. */
static void format_angle(char *text, gsize size, double angle)
{
    double degrees = round(remainder(angle, 2 * G_PI) * 180 / G_PI * 10) / 10;
    if (degrees <= -180)
        degrees += 360;
    g_snprintf(text, size, "%.1f\302\260", degrees == 0 ? 0 : degrees);
}

/* How far from a fixed joint, along the unit direction given, the middle of
   a label's box has to be for the box to clear the joint's ground symbol:
   the symbol fills a box that hangs from the joint, and the label has to be
   past one side of it. */
static double ground_label_distance(double dir_x, double dir_y, double half_width,
                                    double half_height)
{
    double distance = INFINITY;
    if (dir_x != 0)
        distance = (GROUND_HALF_WIDTH + GROUND_LABEL_GAP + half_width) / fabs(dir_x);
    if (dir_y > 0)
        distance = fmin(distance, (GROUND_DEPTH + GROUND_LABEL_GAP + half_height) / dir_y);
    else if (dir_y < 0)
        distance = fmin(distance, (GROUND_LABEL_GAP + half_height) / -dir_y);
    return distance;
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
    set_text_font(cr);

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

        cairo_text_extents_t extents;
        cairo_text_extents(cr, joint->name, &extents);
        /* Half-extent of the text box along the push direction, so the whole
           box ends up at least LABEL_GAP from the joint. */
        double reach = (fabs(dir_x) * extents.width + fabs(dir_y) * extents.height) / 2;
        double distance = LABEL_GAP + reach;
        if (joint->fixed)
            distance = fmax(distance, ground_label_distance(dir_x, dir_y, extents.width / 2,
                                                            extents.height / 2));
        double text_x = x + dir_x * distance - extents.width / 2;
        double text_y = y + dir_y * distance - extents.height / 2;
        cairo_move_to(cr, text_x - extents.x_bearing, text_y - extents.y_bearing);
        cairo_show_text(cr, joint->name);
    }

    cairo_set_source_rgb(cr, 0.4, 0.4, 0.4);
    cairo_move_to(cr, 12, 22);
    cairo_show_text(cr, app->caption);
}

/* Room for any number written like `text`, which is overwritten: its width
   with the font's widest digit in place of every digit. */
static double number_width(cairo_t *cr, char *text)
{
    char digit[] = "0", widest_digit = '0';
    for (char c = '1'; c <= '9'; c++) {
        char other[] = {c, 0};
        if (text_width(cr, other) > text_width(cr, digit))
            digit[0] = widest_digit = c;
    }
    for (char *c = text; *c; c++)
        if (g_ascii_isdigit(*c))
            *c = widest_digit;
    return text_width(cr, text);
}

/* Width of the widest coordinate the panel may have to show, for
   coordinates from `low` to `high`: the longest is at one end of the range. */
static double widest_coordinate(cairo_t *cr, double low, double high)
{
    char text[32];
    format_coordinate(text, sizeof text, low);
    double width = number_width(cr, text);
    format_coordinate(text, sizeof text, high);
    return fmax(width, number_width(cr, text));
}

/* Sizes the panel for the crank angle and for the coordinates the traced
   point can take inside app->bounds. */
static void measure_panel(App *app)
{
    cairo_surface_t *surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32, 1, 1);
    cairo_t *cr = cairo_create(surface);
    cairo_font_extents_t font;
    Panel *panel = &app->panel;
    char longest[32];

    set_text_font(cr);
    cairo_font_extents(cr, &font);
    panel->ascent = font.ascent;
    panel->height = ceil(2 * PANEL_PADDING + font.ascent + font.descent);

    format_angle(longest, sizeof longest, -179.9 * G_PI / 180);
    double row_width = text_width(cr, CRANK_HEADING) + PANEL_COLUMN_GAP + number_width(cr, longest);
    if (app->trace) {
        panel->number_width =
            ceil(fmax(widest_coordinate(cr, app->bounds.min_x, app->bounds.max_x),
                      widest_coordinate(cr, app->bounds.min_y, app->bounds.max_y)));
        row_width = fmax(row_width, 2 * PANEL_DOT_RADIUS +
                                        2 * (PANEL_COLUMN_GAP + panel->number_width));
    }
    panel->width = ceil(2 * PANEL_PADDING + row_width);

    cairo_destroy(cr);
    cairo_surface_destroy(surface);
}

static void show_text_ending_at(cairo_t *cr, const char *text, double right, double baseline)
{
    cairo_move_to(cr, right - text_width(cr, text), baseline);
    cairo_show_text(cr, text);
}

/* The crank angle as it is now, in the bottom right corner of a widget of the
   given size. While the traced point is dragged, a row above the angle gives
   the point's coordinates too. */
static void draw_panel(cairo_t *cr, const App *app, double width, double height)
{
    if (!app->kinematics)
        return;

    const Panel *panel = &app->panel;
    gboolean point_row = app->drag == DRAG_TRACE_POINT;
    double left = width - PANEL_INSET - panel->width;
    double right = left + panel->width - PANEL_PADDING;
    double bottom = height - PANEL_INSET;
    double angle_top = bottom - panel->height;
    double top = angle_top - (point_row ? PANEL_ROW : 0);
    double baseline = round(angle_top + PANEL_PADDING + panel->ascent);
    char text[32];

    cairo_rectangle(cr, left + 0.5, top + 0.5, panel->width - 1, bottom - top - 1);
    cairo_set_source_rgb(cr, 0.97, 0.97, 0.97);
    cairo_fill_preserve(cr);
    cairo_set_source_rgb(cr, 0.8, 0.8, 0.8);
    cairo_set_line_width(cr, 1);
    cairo_stroke(cr);

    set_text_font(cr);
    cairo_set_source_rgb(cr, 0.4, 0.4, 0.4);
    cairo_move_to(cr, left + PANEL_PADDING, baseline);
    cairo_show_text(cr, CRANK_HEADING);
    cairo_set_source_rgb(cr, 0.1, 0.1, 0.1);
    format_angle(text, sizeof text, kinematics_crank_angle(app->kinematics));
    show_text_ending_at(cr, text, right, baseline);

    if (point_row) {
        /* Named by a dot like the one being dragged. */
        Point point = trace_point(app->trace);
        baseline -= PANEL_ROW;

        cairo_arc(cr, left + PANEL_PADDING + PANEL_DOT_RADIUS, baseline - PANEL_DOT_RADIUS,
                  PANEL_DOT_RADIUS, 0, 2 * G_PI);
        set_trace_color(cr);
        cairo_fill(cr);
        cairo_set_source_rgb(cr, 0.1, 0.1, 0.1);
        format_coordinate(text, sizeof text, point.x);
        show_text_ending_at(cr, text, right - panel->number_width - PANEL_COLUMN_GAP, baseline);
        format_coordinate(text, sizeof text, point.y);
        show_text_ending_at(cr, text, right, baseline);
    }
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
    draw_panel(cr, app, gtk_widget_get_allocated_width(widget),
               gtk_widget_get_allocated_height(widget));
    return TRUE;
}

/* Whether a widget position is on the crank: near its line anywhere from the
   pivot to the end, or in the wider circle around the end. */
static gboolean over_crank(const App *app, GtkWidget *widget, double x, double y)
{
    const Joint *end = crank_end(app);
    if (!end)
        return FALSE;
    View view = widget_view(app, widget);
    double pivot_x, pivot_y, end_x, end_y;
    to_screen(&view, crank_pivot(app), &pivot_x, &pivot_y);
    to_screen(&view, end, &end_x, &end_y);
    if (hypot(x - end_x, y - end_y) <= GRAB_RADIUS)
        return TRUE;

    double span_x = end_x - pivot_x, span_y = end_y - pivot_y;
    double length_squared = span_x * span_x + span_y * span_y;
    double along = 0;
    if (length_squared > 0)
        along = CLAMP(((x - pivot_x) * span_x + (y - pivot_y) * span_y) / length_squared, 0, 1);
    return hypot(x - (pivot_x + along * span_x), y - (pivot_y + along * span_y)) <=
           CRANK_GRAB_RADIUS;
}

/* Direction from the crank pivot to a widget position, as a crank angle.
   Fails within `clearance` px of the pivot; on top of it there is no
   direction at all. */
static gboolean pointer_angle(const App *app, GtkWidget *widget, double x, double y,
                              double clearance, double *angle)
{
    View view = widget_view(app, widget);
    double pivot_x, pivot_y;
    to_screen(&view, crank_pivot(app), &pivot_x, &pivot_y);
    if (hypot(x - pivot_x, y - pivot_y) < fmax(clearance, 1))
        return FALSE;
    *angle = atan2(pivot_y - y, x - pivot_x);
    return TRUE;
}

/* Fixes where on the crank a drag holds it, so that the crank keeps the
   angle it has now to the pointer. Leaves that pending while the pointer is
   too close to the pivot. */
static void take_crank_hold(App *app, GtkWidget *widget, double x, double y)
{
    double asked;
    app->grab_pending = !pointer_angle(app, widget, x, y, PIVOT_CLEARANCE, &asked);
    if (!app->grab_pending)
        app->grab_offset = kinematics_crank_angle(app->kinematics) - asked;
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
    else if (over_trace_point(app, widget, x, y) || over_crank(app, widget, x, y))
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
        gtk_widget_queue_draw(widget); /* the panel shows the point while it is held */
    } else if (over_crank(app, widget, event->x, event->y)) {
        /* Taking hold of the crank takes it from the motor. */
        gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(app->run_button), FALSE);
        app->drag = DRAG_CRANK;
        take_crank_hold(app, widget, event->x, event->y);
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
    if (app->drag == DRAG_TRACE_POINT)
        gtk_widget_queue_draw(widget); /* the panel stops showing the point */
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
        if (app->grab_pending) {
            take_crank_hold(app, widget, event->x, event->y);
        } else if (pointer_angle(app, widget, event->x, event->y, 0, &asked)) {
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
        g_string_append(caption, "Drag the orange crank to turn it. The green point draws its path; "
                                 "drag it along the coupler to reshape the path.");
    else if (app->kinematics)
        g_string_append(caption, "Drag the orange crank to turn it.");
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
    if (app.kinematics)
        measure_panel(&app);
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
