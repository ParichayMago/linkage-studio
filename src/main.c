#include <gtk/gtk.h>
#include <math.h>
#include <string.h>

#include "document.h"
#include "kinematics.h"
#include "linkage.h"
#include "motor.h"
#include "trace.h"

/* The linkages that come with the viewer, as the Fixtures menu lists them.
   The first is shown when no file is given. */
static const struct {
    const char *label;
    const char *path;
} FIXTURES[] = {
    {"_Four-bar", "fixtures/four-bar.json"},
    {"_Crank-rocker", "fixtures/crank-rocker.json"},
};
#define FIXTURE_COUNT G_N_ELEMENTS(FIXTURES)
#define NO_FIXTURE FIXTURE_COUNT /* where an index into FIXTURES would be */

/* px kept free around the linkage, for the joints' labels and for the panel
   in the corner, whose two rows are well short of it. */
#define MARGIN 100.0
#define CAPTION_INSET 12.0 /* px between the caption and the widget's sides */
#define CAPTION_ROW 18.0   /* px from one line of the caption to the next */
#define PANEL_INSET 8.0 /* px between the panel and the widget's edges */
#define PANEL_PADDING 7.0
#define PANEL_ROW 17.0 /* px from one row of the panel to the next */
#define PANEL_COLUMN_GAP 14.0
#define CRANK_HEADING "Crank" /* before the crank angle in the panel */
#define PANEL_DOT_RADIUS 4.0  /* the dot that stands for a traced point in the panel */
#define JOINT_RADIUS 6.0
#define HANDLE_RADIUS 8.0
#define GRAB_RADIUS 16.0 /* px around the crank end that start a drag */
/* px either side of the crank's line, or of the coupler's, that start a drag */
#define LINK_GRAB_RADIUS 10.0
/* px around the crank pivot where the pointer is too close to take hold by:
   a pixel of travel there is a large swing about the pivot. */
#define PIVOT_CLEARANCE 8.0
#define LABEL_GAP 14.0
#define GROUND_HALF_WIDTH 18.0 /* px a ground symbol reaches to each side of its joint */
#define GROUND_DEPTH 24.0      /* px a ground symbol reaches below its joint */
#define GROUND_LABEL_GAP 4.0   /* px kept free between a ground symbol and a label */
#define TRACE_START 0.5 /* where the traced point starts: halfway along the coupler */
/* The colours the traced point's dot and path can be given, as the menu
   lists them. The point starts with the first. None is close to the orange
   of the crank or the blue of the other links. */
static const struct {
    const char *name;
    double red, green, blue;
} PALETTE[] = {
    {"Green", 0.08, 0.58, 0.30},  {"Purple", 0.58, 0.20, 0.78}, {"Red", 0.80, 0.10, 0.16},
    {"Pink", 0.93, 0.33, 0.64},   {"Teal", 0.00, 0.56, 0.62},   {"Brown", 0.50, 0.31, 0.12},
};
#define PALETTE_COUNT G_N_ELEMENTS(PALETTE)
#define SWATCH_SIZE 14.0 /* px across the dot that shows a colour in a menu */
/* Key of the palette index a swatch widget shows, kept on the widget. */
#define SWATCH_COLOR "linkage-swatch-color"
#define TRACE_DOT_RADIUS 5.5
#define TRACE_PATH_WIDTH 2.5    /* px across the traced point's path */
#define DROPPED_CURVE_WIDTH 1.5 /* px across a curve dropped on the coupler */
/* px around a traced point that start a drag of it. Smaller than
   GRAB_RADIUS, so that with the point parked on the crank end a press on the
   dot moves the point and a press just outside it still turns the crank. */
#define TRACE_GRAB_RADIUS 10.0

/* px from a joint of the coupler within which a dragged traced point lands
   on the joint: about where the two dots would start to overlap. */
#define SNAP_DISTANCE 10.0

/* Degrees of crank per second when it runs itself: what the speed slider
   starts at, and the ends of it. */
#define DEFAULT_SPEED 45.0
#define MIN_SPEED 5.0
#define MAX_SPEED 360.0
#define SPEED_STEP 5.0   /* degrees per second for an arrow key on the slider */
#define SPEED_WIDTH 170  /* px across the slider, with the speed written beside it */
#define TOOLBAR_BORDER 6   /* px kept free around the toolbar */
#define TOOLBAR_GAP 18     /* px between the things in a row of the toolbar */
#define TOOLBAR_ROW_GAP 6  /* px between its two rows, when it is wrapped */
/* Longest time one frame may move the crank for, so that a stalled frame
   does not show as a jump. */
#define MAX_FRAME_SECONDS 0.05
/* Seconds the run toggle stays lit after the links have stopped the crank,
   so that the stop is seen to be one. */
#define STOP_BEAT 0.6

typedef enum {
    DRAG_NONE,
    DRAG_CRANK,
    DRAG_TRACE_POINT,
} Drag;

/* What a press can land on. */
typedef enum {
    TARGET_NONE,
    TARGET_TRACE_POINT,
    TARGET_CRANK,
    TARGET_COUPLER, /* clear of the traced point on it */
} Target;

/* Layout of the panel that gives the crank angle and, in a row above it that
   shows only while a traced point is dragged, that point's coordinates. It
   is measured once, so that it holds every value the linkage can reach
   without changing width. */
typedef struct {
    double width;
    double height;       /* with the crank angle's row alone */
    double number_width; /* each of the point's two columns, x and y */
    double ascent;       /* from the top of a row to its baseline */
} Panel;

/* A text field for the length of one link. */
typedef struct {
    guint link;
    GtkWidget *entry;
    /* The text is what the user typed. Until then it is the link's length
       rounded for show, and stands for the length as it is. */
    gboolean typed;
} LengthField;

typedef struct {
    GtkWidget *window;
    GtkWidget *content; /* the box that holds the menu bar, the toolbar and the drawing */
    /* A box of the buttons and then the length fields: side by side, or
       one over the other when the fields have no room beside the buttons.
       NULL when the linkage cannot be driven. */
    GtkWidget *toolbar;
    GtkWidget *buttons; /* the box of what comes before the fields in it */
    guint wrap_idle;    /* a pending update_toolbar_rows, else 0 */
    /* The file that Save writes to. NULL until the linkage has been saved
       when it is a fixture, shown for want of a file to open or picked from
       the Fixtures menu, which is somewhere to start from and not the
       user's to write over. */
    char *path;
    /* The fixture on show, as an index into FIXTURES, for the Fixtures menu
       to mark. NO_FIXTURE when the linkage is a file's: one that was
       opened, or a fixture since it was saved. */
    guint fixture;
    GtkWidget *fixture_items[FIXTURE_COUNT]; /* the items of the Fixtures menu */

    Linkage *linkage;
    Kinematics *kinematics; /* NULL when the linkage cannot be driven */
    Trace *trace;           /* NULL when there is no coupler to trace */
    /* Trace: the curves dropped on the coupler, each the path of a spot on
       it that has no dot to move it by. NULL when there is no trace. */
    GPtrArray *curves;
    guint color;            /* the traced point's colour, as an index into PALETTE */
    GtkWidget *color_swatch; /* the dot on the colour menu button */
    GtkWidget *color_items[PALETTE_COUNT]; /* the items of the colour menu */
    Link coupler;           /* the link the traced point rides on; valid with trace */
    char *caption;
    GArray *fields; /* LengthField: one for each link that has two ends */
    GtkWidget *fields_row;      /* the box the fields are in */
    GtkWidget *fields_scroller; /* the scrolled window around that */
    guint scrollbar_idle;       /* a pending update_fields_scrollbar, else 0 */
    char *problem;  /* what is wrong with the lengths typed, or NULL */
    Bounds bounds;  /* what the view keeps in sight */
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
    /* Degrees of crank per second that the motor runs at. The slider sets
       it, and it stays as it is set when another linkage is shown. */
    double speed;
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

static void set_palette_color(cairo_t *cr, guint color)
{
    cairo_set_source_rgb(cr, PALETTE[color].red, PALETTE[color].green, PALETTE[color].blue);
}

static void set_trace_color(cairo_t *cr, const App *app)
{
    set_palette_color(cr, app->color);
}

static void draw_path(cairo_t *cr, const View *view, const Trace *trace, double line_width)
{
    guint count;
    const Point *path = trace_path(trace, &count);

    cairo_set_line_width(cr, line_width);
    for (guint i = 0; i < count; i++) {
        double x, y;
        point_to_screen(view, path[i], &x, &y);
        cairo_line_to(cr, x, y);
    }
    cairo_stroke(cr);
}

/* The path the traced point has covered so far, over the thinner ones of the
   curves dropped on the coupler. */
static void draw_trace_paths(cairo_t *cr, const App *app, const View *view)
{
    if (!app->trace)
        return;

    cairo_set_line_join(cr, CAIRO_LINE_JOIN_ROUND);
    set_trace_color(cr, app);
    for (guint i = 0; i < app->curves->len; i++)
        draw_path(cr, view, g_ptr_array_index(app->curves, i), DROPPED_CURVE_WIDTH);
    draw_path(cr, view, app->trace, TRACE_PATH_WIDTH);
}

static void draw_trace_point(cairo_t *cr, const App *app, const View *view)
{
    if (!app->trace)
        return;

    double x, y;
    point_to_screen(view, trace_point(app->trace), &x, &y);
    cairo_arc(cr, x, y, TRACE_DOT_RADIUS, 0, 2 * G_PI);
    set_trace_color(cr, app);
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

}

/* Writes text from the baseline `y` down, on as many lines as it takes to
   stay inside `width`, and returns the baseline for what comes next. */
static double show_wrapped(cairo_t *cr, const char *text, double x, double y, double width)
{
    char **words = g_strsplit(text, " ", -1);
    GString *line = g_string_new(NULL);

    for (char **word = words; *word; word++) {
        gsize length = line->len;
        g_string_append_printf(line, "%s%s", length ? " " : "", *word);
        if (length && text_width(cr, line->str) > width) {
            g_string_truncate(line, length);
            cairo_move_to(cr, x, y);
            cairo_show_text(cr, line->str);
            y += CAPTION_ROW;
            g_string_assign(line, *word);
        }
    }
    cairo_move_to(cr, x, y);
    cairo_show_text(cr, line->str);
    g_string_free(line, TRUE);
    g_strfreev(words);
    return y + CAPTION_ROW;
}

/* What to do with the linkage and, under it, what is wrong with the lengths
   typed, across the top of a widget of the given width. */
static void draw_caption(cairo_t *cr, const App *app, double width)
{
    double room = fmax(width - 2 * CAPTION_INSET, 1);

    set_text_font(cr);
    cairo_set_source_rgb(cr, 0.4, 0.4, 0.4);
    double y = show_wrapped(cr, app->caption, CAPTION_INSET, 22, room);
    if (app->problem) {
        cairo_set_source_rgb(cr, 0.75, 0.1, 0.1);
        show_wrapped(cr, app->problem, CAPTION_INSET, y, room);
    }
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

/* Sizes the panel for the crank angle and for the coordinates a traced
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
   given size. While a traced point is dragged, a row above the angle gives
   that point's coordinates too. */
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
        set_trace_color(cr, app);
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
    draw_trace_paths(cr, app, &view);
    draw_joints(cr, app, &view);
    draw_trace_point(cr, app, &view);
    draw_labels(cr, app, &view);
    draw_caption(cr, app, gtk_widget_get_allocated_width(widget));
    draw_panel(cr, app, gtk_widget_get_allocated_width(widget),
               gtk_widget_get_allocated_height(widget));
    return TRUE;
}

/* How far a widget position is, in px, from the line between two joints as
   it is drawn, anywhere from one joint to the other. */
static double distance_to_line(const View *view, const Joint *a, const Joint *b, double x,
                               double y)
{
    double ax, ay, bx, by;
    to_screen(view, a, &ax, &ay);
    to_screen(view, b, &bx, &by);

    double span_x = bx - ax, span_y = by - ay;
    double length_squared = span_x * span_x + span_y * span_y;
    double along = 0;
    if (length_squared > 0)
        along = CLAMP(((x - ax) * span_x + (y - ay) * span_y) / length_squared, 0, 1);
    return hypot(x - (ax + along * span_x), y - (ay + along * span_y));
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

/* Whether a widget position is on the traced point. */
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
   above 1 beyond the ends. Fails when the coupler is too short on screen.
   Gives the coupler's length on screen, in px, if `length` is given. */
static gboolean pointer_along(const App *app, GtkWidget *widget, double x, double y, double *along,
                              double *length)
{
    View view = widget_view(app, widget);
    double ax, ay, bx, by;
    to_screen(&view, joint_at(app, app->coupler.a), &ax, &ay);
    to_screen(&view, joint_at(app, app->coupler.b), &bx, &by);
    double length_squared = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
    if (length_squared < 1)
        return FALSE;
    *along = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / length_squared;
    if (length)
        *length = sqrt(length_squared);
    return TRUE;
}

/* What a press at a widget position takes hold of. The traced point is
   drawn on top, so it comes first, and then the circle around the crank
   end. Where the crank and the coupler are both in reach, as they are
   beside the joint they share, it is the one whose line is nearer. */
static Target target_at(const App *app, GtkWidget *widget, double x, double y)
{
    if (!app->kinematics)
        return TARGET_NONE;

    /* The point can only be put somewhere along a coupler that has some
       length on screen. */
    double along;
    gboolean slides = app->trace && pointer_along(app, widget, x, y, &along, NULL);
    if (slides && over_trace_point(app, widget, x, y))
        return TARGET_TRACE_POINT;

    View view = widget_view(app, widget);
    const Joint *pivot = crank_pivot(app), *end = crank_end(app);
    double end_x, end_y;
    to_screen(&view, end, &end_x, &end_y);
    if (hypot(x - end_x, y - end_y) <= GRAB_RADIUS)
        return TARGET_CRANK;

    double crank = distance_to_line(&view, pivot, end, x, y);
    if (slides) {
        double coupler = distance_to_line(&view, joint_at(app, app->coupler.a),
                                          joint_at(app, app->coupler.b), x, y);
        if (coupler <= LINK_GRAB_RADIUS && coupler < crank)
            return TARGET_COUPLER;
    }
    return crank <= LINK_GRAB_RADIUS ? TARGET_CRANK : TARGET_NONE;
}

static void update_cursor(const App *app, GtkWidget *widget, double x, double y)
{
    const char *name = NULL;
    if (app->drag != DRAG_NONE) {
        name = "grabbing";
    } else {
        switch (target_at(app, widget, x, y)) {
        case TARGET_TRACE_POINT:
        case TARGET_CRANK:
            name = "grab";
            break;
        case TARGET_COUPLER:
            name = "pointer"; /* a press here drops a curve */
            break;
        case TARGET_NONE:
            break;
        }
    }
    GdkCursor *cursor = name ? gdk_cursor_new_from_name(gtk_widget_get_display(widget), name) : NULL;
    gdk_window_set_cursor(gtk_widget_get_window(widget), cursor);
    g_clear_object(&cursor);
}

/* Puts the held traced point where the pointer asks for it, or on the
   coupler joint that is close by. That changes
   when the pointer moves, and also when the crank runs and moves the coupler
   under a pointer that is holding still. */
static void slide_trace_point(App *app, GtkWidget *widget)
{
    double asked, length;
    if (!pointer_along(app, widget, app->pointer_x, app->pointer_y, &asked, &length))
        return;
    Trace *trace = app->trace;
    double along = trace_snap_to_ends(CLAMP(asked + app->grab_offset, 0, 1),
                                      SNAP_DISTANCE / length);
    if (along != trace_along(trace)) {
        trace_move(trace, along);
        gtk_widget_queue_draw(widget);
    }
}

/* Drops a curve on the coupler, `along` it: the path that spot takes over
   the crank angles the traced point has been through, which grows as the
   point's does from here on. A spot that has a curve gets no second one. */
static void drop_curve(App *app, double along)
{
    for (guint i = 0; i < app->curves->len; i++)
        if (trace_along(g_ptr_array_index(app->curves, i)) == along)
            return;
    g_ptr_array_add(app->curves, trace_copy(app->trace, along));
    gtk_widget_queue_draw(app->area);
}

static gboolean on_button_press(GtkWidget *widget, GdkEventButton *event, gpointer user_data)
{
    App *app = user_data;
    double asked = 0, length = 1;

    /* A press on the drawing is done with typing lengths. */
    gtk_widget_grab_focus(widget);
    if (event->type != GDK_BUTTON_PRESS || event->button != GDK_BUTTON_PRIMARY ||
        app->drag != DRAG_NONE)
        return FALSE;

    switch (target_at(app, widget, event->x, event->y)) {
    case TARGET_NONE:
        return FALSE;
    case TARGET_COUPLER:
        /* The bare coupler: a curve lands at the press, snapped as a
           dragged point is, and the point stays where it is. target_at
           finds the coupler only where pointer_along can measure it. */
        pointer_along(app, widget, event->x, event->y, &asked, &length);
        drop_curve(app, trace_snap_to_ends(CLAMP(asked, 0, 1), SNAP_DISTANCE / length));
        return TRUE;
    case TARGET_CRANK:
        /* Taking hold of the crank takes it from the motor. */
        gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(app->run_button), FALSE);
        app->drag = DRAG_CRANK;
        take_crank_hold(app, widget, event->x, event->y);
        break;
    case TARGET_TRACE_POINT:
        pointer_along(app, widget, event->x, event->y, &asked, NULL);
        app->drag = DRAG_TRACE_POINT;
        app->grab_offset = trace_along(app->trace) - asked;
        gtk_widget_queue_draw(widget); /* the panel shows the point while it is held */
        break;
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

    /* The pause at a stop is timed as it is: nothing moves in it to jump. */
    if (!motor_is_stopped(app->motor))
        seconds = fmin(seconds, MAX_FRAME_SECONDS);
    gboolean running = motor_advance(app->motor, seconds);
    if (app->drag == DRAG_TRACE_POINT)
        slide_trace_point(app, widget);
    gtk_widget_queue_draw(widget);
    if (running)
        return G_SOURCE_CONTINUE;

    /* Stopped at a limit, a beat ago: this callback ends here, and the
       toggle pops out. */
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

static void on_speed_changed(GtkRange *range, gpointer user_data)
{
    App *app = user_data;

    app->speed = gtk_range_get_value(range);
    motor_set_speed(app->motor, app->speed * G_PI / 180);
}

/* Writes a speed as the slider shows it. */
static char *on_format_speed(GtkScale *scale, double value, gpointer user_data)
{
    (void)scale;
    (void)user_data;
    return g_strdup_printf("%.0f\302\260/s", value);
}

/* A slider for the speed the crank runs at. */
static GtkWidget *make_speed_slider(App *app)
{
    GtkWidget *slider = gtk_scale_new_with_range(GTK_ORIENTATION_HORIZONTAL, MIN_SPEED, MAX_SPEED,
                                                 SPEED_STEP);
    gtk_scale_set_digits(GTK_SCALE(slider), 0);
    gtk_scale_set_value_pos(GTK_SCALE(slider), GTK_POS_RIGHT);
    gtk_range_set_value(GTK_RANGE(slider), app->speed);
    gtk_widget_set_size_request(slider, SPEED_WIDTH, -1);
    gtk_widget_set_tooltip_text(slider, "How fast the crank runs, in degrees a second");
    atk_object_set_name(gtk_widget_get_accessible(slider), "Crank speed");
    g_signal_connect(slider, "format-value", G_CALLBACK(on_format_speed), NULL);
    g_signal_connect(slider, "value-changed", G_CALLBACK(on_speed_changed), app);
    return slider;
}

static void on_clear_paths(GtkButton *button, gpointer user_data)
{
    App *app = user_data;
    (void)button;

    trace_clear(app->trace, kinematics_crank_angle(app->kinematics));
    g_ptr_array_set_size(app->curves, 0);
    gtk_widget_queue_draw(app->area);
}

/* A dot in the palette colour kept on the widget. */
static gboolean on_swatch_draw(GtkWidget *widget, cairo_t *cr, gpointer user_data)
{
    guint color = GPOINTER_TO_UINT(g_object_get_data(G_OBJECT(widget), SWATCH_COLOR));
    (void)user_data;

    cairo_arc(cr, gtk_widget_get_allocated_width(widget) / 2.0,
              gtk_widget_get_allocated_height(widget) / 2.0, SWATCH_SIZE / 2, 0, 2 * G_PI);
    set_palette_color(cr, color);
    cairo_fill(cr);
    return TRUE;
}

static void set_swatch_color(GtkWidget *swatch, guint color)
{
    g_object_set_data(G_OBJECT(swatch), SWATCH_COLOR, GUINT_TO_POINTER(color));
    gtk_widget_queue_draw(swatch);
}

static GtkWidget *make_swatch(guint color)
{
    GtkWidget *swatch = gtk_drawing_area_new();
    gtk_widget_set_size_request(swatch, SWATCH_SIZE, SWATCH_SIZE);
    gtk_widget_set_valign(swatch, GTK_ALIGN_CENTER);
    g_signal_connect(swatch, "draw", G_CALLBACK(on_swatch_draw), NULL);
    set_swatch_color(swatch, color);
    return swatch;
}

static void on_color_picked(GtkCheckMenuItem *item, gpointer user_data)
{
    App *app = user_data;

    if (!gtk_check_menu_item_get_active(item))
        return; /* the item of the colour given up */
    for (guint c = 0; c < PALETTE_COUNT; c++)
        if (app->color_items[c] == GTK_WIDGET(item))
            app->color = c;
    set_swatch_color(app->color_swatch, app->color);
    gtk_widget_queue_draw(app->area);
}

/* A button that shows the traced point's colour and opens a menu of the
   colours it can have. */
static GtkWidget *make_color_menu(App *app)
{
    GtkWidget *menu = gtk_menu_new();
    GSList *group = NULL;
    for (guint c = 0; c < PALETTE_COUNT; c++) {
        GtkWidget *item = app->color_items[c] = gtk_radio_menu_item_new(group);
        GtkWidget *label = gtk_label_new(PALETTE[c].name);
        GtkWidget *content = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
        group = gtk_radio_menu_item_get_group(GTK_RADIO_MENU_ITEM(item));
        gtk_box_pack_start(GTK_BOX(content), make_swatch(c), FALSE, FALSE, 0);
        gtk_box_pack_start(GTK_BOX(content), label, FALSE, FALSE, 0);
        gtk_container_add(GTK_CONTAINER(item), content);
        gtk_check_menu_item_set_active(GTK_CHECK_MENU_ITEM(item), c == app->color);
        gtk_menu_shell_append(GTK_MENU_SHELL(menu), item);
    }
    /* Connected once the menu shows the point's colour, which is not a pick. */
    for (guint c = 0; c < PALETTE_COUNT; c++)
        g_signal_connect(app->color_items[c], "toggled", G_CALLBACK(on_color_picked), app);
    gtk_widget_show_all(menu);

    GtkWidget *button = gtk_menu_button_new();
    GtkWidget *face = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 4);
    app->color_swatch = make_swatch(app->color);
    gtk_box_pack_start(GTK_BOX(face), app->color_swatch, FALSE, FALSE, 0);
    gtk_box_pack_start(GTK_BOX(face),
                       gtk_image_new_from_icon_name("pan-down-symbolic", GTK_ICON_SIZE_BUTTON),
                       FALSE, FALSE, 0);
    gtk_container_add(GTK_CONTAINER(button), face);
    gtk_menu_button_set_popup(GTK_MENU_BUTTON(button), menu);
    gtk_widget_set_tooltip_text(button, "Pick another colour for the point and the path "
                                        "drawn in this one");
    atk_object_set_name(gtk_widget_get_accessible(button), "Colour of the traced point");
    return button;
}

/* A link's name: those of the joints it joins. */
static char *link_name(const App *app, guint index)
{
    const Link *link = &g_array_index(app->linkage->links, Link, index);
    return g_strdup_printf("%s–%s", joint_at(app, link->a)->name, joint_at(app, link->b)->name);
}

/* A length as a field first shows it: to two decimal places, or to three
   figures when it is below 1, without zeros on the end. */
static char *format_length(double length)
{
    int decimals = 2;
    if (length > 0 && length < 1)
        decimals = MIN(2 + (int)ceil(-log10(length)), 12);
    char *text = g_strdup_printf("%.*f", decimals, length);
    size_t end = strlen(text);
    while (end > 1 && text[end - 1] == '0')
        end--;
    if (end > 1 && !g_ascii_isdigit(text[end - 1]))
        end--; /* the decimal point, with nothing left after it */
    text[end] = 0;
    return text;
}

static gboolean is_blank(const char *text)
{
    while (g_ascii_isspace(*text))
        text++;
    return !*text;
}

/* Whether a field's text is not a length yet but may be the start of one:
   nothing, or a number so far without a digit above zero, like "0.". */
static gboolean is_unfinished(const char *text)
{
    gboolean point = FALSE;
    while (g_ascii_isspace(*text))
        text++;
    if (*text == '+')
        text++;
    for (; *text == '0' || ((*text == '.' || *text == ',') && !point); text++)
        point = point || *text != '0';
    return is_blank(text);
}

/* Reads a length: a number above zero and nothing else. */
static gboolean parse_length(const char *text, double *length)
{
    char *end;
    double value = g_strtod(text, &end);
    if (end == text || !is_blank(end) || !isfinite(value) || value <= 0)
        return FALSE;
    *length = value;
    return TRUE;
}

/* A length as it was typed, to go in a sentence: without the spaces around
   it, or a decimal point that has nothing after it yet, which would read as
   a full stop. */
static char *typed_length(const char *text)
{
    char *typed = g_strstrip(g_strdup(text));
    size_t end = strlen(typed);
    if (end > 1 && (typed[end - 1] == '.' || typed[end - 1] == ','))
        typed[end - 1] = 0;
    return typed;
}

/* Adds an item to a list written "a, b and c", which has `count` items. */
static void append_listed(GString *list, guint index, guint count, const char *item)
{
    g_string_append_printf(list, "%s%s", index == 0 ? "" : index == count - 1 ? " and " : ", ", item);
}

/* Marks the fields whose text is not the length their link has, and says
   what is wrong with them and what the drawing has instead. A field with
   only the start of a length in it is not marked: it is waiting for the
   rest. */
static void show_problems(App *app)
{
    GString *unread = g_string_new(NULL);
    GPtrArray *unjoined = g_ptr_array_new_with_free_func(g_free);
    GPtrArray *drawn = g_ptr_array_new_with_free_func(g_free);

    for (guint i = 0; i < app->fields->len; i++) {
        const LengthField *field = &g_array_index(app->fields, LengthField, i);
        const char *text = gtk_entry_get_text(GTK_ENTRY(field->entry));
        GtkStyleContext *style = gtk_widget_get_style_context(field->entry);
        double length, has = kinematics_length(app->kinematics, field->link);
        gboolean read = parse_length(text, &length);

        if (!field->typed || is_unfinished(text) || (read && length == has)) {
            gtk_style_context_remove_class(style, GTK_STYLE_CLASS_ERROR);
            continue;
        }
        gtk_style_context_add_class(style, GTK_STYLE_CLASS_ERROR);

        char *name = link_name(app, field->link), *shown = format_length(has);
        if (read) {
            char *asked = typed_length(text);
            g_ptr_array_add(unjoined, g_strdup_printf("%s at %s", name, asked));
            g_free(asked);
        } else {
            g_string_append_printf(unread, "%s needs a number above zero. ", name);
        }
        g_ptr_array_add(drawn, g_strdup_printf("%s at %s", name, shown));
        g_free(name);
        g_free(shown);
    }

    g_free(app->problem);
    app->problem = NULL;
    if (drawn->len) {
        GString *problem = g_string_new(unread->str);
        if (unjoined->len) {
            g_string_append(problem, "The links cannot be joined with ");
            for (guint i = 0; i < unjoined->len; i++)
                append_listed(problem, i, unjoined->len, g_ptr_array_index(unjoined, i));
            g_string_append(problem, ". ");
        }
        g_string_append(problem, "The drawing has ");
        for (guint i = 0; i < drawn->len; i++)
            append_listed(problem, i, drawn->len, g_ptr_array_index(drawn, i));
        g_string_append(problem, ".");
        app->problem = g_string_free(problem, FALSE);
    }
    g_string_free(unread, TRUE);
    g_ptr_array_free(unjoined, TRUE);
    g_ptr_array_free(drawn, TRUE);
    gtk_widget_queue_draw(app->area);
}

/* Takes in what a change of lengths did to the linkage. */
static void linkage_resized(App *app)
{
    app->bounds = kinematics_reach(app->kinematics);
    measure_panel(app);
    if (app->trace) {
        /* The paths are the new linkage's, over the crank angles visited
           before that it can still be turned to. The curves have been
           through the same angles as the point, so they ask for the same
           ones. */
        double angle = kinematics_crank_angle(app->kinematics), low, high;
        gboolean revisit = trace_restart(app->trace, angle, &low, &high);
        for (guint i = 0; i < app->curves->len; i++)
            trace_restart(g_ptr_array_index(app->curves, i), angle, &low, &high);
        if (revisit)
            kinematics_revisit(app->kinematics, low, high);
    }
    gtk_widget_queue_draw(app->area);
}

/* Gives the links these lengths, if that is a change and they can be joined. */
static gboolean try_lengths(App *app, const double *lengths)
{
    gboolean change = FALSE;
    for (guint i = 0; i < app->linkage->links->len && !change; i++)
        change = lengths[i] != kinematics_length(app->kinematics, i);
    return change && kinematics_set_lengths(app->kinematics, lengths);
}

static void on_length_changed(GtkEditable *editable, gpointer user_data)
{
    App *app = user_data;
    guint count = app->linkage->links->len;
    /* Every length typed, and the one typed just now on its own. */
    double *all = g_new(double, count), *one = g_new(double, count);
    for (guint i = 0; i < count; i++)
        all[i] = one[i] = kinematics_length(app->kinematics, i);

    for (guint i = 0; i < app->fields->len; i++) {
        LengthField *field = &g_array_index(app->fields, LengthField, i);
        gboolean this_one = field->entry == GTK_WIDGET(editable);
        double length;
        if (this_one)
            field->typed = TRUE;
        if (field->typed && parse_length(gtk_entry_get_text(GTK_ENTRY(field->entry)), &length)) {
            all[field->link] = length;
            if (this_one)
                one[field->link] = length;
        }
    }

    /* Together if they fit together. Failing that, a field that was left
       holding a length that does not fit should not hold up this one. */
    if (try_lengths(app, all) || try_lengths(app, one))
        linkage_resized(app);
    show_problems(app);
    g_free(all);
    g_free(one);
}

/* Shows a field's link at the length it has. */
static void show_length(App *app, LengthField *field)
{
    char *text = format_length(kinematics_length(app->kinematics, field->link));
    g_signal_handlers_block_by_func(field->entry, on_length_changed, app);
    gtk_entry_set_text(GTK_ENTRY(field->entry), text);
    g_signal_handlers_unblock_by_func(field->entry, on_length_changed, app);
    field->typed = FALSE;
    g_free(text);
}

/* A field left without a length in it goes back to showing its link's. */
static gboolean on_length_focus_out(GtkWidget *entry, GdkEventFocus *event, gpointer user_data)
{
    App *app = user_data;
    (void)event;

    /* Closing the window takes the focus away too, with the drawing gone. */
    if (gtk_widget_in_destruction(entry))
        return FALSE;
    for (guint i = 0; i < app->fields->len; i++) {
        LengthField *field = &g_array_index(app->fields, LengthField, i);
        if (field->entry == entry && is_unfinished(gtk_entry_get_text(GTK_ENTRY(entry)))) {
            show_length(app, field);
            show_problems(app);
        }
    }
    return FALSE;
}

static gboolean fields_fit(const App *app)
{
    int natural;
    gtk_widget_get_preferred_width(app->fields_row, NULL, &natural);
    return natural <= gtk_widget_get_allocated_width(app->fields_scroller);
}

/* Gives the fields a scrollbar while some of them are out of sight, and at
   other times none, so that no room is kept for one. */
static gboolean update_fields_scrollbar(gpointer user_data)
{
    App *app = user_data;
    app->scrollbar_idle = 0;
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(app->fields_scroller),
                                   fields_fit(app) ? GTK_POLICY_EXTERNAL : GTK_POLICY_ALWAYS,
                                   GTK_POLICY_NEVER);
    return G_SOURCE_REMOVE;
}

static void on_fields_allocated(GtkWidget *scroller, GdkRectangle *allocation, gpointer user_data)
{
    App *app = user_data;
    GtkPolicyType policy;
    (void)allocation;

    gtk_scrolled_window_get_policy(GTK_SCROLLED_WINDOW(scroller), &policy, NULL);
    /* Changing the policy asks for a new layout, which cannot be done from
       inside this one. */
    if ((policy == GTK_POLICY_EXTERNAL) != fields_fit(app) && !app->scrollbar_idle)
        app->scrollbar_idle = g_idle_add(update_fields_scrollbar, app);
}

/* Escape takes a field back to its link's length as drawn. */
static gboolean on_length_key(GtkWidget *entry, GdkEventKey *event, gpointer user_data)
{
    App *app = user_data;

    if (event->keyval != GDK_KEY_Escape)
        return FALSE;
    for (guint i = 0; i < app->fields->len; i++) {
        LengthField *field = &g_array_index(app->fields, LengthField, i);
        if (field->entry == entry) {
            show_length(app, field);
            gtk_editable_select_region(GTK_EDITABLE(entry), 0, -1);
            show_problems(app);
        }
    }
    return TRUE;
}

/* The fields for the links' lengths, in a row that scrolls sideways when
   there are more than fit across the window. */
static GtkWidget *make_length_fields(App *app)
{
    GtkWidget *row = app->fields_row = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 16);

    app->fields = g_array_new(FALSE, FALSE, sizeof(LengthField));
    for (guint i = 0; i < app->linkage->links->len; i++) {
        const Link *link = &g_array_index(app->linkage->links, Link, i);
        if (link->a == link->b)
            continue; /* joins a joint to itself: no length to speak of */

        LengthField field = {.link = i, .entry = gtk_entry_new()};
        char *name = link_name(app, i);
        GtkWidget *label = gtk_label_new(name);
        gtk_label_set_mnemonic_widget(GTK_LABEL(label), field.entry);
        gtk_entry_set_width_chars(GTK_ENTRY(field.entry), 7);
        gtk_entry_set_max_width_chars(GTK_ENTRY(field.entry), 7);
        gtk_entry_set_input_purpose(GTK_ENTRY(field.entry), GTK_INPUT_PURPOSE_NUMBER);

        char *tip;
        if (!kinematics_can_resize(app->kinematics, i)) {
            gtk_widget_set_sensitive(field.entry, FALSE);
            tip = g_strdup_printf("%s joins fixed joints that other links hold where they are, "
                                  "so its length cannot be changed",
                                  name);
        } else if (app->linkage->units) {
            tip = g_strdup_printf("Length of link %s, in %s. The drawing follows as you type; "
                                  "Escape puts back the length drawn.",
                                  name, app->linkage->units);
        } else {
            tip = g_strdup_printf("Length of link %s. The drawing follows as you type; "
                                  "Escape puts back the length drawn.",
                                  name);
        }
        gtk_widget_set_tooltip_text(field.entry, tip);
        g_free(tip);
        g_free(name);

        g_signal_connect(field.entry, "changed", G_CALLBACK(on_length_changed), app);
        g_signal_connect(field.entry, "focus-out-event", G_CALLBACK(on_length_focus_out), app);
        g_signal_connect(field.entry, "key-press-event", G_CALLBACK(on_length_key), app);
        g_array_append_val(app->fields, field);
        show_length(app, &g_array_index(app->fields, LengthField, app->fields->len - 1));

        GtkWidget *pair = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 5);
        gtk_box_pack_start(GTK_BOX(pair), label, FALSE, FALSE, 0);
        gtk_box_pack_start(GTK_BOX(pair), field.entry, FALSE, FALSE, 0);
        gtk_widget_set_valign(pair, GTK_ALIGN_START);
        gtk_box_pack_start(GTK_BOX(row), pair, FALSE, FALSE, 0);
    }

    GtkWidget *scroller = app->fields_scroller = gtk_scrolled_window_new(NULL, NULL);
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(scroller), GTK_POLICY_EXTERNAL,
                                   GTK_POLICY_NEVER);
    /* A scrollbar under the fields, where one over them would hide them. */
    gtk_scrolled_window_set_overlay_scrolling(GTK_SCROLLED_WINDOW(scroller), FALSE);
    gtk_container_add(GTK_CONTAINER(scroller), row);
    /* A field that Tab moves to is scrolled into sight. */
    gtk_container_set_focus_hadjustment(
        GTK_CONTAINER(row), gtk_scrolled_window_get_hadjustment(GTK_SCROLLED_WINDOW(scroller)));
    g_signal_connect(scroller, "size-allocate", G_CALLBACK(on_fields_allocated), app);
    return scroller;
}

static void on_pose(double crank_angle, gpointer user_data)
{
    App *app = user_data;
    trace_record(app->trace, crank_angle);
    for (guint i = 0; i < app->curves->len; i++)
        trace_record(g_ptr_array_index(app->curves, i), crank_angle);
}

/* Starts tracing a point of the coupler, when the linkage has one. */
static void start_trace(App *app)
{
    if (!app->kinematics || !kinematics_coupler(app->kinematics, &app->coupler))
        return;
    app->trace = trace_new(app->linkage, app->coupler.a, app->coupler.b, TRACE_START,
                           kinematics_crank_angle(app->kinematics));
    app->color = 0;
    app->curves = g_ptr_array_new_with_free_func((GDestroyNotify)trace_free);
    kinematics_watch(app->kinematics, on_pose, app);
}

static char *make_caption(const App *app, const GError *undriven)
{
    GString *caption = g_string_new(NULL);
    if (app->linkage->units)
        g_string_append_printf(caption, "Coordinates in %s. ", app->linkage->units);
    if (app->kinematics && app->trace)
        g_string_append(caption, "Drag the orange crank to turn it. The point on the coupler "
                                 "draws its path; drag it along the coupler. Click the "
                                 "coupler anywhere else to drop a curve there.");
    else if (app->kinematics)
        g_string_append(caption, "Drag the orange crank to turn it.");
    else
        g_string_append_printf(caption, "Cannot be moved: %s.", undriven->message);
    return g_string_free(caption, FALSE);
}

/* Whether a toolbar `width` px across has room for the length fields
   beside the buttons. */
static gboolean toolbar_fits(const App *app, int width)
{
    int buttons, fields;
    gtk_widget_get_preferred_width(app->buttons, NULL, &buttons);
    gtk_widget_get_preferred_width(app->fields_row, NULL, &fields);
    return buttons + TOOLBAR_GAP + fields <= width - 2 * TOOLBAR_BORDER;
}

static gboolean toolbar_is_wrapped(const App *app)
{
    return gtk_orientable_get_orientation(GTK_ORIENTABLE(app->toolbar)) ==
           GTK_ORIENTATION_VERTICAL;
}

/* Lays the toolbar out for a width, once its widgets are shown: the fields
   beside the buttons where there is room for them all, and otherwise in a
   row of their own underneath, which scrolls if it is still too long. */
static void arrange_toolbar(App *app, int width)
{
    gboolean fits = toolbar_fits(app, width);
    gtk_orientable_set_orientation(GTK_ORIENTABLE(app->toolbar),
                                   fits ? GTK_ORIENTATION_HORIZONTAL : GTK_ORIENTATION_VERTICAL);
    gtk_box_set_spacing(GTK_BOX(app->toolbar), fits ? TOOLBAR_GAP : TOOLBAR_ROW_GAP);
}

static gboolean update_toolbar_rows(gpointer user_data)
{
    App *app = user_data;
    app->wrap_idle = 0;
    arrange_toolbar(app, gtk_widget_get_allocated_width(app->toolbar));
    return G_SOURCE_REMOVE;
}

static void on_toolbar_allocated(GtkWidget *toolbar, GdkRectangle *allocation, gpointer user_data)
{
    App *app = user_data;
    (void)toolbar;

    /* As with the fields' scrollbar, a new layout has to wait for this one
       to be over. */
    if (toolbar_is_wrapped(app) == toolbar_fits(app, allocation->width) && !app->wrap_idle)
        app->wrap_idle = g_idle_add(update_toolbar_rows, app);
}

/* The buttons and fields that work the linkage, which has to be one that
   can be driven. */
static GtkWidget *make_toolbar(App *app)
{
    GtkWidget *toolbar = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, TOOLBAR_GAP);
    GtkWidget *bar = app->buttons = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, TOOLBAR_GAP);
    gtk_container_set_border_width(GTK_CONTAINER(toolbar), TOOLBAR_BORDER);

    app->run_button = gtk_toggle_button_new_with_mnemonic("_Run crank");
    gtk_widget_set_tooltip_text(app->run_button, "Turn the crank until it reaches a limit; "
                                                 "the next run goes back the other way");
    g_signal_connect(app->run_button, "toggled", G_CALLBACK(on_run_toggled), app);
    /* With its slider, which sits level with the middle of the button. */
    GtkWidget *run = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_box_pack_start(GTK_BOX(run), app->run_button, FALSE, FALSE, 0);
    gtk_box_pack_start(GTK_BOX(run), make_speed_slider(app), FALSE, FALSE, 0);
    gtk_widget_set_valign(run, GTK_ALIGN_START);
    gtk_box_pack_start(GTK_BOX(bar), run, FALSE, FALSE, 0);
    if (app->trace) {
        GtkWidget *clear_button = gtk_button_new_with_mnemonic("_Clear paths");
        gtk_widget_set_tooltip_text(clear_button,
                                    "Forget the curves drawn so far: the point's starts again "
                                    "from where the crank is now, and the ones dropped on the "
                                    "coupler are gone");
        g_signal_connect(clear_button, "clicked", G_CALLBACK(on_clear_paths), app);
        gtk_widget_set_valign(clear_button, GTK_ALIGN_START);
        gtk_box_pack_start(GTK_BOX(bar), clear_button, FALSE, FALSE, 0);
        GtkWidget *color_menu = make_color_menu(app);
        gtk_widget_set_valign(color_menu, GTK_ALIGN_START);
        gtk_box_pack_start(GTK_BOX(bar), color_menu, FALSE, FALSE, 0);
    }
    gtk_box_pack_start(GTK_BOX(toolbar), bar, FALSE, FALSE, 0);
    gtk_box_pack_start(GTK_BOX(toolbar), make_length_fields(app), TRUE, TRUE, 0);
    g_signal_connect(toolbar, "size-allocate", G_CALLBACK(on_toolbar_allocated), app);
    return toolbar;
}

static void show_title(App *app, const char *path)
{
    char *name = g_path_get_basename(path);
    char *title = g_strdup_printf("%s — linkage", name);
    gtk_window_set_title(GTK_WINDOW(app->window), title);
    g_free(title);
    g_free(name);
}

/* Lets go of the linkage on show and of everything made for it. */
static void close_linkage(App *app)
{
    if (app->tick_id)
        gtk_widget_remove_tick_callback(app->area, app->tick_id);
    if (app->scrollbar_idle)
        g_source_remove(app->scrollbar_idle);
    if (app->wrap_idle)
        g_source_remove(app->wrap_idle);
    app->tick_id = app->scrollbar_idle = app->wrap_idle = 0;
    /* The toolbar first: a field that has the focus looks to the linkage as
       it loses it. */
    if (app->toolbar)
        gtk_widget_destroy(app->toolbar);
    app->toolbar = app->buttons = app->run_button = NULL;
    app->fields_row = app->fields_scroller = NULL;
    if (app->fields)
        g_array_free(app->fields, TRUE);
    app->fields = NULL;
    g_clear_pointer(&app->caption, g_free);
    g_clear_pointer(&app->problem, g_free);
    g_clear_pointer(&app->motor, motor_free);
    g_clear_pointer(&app->curves, g_ptr_array_unref);
    g_clear_pointer(&app->trace, trace_free);
    g_clear_pointer(&app->kinematics, kinematics_free);
    g_clear_pointer(&app->linkage, linkage_free);
    app->drag = DRAG_NONE;
}

/* The colour in the palette with this name, whatever its case. */
static gboolean find_color(const char *name, guint *color)
{
    for (guint c = 0; c < PALETTE_COUNT; c++) {
        if (g_ascii_strcasecmp(name, PALETTE[c].name) == 0) {
            *color = c;
            return TRUE;
        }
    }
    return FALSE;
}

/* Finds the colour of the traced point a file holds, which has to be one
   from the palette. Of several points in a file, it is the first that the
   viewer shows. */
static gboolean read_color(const SavedTraces *saved, guint *color, GError **error)
{
    const char *name = g_array_index(saved->points, SavedPoint, 0).color;

    if (!find_color(name, color)) {
        GString *known = g_string_new(NULL);
        for (guint c = 0; c < PALETTE_COUNT; c++) {
            char *lower = g_ascii_strdown(PALETTE[c].name, -1);
            append_listed(known, c, PALETTE_COUNT, lower);
            g_free(lower);
        }
        g_set_error(error, g_quark_from_static_string("linkage-view"), 0,
                    "the traced point has the colour \"%s\", which is not one of %s", name,
                    known->str);
        g_string_free(known, TRUE);
        return FALSE;
    }
    return TRUE;
}

/* Shows the linkage in a file in place of the one on show, with the point
   traced on it, its path and the curves dropped on the coupler if the file
   has them. Changes nothing when the file will not do. */
static gboolean open_linkage(App *app, const char *path, GError **error)
{
    SavedTraces *saved;
    guint color = 0;
    Linkage *linkage = document_load(path, &saved, error);

    if (!linkage)
        return FALSE;
    if (saved && !read_color(saved, &color, error)) {
        g_prefix_error(error, "%s: ", path);
        saved_traces_free(saved);
        linkage_free(linkage);
        return FALSE;
    }

    GError *undriven = NULL;
    close_linkage(app);
    app->linkage = linkage;
    app->kinematics = kinematics_new(linkage, &undriven);
    app->bounds = app->kinematics ? kinematics_reach(app->kinematics) : linkage_bounds(linkage);
    start_trace(app);
    if (saved && app->trace) {
        /* Any other points the file holds are left out. */
        g_array_set_size(saved->points, 1);
        saved_traces_restore(saved, &app->trace, app->kinematics);
        app->color = color;
        for (guint i = 0; i < saved->curves->len; i++)
            drop_curve(app, g_array_index(saved->curves, SavedPoint, i).along);
    }
    saved_traces_free(saved);
    app->caption = make_caption(app, undriven);
    g_clear_error(&undriven);

    if (app->kinematics) {
        measure_panel(app);
        app->motor = motor_new(app->kinematics, app->speed * G_PI / 180);
        motor_set_stop_pause(app->motor, STOP_BEAT);
        app->toolbar = make_toolbar(app);
        gtk_box_pack_start(GTK_BOX(app->content), app->toolbar, FALSE, FALSE, 0);
        gtk_box_reorder_child(GTK_BOX(app->content), app->toolbar, 1); /* under the menu bar */
        gtk_widget_show_all(app->toolbar);
        /* Wrapped from the start if it will be: across the window as it is,
           or as it is about to open. */
        int width = gtk_widget_get_allocated_width(app->content);
        if (width <= 1)
            gtk_window_get_default_size(GTK_WINDOW(app->window), &width, NULL);
        arrange_toolbar(app, width);
    }
    show_title(app, path);
    gtk_widget_grab_focus(app->area);
    gtk_widget_queue_draw(app->area);
    return TRUE;
}

static void on_fixture_picked(GtkMenuItem *item, gpointer user_data);

/* Takes in that the linkage on show is now fixture `shown`, or a file's
   when that is NO_FIXTURE, and marks that one in the Fixtures menu and no
   other. */
static void set_fixture(App *app, guint shown)
{
    app->fixture = shown;
    for (guint i = 0; i < FIXTURE_COUNT; i++) {
        GtkWidget *item = app->fixture_items[i];
        /* Setting an item activates it, which is not a pick. */
        g_signal_handlers_block_by_func(item, on_fixture_picked, app);
        gtk_check_menu_item_set_active(GTK_CHECK_MENU_ITEM(item), i == shown);
        g_signal_handlers_unblock_by_func(item, on_fixture_picked, app);
    }
}

/* Tells the user what went wrong, and takes the error. */
static void show_error(App *app, const char *summary, GError *error)
{
    GtkWidget *dialog = gtk_message_dialog_new(GTK_WINDOW(app->window), GTK_DIALOG_MODAL,
                                               GTK_MESSAGE_ERROR, GTK_BUTTONS_CLOSE, "%s", summary);
    gtk_message_dialog_format_secondary_text(GTK_MESSAGE_DIALOG(dialog), "%s", error->message);
    gtk_dialog_run(GTK_DIALOG(dialog));
    gtk_widget_destroy(dialog);
    g_error_free(error);
}

/* Asks for a file to open or to save to. Returns NULL when the user backs out. */
static char *choose_file(App *app, GtkFileChooserAction action)
{
    gboolean saving = action == GTK_FILE_CHOOSER_ACTION_SAVE;
    GtkWidget *dialog = gtk_file_chooser_dialog_new(
        saving ? "Save linkage" : "Open linkage", GTK_WINDOW(app->window), action, "_Cancel",
        GTK_RESPONSE_CANCEL, saving ? "_Save" : "_Open", GTK_RESPONSE_ACCEPT, NULL);
    GtkFileChooser *chooser = GTK_FILE_CHOOSER(dialog);

    GtkFileFilter *linkages = gtk_file_filter_new(), *all = gtk_file_filter_new();
    gtk_file_filter_set_name(linkages, "Linkage files (*.json)");
    gtk_file_filter_add_pattern(linkages, "*.json");
    gtk_file_filter_set_name(all, "All files");
    gtk_file_filter_add_pattern(all, "*");
    gtk_file_chooser_add_filter(chooser, linkages);
    gtk_file_chooser_add_filter(chooser, all);

    /* Beside the file on show, or failing one, where the viewer was started. */
    char *folder = app->path ? g_path_get_dirname(app->path) : g_get_current_dir();
    if (saving && app->path) {
        gtk_file_chooser_set_filename(chooser, app->path);
    } else {
        gtk_file_chooser_set_current_folder(chooser, folder);
        if (saving)
            gtk_file_chooser_set_current_name(chooser, "linkage.json");
    }
    g_free(folder);
    gtk_file_chooser_set_do_overwrite_confirmation(chooser, TRUE);

    /* The pointer is the dialog's now: a drag in the drawing is over. */
    app->drag = DRAG_NONE;
    char *path = NULL;
    if (gtk_dialog_run(GTK_DIALOG(dialog)) == GTK_RESPONSE_ACCEPT)
        path = gtk_file_chooser_get_filename(chooser);
    gtk_widget_destroy(dialog);
    return path;
}

static void set_path(App *app, char *path)
{
    g_free(app->path);
    app->path = path;
}

static void on_open(GtkMenuItem *item, gpointer user_data)
{
    App *app = user_data;
    GError *error = NULL;
    char *path = choose_file(app, GTK_FILE_CHOOSER_ACTION_OPEN);
    (void)item;

    if (!path)
        return;
    if (open_linkage(app, path, &error)) {
        set_path(app, path);
        set_fixture(app, NO_FIXTURE);
    } else {
        show_error(app, "The file could not be opened", error);
        g_free(path);
    }
}

/* Shows the fixture picked from the Fixtures menu as its file has it, in
   place of the linkage on show, which may be that fixture itself. */
static void on_fixture_picked(GtkMenuItem *item, gpointer user_data)
{
    App *app = user_data;
    GError *error = NULL;
    guint picked = 0;
    while (app->fixture_items[picked] != GTK_WIDGET(item))
        picked++;

    if (open_linkage(app, FIXTURES[picked].path, &error)) {
        /* Not the user's to write over: Save asks for a name. */
        set_path(app, NULL);
        set_fixture(app, picked);
    } else {
        set_fixture(app, app->fixture); /* the item marked or unmarked itself */
        show_error(app, "The fixture could not be opened", error);
    }
}

/* Writes the linkage as it is drawn, and what is traced on it, to a file. */
static gboolean save_linkage(App *app, const char *path, GError **error)
{
    SavedTraces *saved = NULL;
    if (app->trace) {
        char *name = g_ascii_strdown(PALETTE[app->color].name, -1);
        saved = saved_traces_new(&app->trace, (const char *const *)&name, 1,
                                 kinematics_crank_angle(app->kinematics));
        for (guint i = 0; i < app->curves->len; i++)
            saved_traces_add_curve(saved, g_ptr_array_index(app->curves, i));
        g_free(name);
    }
    gboolean done = document_save(path, app->linkage, saved, error);
    saved_traces_free(saved);
    return done;
}

static void on_save_as(GtkMenuItem *item, gpointer user_data)
{
    App *app = user_data;
    GError *error = NULL;
    char *path = choose_file(app, GTK_FILE_CHOOSER_ACTION_SAVE);
    (void)item;

    if (!path)
        return;
    if (save_linkage(app, path, &error)) {
        show_title(app, path);
        set_path(app, path);
        set_fixture(app, NO_FIXTURE); /* the file's from here on */
    } else {
        show_error(app, "The linkage could not be saved", error);
        g_free(path);
    }
}

static void on_save(GtkMenuItem *item, gpointer user_data)
{
    App *app = user_data;
    GError *error = NULL;

    if (!app->path)
        on_save_as(item, user_data);
    else if (!save_linkage(app, app->path, &error))
        show_error(app, "The linkage could not be saved", error);
}

static void on_quit(GtkMenuItem *item, gpointer user_data)
{
    App *app = user_data;
    (void)item;
    gtk_widget_destroy(app->window);
}

static GtkWidget *make_menu_bar(App *app)
{
    static const struct {
        const char *label; /* NULL for a separator */
        GCallback activate;
        guint key;
        GdkModifierType modifiers;
    } items[] = {
        {"_Open\342\200\246", G_CALLBACK(on_open), GDK_KEY_o, GDK_CONTROL_MASK},
        {"_Save", G_CALLBACK(on_save), GDK_KEY_s, GDK_CONTROL_MASK},
        {"Save _As\342\200\246", G_CALLBACK(on_save_as), GDK_KEY_s, GDK_CONTROL_MASK | GDK_SHIFT_MASK},
        {NULL, NULL, 0, 0},
        {"_Quit", G_CALLBACK(on_quit), GDK_KEY_q, GDK_CONTROL_MASK},
    };
    GtkAccelGroup *keys = gtk_accel_group_new();
    GtkWidget *menu = gtk_menu_new();

    gtk_window_add_accel_group(GTK_WINDOW(app->window), keys);
    g_object_unref(keys);
    for (guint i = 0; i < G_N_ELEMENTS(items); i++) {
        GtkWidget *item = items[i].label ? gtk_menu_item_new_with_mnemonic(items[i].label)
                                         : gtk_separator_menu_item_new();
        if (items[i].label) {
            g_signal_connect(item, "activate", items[i].activate, app);
            gtk_widget_add_accelerator(item, "activate", keys, items[i].key, items[i].modifiers,
                                       GTK_ACCEL_VISIBLE);
        }
        gtk_menu_shell_append(GTK_MENU_SHELL(menu), item);
    }

    /* The fixtures, picked with Ctrl and their place in the menu too. */
    GtkWidget *fixtures_menu = gtk_menu_new();
    for (guint i = 0; i < FIXTURE_COUNT; i++) {
        GtkWidget *item = app->fixture_items[i] =
            gtk_check_menu_item_new_with_mnemonic(FIXTURES[i].label);
        gtk_check_menu_item_set_draw_as_radio(GTK_CHECK_MENU_ITEM(item), TRUE);
        g_signal_connect(item, "activate", G_CALLBACK(on_fixture_picked), app);
        if (i < 9)
            gtk_widget_add_accelerator(item, "activate", keys, GDK_KEY_1 + i, GDK_CONTROL_MASK,
                                       GTK_ACCEL_VISIBLE);
        gtk_menu_shell_append(GTK_MENU_SHELL(fixtures_menu), item);
    }

    GtkWidget *bar = gtk_menu_bar_new(), *file = gtk_menu_item_new_with_mnemonic("_File");
    GtkWidget *fixtures = gtk_menu_item_new_with_mnemonic("Fi_xtures");
    gtk_menu_item_set_submenu(GTK_MENU_ITEM(file), menu);
    gtk_menu_item_set_submenu(GTK_MENU_ITEM(fixtures), fixtures_menu);
    gtk_menu_shell_append(GTK_MENU_SHELL(bar), file);
    gtk_menu_shell_append(GTK_MENU_SHELL(bar), fixtures);
    return bar;
}

int main(int argc, char **argv)
{
    gtk_init(&argc, &argv);

    if (argc > 2) {
        g_printerr("usage: %s [linkage.json]\n", argv[0]);
        return 2;
    }

    App app = {.speed = DEFAULT_SPEED};
    app.window = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_default_size(GTK_WINDOW(app.window), 900, 640);
    app.content = gtk_box_new(GTK_ORIENTATION_VERTICAL, 0);
    gtk_container_add(GTK_CONTAINER(app.window), app.content);
    gtk_box_pack_start(GTK_BOX(app.content), make_menu_bar(&app), FALSE, FALSE, 0);

    GtkWidget *area = app.area = gtk_drawing_area_new();
    gtk_widget_set_can_focus(area, TRUE);
    gtk_widget_add_events(area, GDK_BUTTON_PRESS_MASK | GDK_BUTTON_RELEASE_MASK |
                                    GDK_POINTER_MOTION_MASK);
    g_signal_connect(area, "draw", G_CALLBACK(on_draw), &app);
    g_signal_connect(area, "button-press-event", G_CALLBACK(on_button_press), &app);
    g_signal_connect(area, "button-release-event", G_CALLBACK(on_button_release), &app);
    g_signal_connect(area, "motion-notify-event", G_CALLBACK(on_motion), &app);
    gtk_box_pack_start(GTK_BOX(app.content), area, TRUE, TRUE, 0);
    g_signal_connect(app.window, "destroy", G_CALLBACK(gtk_main_quit), NULL);

    GError *error = NULL;
    if (!open_linkage(&app, argc == 2 ? argv[1] : FIXTURES[0].path, &error)) {
        g_printerr("%s\n", error->message);
        g_error_free(error);
        return 1;
    }
    if (argc == 2)
        app.path = g_canonicalize_filename(argv[1], NULL);
    set_fixture(&app, argc == 2 ? NO_FIXTURE : 0);

    gtk_widget_show_all(app.window);
    gtk_main();

    /* The window took its widgets with it, and a run in progress. */
    app.toolbar = NULL;
    app.tick_id = 0;
    close_linkage(&app);
    g_free(app.path);
    return 0;
}
