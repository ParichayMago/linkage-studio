#include "length_text.h"

#include <math.h>
#include <string.h>

/* A length to so many decimal places, without zeros on the end. */
static char *format_decimals(double length, int decimals)
{
    char *text = g_strdup_printf("%.*f", decimals, length);
    size_t end = strlen(text);
    while (decimals > 0 && end > 1 && text[end - 1] == '0')
        end--;
    if (end > 1 && !g_ascii_isdigit(text[end - 1]))
        end--; /* the decimal point, with nothing left after it */
    text[end] = 0;
    return text;
}

char *length_format(double length)
{
    int decimals = 2;
    if (length > 0 && length < 1)
        decimals = MIN(2 + (int)ceil(-log10(length)), 12);
    return format_decimals(length, decimals);
}

static gboolean is_blank(const char *text)
{
    while (g_ascii_isspace(*text))
        text++;
    return !*text;
}

gboolean length_is_unfinished(const char *text)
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

gboolean length_parse(const char *text, double *length)
{
    char *end;
    double value = g_strtod(text, &end);
    if (end == text || !is_blank(end) || !isfinite(value) || value <= 0)
        return FALSE;
    *length = value;
    return TRUE;
}

/* How many decimal places it takes to write a number out in full, up to 12. */
static int decimals_of(double value)
{
    int decimals = 0;
    for (gboolean exact = FALSE; decimals < 12 && !exact; decimals += !exact) {
        char *text = g_strdup_printf("%.*f", decimals, value);
        exact = g_strtod(text, NULL) == value;
        g_free(text);
    }
    return decimals;
}

char *length_step(const char *text, double drawn, double step)
{
    double length;
    if (!length_parse(text, &length)) {
        /* From the length as the field would show it, so that the step
           lands on a number as short as that. */
        char *shown = length_format(drawn);
        if (!length_parse(shown, &length))
            length = drawn; /* too short to show as anything but 0 */
        g_free(shown);
    }

    int decimals = MAX(decimals_of(length), decimals_of(fabs(step)));
    char *stepped = format_decimals(length + step, decimals);
    if (!length_parse(stepped, &length))
        g_clear_pointer(&stepped, g_free);
    return stepped;
}
