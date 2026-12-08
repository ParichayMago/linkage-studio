#pragma once

#include <glib.h>

/*
 * A link's length as the text of a field: how one is written for show, how
 * what was typed is read, and how the number in a field is stepped.
 */

/* What the Up and Down keys step a length by, and with Shift held. */
#define LENGTH_STEP 0.1
#define LENGTH_BIG_STEP 1.0

/* A length as a field first shows it: to two decimal places, or to three
   figures when it is below 1, without zeros on the end. */
char *length_format(double length);

/* Reads a length: a number above zero and nothing else. */
gboolean length_parse(const char *text, double *length);

/* Whether a field's text is not a length yet but may be the start of one:
   nothing, or a number so far without a digit above zero, like "0.". */
gboolean length_is_unfinished(const char *text);

/* The text of a field after its length is put up or down by `step`. It
   starts from the length in `text`, or from `drawn` as a field shows it
   when `text` holds none, and keeps the decimal places that has, with as
   many more as the step needs. Returns NULL when the step would leave
   nothing above zero, and is not to be taken. */
char *length_step(const char *text, double drawn, double step);
