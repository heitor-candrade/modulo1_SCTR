#include "rms_window.h"
#include <string.h>

_Static_assert((RMS_WINDOW_MAX & (RMS_WINDOW_MAX - 1)) == 0, "RMS_WINDOW_MAX deve ser potencia de 2");

void rms_window_reset(rms_window_t *w)
{
    memset(w, 0, sizeof(*w));
}
