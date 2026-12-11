#include "packet.h"
#include "app_config.h"
#include <stdio.h>
#include <inttypes.h>

int packet_build_json(char *buf, size_t buflen, const packet_data_t *d)
{
    char seq[24] = "";
#if PKT_INCLUDE_SEQ
    snprintf(seq, sizeof(seq), "\"seq\":%" PRIu32 ",", d->seq);
#endif

    const int n = snprintf(buf, buflen,
        "{\"URI\":\"%s\","
        "\"idMU\":%d,"
        "%s"
        "\"timestamp\":%" PRIu64 ","
        "\"rms_fase_a\":%.2f,"
        "\"rms_fase_b\":%.2f,"
        "\"rms_fase_c\":%.2f,"
        "\"pickup_ativo\":%s}",
        d->anomalia ? PKT_URI_ANOMALIA : PKT_URI_NORMAL,
        d->id_mu,
        seq,
        d->timestamp_us,
        (double)d->irms[0], (double)d->irms[1], (double)d->irms[2],
        d->pickup_ativo ? "true" : "false");

    if (n < 0 || (size_t)n >= buflen) {
        return -1;
    }
    return n;
}
