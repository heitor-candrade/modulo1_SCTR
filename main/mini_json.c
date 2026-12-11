#include "mini_json.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

/* Retorna ponteiro para o primeiro caractere do VALOR da chave, ou NULL. */
static const char *find_value(const char *js, const char *key)
{
    const size_t klen = strlen(key);
    const char *p = js;
    while ((p = strchr(p, '"')) != NULL) {
        const char *k = p + 1;
        if (strncmp(k, key, klen) == 0 && k[klen] == '"') {
            const char *v = k + klen + 1;
            while (isspace((unsigned char)*v)) v++;
            if (*v == ':') {
                v++;
                while (isspace((unsigned char)*v)) v++;
                return v;
            }
        }
        /* pula a string atual inteira */
        const char *end = strchr(p + 1, '"');
        if (!end) return NULL;
        p = end + 1;
    }
    return NULL;
}

bool json_get_number(const char *js, const char *key, float *out)
{
    const char *v = find_value(js, key);
    if (!v) return false;
    char *end = NULL;
    const float f = strtof(v, &end);
    if (end == v) return false;
    *out = f;
    return true;
}

bool json_get_string(const char *js, const char *key, char *out, size_t outlen)
{
    const char *v = find_value(js, key);
    if (!v || *v != '"' || outlen == 0) return false;
    v++;
    const char *end = strchr(v, '"');
    if (!end) return false;
    size_t n = (size_t)(end - v);
    if (n >= outlen) n = outlen - 1;
    memcpy(out, v, n);
    out[n] = '\0';
    return true;
}

bool json_get_bool(const char *js, const char *key, bool *out)
{
    const char *v = find_value(js, key);
    if (!v) return false;
    if (strncmp(v, "true", 4) == 0)  { *out = true;  return true; }
    if (strncmp(v, "false", 5) == 0) { *out = false; return true; }
    if (*v == '1') { *out = true;  return true; }
    if (*v == '0') { *out = false; return true; }
    return false;
}
