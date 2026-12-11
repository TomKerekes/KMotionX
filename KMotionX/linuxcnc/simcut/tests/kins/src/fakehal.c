/* fakehal.c - a HAL that lives in this process only.
 *
 * Reader B's harness: the kinematics modules of /home/tk/linuxcnc-master are
 * compiled unchanged and linked against this file INSTEAD of liblinuxcnchal,
 * so nothing here can reach a running LinuxCNC.  A "pin" is 8 bytes of heap;
 * hal.h's own inline hal_get_real()/hal_set_real() read and write it through
 * the handle, exactly as they do with the real shared memory.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <rtapi.h>
#include <hal.h>

#define MAXPINS 256
typedef union { volatile rtapi_bool b; volatile rtapi_sint s; volatile rtapi_uint u; volatile rtapi_real r; } cell_t;
static struct pin { char name[HAL_NAME_LEN + 1]; int type; int dir; cell_t *cell; } pins[MAXPINS];
static int npins;
static int quiet = 1;
static char lastmsg[4096];

void fake_quiet(int q) { quiet = q; }
const char *fake_lastmsg(void) { return lastmsg; }

int hal_init(const char *name) { (void)name; return 42; }
int hal_ready(int comp_id) { (void)comp_id; return 0; }
int hal_exit(int comp_id) { (void)comp_id; return 0; }
void *hal_malloc(long int size) { return calloc(1, size); }

static int new_pin(int type, int dir, void **ref, const char *fmt, va_list ap)
{
    struct pin *p;
    if (npins >= MAXPINS) return -1;
    p = &pins[npins++];
    vsnprintf(p->name, sizeof(p->name), fmt, ap);
    p->type = type;
    p->dir  = dir;
    p->cell = calloc(1, sizeof(cell_t));
    *ref = p->cell;
    return 0;
}

int hal_pin_new_bool(int compid, hal_pdir_t dir, hal_bool_t *ref, rtapi_bool def, const char *fmt, ...)
{ va_list ap; int r; (void)compid; va_start(ap, fmt); r = new_pin(HAL_BOOL, dir, (void **)ref, fmt, ap); va_end(ap);
  if (!r) hal_set_bool(*ref, def); return r; }
int hal_pin_new_sint(int compid, hal_pdir_t dir, hal_sint_t *ref, rtapi_sint def, const char *fmt, ...)
{ va_list ap; int r; (void)compid; va_start(ap, fmt); r = new_pin(HAL_SINT, dir, (void **)ref, fmt, ap); va_end(ap);
  if (!r) hal_set_sint(*ref, def); return r; }
int hal_pin_new_uint(int compid, hal_pdir_t dir, hal_uint_t *ref, rtapi_uint def, const char *fmt, ...)
{ va_list ap; int r; (void)compid; va_start(ap, fmt); r = new_pin(HAL_UINT, dir, (void **)ref, fmt, ap); va_end(ap);
  if (!r) hal_set_uint(*ref, def); return r; }
int hal_pin_new_real(int compid, hal_pdir_t dir, hal_real_t *ref, rtapi_real def, const char *fmt, ...)
{ va_list ap; int r; (void)compid; va_start(ap, fmt); r = new_pin(HAL_REAL, dir, (void **)ref, fmt, ap); va_end(ap);
  if (!r) hal_set_real(*ref, def); return r; }

/* halcompile components with a "function" export it; nothing here runs threads */
int hal_export_funct(const char *name, void (*funct)(void *, long), void *arg, int reentrant, int comp_id)
{ (void)name; (void)funct; (void)arg; (void)reentrant; (void)comp_id; return 0; }
int hal_export_functf(void (*funct)(void *, long), void *arg, int reentrant, int comp_id, const char *fmt, ...)
{ (void)funct; (void)arg; (void)reentrant; (void)comp_id; (void)fmt; return 0; }

void rtapi_print(const char *fmt, ...)
{ va_list ap; va_start(ap, fmt); vsnprintf(lastmsg, sizeof(lastmsg), fmt, ap); va_end(ap);
  if (!quiet) fputs(lastmsg, stderr); }
void rtapi_print_msg(msg_level_t level, const char *fmt, ...)
{ va_list ap; va_start(ap, fmt); vsnprintf(lastmsg, sizeof(lastmsg), fmt, ap); va_end(ap);
  if (!quiet || level <= RTAPI_MSG_ERR) fprintf(stderr, "[rtapi msg %d] %s", (int)level, lastmsg); }
int rtapi_snprintf(char *buf, unsigned long int size, const char *fmt, ...)
{ va_list ap; int r; va_start(ap, fmt); r = vsnprintf(buf, size, fmt, ap); va_end(ap); return r; }
int rtapi_vsnprintf(char *buf, unsigned long size, const char *fmt, va_list ap)
{ return vsnprintf(buf, size, fmt, ap); }

/* ---- what the test driver uses ---- */
static struct pin *find(const char *name)
{ int i; for (i = 0; i < npins; i++) if (!strcmp(pins[i].name, name)) return &pins[i]; return NULL; }

int fake_npins(void) { return npins; }
const char *fake_pin_name(int i) { return (i >= 0 && i < npins) ? pins[i].name : ""; }
int fake_pin_type(int i) { return (i >= 0 && i < npins) ? pins[i].type : -1; }
int fake_pin_dir(int i) { return (i >= 0 && i < npins) ? pins[i].dir : -1; }

int fake_setp(const char *name, double v)
{
    struct pin *p = find(name);
    if (!p) return -1;
    switch (p->type) {
    case HAL_BOOL: hal_set_bool((hal_bool_t)p->cell, v != 0.0); break;
    case HAL_SINT: hal_set_sint((hal_sint_t)p->cell, (rtapi_sint)v); break;
    case HAL_UINT: hal_set_uint((hal_uint_t)p->cell, (rtapi_uint)v); break;
    default:       hal_set_real((hal_real_t)p->cell, v); break;
    }
    return 0;
}

double fake_getp(const char *name)
{
    struct pin *p = find(name);
    if (!p) return -9.99e99;
    switch (p->type) {
    case HAL_BOOL: return hal_get_bool((hal_bool_t)p->cell) ? 1.0 : 0.0;
    case HAL_SINT: return (double)hal_get_sint((hal_sint_t)p->cell);
    case HAL_UINT: return (double)hal_get_uint((hal_uint_t)p->cell);
    default:       return hal_get_real((hal_real_t)p->cell);
    }
}
