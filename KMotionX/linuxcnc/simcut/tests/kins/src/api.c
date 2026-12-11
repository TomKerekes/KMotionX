/* api.c - what the Python driver calls.  One copy is linked into the shared
 * object of every module under test, next to that module's unchanged sources.
 * Everything goes through the module's classic entry points
 * (kinematicsForward() and friends), i.e. the same code path motion uses:
 * pins -> parameter block -> ops table.
 */
#include <string.h>
#include <rtapi.h>
#include <hal.h>
#include <kinematics.h>

/* module parameters, as rtapi_app sets them: through the address every
   RTAPI_MP_STRING leaves in rtapi_info_address_<name> (rtapi.h MODULE_PARM) */
extern void *rtapi_info_address_coordinates __attribute__((weak));
extern void *rtapi_info_address_sparm       __attribute__((weak));
extern void *rtapi_info_address_kinstype    __attribute__((weak));
extern int rtapi_app_main(void);
extern int kinematicsSetTool(const EmcPose *tool) __attribute__((weak));
extern int kinematicsToolFrame(const double *, PmRotationMatrix *, const KINEMATICS_FORWARD_FLAGS *) __attribute__((weak));
extern int kinematicsWorkFrame(const double *, PmRotationMatrix *, const KINEMATICS_FORWARD_FLAGS *) __attribute__((weak));
extern int kinematicsMachineFrame(const double *, EmcPose *) __attribute__((weak));

static char s_coordinates[64], s_sparm[64], s_kinstype[64];

int h_has_param(int which)
{
    if (which == 0) return &rtapi_info_address_coordinates != NULL;
    if (which == 1) return &rtapi_info_address_sparm != NULL;
    return &rtapi_info_address_kinstype != NULL;
}

/* "" means: leave the module parameter as the module initialised it */
int h_load(const char *coordinates, const char *sparm, const char *kinstype)
{
    if (coordinates && coordinates[0]) {
        if (!&rtapi_info_address_coordinates) return -100;
        strncpy(s_coordinates, coordinates, sizeof(s_coordinates) - 1);
        *(char **)rtapi_info_address_coordinates = s_coordinates;
    }
    if (sparm && sparm[0]) {
        if (!&rtapi_info_address_sparm) return -101;
        strncpy(s_sparm, sparm, sizeof(s_sparm) - 1);
        *(char **)rtapi_info_address_sparm = s_sparm;
    }
    if (kinstype && kinstype[0]) {
        if (!&rtapi_info_address_kinstype) return -102;
        strncpy(s_kinstype, kinstype, sizeof(s_kinstype) - 1);
        *(char **)rtapi_info_address_kinstype = s_kinstype;
    }
    return rtapi_app_main();
}

int h_kinematics_type(void) { return (int)kinematicsType(); }
int h_switchable(void) { return kinematicsSwitchable(); }
int h_switch(int t) { return kinematicsSwitch(t); }
int h_typeflags(int k) { return kinematicsTypeFlags(k); }

int h_settool(double x, double y, double z)
{
    EmcPose t;
    if (!kinematicsSetTool) return -100;
    memset(&t, 0, sizeof(t));
    t.tran.x = x; t.tran.y = y; t.tran.z = z;
    return kinematicsSetTool(&t);
}

static void to9(const EmcPose *p, double *o)
{ o[0]=p->tran.x; o[1]=p->tran.y; o[2]=p->tran.z; o[3]=p->a; o[4]=p->b; o[5]=p->c; o[6]=p->u; o[7]=p->v; o[8]=p->w; }
static void from9(const double *o, EmcPose *p)
{ p->tran.x=o[0]; p->tran.y=o[1]; p->tran.z=o[2]; p->a=o[3]; p->b=o[4]; p->c=o[5]; p->u=o[6]; p->v=o[7]; p->w=o[8]; }

/* joints: EMCMOT_MAX_JOINTS doubles; pose: x y z a b c u v w */
int h_forward(const double *joints, double *pose9)
{
    EmcPose p; KINEMATICS_FORWARD_FLAGS ff = 0; KINEMATICS_INVERSE_FLAGS fi = 0; int r;
    from9(pose9, &p);
    r = kinematicsForward(joints, &p, &ff, &fi);
    to9(&p, pose9);
    return r;
}

int h_inverse(const double *pose9, double *joints)
{
    EmcPose p; KINEMATICS_FORWARD_FLAGS ff = 0; KINEMATICS_INVERSE_FLAGS fi = 0;
    from9(pose9, &p);
    return kinematicsInverse(&p, joints, &fi, &ff);
}

/* m[3*r+c]: component r of frame axis c in machine coordinates, i.e. the
   matrix whose COLUMNS are the frame's axes (posemath: rot->x is column 0) */
static void tom(const PmRotationMatrix *R, double *m)
{
    m[0]=R->x.x; m[1]=R->y.x; m[2]=R->z.x;
    m[3]=R->x.y; m[4]=R->y.y; m[5]=R->z.y;
    m[6]=R->x.z; m[7]=R->y.z; m[8]=R->z.z;
}

int h_workframe(const double *joints, double *m)
{
    PmRotationMatrix R; KINEMATICS_FORWARD_FLAGS ff = 0; int r;
    if (!kinematicsWorkFrame) return -100;
    r = kinematicsWorkFrame(joints, &R, &ff);
    if (!r) tom(&R, m);
    return r;
}

int h_toolframe(const double *joints, double *m)
{
    PmRotationMatrix R; KINEMATICS_FORWARD_FLAGS ff = 0; int r;
    if (!kinematicsToolFrame) return -100;
    r = kinematicsToolFrame(joints, &R, &ff);
    if (!r) tom(&R, m);
    return r;
}

int h_machineframe(const double *joints, double *pose9)
{
    EmcPose p; int r;
    if (!kinematicsMachineFrame) return -100;
    from9(pose9, &p);
    r = kinematicsMachineFrame(joints, &p);
    to9(&p, pose9);
    return r;
}
