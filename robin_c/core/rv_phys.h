/*
 * rv_phys.h - a rigid-body world that behaves like Bullet 2.75, the physics engine inside
 * MikuMikuDance (headless: no window, no GL). Double precision throughout.
 *
 * What it simulates: spheres, boxes and capsules (PMX shape numbering), each either dynamic
 * (mass > 0), kinematic (placed by the caller before every step) or static (mass 0); spring 6DOF
 * joints (btGeneric6DofSpringConstraint as Bullet 2.75 builds it); contacts between every pair of
 * shape types, filtered by collision group and mask; and the fixed-step sequence of
 * btDiscreteDynamicsWorld::stepSimulation with one substep per call:
 *
 *   rv_phys_step(world, dt):
 *     1. kinematic velocities from the previous and the new placement (saveKinematicState(dt))
 *     2. gravity force on every dynamic body (applyGravity)
 *     3. v += F/m dt, w += I^-1 T dt, |w| dt clamped to pi/2 (integrateVelocities), then damping:
 *        v *= (1 - linear_damping)^dt, w *= (1 - angular_damping)^dt, dampings clamped to [0, 1],
 *        then Bullet's "additional damping" if enabled (applyDamping)
 *     4. collision detection at the current placements: broadphase on AABBs grown by 0.02, group
 *        and mask filter, narrowphase per shape pair, persistent manifolds of up to 4 points
 *     5. sequential impulses: joint rows, then contact rows, then friction rows, 10 iterations,
 *        contacts warm-started with 0.85 of last step's impulse (btSequentialImpulseConstraintSolver)
 *     6. new placements from v and w (exponential map, angle per step clamped to pi/4), world
 *        inverse inertia updated (integrateTransforms)
 *
 * Coordinates are whatever the caller uses; Robin uses MMD's own numbers unchanged (rv_xform.h).
 * The algorithms are Bullet 2.75's, written anew in C from its public source (zlib licence);
 * box-box contact generation follows ODE's dBoxBox as Bullet 2.75 carries it. README.md lists
 * what was ported closely. Each place that departs from Bullet says so where it is done.
 */
#ifndef RV_PHYS_H
#define RV_PHYS_H

#include "pmx.h"
#include "rv_xform.h"

#ifdef __cplusplus
extern "C" {
#endif

enum RvPhysShape {
    RV_PHYS_SPHERE = 0,  /* size[0] = radius */
    RV_PHYS_BOX = 1,     /* size = half extents */
    RV_PHYS_CAPSULE = 2  /* size[0] = radius, size[1] = length of the cylinder part, along local Y */
};

typedef struct RvPhysParams {
    double gravity[3];      /* (0, -98, 0): MMD's 9.8 times its 10 units per metre */
    int iterations;         /* solver iterations per step: 10 */
    double erp;             /* contacts' position correction and the motor factor: 0.2 */
    double limit_erp;       /* joint limits (angular m_ERP and linear m_restitution): 0.5 */
    double warmstart;       /* contact warm-start factor: 0.85 */
    int collisions;         /* 0: no collision detection at all (stage (a) tests) */
    int additional_damping; /* Bullet's additional damping, as MMD tools enable it: 1 */
    int ground;             /* 1: a static plane y = 0 that every body collides with: 0 */
} RvPhysParams;

typedef struct RvPhysBodyDesc {
    int shape;              /* enum RvPhysShape */
    double size[3];
    double mass;            /* 0: static (or kinematic, if kinematic is set) */
    int kinematic;          /* 1: the caller places it before every step */
    double linear_damping, angular_damping; /* clamped to [0, 1] as btRigidBody::setDamping does */
    double restitution, friction;
    unsigned group;         /* this body's collision group bits (1 << n) */
    unsigned mask;          /* groups it collides with (a pair collides if each passes the other's mask) */
    RvXform xf;             /* initial placement */
} RvPhysBodyDesc;

typedef struct RvPhysBody {
    int shape;
    double size[3];
    int kinematic;
    double inv_mass;        /* 0 for kinematic and static bodies */
    double inv_inertia[3];  /* local, diagonal */
    double inv_inertia_world[9];
    double lin_damping, ang_damping, restitution, friction;
    unsigned group, mask;
    RvXform xf;             /* current placement */
    RvXform prev;           /* kinematic: the placement at the last step (interpolation transform) */
    double v[3], w[3];      /* linear and angular velocity */
    double force[3];        /* accumulated this step (gravity) */
    double aabb_min[3], aabb_max[3];
    double breaking;        /* contact breaking threshold of the shape */
} RvPhysBody;

typedef struct RvPhysJointDesc {
    int body_a, body_b;
    RvXform frame_a, frame_b; /* the joint frame in each body's local coordinates */
    double lin_lo[3], lin_hi[3]; /* lo > hi: free; lo == hi: locked */
    double ang_lo[3], ang_hi[3];
    double stiffness[6];    /* translation x y z, rotation x y z; 0 = no spring on that axis */
} RvPhysJointDesc;

typedef struct RvPhysJoint {
    RvPhysJointDesc d;
    int spring[6];          /* spring (and so motor) enabled per axis */
    /* state of the last step (for tests and statistics) */
    double lin_diff[3];     /* frame B's origin in frame A's axes */
    double ang_diff[3];     /* Bullet's Euler angles of the relative rotation */
    int rows;               /* solver rows it produced */
} RvPhysJoint;

typedef struct RvPhysContact {  /* btManifoldPoint */
    double local_a[3], local_b[3];
    double world_a[3], world_b[3];
    double normal[3];       /* on B, pointing towards A */
    double distance;        /* < 0: penetration */
    double friction, restitution;
    double impulse;         /* normal impulse of the last solve (warm start) */
    double friction_impulse;
    int lifetime;
} RvPhysContact;

#define RV_PHYS_MANIFOLD_POINTS 4
#define RV_PHYS_GROUND (-1) /* body index of the ground plane in a manifold */

typedef struct RvPhysManifold {
    int a, b;               /* bodies, a < b; b == RV_PHYS_GROUND for the ground plane */
    double threshold;       /* contact breaking threshold: the smaller of the two shapes' */
    int count;
    RvPhysContact pts[RV_PHYS_MANIFOLD_POINTS];
} RvPhysManifold;

typedef struct RvPhysStats {
    long long steps;
    double collide_s;       /* wall-clock seconds in collision detection, all steps */
    double solve_s;         /* in integration, solver setup, iterations and writeback */
    int pairs;              /* last step: broadphase pairs that passed the filter */
    int manifolds;          /* last step: manifolds with at least one point */
    int contacts;           /* last step: contact points */
    int rows;               /* last step: joint rows */
} RvPhysStats;

struct RvPhysScratch;

typedef struct RvPhysWorld {
    RvPhysParams params;
    int body_count, body_cap;
    RvPhysBody *bodies;
    int joint_count, joint_cap;
    RvPhysJoint *joints;
    int manifold_count, manifold_cap;
    RvPhysManifold *manifolds;  /* sorted by (a, b) */
    struct RvPhysScratch *scratch;
    RvPhysStats stats;
} RvPhysWorld;

void rv_phys_params_default(RvPhysParams *p);
int rv_phys_init(RvPhysWorld *w, const RvPhysParams *p, PmxError *err);
void rv_phys_free(RvPhysWorld *w);

/* Returns the new body's index, or -1 with *err. */
int rv_phys_add_body(RvPhysWorld *w, const RvPhysBodyDesc *d, PmxError *err);
/* Returns the new joint's index, or -1 with *err. */
int rv_phys_add_joint(RvPhysWorld *w, const RvPhysJointDesc *d, PmxError *err);

/* A kinematic body's placement for the next step (its velocity is derived from the move). */
void rv_phys_set_kinematic(RvPhysWorld *w, int body, const RvXform *xf);
/* Put a body at xf with zero velocity (kinematic: also its previous placement). */
void rv_phys_place(RvPhysWorld *w, int body, const RvXform *xf);
/* Forget every contact (warm-start impulses included). */
void rv_phys_clear_contacts(RvPhysWorld *w);

void rv_phys_step(RvPhysWorld *w, double dt);

/* ---- helpers, also used by the tests */

/* MMD's rotation from PMX Euler angles (radians): R = Ry(y) Rx(x) Rz(z) on column vectors, the
   same as Direct3D's RotationYawPitchRoll(y, x, z), which is what MMD and babylon-mmd use. */
void rv_phys_euler_mmd(double r[9], const double e[3]);
/* Bullet's matrixToEulerXYZ on a row-major rotation (btGeneric6DofConstraint). */
void rv_phys_matrix_to_euler_xyz(const double r[9], double xyz[3]);
/* The shape's local inertia (Bullet's calculateLocalInertia) for a mass. */
void rv_phys_shape_inertia(int shape, const double size[3], double mass, double inertia[3]);
/* The contact breaking threshold Bullet derives from the shape (getContactBreakingThreshold). */
double rv_phys_shape_breaking(int shape, const double size[3]);

/* Narrowphase on two bodies as they stand, without touching any manifold: up to max contacts,
   each with the normal on b pointing towards a, the point on b, and the signed distance
   (< 0 penetrating). Contacts farther apart than the pair's breaking threshold are not
   reported. Returns the number written. */
typedef struct RvPhysContactOut {
    double normal[3];
    double point_b[3];
    double distance;
} RvPhysContactOut;
int rv_phys_collide(const RvPhysWorld *w, int a, int b, RvPhysContactOut *out, int max);

/* The joint's frames as the bodies stand now: frame B's origin in frame A's axes, Bullet's Euler
   angles of the relative rotation, and how far each lies outside its limits (0 inside or free):
   the length of the linear excess and the largest angular excess. */
void rv_phys_joint_measure(const RvPhysWorld *w, int joint, double lin[3], double ang[3], double *lin_excess,
                           double *ang_excess);

#ifdef __cplusplus
}
#endif

#endif /* RV_PHYS_H */
