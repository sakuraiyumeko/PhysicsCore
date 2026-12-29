#include "pcore_single.h"
#include <float.h>
#include <math.h>
#include "pcore_math.h"
void pcore_body_init_policy(PCoreBody *b)
{
    if (!b)
        return;
    b->allow_sleep = true;
    b->pad_policy = 0;
    b->gravity_scale = 1.0;
    b->linear_damping = -1.0;
    b->angular_damping = -1.0;
}
void pcore_single_apply_impulse(PCoreBody *b, Vec3 impulse, Vec3 r)
{
    if (!b || b->mass <= 0.0)
        return;
    if (v3_dot(impulse, impulse) > 1e-8)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->mom = v3_add(b->mom, impulse);
    b->ang_mom = v3_add(b->ang_mom, v3_cross(r, impulse));
}
void pcore_single_apply_force(PCoreBody *b, Vec3 force, Vec3 r)
{
    if (!b || b->mass <= 0.0)
        return;
    if (v3_dot(force, force) > 1e-8)
    {
        b->sleeping = false;
        b->sleep_timer = 0.0;
    }
    b->force = v3_add(b->force, force);
    b->torque = v3_add(b->torque, v3_cross(r, force));
}
/* Map an arbitrary angular momentum into world-space angular velocity through the step-start body-frame inverse inertia */
static inline Vec3 ang_vel_from_L(const PCoreBody *b, const Vec3 axes[AX_DIM], Vec3 L)
{
    double lx = v3_dot(L, axes[AX_X]) * b->inv_inertia_b.x;
    double ly = v3_dot(L, axes[AX_Y]) * b->inv_inertia_b.y;
    double lz = v3_dot(L, axes[AX_Z]) * b->inv_inertia_b.z;
    return v3_add(v3_add(v3_scale(axes[AX_X], lx), v3_scale(axes[AX_Y], ly)), v3_scale(axes[AX_Z], lz));
}

/* f(y) = y - 1 + e^(-y). It is the part of "dt - tau*(1-e)" with the tau factor pulled off.
   Computing dt - k_impulse directly subtracts two dt-magnitude numbers when dt/tau is small,
   leaving only two or three significant digits; small y takes the Taylor expansion
   (y²/2 - y³/6 + y⁴/24 - y⁵/120) and keeps full precision. */
/* ---------- collinear closed form for quadratic drag ----------
   Model (same origin as the engine's instantaneous k_eff form): dp/dt = F - (k2/m²) p |p|,
   k2 = ρ·S_proj·cd2. That equation is analytically integrable only while "F is collinear with p"
   (or p≡0); once the 3D case is non-collinear it falls back to the instantaneous-k_eff exponential
   solution (see the call site).

   All three branches are written to avoid catastrophic cancellation and overflow:
   - pure deceleration (F=0): p1 = p0/(1+αΔt), Δx = (m/k2)ln(1+αΔt)·p̂0,
     using log1p rather than log(1+x) so precision survives even for tiny Δt;
   - tailwind acceleration: p = p_t·tanh(...), Δx needs ln(cosh τ). **Do not compute cosh(τ)
     directly** -- it is Inf for any largish τ; use the equivalent |τ| + log1p(exp(-2|τ|)) - ln2,
     which cannot overflow for any τ;
   - headwind deceleration: p = p_t·tan(θ0 - β p_t t), Δx uses ln(cosθ).
     If Δt crosses the velocity zero crossing t_apex, advance exactly to p=0 first, then spend the
     remaining time on the tailwind branch --
     past the zero crossing the drag direction flips, so a single-segment arctan formula would return
     a completely wrong final state. */
static double ln_cosh(double x)
{
    double a = fabs(x);
    /* M_LN2 is not in math.h under -std=c11 (it is a POSIX extension), so spell the constant out */
    return a + log1p(exp(-2.0 * a)) - 0.6931471805599453;
}

typedef struct
{
    Vec3 mom; /* end-of-step momentum */
    Vec3 dpos;
} SingleQuadResult;

/* Returning false means "the collinear closed form does not apply to this step" (non-collinear /
   mixed drag); the caller falls back to the exponential solution. */
static bool quad_drag_collinear_step(const PCoreBody *b, Vec3 f_total, double dt, double rho_s_cd2,
                                     SingleQuadResult *out)
{
    const double m = b->mass;
    const double k2 = rho_s_cd2;
    if (!(k2 > 0.0) || !(dt > 0.0) || !(m > 0.0))
        return false;
    const double beta = k2 / (m * m); /* β = k2/m², unit 1/(kg·m) */
    const Vec3 p0v = b->mom;
    const double p0 = v3_len(p0v);
    const double f_mag = v3_len(f_total);

    /* Reference direction: use the momentum direction if there is momentum, else the force
       direction; neither means no motion, so nothing to solve */
    Vec3 dir;
    if (p0 > PCORE_MIN_DRAG_COEFF)
        dir = v3_scale(p0v, 1.0 / p0);
    else if (f_mag > PCORE_EPSILON)
        dir = v3_scale(f_total, 1.0 / f_mag);
    else
    {
        out->mom = p0v;
        out->dpos = v3_scale(p0v, dt / m);
        return true;
    }
    /* Collinearity test: the external force must be parallel to the reference direction (automatic when p0≈0) */
    double f_along = v3_dot(f_total, dir);
    if (p0 > PCORE_MIN_DRAG_EPS)
    {
        Vec3 f_perp = v3_sub(f_total, v3_scale(dir, f_along));
        if (v3_len(f_perp) > PCORE_MIN_DRAG_EPS * (1.0 + f_mag))
            return false; /* non-collinear: fall back to the exponential solution */
    }

    if (p0 <= PCORE_MIN_DRAG_EPS && f_mag <= PCORE_EPSILON)
    {
        out->mom = (Vec3){0, 0, 0};
        out->dpos = (Vec3){0, 0, 0};
        return true;
    }

    if (f_mag <= PCORE_EPSILON)
    {
        /* ---- pure deceleration (no external force): p0/(1+αΔt) ---- */
        double alpha = beta * p0;
        double denom = 1.0 + alpha * dt;
        double p1 = p0 / denom;
        double dx = (m / k2) * log1p(alpha * dt);
        out->mom = v3_scale(dir, p1);
        out->dpos = v3_scale(dir, dx);
        return true;
    }

    /* With an external force: terminal momentum p_t = m·sqrt(|F|/k2); the sign of f_along picks tailwind or headwind */
    double p_term = m * sqrt(f_mag / k2);
    double rate = beta * p_term; /* 1/s */
    if (!(p_term > 0.0) || !(rate > 0.0))
        return false;
    double u0 = p0 / p_term;

    if (f_along >= 0.0)
    {
        /* ---- tailwind: p = p_t·tanh(atanh(u0) + rate·t) ---- */
        if (u0 >= 1.0)
            u0 = 1.0 - 1e-12; /* already above terminal velocity: clamp, keeps atanh from diverging */
        double a0 = atanh(u0);
        double a1 = a0 + rate * dt;
        double p1 = p_term * tanh(a1);
        double dx = (m / k2) * (ln_cosh(a1) - ln_cosh(a0));
        out->mom = v3_scale(dir, p1);
        out->dpos = v3_scale(dir, dx);
        return true;
    }

    /* ---- headwind: first check whether this step crosses the velocity zero crossing ---- */
    double theta0 = atan(u0);          /* atan(p0/p_t) */
    /* rate can be subnormal for a tiny force (beta * p_term underflows), and theta0 / rate then
       overflows to Inf. The branch below would take "dt <= Inf" and produce NaN out of acosh.
       Below DBL_EPSILON the drag is not resolvable in double anyway: fall back to the
       constant-acceleration solution, which is the rate -> 0 limit of this closed form. */
    if (!isfinite(rate) || rate <= DBL_EPSILON)
        return false;
    double t_apex = theta0 / rate;     /* time at which p=0 is reached */
    if (!isfinite(t_apex))
        return false;
    if (dt <= t_apex)
    {
        double theta1 = theta0 - rate * dt;
        double p1 = p_term * tan(theta1);
        /* ∫ tan(θ0 - Bs) ds = (1/B)[ln cos θ1 - ln cos θ0], then multiplied by p_t/m = m/k2.
           Mind the order: θ1 < θ0 and cos θ1 > cos θ0, so the displacement is positive (still moving along +dir). */
        double dx = (m / k2) * (log(cos(theta1)) - log(cos(theta0)));
        out->mom = v3_scale(dir, p1);
        out->dpos = v3_scale(dir, dx);
        return true;
    }
    /* Crossing the zero: segment one runs to p=0, segment two accelerates the other way along the external force */
    double dx1 = (m / k2) * (-log(cos(theta0))); /* ln cos θ1 = ln cos 0 = 0 */
    double rest = dt - t_apex;
    double a1 = rate * rest; /* segment two starts at p=0 -> atanh(0)=0 */
    double p2 = p_term * tanh(a1);
    double dx2 = (m / k2) * ln_cosh(a1); /* ln cosh(0)=0 */
    /* Segment one moves along +dir (decelerating), segment two along -dir (accelerating in reverse) */
    out->mom = v3_scale(dir, -p2);
    out->dpos = v3_add(v3_scale(dir, dx1), v3_scale(dir, -dx2));
    return true;
}

void pcore_single_step(PCoreBody *b, const PCoreMaterial *mat, double dt, double g, double density, double s_proj,
                       bool advance_position)
{
    if (!b->active || b->mass <= 0.0 || b->sleeping)
        return;
    Vec3 axes[AX_DIM];
    pcore_single_quat_axes(b->rot, axes);
    // 0. Neither force nor torque is pre-applied as a first-order Euler kick at the top of the step
    //    any more: the force rides the closed form below, the torque the step-4 closed form
    // 1. Constant force vector: persistent external force + uniform gravity
    Vec3 f_total = b->force;
    f_total.y -= b->mass * g;
    // 2. Instantaneous effective air drag k_eff (upwind area computed by the caller from the shape policy)
    //    A per-body override (Batch TA) replaces the whole material model: k_eff is then the drag
    //    itself [N*s/m], so tau = m / k_eff and the terminal speed is F / k_eff.
    const bool linear_override = (b->linear_damping >= 0.0);
    double k_eff;
    if (linear_override)
    {
        k_eff = b->linear_damping;
    }
    else
    {
        double p_mag = v3_len(b->mom);
        k_eff = density * s_proj * (mat->drag_cd1 + mat->drag_cd2 * (p_mag / b->mass));
    }
    /* When drag is small enough to ignore, take the exact constant-acceleration limit; don't let
       the 1e-8 clamp floor turn into a fake drag that keeps quietly slowing the body down */
    bool no_drag = (k_eff < 1e-8);
    if (no_drag)
        k_eff = 1e-8;
    /* 3a. Try the **collinear closed form for quadratic drag** first (exact when cd1 is negligible
       and F is collinear with p).
       This branch is enabled only when k2>0, so vacuum scenes (medium_density=0) stay bit-identical;
       non-collinear or mixed drag returns false inside the function and drops back to the
       exponential solution below automatically. */
    if (!linear_override && density > 0.0 && s_proj > 0.0 && mat->drag_cd2 > 0.0)
    {
        double k1 = density * s_proj * mat->drag_cd1;
        double k2 = density * s_proj * mat->drag_cd2;
        /* "cd1 is negligible" must be judged on the **velocity scale**, never on the current k_eff:
           when the speed is 0 k_eff is always 0 (no_drag), which would misjudge "starting from rest
           with a tailwind" as drag-free.
           The velocity scale is max(current speed, terminal speed, 1 m/s), so it does not degrade
           when starting from rest. */
        double v_now = v3_len(b->mom) / b->mass;
        double f_mag0 = v3_len(f_total);
        double v_term0 = (f_mag0 > PCORE_EPSILON) ? sqrt(f_mag0 / k2) : 0.0;
        double v_scale = fmax(1.0, fmax(v_now, v_term0));
        if (k1 <= PCORE_QUAD_DRAG_LINEAR_REL * k2 * v_scale)
        {
            SingleQuadResult qr;
            if (quad_drag_collinear_step(b, f_total, dt, k2, &qr))
            {
                if (advance_position)
                    b->pos = v3_add(b->pos, qr.dpos);
                b->mom = qr.mom;
                goto after_translation;
            }
        }
    }

    // 3. Closed-form exponential step, uniform on all three axes
    //      dp/dt = F_total - p/tau,        tau = m / k_eff
    //      p(t)  = p_inf + (p0 - p_inf) e^(-t/tau),          p_inf = F_total * tau
    //      x(dt) = (p0 - p_inf)/k_eff * (1 - e) + p_inf/m * dt
    //    Factor out p_inf and rewrite as the three quantities below: equivalent, but free of
    //    catastrophic cancellation when tau is large:
    //      k_impulse    = ∫0^dt e^(-t/tau) dt      = tau * (1 - e)      (drag-free = dt)
    //      k_lag_scaled = tau * (dt - k_impulse)                       (drag-free = dt²/2)
    //      Δx = p0 * k_impulse / m + F_total * k_lag_scaled / m
    //      p1 = p0 * e + F_total * k_impulse
    double tau = b->mass / k_eff;
    double y = dt / tau;
    double decay;
    double k_impulse;
    double k_lag_scaled;
    if (no_drag)
    {
        decay = 1.0;
        k_impulse = dt;
        k_lag_scaled = 0.5 * dt * dt;
    }
    else
    {
        decay = exp(-y);
        k_impulse = tau * (-expm1(-y));
        k_lag_scaled = tau * tau * exp_lag_factor(y);
    }
    if (advance_position)
    {
        Vec3 dpos = v3_add(v3_scale(b->mom, k_impulse / b->mass),
                           v3_scale(f_total, k_lag_scaled / b->mass));
        b->pos = v3_add(b->pos, dpos);
    }
    b->mom = v3_add(v3_scale(b->mom, decay), v3_scale(f_total, k_impulse));
    /* A label must be followed by a statement; C11 forbids a label directly before a declaration (-Wpedantic reports it) */
after_translation:;
    // 4. Closed form for constant torque + rotational damping; attitude takes one exponential-map left multiply
    //    dL/dt = tau - gamma*L,  gamma = rot_drag * rho / m  (or the per-body override [1/s])
    //    L1  = L0 e^(-y) + tau * (1 - e^(-y)) / gamma
    //    L̄   = L0*phi1 + tau*phi2  (mean angular momentum over the substep, phi1 = (1-e)/y,
    //                               phi2 = (y-1+e)/(gamma*y) = exp_lag_factor(y)/(gamma*y))
    //    q   <- rotvec( Ī⁻¹ L̄ · dt ) ⊗ q
    double gamma = (b->angular_damping >= 0.0) ? b->angular_damping
                                                : (mat->rot_drag * density) / b->mass;
    Vec3 L0 = b->ang_mom;
    Vec3 L1;
    Vec3 Lavg;
    if (gamma > 1e-12)
    {
        double y = gamma * dt;
        double one_minus = -expm1(-y);
        L1 = v3_add(v3_scale(L0, exp(-y)), v3_scale(b->torque, one_minus / gamma));
        double phi1 = one_minus / y;
        double phi2 = exp_lag_factor(y) / (gamma * y);
        Lavg = v3_add(v3_scale(L0, phi1), v3_scale(b->torque, phi2));
    }
    else
    {
        /* No damping: L grows linearly, so the mean angular momentum is the midpoint (exact second order) */
        L1 = v3_add(L0, v3_scale(b->torque, dt));
        Lavg = v3_add(L0, v3_scale(b->torque, 0.5 * dt));
    }
    b->ang_mom = L1;
    {
        /* Freeze the world-space inertia tensor orientation at step start for this whole step (axes are the step-start body axes) */
        Vec3 w_bar = ang_vel_from_L(b, axes, Lavg);
        Vec3 theta = v3_scale(w_bar, dt);
        b->rot = pcore_quat_mul(pcore_quat_from_rotvec(theta), b->rot);
    }
}
