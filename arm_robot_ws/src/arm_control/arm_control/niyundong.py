#!/usr/bin/env python3
import numpy as np

# ---------- DH (和你当前一致) ----------
a_list = [0.0, 0.0, 110.0, 85.0, 70.0]
alpha_list = [0.0, np.pi/2, 0.0, 0.0, np.pi/2]
d_list = [100.0, 0.0, 0.0, 0.0, 0.0]
offsets = np.array([0.0, np.pi/2, 0.0, 0.0, 0.0])

# joint limits (deg)
joint_limits_deg = [

(-180,180),

(-90,90),

(-120,30),

(-120,120),

(-180,180)

]

# --------- helper (same as before) ----------
def Link_Transformation(last_i, i, a_list, alpha_list, d_list, theta_list):
    T = np.zeros((4,4))
    th = theta_list[i-1]; a = a_list[i-1]; al = alpha_list[i-1]; d = d_list[i-1]
    T[0,0] = np.cos(th); T[0,1] = -np.sin(th); T[0,2] = 0; T[0,3] = a
    T[1,0] = np.sin(th)*np.cos(al); T[1,1] = np.cos(th)*np.cos(al); T[1,2] = -np.sin(al); T[1,3] = -np.sin(al)*d
    T[2,0] = np.sin(th)*np.sin(al); T[2,1] = np.cos(th)*np.sin(al); T[2,2] = np.cos(al); T[2,3] = np.cos(al)*d
    T[3,0]=0;T[3,1]=0;T[3,2]=0;T[3,3]=1
    return T

def forward_all_transforms(q):
    n = len(q)
    Ts = [np.eye(4)]
    T = np.eye(4)
    for i in range(1, n+1):
        A = Link_Transformation(i-1, i, a_list, alpha_list, d_list, q)
        T = T @ A
        Ts.append(T.copy())
    origins = [Ti[0:3,3].copy() for Ti in Ts]
    zaxes = [Ti[0:3,2].copy() for Ti in Ts]
    return Ts, origins, zaxes

def forward_fk(q):
    Ts,_,_ = forward_all_transforms(q)
    return Ts[-1]

def geom_jacobian_pos(q):
    Ts, origins, zaxes = forward_all_transforms(q)
    o_n = origins[-1]
    n = len(q)
    Jv = np.zeros((3,n))
    for i in range(n):
        Jv[:,i] = np.cross(zaxes[i], o_n - origins[i])
    return Jv

def wrap_to_pi(x): return (x + np.pi) % (2*np.pi) - np.pi
def deg2rad(x): return np.array(x)*np.pi/180.0
def rad2deg(x): return np.array(x)*180.0/np.pi

def clip_soft(q, joint_limits_deg, slack=0.05):
    """软裁剪：当超出 limit ± slack*range 时做线性牵引到边界附近，但允许短暂超出"""
    q2 = q.copy()
    for i,(lo_deg,hi_deg) in enumerate(joint_limits_deg):
        lo = lo_deg*np.pi/180.0; hi = hi_deg*np.pi/180.0
        rng = hi - lo
        s = slack*rng
        # if beyond hard limits, clamp hard
        if q2[i] < lo: q2[i] = lo
        if q2[i] > hi: q2[i] = hi
        # else if near boundary (within s), gently push inside by scaling
        if q2[i] < (lo + s):
            q2[i] = lo + (q2[i] - lo) * 0.2  # shrink
        if q2[i] > (hi - s):
            q2[i] = hi - (hi - q2[i]) * 0.2
    return q2

# reachable check (simple): planar reach ignoring base offset d1
max_reach = sum(a_list[2:])  # 110+85+70 = 265 (projected reach from shoulder pivot)
def reachable_pos(target):
    x,y,z = target
    rho = np.hypot(x,y)
    if rho > max_reach + 1e-6:
        return False
    return True

# ---------- improved DLS IK with restarts ----------
def ik_position_dls_multistart(target_pos, q_initial_list=None,
                               max_iter=600, eps=5e-3, damping=0.5, alpha=0.25,
                               joint_limits_deg=joint_limits_deg, verbose=True):
    if not reachable_pos(target_pos):
        if verbose: print("Target outside max planar reach (rho > {:.1f} mm)".format(max_reach))
        # still attempt, but warn
    n = 5
    if q_initial_list is None:
        # several seeds: straight up, elbow-up, elbow-down, random small perturbations
        q0 = np.array([0.0, np.pi/2, 0.0, 0.0, 0.0])
        # 固定稻谷弯曲方向
        seeds = [

            np.array([
                0,
                np.pi/2,
                -0.8,
                1.0,
                0
            ])

        ]
    else:
        seeds = q_initial_list

    best = None
    best_err = 1e9
    for idx, seed in enumerate(seeds):
        q = seed.copy().astype(float)
        if verbose: print(f"--- try seed {idx} ---")
        for it in range(max_iter):
            Tcur = forward_fk(q)
            pcur = Tcur[0:3,3]
            err_vec = target_pos - pcur
            # ==========================
            # elbow forward constraint
            # ==========================

            posture_error = np.array([
                0,
                -0.8-q[1],
                0.5-q[2],
                0,
                0
            ])


            q = q + 0.02 * posture_error
            err = np.linalg.norm(err_vec)
            if it % 10 == 0 and verbose:
                print(f"seed {idx} iter {it} err={err:.6e}")
            if err < eps:
                if verbose: print("Converged early")
                break
            Jv = geom_jacobian_pos(q)
            JJt = Jv @ Jv.T
            try:
                inv_term = np.linalg.solve(JJt + (damping**2)*np.eye(3), err_vec)
            except np.linalg.LinAlgError:
                inv_term = np.linalg.lstsq(JJt + (damping**2)*np.eye(3), err_vec, rcond=None)[0]
            dq = Jv.T @ inv_term
            # limit maximum joint step to avoid flying
            max_step = 0.2  # rad per iteration
            step_norm = np.linalg.norm(dq)
            if step_norm > max_step:
                dq = dq * (max_step / step_norm)
            q = q + alpha * dq
            # wrap, but **do not hard clip** inside iteration; use soft clipping
            q = np.array([wrap_to_pi(x) for x in q])
            q = clip_soft(q, joint_limits_deg, slack=0.05)
        # after iterations compute final error
        Tfin = forward_fk(q)
        err_fin = np.linalg.norm(target_pos - Tfin[0:3,3])
        if verbose: print(f"seed {idx} final err = {err_fin:.6f}")
        if err_fin < best_err:
            best_err = err_fin; best = q.copy()
    # final: try adding/subtracting 2π on each joint to fit into hard limits if possible
    def try_wraps(q):
        q_deg = rad2deg(q)
        final = q.copy()
        ok = True
        for i in range(len(q)):
            lo,hi = joint_limits_deg[i]
            a = q_deg[i]
            # try shifts k in -2..2
            found = None
            for k in (-2,-1,0,1,2):
                val = a + 360*k
                if lo-1e-6 <= val <= hi+1e-6:
                    found = val; break
            if found is None:
                # clip
                if a < lo: final[i] = lo * np.pi/180.0
                elif a > hi: final[i] = hi * np.pi/180.0
                ok = False
            else:
                final[i] = found * np.pi/180.0
        return final, ok

    q_best_wrapped, ok_wrap = try_wraps(best)
    return q_best_wrapped, best_err, ok_wrap

# ----------------- 示例运行 -----------------
if __name__ == "__main__":
    print("FK at q0 (straight up):", forward_fk(np.array([0,np.pi/2,0,0,0]))[0:3,3])
    target = np.array([0, 80.0, 190.0])
    q_sol, err_final, ok = ik_position_dls_multistart(target, verbose=True,
                                                     max_iter=400, eps=5e-2,
                                                     damping=0.7, alpha=0.2)
    print("Best err(mm):", err_final)
    print("q_sol (rad):", q_sol)
    print("q_sol (deg):", rad2deg(q_sol))
    print("FK at q_sol:", forward_fk(q_sol)[0:3,3])
    print("Within limits after wrap:", ok)
