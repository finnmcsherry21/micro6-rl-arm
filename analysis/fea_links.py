"""3D linear-elastic FEA of the four J2-J5 load-path links, from the CAD in cad/model.py.

    pip install -r requirements-dev.txt gmsh scikit-fem pypardiso matplotlib && python analysis/fea_links.py

Quadratic tetrahedra, two mesh sizes. Linear statics is justified: strains stay under 0.5 % and deflections
under 1 % of the link length in the working load case.
Load cases (arm horizontal, 1 g):
  hold   : the weight of everything further out plus the part's own weight
  stall  : the arm tip blocked while the joint that drives the part pushes at full stall torque, plus gravity
Material: Bambu PLA Basic along the layers. Links print on their side, so bending runs along the layers.
The 4-wall / 25 % infill print is modelled as a solid with its modulus scaled by the printed mass fraction;
stresses are divided by the same fraction, because the walls carry them.
"""
import json, os, sys, tempfile
import numpy as np, scipy.sparse as sp, gmsh, trimesh, cadquery as cq
from pypardiso import spsolve
from skfem import MeshTet, Basis, ElementTetP2, ElementVector, FacetBasis, BilinearForm, LinearForm, asm
from skfem.helpers import ddot, sym_grad, eye, trace
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); sys.path[:0] = [ROOT, ROOT+"/cad"]
import model as M
from control import kinematics as K
OUT = ROOT+"/docs/analysis"; os.makedirs(OUT, exist_ok=True)
E0, NU, RHO, S_XY = 2580., .35, 1.24e-9, 35.       # MPa, -, tonne/mm3, MPa
G = 9810.                                          # mm/s2
STALL = {"MG": 1079., "MS": 154.}                  # N.mm: 11 kgf.cm at 6.0 V, 1.57 kgf.cm at 5.2 V


def mesh(wp, h):
    f = tempfile.mktemp(suffix=".step"); cq.exporters.export(wp, f)
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0); gmsh.model.occ.importShapes(f); gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", h); gmsh.option.setNumber("Mesh.MeshSizeMin", h/4); gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 14)
    gmsh.model.mesh.generate(3); gmsh.model.mesh.optimize("Netgen")
    tags, xyz, _ = gmsh.model.mesh.getNodes(); order = np.argsort(tags); tags = tags[order]; X = xyz.reshape(-1, 3)[order]
    et, _, en = gmsh.model.mesh.getElements(3); T = np.searchsorted(tags, en[list(et).index(4)].astype(int)).reshape(-1, 4)
    q = np.array(gmsh.model.mesh.getElementQualities(gmsh.model.mesh.getElementsByType(4)[0], "gamma")); gmsh.finalize(); os.remove(f)
    use, inv = np.unique(T, return_inverse=True)
    return MeshTet(X[use].T, inv.reshape(-1, 4).T), q


def cyl_y_facets(m, x, z, r, y0, y1, tol=.12):
    """Facets lying on a Y-direction bore."""
    c = m.p[:, m.facets]                            # 3 x 3 x nf
    d = np.hypot(c[0]-x, c[2]-z); b = m.boundary_facets()
    ok = np.all(np.abs(d-r) < tol, axis=0) & np.all((c[1] > y0-.05) & (c[1] < y1+.05), axis=0)
    return np.intersect1d(np.where(ok)[0], b)


def cyl_z_facets(m, x, y, r, z0, z1, tol=.12):
    c = m.p[:, m.facets]; d = np.hypot(c[0]-x, c[1]-y); b = m.boundary_facets()
    ok = np.all(np.abs(d-r) < tol, axis=0) & np.all((c[2] > z0-.05) & (c[2] < z1+.05), axis=0)
    return np.intersect1d(np.where(ok)[0], b)


def plane_facets(m, ax, v, tol=.02):
    c = m.p[:, m.facets]; return np.intersect1d(np.where(np.all(np.abs(c[ax]-v) < tol, axis=0))[0], m.boundary_facets())


def solve(wp, frac, fixed, roller, load_f, F, Mom, zref, h, gmax, tied):
    """fixed / roller / load_f: functions mesh -> facets. F (N along +x), Mom (N.mm about +y) applied at height zref.
    tied: the four screw seats move as one rigid body, because a screwed-in servo bridges them. False leaves them free (upper bound)."""
    m, q = mesh(wp, h); E = E0*frac; lam, mu = E*NU/(1+NU)/(1-2*NU), E/2/(1+NU)
    B = Basis(m, ElementVector(ElementTetP2()))
    A = asm(BilinearForm(lambda u, v, w: 2*mu*ddot(sym_grad(u), sym_grad(v))+lam*trace(sym_grad(u))*trace(sym_grad(v))), B)
    b = asm(LinearForm(lambda v, w: RHO*frac*gmax*v[0]), B)            # own weight along +x
    lf = load_f(m); fb = FacetBasis(m, B.elem, facets=lf); z = fb.global_coordinates().value[2]; dx = fb.dx
    x = fb.global_coordinates().value[0]; flat = np.ptp(z) < .1; S0 = dx.sum()
    r_, r0 = (x, (x*dx).sum()/S0) if flat else (z, zref); S1, S2 = ((r_-r0)*dx).sum(), ((r_-r0)**2*dx).sum()
    if tied: pass                                                       # the force goes in at the rigid servo instead
    elif flat:                                                          # a deck: shear along x, bending as a push-pull along z
        b = b+asm(LinearForm(lambda v, w: F/S0*v[0]-Mom/S2*(w.x[0]-r0)*v[2]), fb)
    else:                                                               # a screw pattern: traction along x, varying with height
        a_, b_ = np.linalg.solve([[S0, S1], [S1, S2]], [F, Mom]); b = b+asm(LinearForm(lambda v, w: (a_+b_*(w.x[2]-zref))*v[0]), fb)
    D = B.get_dofs(fixed(m)).all()
    if roller is not None: D = np.union1d(D, np.concatenate([B.get_dofs(roller(m)).all("u^1"), B.get_dofs(roller(m)).all("u^3")]))
    n = A.shape[0]; P = B.doflocs; free = np.setdiff1d(np.arange(n), D); f_t = np.zeros(n)
    if tied:
        S = np.setdiff1d(B.get_dofs(lf).all(), D); free = np.setdiff1d(free, S); comp = np.empty(n, int)
        for k in range(3): comp[B.get_dofs(elements=np.arange(m.t.shape[1])).all(f"u^{k+1}")] = k
        r = P[:, S]-np.array([0, 0, zref])[:, None]; k = comp[S]; R6 = np.zeros((S.size, 6)); R6[np.arange(S.size), k] = 1
        for j in range(3): R6[:, 3+j] = np.cross(np.eye(3)[j], r.T)[np.arange(S.size), k]
        T = sp.hstack([sp.csr_matrix((np.ones(free.size), (free, np.arange(free.size))), (n, free.size)),
                       sp.csr_matrix((R6.ravel(), (np.repeat(S, 6), np.tile(np.arange(6), S.size))), (n, 6))]).tocsr()
        rhs = T.T@b; rhs[free.size] += F; rhs[free.size+4] += Mom
    else: T = sp.csr_matrix((np.ones(free.size), (free, np.arange(free.size))), (n, free.size)); rhs = T.T@b
    Ac = (T.T@A@T).tocsr(); Ac.sort_indices(); s = spsolve(Ac, rhs); u = T@s; res = float(np.linalg.norm(Ac@s-rhs)/np.linalg.norm(rhs))
    xd = B.get_dofs(elements=np.arange(m.t.shape[1])).all("u^1"); Rx = float((A@u-b)[np.intersect1d(D, xd)].sum())
    e = sym_grad(B.interpolate(u)).value if hasattr(sym_grad(B.interpolate(u)), "value") else sym_grad(B.interpolate(u))
    s6 = 2*mu*e+lam*np.einsum("ii...->...", e)*np.eye(3)[:, :, None, None]
    dev = s6-np.einsum("ii...->...", s6)/3*np.eye(3)[:, :, None, None]; vm = np.sqrt(1.5*(dev**2).sum((0, 1)))/frac    # wall stress
    el = vm.mean(1); xc = m.p[:, m.t].mean(1)
    U = B.interpolate(u).value if hasattr(B.interpolate(u), "value") else B.interpolate(u)
    # rigid motion of the loaded screw pattern: translation and rotation about y
    Uf = fb.interpolate(u); uf = np.asarray(Uf.value if hasattr(Uf, "value") else Uf); wt = np.sqrt(dx.ravel())
    fit = lambda v: np.linalg.lstsq(np.c_[np.ones(z.size), (r_-r0).ravel()]*wt[:, None], v.ravel()*wt, rcond=None)[0]
    c = [fit(uf[0])[0], -fit(uf[2])[1]] if flat else fit(uf[0])
    un = np.zeros((3, m.p.shape[1])); nd = B.nodal_dofs; un = u[nd]
    return dict(mesh_mm=h, nodes=int(B.N/3), tets=int(m.t.shape[1]), quality_min=round(float(q.min()), 3), quality_mean=round(float(q.mean()), 3), solver_residual=res,
                load_x_N=round(float(F+RHO*frac*gmax*vol(m)), 4), reaction_x_N=round(-Rx, 4), vm_p995_MPa=float(np.percentile(el, 99.5)), vm_max_MPa=float(el.max()),
                at_mm=[round(float(v), 1) for v in xc[:, el.argmax()]], dx_mm=float(c[0]), rot_rad=float(c[1])), m, un, el


def vol(m): p = m.p[:, m.t]; return float(np.abs(np.einsum("ij,ij->j", np.cross(p[:, 1]-p[:, 0], p[:, 2]-p[:, 0], axis=0), p[:, 3]-p[:, 0])).sum()/6)


# ------------------------------------------------------------------ loads: arm along +z, gravity along +x (arm horizontal)
q0 = np.zeros(6); R_, p_ = K.joint_frames(q0); com = p_+K.COM; mass = K.MASS; zc = com[:, 2]*1e3; tip = K.fk(q0)[2, 3]*1e3
def outboard(i, z): w = mass[i:]*9.81; return float(w.sum()), float((w*(zc[i:]-z)).sum())      # links i.. : force N, moment N.mm about height z
def blocked(torque, zj, z): f = torque/(tip-zj); return f, f*(tip-z)
grams = {k: v["grams"] for k, v in json.load(open(ROOT+"/build_cache/manifest.json"))["parts"].items()}
VOLS = {}
def frac(n, wp): return min(1.0, grams[n]*1e-3/(wp.val().Volume()*1.24e-6))
servo_w = .053*9.81
mgz = lambda z: [z-M.MG["off"]+s*M.MG["hx"] for s in (-1, 1)]
def mg_screw_facets(z):
    f = M.Y_MG+M.MG["fl_z"]
    return lambda m: np.concatenate([cyl_y_facets(m, x, k, M.FIT["m3_ins"]/2, f-10, f) for x in (-M.MG["hy"], M.MG["hy"]) for k in mgz(z)])
def horn_face(z, r=9.2): return lambda m: np.array([f for f in plane_facets(m, 1, M.Y_EH0) if np.hypot(*(m.p[[0, 2]][:, m.facets[:, f]].mean(1)-[0, z])) < r])
def bush(z): return lambda m: cyl_y_facets(m, 0, z, (10+M.FIT["pivot"])/2, M.Y_EI0, M.Y_EI1)
fl4 = M.ZB4+M.MS["fl_z"]
def deck(z, hw): return lambda m: np.array([f for f in plane_facets(m, 2, z) if abs(m.p[1][m.facets[:, f]].mean()-(-M.MS["off"])) < 17])
def cases(zj, torque, i, z, extra=0.):
    Fh, Mh = outboard(i, z); f, mm = blocked(torque, zj, z); return {"hold": (Fh+extra, Mh, G), "stall": (f+Fh+extra, mm+Mh, G)}
MSF = lambda z: M.Y_MS+M.MS["fl_z"]
PARTS = {
 "shoulder_bracket": (M.shoulder_bracket(), lambda m: plane_facets(m, 2, M.Z_J1), None, mg_screw_facets(M.Z_J2), M.Z_J2, cases(M.Z_J2, STALL["MG"], 1, M.Z_J2, servo_w)),
 "upper_arm": (M.upper_arm(), horn_face(M.Z_J2), bush(M.Z_J2), mg_screw_facets(M.Z_J3), M.Z_J3, cases(M.Z_J2, STALL["MG"], 2, M.Z_J3, servo_w)),
 "forearm": (M.forearm(), horn_face(M.Z_J3), bush(M.Z_J3), deck(fl4, M.HW), fl4, cases(M.Z_J3, STALL["MG"], 3, fl4, .0085*9.81)),
}
if __name__ == "__main__":
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    res = {}; pics = []
    for n, (wp, fx, ro, lf, zr, cs) in PARTS.items():
        fr = frac(n, wp); res[n] = {"mass_fraction": round(fr, 3)}
        for cname, (F, Mo, g) in cs.items():
            for tied in (True, False):
                rs = []
                for h in (3.5, 2.2):
                    r, m, un, el = solve(wp, fr, fx, ro, lf, F, Mo, zr, h, g, tied); rs.append(r)
                key = cname if tied else cname+"_servo_ignored"
                res[n][key] = {"F_N": round(F, 3), "M_Nmm": round(Mo, 1), "coarse": rs[0], "fine": rs[1],
                               "SF_on_p995": round(S_XY/rs[1]["vm_p995_MPa"], 1), "change_dx_percent": round(100*abs(rs[1]["dx_mm"]/rs[0]["dx_mm"]-1), 1),
                               "change_rot_percent": round(100*abs(rs[1]["rot_rad"]/rs[0]["rot_rad"]-1), 1)}
                f = rs[1]; print(n, key, f"dx {f['dx_mm']:.4f} mm rot {f['rot_rad']:.5f} rad p99.5 {f['vm_p995_MPa']:.2f} max {f['vm_max_MPa']:.2f} MPa at {f['at_mm']} load {f['load_x_N']} react {f['reaction_x_N']} res {f['solver_residual']:.1e} change {res[n][key]['change_dx_percent']} / {res[n][key]['change_rot_percent']} %", flush=True)
                if key == "stall": pics.append((n, m, un, el, rs[1]))
    json.dump(res, open(OUT+"/fea.json", "w"), indent=1)
    fig = plt.figure(figsize=(15, 6.5), dpi=180)
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    for k, (n, m, un, el, r) in enumerate(pics):
        ax = fig.add_subplot(1, 3, k+1, projection="3d"); bf = m.boundary_facets(); s = 6/max(abs(un).max(), 1e-9)
        P = (m.p+un*s)[:, m.facets[:, bf]].transpose(2, 1, 0); v = el[m.f2t[0, bf]]; vm = np.percentile(el, 99.8)
        pc = Poly3DCollection(P, facecolors=plt.cm.turbo(np.clip(v/vm, 0, 1)), linewidths=.05, edgecolors=(0, 0, 0, .15)); ax.add_collection3d(pc)
        lo, hi = P.reshape(-1, 3).min(0), P.reshape(-1, 3).max(0); ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(lo[2], hi[2])); ax.set_box_aspect(hi-lo); ax.view_init(18, -55); ax.tick_params(labelsize=6)
        ax.set_title(f"{n}, J{ {'shoulder_bracket': 2, 'upper_arm': 2, 'forearm': 3}[n]} stalled\n99.5 % of volume below {r['vm_p995_MPa']:.1f} MPa, peak {r['vm_max_MPa']:.1f} MPa\nmoves {r['dx_mm']:.2f} mm (drawn x{s:.0f})", fontsize=9)
        cb = fig.colorbar(plt.cm.ScalarMappable(plt.Normalize(0, vm), "turbo"), ax=ax, shrink=.55, pad=.08); cb.set_label("von Mises in the walls (MPa)", fontsize=7); cb.ax.tick_params(labelsize=7)
    fig.tight_layout(); fig.savefig(OUT+"/fea_links.png")
