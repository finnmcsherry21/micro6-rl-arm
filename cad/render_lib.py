import json, os, numpy as np, vtk
from vtk.util import numpy_support as ns
from PIL import Image, ImageDraw, ImageFont
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
B = os.path.join(ROOT, "build_cache")
MAN = json.load(open(B+"/manifest.json")); ROB = json.load(open(ROOT+"/config/robot.json"))
COL = dict(print=(.235, .25, .275), accent=(.98, .58, .08), servo=(.08, .085, .10), micro=(.10, .34, .80),
           horn=(.93, .93, .91), steel=(.78, .80, .83), screw=(.62, .64, .67))
FB, FR = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
font = lambda s, b=False: ImageFont.truetype(FB if b else FR, s)
_c = {}

def poly(f):
    if f not in _c:
        r = vtk.vtkSTLReader(); r.SetFileName(f if os.path.isabs(f) else os.path.join(B, f))
        c = vtk.vtkCleanPolyData(); c.SetInputConnection(r.GetOutputPort())
        n = vtk.vtkPolyDataNormals(); n.SetInputConnection(c.GetOutputPort()); n.SetFeatureAngle(28); n.SplittingOn(); n.ConsistencyOn()
        n.Update(); _c[f] = n.GetOutput()
    return _c[f]

def fk(q):
    """link -> 4x4 (mm) that moves zero-pose world geometry to pose q (deg)."""
    M = {"base_link": np.eye(4)}; cur = np.eye(4)
    for j, a in zip(ROB["joints"], q):
        a = np.radians(a); x, y, z = j["axis"]; c, s = np.cos(a), np.sin(a)
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]]) if z else np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        o = np.array([0, 0, MAN["frames"][j["child"]]]); T = np.eye(4); T[:3, :3] = R; T[:3, 3] = o-R@o
        cur = cur@T; M[j["child"]] = cur
    return M

class Scene:
    def __init__(s, w, h, line=False, bg=(1, 1, 1), ss=2):
        s.w, s.h, s.line, s.ss = w, h, line, ss
        s.r = vtk.vtkRenderer(); s.r.SetBackground(*bg)
        s.win = vtk.vtkRenderWindow(); s.win.SetOffScreenRendering(1); s.win.SetSize(w*ss, h*ss); s.win.SetMultiSamples(0); s.win.AddRenderer(s.r)
        if not line:
            s.r.SetBackground(.90, .915, .93); s.r.SetBackground2(1, 1, 1); s.r.GradientBackgroundOn()
        s.feat = []
    def add(s, f, color=None, T=None, edges=True, shade=None):
        p = poly(f); a = vtk.vtkActor(); mp = vtk.vtkPolyDataMapper(); mp.SetInputData(p); mp.ScalarVisibilityOff(); a.SetMapper(mp)
        pr = a.GetProperty()
        if s.line:
            pr.SetColor(*(shade or (1, 1, 1))); pr.SetAmbient(.80); pr.SetDiffuse(.24); pr.SetSpecular(0)
        else:
            pr.SetColor(*color); pr.SetAmbient(.20); pr.SetDiffuse(.85); pr.SetSpecular(.22); pr.SetSpecularPower(24)
        mp.SetResolveCoincidentTopologyToPolygonOffset(); mp.SetRelativeCoincidentTopologyPolygonOffsetParameters(1.2, 1.2)
        m = vtk.vtkMatrix4x4(); [m.SetElement(i, j, float((T if T is not None else np.eye(4))[i][j])) for i in range(4) for j in range(4)]
        a.SetUserMatrix(m); s.r.AddActor(a)
        if edges:
            fe = vtk.vtkFeatureEdges(); fe.SetInputData(p if False else _clean(f)); fe.BoundaryEdgesOff(); fe.NonManifoldEdgesOff(); fe.ManifoldEdgesOff(); fe.FeatureEdgesOn(); fe.SetFeatureAngle(28); fe.ColoringOff()
            em = vtk.vtkPolyDataMapper(); em.SetInputConnection(fe.GetOutputPort()); em.ScalarVisibilityOff(); ea = vtk.vtkActor(); ea.SetMapper(em); ea.SetUserMatrix(m)
            k = (0, 0, 0) if s.line else tuple(max(0, c*.42) for c in color) if sum(color) > .9 else (.42, .44, .48)
            ea.GetProperty().SetColor(*k); ea.GetProperty().SetLineWidth((1.5 if s.line else .9)*s.ss); ea.GetProperty().SetLighting(False); s.r.AddActor(ea)
            if s.line: s.feat.append((_clean(f), m))
        return a
    def camera(s, center, direction, height, up=(0, 0, 1), persp=False):
        c = s.r.GetActiveCamera(); d = np.array(direction, float); d /= np.linalg.norm(d); center = np.array(center, float)
        dist = 2600. if not persp else 1500.
        c.SetFocalPoint(*center); c.SetPosition(*(center+d*dist)); c.SetViewUp(*up)
        if persp: c.SetViewAngle(np.degrees(2*np.arctan(height/2/dist)))
        else: c.ParallelProjectionOn(); c.SetParallelScale(height/2)
        s.d = d
        for P, m in s.feat:     # silhouette of curved surfaces
            si = vtk.vtkPolyDataSilhouette(); si.SetInputData(_xf(P, m)); si.SetCamera(c); si.SetEnableFeatureAngle(0)
            mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(si.GetOutputPort()); mp.ScalarVisibilityOff(); a = vtk.vtkActor(); a.SetMapper(mp)
            a.GetProperty().SetColor(0, 0, 0); a.GetProperty().SetLineWidth(2.0*s.ss); a.GetProperty().SetLighting(False); s.r.AddActor(a)
        s.r.ResetCameraClippingRange()
        s.r.RemoveAllLights() ; s.r.AutomaticLightCreationOff()
        right = np.cross(np.array(up), d); right /= np.linalg.norm(right); u = np.cross(d, right)
        for (x, y, z, i) in ((-.7, .9, .9, .95), (.9, .25, .7, .55), (0, .9, -.9, .35)) if not s.line else ((-.6, .9, .8, 1.),):
            l = vtk.vtkLight(); l.SetLightTypeToSceneLight(); l.SetPositional(False); v = right*x+u*y+d*z
            l.SetPosition(*(center+v*1000)); l.SetFocalPoint(*center); l.SetIntensity(i); s.r.AddLight(l)
    def px(s, p):
        s.r.SetWorldPoint(*[float(x) for x in p], 1); s.r.WorldToDisplay(); x, y, _ = s.r.GetDisplayPoint(); return x/s.ss, s.h-y/s.ss
    def shot(s):
        if not s.line:
            ba = vtk.vtkRenderStepsPass(); sa = vtk.vtkSSAOPass(); sa.SetRadius(18); sa.SetBias(.4); sa.SetKernelSize(128); sa.BlurOn(); sa.SetDelegatePass(ba); s.r.SetPass(sa)
        s.win.Render(); g = vtk.vtkWindowToImageFilter(); g.SetInput(s.win); g.ReadFrontBufferOff(); g.Update(); o = g.GetOutput()
        a = ns.vtk_to_numpy(o.GetPointData().GetScalars()).reshape(o.GetDimensions()[1], o.GetDimensions()[0], -1)[::-1, :, :3]
        im = Image.fromarray(a.copy()).resize((s.w, s.h), Image.LANCZOS)
        s.px((0, 0, 0)); return im

_cl = {}
def _clean(f):
    if f not in _cl:
        r = vtk.vtkSTLReader(); r.SetFileName(f if os.path.isabs(f) else os.path.join(B, f)); c = vtk.vtkCleanPolyData(); c.SetInputConnection(r.GetOutputPort()); c.Update(); _cl[f] = c.GetOutput()
    return _cl[f]
def _xf(P, m):
    t = vtk.vtkTransform(); t.SetMatrix(m); f = vtk.vtkTransformPolyDataFilter(); f.SetInputData(P); f.SetTransform(t); f.Update(); return f.GetOutput()

def trans(d): T = np.eye(4); T[:3, 3] = d; return T

def label(d, xy, tip, text, f, fill=(20, 22, 26), anchor="lm", line=(90, 95, 105)):
    if tip is not None:
        d.line([xy, tip], fill=line, width=2); d.ellipse([tip[0]-4, tip[1]-4, tip[0]+4, tip[1]+4], fill=line)
    b = d.textbbox(xy, text, font=f, anchor=anchor); p = 7
    d.rounded_rectangle([b[0]-p, b[1]-p, b[2]+p, b[3]+p], 6, fill=(255, 255, 255), outline=(190, 194, 200)); d.text(xy, text, font=f, fill=fill, anchor=anchor)
