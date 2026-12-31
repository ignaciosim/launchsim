"""Renders of the CAD models for the README (VTK, off-screen): shaded parts with their feature edges, named views.

Used by lv/wr_cad.py. Parts come in as (name, vertices [m] (n,3), triangles (m,3), colour rgb 0..1, opacity); the
picture is put together from one VTK render per view, titled and tiled with matplotlib.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, ".cadlib"))

import vtk  # noqa: E402
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy  # noqa: E402

# camera directions: from where the camera looks at the model, in the structural frame (x aft, y right, z up)
VIEWS = {
	"front_left_above": ((-1.0, -1.1, 0.75), (0, 0, 1)),
	"rear_right_above": ((1.2, 0.9, 0.7), (0, 0, 1)),
	"rear_right_below": ((1.1, 1.0, -0.8), (0, 0, 1)),
	"front_left_below": ((-1.0, -1.0, -0.8), (0, 0, 1)),
	"side": ((0.0, -1.0, 0.0), (0, 0, 1)),
	"top": ((0.0, 0.0, 1.0), (0, 1, 0)),
	"bottom": ((0.0, 0.0, -1.0), (0, -1, 0)),
	"rear": ((1.0, 0.0, 0.0), (0, 0, 1)),
	"front": ((-1.0, 0.0, 0.0), (0, 0, 1)),
}


def polydata(P, T):
	pts = vtk.vtkPoints()
	pts.SetData(numpy_to_vtk(np.ascontiguousarray(P, dtype=float), deep=True))
	cells = np.hstack([np.full((len(T), 1), 3), T]).astype(np.int64).ravel()
	ca = vtk.vtkCellArray()
	ca.SetCells(len(T), numpy_to_vtkIdTypeArray(cells, deep=True))
	pd = vtk.vtkPolyData()
	pd.SetPoints(pts)
	pd.SetPolys(ca)
	return pd


def _actors(P, T, colour, opacity=1.0, edges=True, feature_angle=35.0, wire=False):
	pd = polydata(P, T)
	cl = vtk.vtkCleanPolyData()
	cl.SetInputData(pd)
	cl.SetTolerance(1e-6)
	nm = vtk.vtkPolyDataNormals()
	nm.SetInputConnection(cl.GetOutputPort())
	nm.SetFeatureAngle(feature_angle)
	nm.SplittingOn()
	nm.ConsistencyOn()
	nm.AutoOrientNormalsOff()
	m = vtk.vtkPolyDataMapper()
	m.SetInputConnection(nm.GetOutputPort())
	a = vtk.vtkActor()
	a.SetMapper(m)
	pr = a.GetProperty()
	pr.SetColor(*colour)
	pr.SetOpacity(opacity)
	pr.SetAmbient(0.30)
	pr.SetDiffuse(0.70)
	pr.SetSpecular(0.15)
	pr.SetSpecularPower(20)
	out = [a]
	if edges:
		fe = vtk.vtkFeatureEdges()
		fe.SetInputConnection(cl.GetOutputPort())
		fe.BoundaryEdgesOn()
		fe.FeatureEdgesOn()
		fe.SetFeatureAngle(feature_angle)
		fe.ManifoldEdgesOff()
		fe.NonManifoldEdgesOff()
		fe.ColoringOff()
		em = vtk.vtkPolyDataMapper()
		em.SetInputConnection(fe.GetOutputPort())
		ea = vtk.vtkActor()
		ea.SetMapper(em)
		ea.GetProperty().SetColor(0.12, 0.12, 0.14)
		ea.GetProperty().SetLineWidth(1.4)
		ea.GetProperty().SetOpacity(min(1.0, opacity + 0.3))
		out.append(ea)
	if wire:
		ex = vtk.vtkExtractEdges()
		ex.SetInputConnection(cl.GetOutputPort())
		wm = vtk.vtkPolyDataMapper()
		wm.SetInputConnection(ex.GetOutputPort())
		wa = vtk.vtkActor()
		wa.SetMapper(wm)
		wa.GetProperty().SetColor(0.3, 0.3, 0.33)
		wa.GetProperty().SetLineWidth(0.6)
		out.append(wa)
	return out


def line_actor(points, colour=(0.1, 0.1, 0.1), width=2.0):
	"""a polyline (n,3) [m]"""
	P = np.asarray(points, float)
	pts = vtk.vtkPoints()
	for p in P:
		pts.InsertNextPoint(*p)
	pl = vtk.vtkPolyLine()
	pl.GetPointIds().SetNumberOfIds(len(P))
	for k in range(len(P)):
		pl.GetPointIds().SetId(k, k)
	ca = vtk.vtkCellArray()
	ca.InsertNextCell(pl)
	pd = vtk.vtkPolyData()
	pd.SetPoints(pts)
	pd.SetLines(ca)
	m = vtk.vtkPolyDataMapper()
	m.SetInputData(pd)
	a = vtk.vtkActor()
	a.SetMapper(m)
	a.GetProperty().SetColor(*colour)
	a.GetProperty().SetLineWidth(width)
	return a


def render_view(parts, view, size=(900, 640), lines=(), zoom=1.0, parallel=False, focus=None, dist=3.0):
	"""one image (h, w, 3 uint8). parts: list of (P, T, colour, opacity[, wireframe]); lines: list of (points, colour, width)"""
	ren = vtk.vtkRenderer()
	ren.SetBackground(1, 1, 1)
	for prt in parts:
		P, T, col, op = prt[:4]
		for a in _actors(P, T, col, op, wire=len(prt) > 4 and prt[4]):
			ren.AddActor(a)
	for pts, col, w in lines:
		ren.AddActor(line_actor(pts, col, w))
	rw = vtk.vtkRenderWindow()
	rw.SetOffScreenRendering(1)
	rw.SetMultiSamples(8)
	rw.AddRenderer(ren)
	rw.SetSize(*size)
	d, up = VIEWS[view] if isinstance(view, str) else view
	allp = np.concatenate([p[0] for p in parts] + [np.asarray(l[0], float) for l in lines]) if parts or lines else np.zeros((1, 3))
	c = np.asarray(focus, float) if focus is not None else 0.5 * (allp.min(0) + allp.max(0))
	cam = ren.GetActiveCamera()
	cam.SetFocalPoint(*c)
	d = np.asarray(d, float) / np.linalg.norm(d)
	cam.SetPosition(*(c + 10.0 * d))
	cam.SetViewUp(*up)
	cam.SetViewAngle(18)
	if parallel:
		cam.ParallelProjectionOn()
	if focus is None:
		ren.ResetCamera()
	else:
		cam.SetPosition(*(c + dist * d))
	cam.Zoom(zoom)
	ren.ResetCameraClippingRange()
	lk = vtk.vtkLightKit()
	lk.SetKeyLightIntensity(0.85)
	lk.AddLightsToRenderer(ren)
	hl = vtk.vtkLight()
	hl.SetLightTypeToHeadlight()
	hl.SetIntensity(0.35)
	ren.AddLight(hl)
	rw.Render()
	w2i = vtk.vtkWindowToImageFilter()
	w2i.SetInput(rw)
	w2i.ReadFrontBufferOff()
	w2i.Update()
	img = w2i.GetOutput()
	wd, ht, _ = img.GetDimensions()
	arr = vtk_to_numpy(img.GetPointData().GetScalars()).reshape(ht, wd, -1)[::-1, :, :3]
	rw.Finalize()
	return arr


def crop(img, pad=12):
	"""trim the white margin"""
	m = np.where((img < 250).any(axis=2))
	if not len(m[0]):
		return img
	y0, y1, x0, x1 = m[0].min(), m[0].max(), m[1].min(), m[1].max()
	return img[max(0, y0 - pad):y1 + pad, max(0, x0 - pad):x1 + pad]


def sheet(images, titles, path, ncol=2, suptitle=None, width=13.0, dpi=110, notes=None):
	"""tile the images with their titles into one PNG"""
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt
	n = len(images)
	nrow = (n + ncol - 1) // ncol
	asp = max(im.shape[0] / im.shape[1] for im in images)
	fig, axs = plt.subplots(nrow, ncol, figsize=(width, width / ncol * asp * nrow + 0.5 + (0.3 if suptitle else 0)),
	                        squeeze=False)
	for k, ax in enumerate(axs.ravel()):
		ax.set_axis_off()
		if k < n:
			ax.imshow(images[k])
			ax.set_title(titles[k], fontsize=10)
	if suptitle:
		fig.suptitle(suptitle, fontsize=12)
	if notes:
		fig.text(0.01, 0.005, notes, fontsize=8.5, color="0.3", va="bottom")
	fig.tight_layout(rect=(0, 0.02 if notes else 0, 1, 0.97 if suptitle else 1))
	fig.savefig(path, dpi=dpi)
	plt.close(fig)
