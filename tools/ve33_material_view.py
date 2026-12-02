"""用 SuperDex 刚体位姿显示 MotorHand (12-DOF / 16-DOF) 的独立 CAD 零件及统一 PBR 材质。"""

from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation
import vtk
from vtk.util.numpy_support import numpy_to_vtkIdTypeArray, vtk_to_numpy

from motorhand.materials import (
    LOGO_WHITE,
    classify_motorhand_part,
    load_cad_components,
    motorhand_material_spec,
    shell_logo_face_mask,
)


def is_metal(component):
    return classify_motorhand_part(component) != "nylon_black"


def _subset_polydata(points, faces_subset):
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    cells = vtk.vtkCellArray()
    arr = np.empty((len(faces_subset), 4), dtype=np.int64)
    arr[:, 0] = 3
    arr[:, 1:] = faces_subset
    cells.SetCells(len(faces_subset), numpy_to_vtkIdTypeArray(arr.ravel(), deep=True))
    poly.SetPolys(cells)
    cleaner = vtk.vtkCleanPolyData()
    cleaner.SetInputData(poly)
    cleaner.PointMergingOff()
    cleaner.Update()
    return cleaner.GetOutput()


def _make_pbr_actor(poly_data, mat_spec, matrix):
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(poly_data)
    normals.SetFeatureAngle(50)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(normals.GetOutputPort())
    part = vtk.vtkActor()
    part.SetMapper(mapper)
    material = part.GetProperty()
    material.SetInterpolationToPBR()
    r, g, b, _a, metallic, roughness = mat_spec
    material.SetColor(r, g, b)
    material.SetMetallic(metallic)
    material.SetRoughness(roughness)
    part.SetUserMatrix(matrix)
    return part


class MaterialView:
    def __init__(self, directory, link_names, environment, *, fit_workspace=False):
        self.fit_workspace = fit_workspace
        self.camera_position = (0.35, -0.55, 1.0)
        self.scene = vtk.vtkRenderer()
        self.scene.SetBackground(0.32, 0.35, 0.38)
        tone = vtk.vtkToneMappingPass()
        tone.SetDelegatePass(vtk.vtkRenderStepsPass())
        tone.SetToneMappingType(vtk.vtkToneMappingPass.GenericFilmic)
        tone.SetGenericFilmicDefaultPresets()
        tone.SetExposure(0.85)
        self.scene.SetPass(tone)
        self.window = vtk.vtkRenderWindow()
        self.window.SetWindowName("VE33 · 右手实时仿真")
        screen_width, screen_height = self.window.GetScreenSize()
        height = min(round(screen_height * 0.80), round(screen_width * 0.65), 1500)
        self.window.SetSize(round(height * 4 / 3), height)
        self.window.AddRenderer(self.scene)
        self.controls = vtk.vtkRenderWindowInteractor()
        self.controls.SetRenderWindow(self.window)
        self.controls.SetInteractorStyle(vtk.vtkInteractorStyleTrackballCamera())
        self.closed = False
        self.controls.AddObserver("ExitEvent", self._close)

        hdr = vtk.vtkHDRReader()
        hdr.SetFileName(str(environment))
        lighting = vtk.vtkTexture()
        lighting.SetInputConnection(hdr.GetOutputPort())
        lighting.SetColorModeToDirectScalars()
        lighting.InterpolateOn()
        lighting.MipmapOn()
        self.scene.UseImageBasedLightingOn()
        self.scene.SetEnvironmentTexture(lighting)

        by_mesh, _, has_explicit_motors = load_cad_components(directory)
        groups = {}
        for link in ElementTree.parse(directory / "hand_tree_only.urdf").findall("link"):
            lname = link.attrib["name"]
            group = vtk.vtkAssembly()
            groups[lname] = group
            self.scene.AddActor(group)
            for visual in link.findall("visual"):
                mesh = visual.find("geometry/mesh")
                path = directory / mesh.attrib["filename"]
                reader = vtk.vtkSTLReader()
                reader.SetFileName(str(path))
                reader.Update()
                raw_poly = reader.GetOutput()
                comp = by_mesh.get(path.name)
                mat_spec = motorhand_material_spec(
                    comp,
                    link_name=lname,
                    has_explicit_motor_parts=has_explicit_motors,
                )
                transform = np.eye(4)
                origin = visual.find("origin")
                if origin is not None:
                    rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
                    transform[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
                    transform[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
                transform[:3, :3] *= np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
                matrix = vtk.vtkMatrix4x4()
                matrix.DeepCopy(transform.ravel())
                pts_data = raw_poly.GetPoints()
                raw_verts = vtk_to_numpy(pts_data.GetData()) if pts_data is not None else np.zeros((0, 3))
                raw_faces = vtk_to_numpy(raw_poly.GetPolys().GetConnectivityArray()).reshape(-1, 3) if raw_poly.GetNumberOfPolys() else np.zeros((0, 3), dtype=np.int64)
                logo_mask = shell_logo_face_mask(raw_verts, raw_faces, comp)
                if logo_mask is not None and not logo_mask.all():
                    body_poly = _subset_polydata(pts_data, raw_faces[~logo_mask])
                    logo_poly = _subset_polydata(pts_data, raw_faces[logo_mask])
                    group.AddPart(_make_pbr_actor(body_poly, mat_spec, matrix))
                    group.AddPart(_make_pbr_actor(logo_poly, LOGO_WHITE, matrix))
                else:
                    group.AddPart(_make_pbr_actor(raw_poly, mat_spec, matrix))
        self.groups = groups
        self.matrices = []
        for name in link_names:
            matrix = vtk.vtkMatrix4x4()
            groups[name].SetUserMatrix(matrix)
            self.matrices.append(matrix)
        self.initial = True

    def _close(self, *_):
        self.closed = True

    def update(self, transforms):
        xyz = np.array([np.asarray(p.translation) for p in transforms])
        rotations = Rotation.from_quat([np.asarray(p.rotation) for p in transforms]).as_matrix()
        matrix = np.eye(4)
        for node, position, rotation in zip(self.matrices, xyz, rotations):
            matrix[:3, :3] = rotation
            matrix[:3, 3] = position
            node.DeepCopy(matrix.ravel())
        if self.initial:
            camera = self.scene.GetActiveCamera()
            camera.SetPosition(*self.camera_position)
            camera.SetViewUp(1, 0, 0)
            camera.ParallelProjectionOn()
            self.scene.ResetCamera()
            if self.fit_workspace:
                self.scene.ResetCameraScreenSpace(0.82)
            else:
                camera.Zoom(1.28)
            self.controls.Initialize()
            self.initial = False
        self.scene.ResetCameraClippingRange()
        self.window.Render()
        self.controls.ProcessEvents()

    def close(self):
        self.window.Finalize()
