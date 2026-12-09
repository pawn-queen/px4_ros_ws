"""Static Gazebo collision geometry used only to score offline predictions."""

import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def bounds_overlap(low, high, other_low, other_high, tolerance=0.):
    return all(a <= d + tolerance and c <= b + tolerance
               for a, b, c, d in zip(low, high, other_low, other_high))


def horizontal_gap(low, high, other_low, other_high):
    return math.hypot(*(max(0., a - d, c - b)
                        for a, b, c, d in zip(low[:2], high[:2], other_low[:2], other_high[:2])))


def clip_polygon(polygon, axis, limit, keep_above):
    result = []
    for start, end in zip(polygon, polygon[1:] + polygon[:1]):
        start_in = start[axis] >= limit if keep_above else start[axis] <= limit
        end_in = end[axis] >= limit if keep_above else end[axis] <= limit
        if start_in:
            result.append(start)
        if start_in != end_in:
            fraction = (limit - start[axis]) / (end[axis] - start[axis])
            result.append(tuple(a + fraction * (b - a) for a, b in zip(start, end)))
    return result


def clip_bounds(polygon, low, high):
    for axis, (minimum, maximum) in enumerate(zip(low, high)):
        polygon = clip_polygon(polygon, axis, minimum, True)
        polygon = clip_polygon(polygon, axis, maximum, False)
    return polygon


def point_segment_distance(point, start, end):
    x, y = end[0] - start[0], end[1] - start[1]
    squared = x*x + y*y
    fraction = 0. if squared == 0. else max(0., min(1.,
        ((point[0] - start[0])*x + (point[1] - start[1])*y) / squared))
    return math.hypot(point[0] - start[0] - fraction*x, point[1] - start[1] - fraction*y)


def triangle_intersects(triangle, low, high, reference_low, reference_high, radius):
    clipped = clip_bounds(triangle, low, high)
    if not clipped:
        return False
    if not radius or clip_bounds(clipped, reference_low[:2], reference_high[:2]):
        return True
    if any(horizontal_gap(point, point, reference_low, reference_high) <= radius for point in clipped):
        return True
    # With disjoint convex polygons a closest pair includes a vertex of at least one.
    return any(point_segment_distance((x, y), start, end) <= radius
               for x in (reference_low[0], reference_high[0])
               for y in (reference_low[1], reference_high[1])
               for start, end in zip(clipped, clipped[1:] + clipped[:1]))


def vector(text, size, description):
    result = tuple(float(component) for component in text.split())
    if len(result) != size or not all(math.isfinite(component) for component in result):
        raise ValueError(f"invalid {description}")
    return result


def translated(origin, pose):
    if pose is None:
        return origin
    values = vector(pose.text or "", 6, "collision pose")
    if pose.attrib or any(values[3:]):
        raise ValueError("collision truth requires resolved, unrotated SDF geometry")
    return tuple(a + b for a, b in zip(origin, values[:3]))


class CollisionMesh:
    def __init__(self, source, origin, scale):
        from vtkmodules.vtkCommonDataModel import vtkStaticCellLocator
        from vtkmodules.vtkIOGeometry import vtkSTLReader

        if source.suffix.lower() != ".stl":
            raise ValueError(f"unsupported collision mesh: {source}")
        reader = vtkSTLReader()
        reader.SetFileName(str(source))
        reader.Update()
        self.data = reader.GetOutput()
        if not self.data.GetNumberOfCells():
            raise ValueError(f"empty collision mesh: {source}")
        self.origin, self.scale = origin, scale
        self.locator = vtkStaticCellLocator()
        self.locator.SetDataSet(self.data)
        self.locator.BuildLocator()

    def intersects(self, low, high, reference_low, reference_high, radius):
        from vtkmodules.vtkCommonCore import vtkIdList
        from vtkmodules.vtkCommonDataModel import vtkGenericCell

        bounds = [(value - origin) / scale
                  for a, b, origin, scale in zip(low, high, self.origin, self.scale)
                  for value in (a, b)]
        candidates = vtkIdList()
        self.locator.FindCellsWithinBounds(bounds, candidates)
        cell = vtkGenericCell()
        for index in range(candidates.GetNumberOfIds()):
            self.data.GetCell(candidates.GetId(index), cell)
            if cell.GetNumberOfPoints() != 3:
                raise ValueError("nontriangular collision STL cell")
            triangle = [tuple(origin + value*scale
                              for value, origin, scale in zip(cell.GetPoints().GetPoint(j),
                                                              self.origin, self.scale))
                        for j in range(3)]
            if triangle_intersects(triangle, low, high, reference_low, reference_high, radius):
                return True
        return False


class StaticCollisionTruth:
    """Volume truth for solid primitives, triangle contact truth for static STLs."""

    def __init__(self, world, models):
        self.world, self.models = Path(world).resolve(), Path(models).resolve()
        self.files, self.primitives, self.meshes, self.mesh_geometry = {}, [], [], []
        scene = self._xml(self.world).find("world")
        if scene is None:
            raise ValueError("SDF collision truth requires a world")
        self._walk(scene, (0., 0., 0.), self.world, (self.world,), True)
        if not self.primitives and not self.meshes:
            raise ValueError("SDF collision truth is empty")

    def _digest(self, path):
        if path not in self.files:
            self.files[path] = hashlib.sha256(path.read_bytes()).hexdigest()

    def _xml(self, path):
        self._digest(path)
        return ET.parse(path).getroot()

    def fingerprint(self):
        # Lights, physics and model names do not define independent obstacle layouts.
        planes, solids = [], []
        for low, high, radius in self.primitives:
            if math.isinf(high[0]):
                planes.append(low[2])
            else:
                solids.append((low, high, radius))
        layout = (sorted(set(planes)), sorted(set(solids)), sorted(set(self.mesh_geometry)))
        return hashlib.sha256(json.dumps(layout, allow_nan=False).encode()).hexdigest()

    def _model(self, model, origin, source, ancestry, inherited_static, override_pose=False):
        if model is None:
            raise ValueError(f"included SDF model is missing: {source}")
        if not override_pose:
            origin = translated(origin, model.find("pose"))
        static = model.findtext("static", "true" if inherited_static else "false") in ("true", "1")
        for link in model.findall("link"):
            collisions = link.findall("collision")
            if not collisions:
                continue
            if not static:
                raise ValueError("dynamic SDF collisions cannot be scored against static truth")
            link_origin = translated(origin, link.find("pose"))
            for collision in collisions:
                self._geometry(collision.find("geometry"), translated(link_origin, collision.find("pose")), source)
        self._walk(model, origin, source, ancestry, static)

    def _walk(self, element, origin, source, ancestry, inherited_static):
        for include in element.findall("include"):
            uri = include.findtext("uri", "")
            if not uri.startswith("model://"):
                raise ValueError(f"unsupported collision model URI: {uri}")
            directory = self.models / uri.removeprefix("model://")
            name = self._xml(directory / "model.config").findtext("sdf")
            if not name:
                raise ValueError(f"missing collision model declaration: {directory}")
            sdf = (directory / name).resolve()
            if sdf in ancestry:
                raise ValueError(f"cyclic collision model include: {sdf}")
            model = self._xml(sdf).find("model")
            pose = include.find("pose")
            self._model(model, translated(origin, pose), sdf, ancestry + (sdf,), False, pose is not None)
        for model in element.findall("model"):
            # Root models in SDF default to dynamic; nested models inherit their parent.
            static = inherited_static and element.tag != "world"
            self._model(model, origin, source, ancestry, static)

    def _geometry(self, geometry, origin, source):
        if geometry is None or len(geometry) != 1:
            raise ValueError("missing or ambiguous collision geometry")
        shape = geometry[0]
        if shape.tag == "mesh":
            uri = shape.findtext("uri", "")
            scale = vector(shape.findtext("scale", "1 1 1"), 3, "collision mesh scale")
            if not uri or any(value <= 0. for value in scale):
                raise ValueError("missing or invalid collision mesh URI/scale")
            parent = self.models if uri.startswith("model://") else source.parent
            mesh = (parent / uri.removeprefix("model://").removeprefix("file://")).resolve()
            self._digest(mesh)
            self.meshes.append(CollisionMesh(mesh, origin, scale))
            self.mesh_geometry.append((self.files[mesh], origin, scale))
            return
        if shape.tag == "plane":
            if vector(shape.findtext("normal", ""), 3, "collision plane") != (0., 0., 1.):
                raise ValueError("unsupported static collision plane normal")
            # Gazebo's collision plane is infinite, regardless of the rendered plane size.
            radius, half = 0., (math.inf, math.inf, 0.)
        elif shape.tag == "box":
            radius = 0.
            half = tuple(value/2. for value in vector(shape.findtext("size", ""), 3, "collision box"))
            if any(value <= 0. for value in half):
                raise ValueError("invalid collision box size")
        elif shape.tag == "cylinder":
            radius = float(shape.findtext("radius", "nan"))
            length = float(shape.findtext("length", "nan"))
            if not all(math.isfinite(value) and value > 0. for value in (radius, length)):
                raise ValueError("invalid collision cylinder dimensions")
            half = (0., 0., length/2.)
        else:
            raise ValueError(f"unsupported static collision geometry: {shape.tag}")
        low = tuple(value - extent for value, extent in zip(origin, half))
        high = tuple(value + extent for value, extent in zip(origin, half))
        self.primitives.append((low, high, radius))

    def intersects(self, low, high, reference_low=None, reference_high=None, radius=0.):
        ref_low, ref_high = (low, high) if reference_low is None else (reference_low, reference_high)
        for shape_low, shape_high, shape_radius in self.primitives:
            if (low[2] <= shape_high[2] and shape_low[2] <= high[2]
                    and horizontal_gap(ref_low, ref_high, shape_low, shape_high) <= radius + shape_radius):
                return True
        return any(mesh.intersects(low, high, ref_low, ref_high, radius) for mesh in self.meshes)
