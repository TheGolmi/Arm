"""Loading a URDF (e.g. exported from CAD) as a MuJoCo arm model.

MuJoCo reads URDF natively, but CAD-exported URDFs usually need a few fixes
first, which this module makes on a copy of the XML (your file is never
changed):

* **Mesh paths.** ROS-style ``package://my_arm/meshes/link1.STL`` paths only
  mean something inside a ROS workspace. They're resolved here the way a ROS
  package is laid out (a folder called ``my_arm`` above the URDF, or the
  URDF's parent folder), or from ``arm: mesh_dir`` in sim_world.yaml.
* **Visual geometry.** MuJoCo's URDF import throws away ``<visual>``
  elements by default and draws the ``<collision>`` shapes instead. We keep
  the visuals (they're what the camera should see) and hide the collision
  shapes wherever a link has a visual.
* **Fixed links.** MuJoCo merges links attached with fixed joints into their
  parent. We keep them, so a ``camera_link`` can carry the camera.
* **Unsupported meshes.** MuJoCo loads STL, OBJ and MSH, not COLLADA
  (.dae). An unsupported *visual* mesh is dropped (the collision shape is
  drawn instead) with a note, rather than refusing to start.
* **Unset limits.** Exporters write ``lower="0" upper="0"`` when no limits
  were set; such joints are loaded as unlimited.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

from armsim.config import MESH_FORMATS

#: The render group MuJoCo shows by default is 0-2; collision shapes that
#: have a visual twin go in group 3, so the viewer and camera don't draw them.
HIDDEN_GROUP = 3


class UrdfError(ValueError):
    pass


def resolve_mesh_path(filename: str, urdf_path: Path, mesh_dir: Path | None) -> Path | None:
    """Find the file a URDF ``<mesh filename=...>`` refers to, or None."""
    urdf_dir = urdf_path.resolve().parent
    filename = filename.strip().replace("\\", "/")  # paths written on Windows
    name = filename.rsplit("/", 1)[-1]
    candidates: list[Path] = []
    if filename.startswith("package://"):
        package, _, inside = filename[len("package://"):].partition("/")
        for ancestor in [urdf_dir, *urdf_dir.parents]:
            if ancestor.name == package:
                candidates.append(ancestor / inside)
        # The usual layout: <package>/urdf/arm.urdf next to <package>/meshes/.
        candidates += [urdf_dir.parent / inside, urdf_dir / inside]
    elif filename.startswith("file://"):
        candidates.append(Path(filename[len("file://"):]))
    else:
        path = Path(filename).expanduser()
        candidates.append(path if path.is_absolute() else urdf_dir / path)
    if mesh_dir is not None and name:
        candidates = [mesh_dir / name, *candidates]
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    # Last resort: a uniquely named file anywhere near the URDF.
    search_root = mesh_dir or urdf_dir.parent
    matches = [p for p in search_root.rglob(name) if p.is_file()] if name else []
    return matches[0].resolve() if len(matches) == 1 else None


def load_urdf(urdf_path: Path, mesh_dir: Path | None = None) -> tuple[mujoco.MjSpec, list[str]]:
    """Parse ``urdf_path`` into an MjSpec. Returns the spec and notes for the user.

    Raises:
        UrdfError: the file isn't usable (with a message saying why).
    """
    try:
        tree = ET.parse(urdf_path)
    except (OSError, ET.ParseError) as exc:
        raise UrdfError(f"cannot read {urdf_path}: {exc}") from exc
    robot = tree.getroot()
    if robot.tag != "robot":
        raise UrdfError(f"{urdf_path} is not a URDF (top-level element is <{robot.tag}>)")

    notes: list[str] = []
    missing: list[str] = []
    for link in robot.iter("link"):
        for kind in ("visual", "collision"):
            for element in list(link.findall(kind)):
                mesh = element.find("geometry/mesh")
                if mesh is None:
                    continue
                filename = mesh.get("filename", "")
                path = resolve_mesh_path(filename, urdf_path, mesh_dir)
                if path is None:
                    missing.append(f"{filename} (link '{link.get('name')}')")
                    continue
                if path.suffix.lower() not in MESH_FORMATS:
                    link.remove(element)
                    notes.append(
                        f"link '{link.get('name')}': MuJoCo can't load {path.suffix} meshes, "
                        f"so its {kind} mesh {path.name} was skipped "
                        "(convert it to STL or OBJ to use it)"
                    )
                    continue
                mesh.set("filename", str(path))
    if missing:
        raise UrdfError(
            "these meshes in the URDF can't be found:\n    "
            + "\n    ".join(missing)
            + "\n  Set `arm: mesh_dir:` in sim_world.yaml to the folder that contains them."
        )

    # lower="0" upper="0" is how exporters say "limits not set". MuJoCo would
    # warn and ignore them; make the joint continuous (unlimited) up front.
    for joint in robot.iter("joint"):
        limit = joint.find("limit")
        if joint.get("type") == "revolute" and limit is not None:
            try:
                unset = float(limit.get("lower", "0")) >= float(limit.get("upper", "0"))
            except ValueError:  # e.g. an unexpanded xacro "${pi/2}": MuJoCo will say
                continue
            if unset:
                joint.set("type", "continuous")

    # Compiler options, in MuJoCo's URDF extension element.
    extension = robot.find("mujoco")
    if extension is None:
        extension = ET.SubElement(robot, "mujoco")
    compiler = extension.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(extension, "compiler")
    compiler.set("discardvisual", "false")  # keep <visual> geometry
    compiler.set("fusestatic", "false")     # keep fixed links (camera_link...)
    compiler.set("strippath", "false")      # we resolved the paths ourselves
    compiler.set("balanceinertia", "true")  # CAD inertias are often slightly invalid
    # Massless moving links won't compile; give them a token mass and inertia.
    for option, value in (("boundmass", "0.001"), ("boundinertia", "1e-7")):
        if compiler.get(option) is None:
            compiler.set(option, value)

    try:
        spec = mujoco.MjSpec.from_string(ET.tostring(robot, encoding="unicode"))
    except Exception as exc:  # mujoco raises its own error types
        raise UrdfError(f"MuJoCo could not read {urdf_path}: {exc}") from exc

    _hide_collision_twins(spec)
    for link in robot.iter("link"):
        if link.find("visual") is None and link.find("collision") is None:
            continue
        body = spec.body(link.get("name", ""))
        if body is not None and not list(body.geoms):
            notes.append(f"link '{link.get('name')}' has no loadable geometry (invisible)")
    return spec, notes


def _hide_collision_twins(spec: mujoco.MjSpec) -> None:
    """Hide collision shapes of links that also have visual geometry.

    MuJoCo's URDF import marks visual geoms as non-colliding (contype and
    conaffinity 0). Both kinds are drawn by default; for a link that has
    both, only the visual one should appear in the viewer and the camera.
    """
    by_body: dict[str, list[mujoco.MjsGeom]] = {}
    for geom in spec.geoms:
        by_body.setdefault(geom.parent.name, []).append(geom)
    for geoms in by_body.values():
        if not any(g.contype == 0 and g.conaffinity == 0 for g in geoms):
            continue  # no visual geometry: keep drawing the collision shapes
        for geom in geoms:
            if geom.contype != 0 or geom.conaffinity != 0:
                geom.group = HIDDEN_GROUP
