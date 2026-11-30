"""Build the articulated SDF and GLB from the same geometry (Python 3.10+)."""

import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field


ROOT = Path(__file__).resolve().parent
MATERIALS = {
    "frame": ((0.04, 0.20, 0.24), 0.40, 0.45),
    "rubber": ((0.025, 0.030, 0.037), 0.00, 0.80),
    "fabric": ((0.065, 0.084, 0.101), 0.00, 0.91),
    "polymer": ((0.040, 0.051, 0.062), 0.00, 0.53),
    "alloy": ((0.46, 0.52, 0.57), 0.65, 0.38),
}
Y = (0, 1, 0)
Z = (0, 0, 1)


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def mul(v, scalar):
    return tuple(x * scalar for x in v)


def sub(a, b):
    return add(a, mul(b, -1))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def unit(vector):
    return mul(vector, 1 / math.sqrt(dot(vector, vector)))


def mix(a, b, t):
    return add(mul(a, 1 - t), mul(b, t))


def rotate_y(v, angle):
    x, y, z = v
    c, s = math.cos(angle), math.sin(angle)
    return (c * x + s * z, y, -s * x + c * z)


@dataclass
class Mesh:
    vertices: list = field(default_factory=list)
    normals: list = field(default_factory=list)
    triangles: list = field(default_factory=list)

    def vertex(self, point, normal):
        self.vertices.append(point)
        self.normals.append(normal)
        return len(self.vertices) - 1

    def surface(self, rows, close_rows=False, close_cols=False):
        height, width = len(rows), len(rows[0])
        for i in range(height if close_rows else height - 1):
            row, next_row = rows[i], rows[(i + 1) % height]
            for j in range(width if close_cols else width - 1):
                k = (j + 1) % width
                a, b, c, d = row[j], row[k], next_row[k], next_row[j]
                self.triangles.extend(((a, b, c), (a, c, d)))

    def box(self, center, size, bevel, pitch=0):
        """Project six subdivided faces onto a rounded box."""
        half = mul(size, 0.5)
        inner = tuple(h - bevel for h in half)
        for axis in range(3):
            u, v = (axis + 1) % 3, (axis + 2) % 3
            for sign in (-1, 1):
                rows = []
                offsets = [[-half[i], -inner[i] - bevel / 2, -inner[i],
                            inner[i], inner[i] + bevel / 2, half[i]] for i in (u, v)]
                for j in offsets[1][::sign]:
                    row = []
                    for i in offsets[0]:
                        face = [0, 0, 0]
                        face[axis], face[u], face[v] = sign * half[axis], i, j
                        nearest = tuple(max(-h, min(h, x)) for x, h in zip(face, inner))
                        normal = unit(sub(face, nearest))
                        point = add(nearest, mul(normal, bevel))
                        row.append(self.vertex(add(center, rotate_y(point, pitch)),
                                               rotate_y(normal, pitch)))
                    rows.append(row)
                self.surface(rows)

    def lathe(self, center, profile, sides=48):
        """Revolve a closed (axial Y, radial) profile around +Y."""
        rows = []
        for i, (y, radius) in enumerate(profile):
            before = profile[i - 1]
            after = profile[(i + 1) % len(profile)]
            tangent_in = unit(sub((y, radius), before))
            tangent_out = unit(sub(after, (y, radius)))
            axial, radial = unit(add(tangent_in, tangent_out))
            row = []
            for j in range(sides):
                angle = -math.tau * j / sides
                c, s = math.cos(angle), math.sin(angle)
                row.append(self.vertex(add(center, (radius * c, y, radius * s)),
                                       (axial * c, -radial, axial * s)))
            rows.append(row)
        self.surface(rows, close_rows=True, close_cols=True)

    def tube(self, path, radius, bend=0.035):
        points = [path[0]]
        for previous, corner, following in zip(path, path[1:], path[2:]):
            start_distance = min(bend, math.dist(previous, corner) * 0.45)
            end_distance = min(bend, math.dist(following, corner) * 0.45)
            start = add(corner, mul(unit(sub(previous, corner)), start_distance))
            end = add(corner, mul(unit(sub(following, corner)), end_distance))
            for i in range(7):
                t = i / 6
                points.append(mix(mix(start, corner, t), mix(corner, end, t), t))
        points.append(path[-1])
        rows = []
        tangents = []
        previous_u = None
        for i, point in enumerate(points):
            tangent = unit(sub(points[min(i + 1, len(points) - 1)], points[max(i - 1, 0)]))
            if previous_u is None:
                previous_u = Y if abs(dot(tangent, Y)) < 0.9 else Z
            u = unit(sub(previous_u, mul(tangent, dot(previous_u, tangent))))
            v = cross(tangent, u)
            row = []
            for j in range(20):
                angle = math.tau * j / 20
                normal = add(mul(u, math.cos(angle)), mul(v, math.sin(angle)))
                row.append(self.vertex(add(point, mul(normal, radius)), normal))
            rows.append(row)
            tangents.append(tangent)
            previous_u = u
        self.surface(rows, close_cols=True)
        for row, point, tangent, sign in zip(
            (rows[0], rows[-1]), (points[0], points[-1]), (tangents[0], tangents[-1]), (-1, 1)
        ):
            normal = mul(tangent, sign)
            center = self.vertex(point, normal)
            edge = [self.vertex(self.vertices[i], normal) for i in row][::sign]
            self.triangles.extend((center, a, b) for a, b in zip(edge, edge[1:] + edge[:1]))


@dataclass
class Part:
    meshes: dict = field(default_factory=dict)

    def use(self, material):
        return self.meshes.setdefault(material, Mesh())


@dataclass
class Collision:
    name: str
    shape: str
    center: tuple
    size: tuple
    rpy: tuple = (0, 0, 0)
    grip: float | None = None


@dataclass
class Link:
    name: str
    part: str
    offset: tuple
    mass: float
    moment: tuple
    com: tuple = (0, 0, 0)
    parent: str | None = None
    joint: str | None = None
    axis: tuple = Z
    damping: float = 0.0
    collisions: list = field(default_factory=list)
    yaw: float = 0.0


def box_moment(mass, size):
    x, y, z = size
    return tuple(mass * (a*a + b*b) / 12 for a, b in ((y, z), (x, z), (x, y)))


def wheel_part(radius, width, rear=False):
    part = Part()
    h = width / 2
    profile = [
        (-h, radius * 0.73), (-h, radius * 0.89), (-h * .87, radius * .96),
        (-h * .62, radius * .991), (-h * .30, radius),
        (h * .30, radius), (h * .62, radius * .991), (h * .87, radius * .96),
        (h, radius * .89), (h, radius * .73),
    ]
    part.use("rubber").lathe((0, 0, 0), profile)
    rim = part.use("alloy" if rear else "polymer")
    for sign in (-1, 1):
        edge = h * .94 * sign
        inner, outer = sorted((edge - sign * .008, edge + sign * .001))
        rim.lathe((0, 0, 0), [(inner, radius*.65), (inner, radius*.78),
                             (outer, radius*.78), (outer, radius*.65)])
    spokes = 5 if rear else 3
    for i in range(spokes):
        angle = math.tau * i / spokes
        rim.box(rotate_y((0, 0, radius*.43), angle),
                (radius*.24, width*.68, radius*.59), radius*.049, angle)
    part.use("polymer").tube([(0, -h*1.09, 0), (0, h*1.09, 0)], radius*.30)
    rim.tube([(0, -h*1.13, 0), (0, h*1.13, 0)], radius*.131)
    return part


def roller_link(name, part, offset, parent, radius, width, mass, grip, damping, contact_width=None):
    radial = mass * radius**2 / 2
    transverse = mass * (3 * radius**2 + width**2) / 12
    return Link(name, part, offset, mass, (transverse, radial, transverse),
                parent=parent, joint=name + "_joint", axis=Y, damping=damping,
                collisions=[Collision("tire", "cylinder", (0, 0, 0),
                                      (radius, width if contact_width is None else contact_width),
                                      (-math.pi/2, 0, 0), grip)])


def build_model(d):
    r, f = d["rear_wheel_diameter"]/2, d["front_wheel_diameter"]/2
    rw, fw = d["rear_wheel_width"], d["front_wheel_width"]
    ry, fy = d["rear_track"]/2, d["front_track"]/2
    pivot, trail = d["caster_pivot_x"], d["caster_trail"]
    pz = d["caster_pivot_height"]
    seat_w, seat_d, seat_z = d["seat_width"], d["seat_depth"], d["seat_height"]
    back_h, arm_z, handle_z = d["backrest_height"], d["armrest_height"], d["handle_height"]
    foot_z, foot_x = d["footrest_height"], d["footrest_front_x"]
    foot_depth = d["footplate_depth"]
    frame_y = min(seat_w/2 + .004, ry - rw/2 - .018)
    seat_base = seat_z - .040
    foot_center_x = foot_x - foot_depth/2
    foot_stem_x = foot_x - .135
    back_pitch, seat_pitch = -.205, -.034
    back_center = (-.009 + math.sin(back_pitch) * back_h/2, 0,
                   seat_z - .009 + math.cos(back_pitch) * back_h/2)
    body = Part()
    frame, fabric, trim = (body.use(material) for material in ("frame", "fabric", "polymer"))
    chassis_collisions = [
        Collision("seat", "box", (seat_d/2-.004, 0, seat_z-.020),
                  (seat_d, seat_w, .040), (0, seat_pitch, 0)),
        Collision("backrest", "box", back_center, (.038, seat_w, back_h), (0, back_pitch, 0)),
    ]
    for collision in chassis_collisions:
        fabric.box(collision.center, collision.size, .015, collision.rpy[1])
    # Longitudinal rails leave space around both sets of tires and the caster sweep.
    for side, sign in (("right", -1), ("left", 1)):
        y, arm_y = sign * frame_y, sign * (seat_w/2 + .032)
        frame.tube([(0, y, r), (.019, y, .243), (.129, y, .246),
                    (pivot-.036, y, pz+.027), (pivot, sign*fy, pz+.027)], .014)
        frame.tube([(-.017, y, .249), (-.014, y, seat_base),
                    (seat_d-.013, y, seat_base+.005), (pivot, sign*fy, pz+.034)], .015, .071)
        # Keep a straight Ø22 section on the CAD clamp axis.
        handle_y = sign * .185
        handle_tilt = math.tan(math.radians(10))
        handle_anchor = handle_z + .00720945
        frame.tube([(-.010, y, seat_base-.013), (-.038, y, seat_z+.144),
                    (-.103, handle_y, handle_z-.040),
                    (-.134, handle_y, handle_anchor + .016*handle_tilt),
                    (-.263, handle_y, handle_anchor - .113*handle_tilt)], .011, .020)
        trim.tube([(-.190, handle_y, handle_anchor-.040*handle_tilt),
                   (-.271, handle_y, handle_anchor-.121*handle_tilt)], .016)
        frame.tube([(-.031, y, arm_z-.072), (.074, arm_y, arm_z-.032), (.348, arm_y, arm_z-.032)], .0105)
        frame.tube([(.086, y, seat_base), (.253, arm_y, arm_z-.037)], .0105)
        arm = Collision(f"armrest_{side}", "box", (.197, arm_y, arm_z-.017), (.348, .054, .034))
        trim.box(arm.center, arm.size, .014)
        chassis_collisions.append(arm)
        body.use("alloy").tube([(0, sign*(ry-rw/2-.074), r), (0, sign*(ry-rw/2+.003), r)], .052)
        frame.tube([(pivot, sign*fy, pz+.046), (pivot, sign*fy, pz-.003)], .024)
        front_tilt = math.tan(math.radians(5))
        frame.tube([(pivot, sign*fy, pz+.057),
                    (.530, sign*.1975, .305 + (.59481-.530)*front_tilt),
                    (.609, sign*.1975, .305 + (.59481-.609)*front_tilt),
                    (foot_stem_x, y, .263), (foot_stem_x+.021, y, foot_z-.022),
                    (foot_center_x, sign*.117, foot_z-.022)], .011, .022)
        foot_width = min(seat_w/2-.012, .205)
        foot_y = sign * (foot_width / 2 + .010)
        foot = Collision(f"footplate_{side}", "box", (foot_center_x, foot_y, foot_z-.012),
                         (foot_depth, foot_width, .024), (0, -.065, 0))
        trim.box(foot.center, foot.size, .009, foot.rpy[1])
        chassis_collisions.append(foot)
        for i in range(4):
            trim.box((foot_center_x+(i-1.5)*foot_depth*.19, foot_y, foot_z+.001+(i-1.5)*.002),
                     (.011, foot_width-.036, .007), .002, -.065)
        frame.tube([(.020, sign*(frame_y-.024), .224), (-.116, sign*(frame_y-.024), .142),
                    (-.220, sign*(frame_y-.024), .055)], .010)
    for x, z in ((.065, .246), (seat_d-.052, seat_base-.012)):
        frame.tube([(x, -frame_y, z), (x, frame_y, z)], .013)
    for sign in (-1, 1):
        frame.tube([(.295, sign*frame_y, .258), (.304, -sign*frame_y, seat_base-.013)], .010)
    frame.tube([(-.054, -frame_y, seat_z+.240), (-.054, frame_y, seat_z+.240)], .010)

    fork = Part()
    axle_z = f - pz
    prong_y = fw/2 + .009
    crown = pz - (2*f + .022)
    fork.use("alloy").tube([(0, 0, .009), (0, 0, -crown)], .012)
    fork.use("frame").box((0, 0, -crown), (.040, 2*prong_y+.012, .020), .007)
    for sign in (-1, 1):
        y = sign*prong_y
        fork.use("frame").tube([(0, y, -crown+.001), (-trail*.45, y, axle_z+.050),
                               (-trail, y, axle_z)], .008, .025)
        fork.use("alloy").tube([(-trail, y-sign*.007, axle_z),
                               (-trail, y+sign*.008, axle_z)], .011)
    parts = {"body": body, "rear_wheel": wheel_part(r, rw, rear=True),
             "front_wheel": wheel_part(f, fw), "fork": fork, "anti_tip": wheel_part(.032, .026)}
    links = [Link("base_link", "body", (0, 0, 0), 22.0,
                  box_moment(22, (.58, .43, .54)), (.184, 0, .325),
                  collisions=chassis_collisions)]
    for side, sign in (("left", 1), ("right", -1)):
        links.append(roller_link(f"rear_{side}_wheel", "rear_wheel", (0, sign*ry, r),
                                 "base_link", r, rw, 2.3, 1.0, .015))
        links[-1].axis = (0, -1, 0)  # Keep the simulation's existing drive-joint sign.
        fork_name = f"front_{side}_fork"
        links.append(Link(fork_name, "fork", (pivot, sign*fy, pz), .38,
                          box_moment(.38, (.060, .083, pz-f)),
                          (-trail*.57, 0, axle_z*.5), "base_link",
                          f"front_{side}_swivel_joint", Z, .012))
        links.append(roller_link(f"front_{side}_wheel", "front_wheel", (-trail, 0, axle_z),
                                 fork_name, f, fw, .68, .02, .004, contact_width=fw*.35))
        links.append(roller_link(f"anti_tip_{side}_roller", "anti_tip",
                                 (-.220, sign*(frame_y-.024), .055),
                                 "base_link", .032, .026, .08, .6, .003))
    add_lidars(parts, links)
    return parts, links


def read_cad_mesh(name):
    mesh = Mesh()
    path = ROOT / "meshes" / f"{name}_alloy.obj"
    with path.open(encoding="ascii") as stream:
        for line in stream:
            fields = line.split()
            if fields and fields[0] in {"v", "vn"}:
                target = mesh.vertices if fields[0] == "v" else mesh.normals
                target.append(tuple(map(float, fields[1:])))
            elif fields and fields[0] == "f":
                mesh.triangles.append(tuple(int(index.split("/")[0])-1 for index in fields[1:]))
    return Part({"alloy": mesh})


def add_lidars(parts, links):
    extrinsics = json.loads((ROOT / "sensors/lidar-extrinsics.json").read_text(encoding="utf-8"))
    poses = extrinsics["after_T_world_from_sensor"]
    parts["lidar_mounts"] = read_cad_mesh("lidar_mounts")
    mast_x, mast_z = -.163677, 1.346034
    mount_collisions = [
        Collision("mast_top", "box", (mast_x, 0, mast_z-.002), (.040, .395, .004)),
        *(Collision(f"mast_{side}", "box", (mast_x, y, 1.144), (.040, .008, .400))
          for side, y in (("left", .195), ("right", -.195))),
    ]
    links.append(Link("lidar_mounts", "lidar_mounts", (0, 0, 0), 1.4,
                      box_moment(1.4, (.45, .50, .72)), (.10, 0, .88),
                      parent="base_link", collisions=mount_collisions))
    for name, key, mass, radius, height in (
        ("lidar_16_link", "lidar_3d", .75, .045, .060),
        ("scan_left_link", "scan_left", .15, .022, .042),
        ("scan_right_link", "scan_right", .15, .022, .042),
    ):
        matrix = poses[key]
        position = tuple(row[3] for row in matrix[:3])
        yaw = math.atan2(matrix[1][0], matrix[0][0])
        part = read_cad_mesh(name)
        enclosure = part.use("polymer")
        enclosure.tube([(0, 0, -height/2), (0, 0, height/2)], radius)
        # Join the CAD plates to the optical-center cylinder.
        big = key == "lidar_3d"
        plate_bottom = -.0975 if big else -.0595
        enclosure.tube([(0, 0, plate_bottom), (0, 0, -height/2+.001)], .028 if big else .011)
        parts[name] = part
        links.append(Link(name, name, position, mass,
                          box_moment(mass, (2*radius, 2*radius, height)),
                          parent="base_link", yaw=yaw,
                          collisions=[Collision("housing", "cylinder", (0, 0, 0), (radius, height))]))


def values(vector):
    return " ".join(f"{value:.8g}" for value in vector)


def element(parent, tag, content=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if content is not None:
        node.text = str(content)
    return node


def save_xml(root, filename):
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(ROOT / filename, encoding="utf-8", xml_declaration=True)


def write_sdf(parts, links):
    sdf = ET.Element("sdf", version="1.9")
    model = element(sdf, "model", name="wheelchair", canonical_link="base_link")
    element(model, "self_collide", "false")
    for link in links:
        node = element(model, "link", name=link.name)
        pose_attrs = {"relative_to": link.parent} if link.parent else {}
        element(node, "pose", values((*link.offset, 0, 0, link.yaw)), **pose_attrs)
        inertial = element(node, "inertial")
        element(inertial, "pose", values((*link.com, 0, 0, 0)))
        element(inertial, "mass", link.mass)
        inertia = element(inertial, "inertia")
        for key, value in zip(("ixx", "iyy", "izz"), link.moment):
            element(inertia, key, f"{value:.8g}")
        for key in ("ixy", "ixz", "iyz"):
            element(inertia, key, 0)
        for material in parts[link.part].meshes:
            visual = element(node, "visual", name=material)
            geometry = element(visual, "geometry")
            mesh = element(geometry, "mesh")
            element(mesh, "uri", f"meshes/{link.part}_{material}.obj")
            color, metal, roughness = MATERIALS[material]
            appearance = element(visual, "material")
            element(appearance, "ambient", values((*color, 1)))
            element(appearance, "diffuse", values((*color, 1)))
            workflow = element(element(appearance, "pbr"), "metal")
            element(workflow, "metalness", metal)
            element(workflow, "roughness", roughness)
        for collider in link.collisions:
            node_collision = element(node, "collision", name=collider.name)
            element(node_collision, "pose", values((*collider.center, *collider.rpy)))
            shape = element(element(node_collision, "geometry"), collider.shape)
            if collider.shape == "box":
                element(shape, "size", values(collider.size))
            else:
                radius, length = collider.size
                element(shape, "radius", radius)
                element(shape, "length", length)
                if collider.grip is not None:
                    friction = element(element(node_collision, "surface"), "friction")
                    ode = element(friction, "ode")
                    element(ode, "mu", collider.grip)
                    element(ode, "mu2", collider.grip)
        if link.parent:
            joint = element(model, "joint", name=link.joint or f"{link.name}_joint",
                            type="revolute" if link.joint else "fixed")
            element(joint, "parent", link.parent)
            element(joint, "child", link.name)
            if link.joint:
                axis = element(joint, "axis")
                element(axis, "xyz", values(link.axis))
                element(element(axis, "dynamics"), "damping", link.damping)
    save_xml(sdf, "model.sdf")
    config = ET.Element("model")
    element(config, "name", "Wheelchair")
    element(config, "version", "0.1.0")
    element(config, "sdf", "model.sdf", version="1.9")
    element(config, "description", "Simplified articulated wheelchair reconstructed from depth scans.")
    save_xml(config, "model.config")


def write_obj(parts):
    meshes = ROOT / "meshes"
    meshes.mkdir(exist_ok=True)
    with (meshes / "wheelchair.mtl").open("w", encoding="ascii", newline="\n") as output:
        for name, (color, _, _) in MATERIALS.items():
            output.write(f"newmtl {name}\nKa {values(color)}\nKd {values(color)}\n\n")
    for name, part in parts.items():
        for material, mesh in part.meshes.items():
            with (meshes / f"{name}_{material}.obj").open("w", encoding="ascii", newline="\n") as output:
                output.write(f"# Generated by generate_model.py\nmtllib wheelchair.mtl\nusemtl {material}\ns 1\n")
                output.writelines(f"v {values(point)}\n" for point in mesh.vertices)
                output.writelines(f"vn {values(normal)}\n" for normal in mesh.normals)
                for triangle in mesh.triangles:
                    output.write("f " + " ".join(f"{i+1}//{i+1}" for i in triangle) + "\n")


def write_urdf(parts, links):
    robot = ET.Element("robot", {"name": "wheelchair_geometry",
                                 "xmlns:xacro": "http://www.ros.org/wiki/xacro"})
    robot.append(ET.Comment("Generated by models/wheelchair/generate_model.py."))
    base_height = .13
    element(robot, "link", name="base_footprint")
    root_joint = element(robot, "joint", name="base_link_joint", type="fixed")
    element(root_joint, "parent", link="base_footprint")
    element(root_joint, "child", link="base_link")
    element(root_joint, "origin", xyz=values((0, 0, base_height)))
    for material, (color, _, _) in MATERIALS.items():
        node = element(robot, "material", name=material)
        element(node, "color", rgba=values((*color, 1)))

    for link in links:
        node = element(robot, "link", name=link.name)
        visual_shift = (0, 0, -base_height) if link.name == "base_link" else (0, 0, 0)
        # The virtual lidars use bit 1. Keep the chassis visible to the GUI
        # and invisible to its own scans, including returns from the seat frame.
        extension = element(robot, "gazebo", reference=link.name)
        element(element(extension, "visual"), "visibility_flags", 2)
        for material in parts[link.part].meshes:
            visual = element(node, "visual")
            element(visual, "origin", xyz=values(visual_shift))
            mesh = f"package://autowheel_description/models/wheelchair/meshes/{link.part}_{material}.obj"
            element(element(visual, "geometry"), "mesh", filename=mesh)
            element(visual, "material", name=material)
        inertial = element(node, "inertial")
        element(inertial, "origin", xyz=values(add(link.com, visual_shift)))
        element(inertial, "mass", value=str(link.mass))
        element(inertial, "inertia", ixx=f"{link.moment[0]:.8g}", iyy=f"{link.moment[1]:.8g}",
                izz=f"{link.moment[2]:.8g}", ixy="0", ixz="0", iyz="0")
        for collider in link.collisions:
            # The URDF converter uses unnamed collisions for link-level tire friction.
            collision = element(node, "collision")
            element(collision, "origin", xyz=values(add(collider.center, visual_shift)),
                    rpy=values(collider.rpy))
            geometry = element(collision, "geometry")
            if collider.shape == "box":
                element(geometry, "box", size=values(collider.size))
            else:
                radius, length = collider.size
                element(geometry, "cylinder", radius=str(radius), length=str(length))
                if collider.grip is not None:
                    gazebo = element(robot, "gazebo", reference=link.name)
                    element(gazebo, "mu1", collider.grip)
                    element(gazebo, "mu2", collider.grip)
        if link.parent:
            joint = element(robot, "joint", name=link.joint or f"{link.name}_joint",
                            type="continuous" if link.joint else "fixed")
            element(joint, "parent", link=link.parent)
            element(joint, "child", link=link.name)
            shift = (0, 0, -base_height) if link.parent == "base_link" else (0, 0, 0)
            element(joint, "origin", xyz=values(add(link.offset, shift)), rpy=values((0, 0, link.yaw)))
            if link.joint:
                element(joint, "axis", xyz=values(link.axis))
                element(joint, "dynamics", damping=str(link.damping))
    save_xml(robot, "../../urdf/wheelchair_geometry.urdf.xacro")


def write_glb(parts, links):
    binary = bytearray()
    views, accessors = [], []

    def accessor(items, fmt, component, kind, target=None, bounds=False):
        binary.extend(b"\0" * (-len(binary) % 4))
        offset = len(binary)
        pack = struct.Struct("<" + fmt).pack
        for item in items:
            binary.extend(pack(*item))
        view = {"buffer": 0, "byteOffset": offset, "byteLength": len(binary) - offset}
        if target:
            view["target"] = target
        data = {"bufferView": len(views), "componentType": component,
                "count": len(items), "type": kind}
        if bounds:
            columns = list(zip(*items))
            data["min"] = [min(column) for column in columns]
            data["max"] = [max(column) for column in columns]
        views.append(view)
        accessors.append(data)
        return len(accessors) - 1

    materials = [
        {"name": name, "pbrMetallicRoughness": {"baseColorFactor": [*color, 1],
                                               "metallicFactor": metal, "roughnessFactor": roughness}}
        for name, (color, metal, roughness) in MATERIALS.items()
    ]
    meshes = []
    for name, part in parts.items():
        primitives = []
        for material, mesh in part.meshes.items():
            indices = [(i,) for triangle in mesh.triangles for i in triangle]
            primitives.append({
                "attributes": {
                    "POSITION": accessor(mesh.vertices, "fff", 5126, "VEC3", 34962, bounds=True),
                    "NORMAL": accessor(mesh.normals, "fff", 5126, "VEC3", 34962),
                },
                "indices": accessor(indices, "H", 5123, "SCALAR", 34963),
                "material": list(MATERIALS).index(material),
            })
        meshes.append({"name": name, "primitives": primitives})
    # Convert the ROS Z-up coordinate system into glTF's Y-up coordinate system.
    nodes = [{"name": "wheelchair", "rotation": [-math.sqrt(.5), 0, 0, math.sqrt(.5)], "children": [1]}]
    node_index = {}
    for link in links:
        node_index[link.name] = len(nodes)
        if link.parent:
            nodes[node_index[link.parent]].setdefault("children", []).append(len(nodes))
        node = {"name": link.name, "translation": link.offset, "mesh": list(parts).index(link.part)}
        if link.yaw:
            node["rotation"] = [0, 0, math.sin(link.yaw/2), math.cos(link.yaw/2)]
        nodes.append(node)

    animation = {"name": "Wheel and caster articulation", "channels": [], "samplers": []}
    times = accessor([(i*.25,) for i in range(17)], "f", 5126, "SCALAR", bounds=True)
    for link in links:
        if not link.joint or link.name.startswith("anti_tip_"):
            continue
        rotations = []
        for i in range(17):
            t = i / 16
            angle = math.tau * t
            if link.axis == Z:
                phase = 0 if "_left_" in link.name else math.pi
                angle = .75 * math.sin(2 * math.pi * t + phase)
            rotations.append((*mul(link.axis, math.sin(angle/2)), math.cos(angle/2)))
        index = accessor(rotations, "ffff", 5126, "VEC4")
        animation["channels"].append({"sampler": len(animation["samplers"]),
                                      "target": {"node": node_index[link.name], "path": "rotation"}})
        animation["samplers"].append({"input": times, "output": index, "interpolation": "LINEAR"})

    binary.extend(b"\0" * (-len(binary) % 4))
    document = {
        "asset": {"version": "2.0", "generator": "generate_model.py"},
        "scene": 0, "scenes": [{"name": "Wheelchair", "nodes": [0]}],
        "nodes": nodes, "meshes": meshes, "materials": materials,
        "animations": [animation],
        "buffers": [{"byteLength": len(binary)}], "bufferViews": views, "accessors": accessors,
    }
    metadata = json.dumps(document, separators=(",", ":")).encode("utf-8")
    metadata += b" " * (-len(metadata) % 4)
    with (ROOT / "wheelchair.glb").open("wb") as output:
        output.write(struct.pack("<4sII", b"glTF", 2, 28 + len(metadata) + len(binary)))
        output.write(struct.pack("<I4s", len(metadata), b"JSON"))
        output.write(metadata)
        output.write(struct.pack("<I4s", len(binary), b"BIN\0"))
        output.write(binary)


def load_dimensions():
    return {key: value / 1000 for key, value in
            json.loads((ROOT / "dimensions.json").read_text(encoding="utf-8")).items()}


def main():
    parts, links = build_model(load_dimensions())
    write_obj(parts)
    write_sdf(parts, links)
    write_glb(parts, links)
    write_urdf(parts, links)


if __name__ == "__main__":
    main()
