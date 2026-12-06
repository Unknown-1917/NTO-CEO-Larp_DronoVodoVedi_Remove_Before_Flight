"""Генераторы SDF-моделей: опора, изолятор, пролёт с проводами, маркер, мир."""

from __future__ import annotations

import math
from typing import Iterable, Sequence

from . import tower_spec as TS

Vec = Sequence[float]


# --------------------------------------------------------------------------- #
# Примитивы
# --------------------------------------------------------------------------- #
def pose_str(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0) -> str:
    return " ".join(f"{v:.5f}" for v in (x, y, z, roll, pitch, yaw))


class Material:
    def __init__(self, rgb, specular: float = 0.1, emissive: float = 0.0):
        self.rgb = rgb
        self.specular = specular
        self.emissive = emissive

    def lines(self, ind: str):
        r, g, b = self.rgb
        out = [
            f"{ind}<material>",
            f"{ind}  <ambient>{r:.4f} {g:.4f} {b:.4f} 1</ambient>",
            f"{ind}  <diffuse>{r:.4f} {g:.4f} {b:.4f} 1</diffuse>",
            f"{ind}  <specular>{self.specular:.3f} {self.specular:.3f} {self.specular:.3f} 1</specular>",
        ]
        if self.emissive > 0:
            out.append(
                f"{ind}  <emissive>{r * self.emissive:.4f} {g * self.emissive:.4f} {b * self.emissive:.4f} 1</emissive>"
            )
        out.append(f"{ind}</material>")
        return out


STEEL = Material(TS.STEEL_RGB, specular=0.30)
STEEL_DARK = Material(TS.STEEL_DARK_RGB, specular=0.30)
GRAY_PLATE = Material(TS.GRAY_PLATE_RGB, specular=0.20)
BLUE = Material(TS.BLUE_RGB, specular=0.05, emissive=0.15)
WIRE = Material(TS.WIRE_RGB, specular=0.15)
METAL_CAP = Material((0.55, 0.56, 0.58), specular=0.4)


def _sub(a: Vec, b: Vec):
    return (b[0] - a[0], b[1] - a[1], b[2] - a[2])


def bar_pose(a: Vec, b: Vec):
    """Поза и длина бокса, длинная ось которого (локальная X) идёт от a к b."""
    dx, dy, dz = _sub(a, b)
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))
    cx, cy, cz = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2)
    return (cx, cy, cz, 0.0, pitch, yaw), length


def cyl_pose(a: Vec, b: Vec):
    """Поза и длина цилиндра (локальная Z) между точками a и b."""
    dx, dy, dz = _sub(a, b)
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.atan2(dy, dx)
    pitch = math.acos(max(-1.0, min(1.0, dz / length))) if length > 1e-9 else 0.0
    cx, cy, cz = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2)
    return (cx, cy, cz, 0.0, pitch, yaw), length


class Link:
    """Накопитель visual/collision для одного link."""

    def __init__(self, name: str = "link"):
        self.name = name
        self._visuals = []
        self._collisions = []
        self._n = 0

    def _next(self, prefix: str) -> str:
        self._n += 1
        return f"{prefix}_{self._n:03d}"

    def _add(self, prefix, pose, geom_lines, material, collision):
        name = self._next(prefix)
        ind = "      "
        vis = [f"{ind}<visual name=\"{name}\">", f"{ind}  <pose>{pose_str(*pose)}</pose>", f"{ind}  <geometry>"]
        vis += [f"{ind}    {ln}" for ln in geom_lines]
        vis += [f"{ind}  </geometry>"]
        vis += material.lines(ind + "  ")
        vis += [f"{ind}</visual>"]
        self._visuals.append("\n".join(vis))
        if collision:
            col = [f"{ind}<collision name=\"{name}_col\">", f"{ind}  <pose>{pose_str(*pose)}</pose>", f"{ind}  <geometry>"]
            col += [f"{ind}    {ln}" for ln in geom_lines]
            col += [f"{ind}  </geometry>", f"{ind}</collision>"]
            self._collisions.append("\n".join(col))

    def box(self, size: Vec, pose: Sequence[float], material: Material, collision=False, prefix="box"):
        geom = [f"<box><size>{size[0]:.5f} {size[1]:.5f} {size[2]:.5f}</size></box>"]
        self._add(prefix, pose, geom, material, collision)

    def cylinder(self, radius: float, length: float, pose: Sequence[float], material: Material,
                 collision=False, prefix="cyl"):
        geom = [f"<cylinder><radius>{radius:.5f}</radius><length>{length:.5f}</length></cylinder>"]
        self._add(prefix, pose, geom, material, collision)

    def bar(self, a: Vec, b: Vec, width: float, material: Material, collision=False, prefix="bar"):
        pose, length = bar_pose(a, b)
        self.box((length, width, width), pose, material, collision, prefix)

    def wire(self, a: Vec, b: Vec, radius: float, material: Material, prefix="wire"):
        pose, length = cyl_pose(a, b)
        self.cylinder(radius, length, pose, material, False, prefix)

    def xml(self, link_pose: str | None = None) -> str:
        out = [f"    <link name=\"{self.name}\">"]
        if link_pose:
            out.append(f"      <pose>{link_pose}</pose>")
        out += self._visuals
        out += self._collisions
        out.append("    </link>")
        return "\n".join(out)

    @property
    def count(self) -> int:
        return len(self._visuals)


def wrap_model(name: str, links: Iterable[Link], pose: str | None = None, static=True) -> str:
    out = [f"  <model name=\"{name}\">"]
    if pose:
        out.append(f"    <pose>{pose}</pose>")
    out.append(f"    <static>{'true' if static else 'false'}</static>")
    out += [ln.xml() for ln in links]
    out.append("  </model>")
    return "\n".join(out)


def wrap_sdf(model_xml: str) -> str:
    return f'<?xml version="1.0" ?>\n<sdf version="1.9">\n{model_xml}\n</sdf>\n'


def model_config(name: str, description: str, sdf_file: str = "model.sdf") -> str:
    return (
        '<?xml version="1.0"?>\n'
        "<model>\n"
        f"  <name>{name}</name>\n"
        "  <version>1.0</version>\n"
        f"  <sdf version=\"1.9\">{sdf_file}</sdf>\n"
        "  <author><name>lep-inspection</name><email>none@example.com</email></author>\n"
        f"  <description>{description}</description>\n"
        "</model>\n"
    )


# --------------------------------------------------------------------------- #
# Опора
# --------------------------------------------------------------------------- #
def build_tower_link() -> Link:
    L = Link("link")
    hw = TS.half_width
    H = TS.TOWER_HEIGHT

    W_POST, W_TIE, W_DIAG, NODE = 0.028, 0.018, 0.014, 0.040

    def corner(k: int, z: float):
        h = hw(z)
        return [(h, h, z), (-h, h, z), (-h, -h, z), (h, -h, z)][k]

    # --- Опорные пластины основания (лежат на земле) -----------------------
    for k in range(4):
        cx, cy, _ = corner(k, 0.0)
        L.box((0.11, 0.11, 0.010), (cx, cy, 0.005, 0, 0, 0), STEEL_DARK, prefix="base_plate")

    # --- Четыре наклонные стойки ------------------------------------------
    z0 = 0.010
    for k in range(4):
        a = corner(k, z0)
        b = corner(k, H)
        L.bar(a, b, W_POST, STEEL, collision=True, prefix="post")

    # --- Горизонтальные связи (кольца) --------------------------------------
    for z in TS.LEVELS:
        for k in range(4):
            L.bar(corner(k, z), corner((k + 1) % 4, z), W_TIE, STEEL, prefix="tie")

    # --- Диагональные раскосы (X) на каждой грани каждой секции -------------
    for z_lo, z_hi in zip(TS.LEVELS[:-1], TS.LEVELS[1:]):
        for k in range(4):
            k2 = (k + 1) % 4
            L.bar(corner(k, z_lo), corner(k2, z_hi), W_DIAG, STEEL, prefix="diag")
            L.bar(corner(k2, z_lo), corner(k, z_hi), W_DIAG, STEEL, prefix="diag")

    # --- Узловые пластины (стойка/связь/раскос) ----------------------------
    for z in TS.LEVELS[1:]:
        for k in range(4):
            cx, cy, cz = corner(k, z)
            L.box((NODE, NODE, NODE), (cx, cy, cz, 0, 0, 0), STEEL_DARK, prefix="node")

    # --- Верхняя крышка -----------------------------------------------------
    L.box((2 * TS.TOP_HALF + 0.02, 2 * TS.TOP_HALF + 0.02, 0.012),
          (0, 0, H + 0.006, 0, 0, 0), STEEL_DARK, prefix="cap")

    # --- Траверсы с треугольными подкосами -----------------------------------
    for tier, zt in TS.ARM_TIER_Z.items():
        for s in (+1, -1):
            y_r = s * hw(zt)
            y_e = s * TS.ARM_TIP
            y_m = (y_r + y_e) / 2.0
            y_s = y_r + 0.72 * (y_e - y_r)
            for x in (+0.022, -0.022):
                L.bar((x, y_r, zt), (x, y_e, zt), 0.016, STEEL, prefix=f"arm_{tier}")      # верхний пояс
                z_low = zt - 0.14
                L.bar((x, s * hw(z_low), z_low), (x, y_s, zt), 0.014, STEEL, prefix=f"brace_{tier}")  # подкос
            for y in (y_m, y_e):
                L.bar((-0.022, y, zt), (0.022, y, zt), 0.016, STEEL, prefix=f"rung_{tier}")
            L.box((0.05, 0.04, 0.04), (0, y_r, zt, 0, 0, 0), STEEL_DARK, prefix=f"gusset_{tier}")
            # проушина под изолятор на внешнем конце
            L.box((0.032, 0.032, 0.017), (0, y_e, zt - 0.0165, 0, 0, 0), STEEL_DARK, prefix=f"hook_{tier}")

    # --- Табличка на лицевой стороне (+X) ------------------------------------
    px, pz = TS.plate_center_local()
    tilt = -TS.FACE_TILT   # поворот вокруг Y: нормаль табличка -> (cos, 0, sin)
    L.box((TS.PLATE_THICK, TS.PLATE_SIZE, TS.PLATE_SIZE), (px, 0, pz, 0, tilt, 0), GRAY_PLATE, prefix="plate_gray")
    off = TS.PLATE_THICK / 2.0 + TS.BLUE_FILM / 2.0
    bx = px + off * math.cos(TS.FACE_TILT)
    bz = pz + off * math.sin(TS.FACE_TILT)
    L.box((TS.BLUE_FILM, TS.PLATE_SIZE, TS.PLATE_SIZE), (bx, 0, bz, 0, tilt, 0), BLUE, prefix="plate_blue")
    return L


def tower_model_xml(name: str = "lep_tower") -> str:
    return wrap_sdf(wrap_model(name, [build_tower_link()]))


# --------------------------------------------------------------------------- #
# Изолятор (начало модели — точка подвеса, изолятор свисает вниз)
# --------------------------------------------------------------------------- #
def build_insulator_link(color: str) -> Link:
    L = Link("link")
    col = Material(TS.COLORS[color], specular=0.05)
    L.cylinder(0.016, 0.020, (0, 0, -0.010, 0, 0, 0), METAL_CAP, prefix="top_cap")
    L.cylinder(0.020, 0.110, (0, 0, -0.075, 0, 0, 0), col, prefix="core")
    for zc in (-0.034, -0.060, -0.086, -0.112):
        L.cylinder(TS.INSULATOR_DIAMETER / 2.0, 0.012, (0, 0, zc, 0, 0, 0), col, prefix="shed")
    L.cylinder(0.018, 0.020, (0, 0, -0.140, 0, 0, 0), METAL_CAP, prefix="bottom_cap")
    return L


def insulator_model_xml(color: str, name: str | None = None) -> str:
    name = name or f"lep_insulator_{color}"
    return wrap_sdf(wrap_model(name, [build_insulator_link(color)]))


# --------------------------------------------------------------------------- #
# Пролёт: 4 провода между нижними концами изоляторов соседних опор
# --------------------------------------------------------------------------- #
def wire_polyline(p0: Vec, p1: Vec, segments: int = 8, sag_ratio: float = 0.03, max_sag: float = 0.12):
    """Точки провисающего провода (парабола), провис ≤ max_sag."""
    horiz = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    sag = min(max_sag, sag_ratio * horiz)
    pts = []
    for i in range(segments + 1):
        t = i / segments
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        z = p0[2] + (p1[2] - p0[2]) * t - 4.0 * sag * t * (1.0 - t)
        pts.append((x, y, z))
    return pts


def build_span_link(wires: dict, segments: int = 8) -> Link:
    """wires: {номер: (p_start, p_end)} в координатах модели."""
    L = Link("link")
    for num in sorted(wires):
        p0, p1 = wires[num]
        pts = wire_polyline(p0, p1, segments)
        for a, b in zip(pts[:-1], pts[1:]):
            L.wire(a, b, TS.WIRE_RADIUS, WIRE, prefix=f"wire{num}")
    return L


def span_model_xml(name: str, wires: dict, pose: str | None = None, segments: int = 8, as_sdf=True) -> str:
    model = wrap_model(name, [build_span_link(wires, segments)], pose=pose)
    return wrap_sdf(model) if as_sdf else model


def default_span_wires(length: float = 3.0) -> dict:
    """Пролёт-образец вдоль +X: провода 1..4 между «башнями» в x=0 и x=length."""
    w = {}
    for n in TS.INSULATOR_NUMBERS:
        _, y, z = TS.insulator_bottom_local(n)
        w[n] = ((0.0, y, z), (length, y, z))
    return w


# --------------------------------------------------------------------------- #
# Маркер ArUco: плоскость с текстурой
# --------------------------------------------------------------------------- #
def marker_model_xml(marker_id: int, x: float, y: float, size_white: float, texture_uri: str,
                     z: float = 0.001, yaw: float = 0.0) -> str:
    return f"""  <model name="aruco_{marker_id}">
    <static>true</static>
    <pose>{x:.5f} {y:.5f} {z:.5f} 0 0 {yaw:.6f}</pose>
    <link name="link">
      <visual name="marker">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>{size_white:.5f} {size_white:.5f}</size>
          </plane>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <pbr>
            <metal>
              <albedo_map>{texture_uri}</albedo_map>
              <metalness>0</metalness>
              <roughness>1</roughness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>"""


# --------------------------------------------------------------------------- #
# Мир (шапка идентична clover2_gz_sim/worlds/clover2_aruco.sdf)
# --------------------------------------------------------------------------- #
WORLD_NAME = "clover2_aruco"   # имя мира жёстко используется мостами clover2_gz_sim

_WORLD_HEAD = """<?xml version="1.0" encoding="UTF-8" ?>
<sdf version="1.9">
  <!-- Сгенерировано 03_world_generation/generate_world.py. Не редактируйте вручную. -->
{comment}
  <world name="{name}">

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands" />
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster" />
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact" />
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu" />
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure" />
    <plugin filename="gz-sim-air-speed-system" name="gz::sim::systems::AirSpeed" />
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench" />
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat" />
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer" />
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <physics type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
      <dart>
        <!-- RaycastData requires DART's Bullet collision detector. -->
        <collision_detector>bullet</collision_detector>
      </dart>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic" />
    <scene>
      <grid>false</grid>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <!-- Тени выключены: проще обнаружение изоляторов и легче рендер в ВМ -->
      <shadows>false</shadows>
    </scene>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <pose>0 0 -0.05 0 0 0</pose>
          <geometry>
            <!-- The box top stays at z=0; Bullet raycasts need a solid shape. -->
            <box>
              <size>100 100 0.1</size>
            </box>
          </geometry>
          <surface>
            <friction />
            <bounce />
            <contact />
          </surface>
        </collision>
      </link>
      <pose>0 0 0 0 -0 0</pose>
      <self_collide>false</self_collide>
    </model>

    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 -0 0</pose>
      <cast_shadows>false</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.904 0.904 0.904 1</diffuse>
      <specular>0.271 0.271 0.271 1</specular>
      <attenuation>
        <range>2000</range>
        <linear>0</linear>
        <constant>1</constant>
        <quadratic>0</quadratic>
      </attenuation>
      <spot>
        <inner_angle>0</inner_angle>
        <outer_angle>0</outer_angle>
        <falloff>0</falloff>
      </spot>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>
"""

_WORLD_TAIL = """
  </world>
</sdf>
"""


def world_xml(body: str, comment: str = "", name: str = WORLD_NAME) -> str:
    comment_xml = "\n".join(f"  <!-- {ln} -->" for ln in comment.splitlines()) if comment else ""
    return _WORLD_HEAD.format(name=name, comment=comment_xml) + "\n" + body + _WORLD_TAIL


def include_xml(uri: str, name: str, pose: str) -> str:
    return (
        "    <include>\n"
        f"      <uri>{uri}</uri>\n"
        f"      <name>{name}</name>\n"
        f"      <pose>{pose}</pose>\n"
        "    </include>"
    )
