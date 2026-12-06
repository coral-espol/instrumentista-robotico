"""Prueba de fricción en plano inclinado: mundo y análisis (sin ROS, para poder probarlos).

Cada caso es un carril independiente: un plano fijo inclinado y una copia del objeto de prueba
apoyada en él, con el largo atravesado a la pendiente.

Las dos superficies declaran el mismo coeficiente en <ode> (lo lee DART) y en <bullet> (lo lee
bullet-featherstone, que ignora <ode>).

Orientaciones: 'normal' desliza a lo largo del eje x local del objeto; 'girado' apoya la misma
cara y desliza en la misma dirección, pero con los ejes del eslabón rotados para que esa dirección
sea su eje z local. Con una fricción isótropa ambas deben dar lo mismo.
"""
from __future__ import annotations

import math
import re
from typing import Dict, List, Tuple

from surgical_cell_sim.grasp_object import box_inertia
from surgical_cell_sim.world import STEP_S

WORLD_NAME = 'friccion'
G = 9.81
ANGLES_DEG = (5, 10, 15, 20, 25, 30, 35, 40)
# (fricción del objeto, fricción del plano): parejas elegidas para distinguir cómo se combinan.
PAIRS = ((0.5, 1.0), (0.5, 0.5), (0.8, 0.4), (0.3, 1.0))
ORIENTATIONS = ('normal', 'girado')
PLANE_SIZE = (3.0, 0.3, 0.02)       # largo, ancho, grosor
LANE_SPACING_M = 0.5
SLIDING_ACCEL = 0.05                # m/s²: por encima se considera que desliza
STILL_DISTANCE_M = 0.001            # recorrido máximo para considerarlo quieto

# Reglas candidatas: (mu del objeto, mu del plano, orientación) -> mu efectiva.
RULES = {
    'producto': lambda a, b, o: a * b,
    'mínimo': lambda a, b, o: min(a, b),
    'máximo': lambda a, b, o: max(a, b),
    'media': lambda a, b, o: (a + b) / 2.0,
    'media geométrica': lambda a, b, o: math.sqrt(a * b),
    # setFriction(mu) y además setAnisotropicFriction(mu, mu2, 1) en cada cuerpo.
    'anisótropa de bullet': lambda a, b, o: (a * b) ** 2 if o == 'normal' else a * b * b,
}


def cases(angles=ANGLES_DEG, pairs=PAIRS, orientations=ORIENTATIONS) -> List[Dict]:
    combos = ((o, mo, mp, a) for o in orientations for mo, mp in pairs for a in angles)
    return [{'name': f'caso_{i:02d}', 'orientation': o, 'angle_deg': a, 'mu_object': mo,
             'mu_plane': mp} for i, (o, mo, mp, a) in enumerate(combos)]


def _surface(mu: float) -> str:
    return (f'<surface><friction><ode><mu>{mu:.6g}</mu><mu2>{mu:.6g}</mu2></ode>'
            f'<bullet><friction>{mu:.6g}</friction><friction2>{mu:.6g}</friction2></bullet>'
            '</friction></surface>')


def _box(size) -> str:
    return f"<geometry><box><size>{' '.join(f'{v:.6g}' for v in size)}</size></box></geometry>"


def _lane(case: Dict, index: int, obj: Dict) -> str:
    theta = math.radians(case['angle_deg'])
    length, width, height = (float(v) for v in obj['size'])
    # Largo en y: atravesado a la pendiente (+x del plano baja).
    if case['orientation'] == 'normal':
        size, pitch = (width, length, height), theta
    else:   # misma caja en el mismo sitio, con el eslabón girado 90°: su z local apunta cuesta abajo
        size, pitch = (height, length, width), theta + math.pi / 2.0
    y = index * LANE_SPACING_M
    # Normal del plano y dirección cuesta abajo, tras girar theta alrededor de +y.
    normal = (math.sin(theta), 0.0, math.cos(theta))
    down = (math.cos(theta), 0.0, -math.sin(theta))
    lift = PLANE_SIZE[2] / 2.0 + height / 2.0
    start = -PLANE_SIZE[0] / 4.0
    x, z = (lift * normal[i] + start * down[i] for i in (0, 2))
    ixx, iyy, izz = box_inertia(obj['mass'], size)
    return f"""    <model name="plano_{case['name']}">
      <static>true</static>
      <pose>0 {y:.6g} 0 0 {theta:.8f} 0</pose>
      <link name="plano">
        <collision name="colision">{_box(PLANE_SIZE)}{_surface(case['mu_plane'])}</collision>
        <visual name="visual">{_box(PLANE_SIZE)}</visual>
      </link>
    </model>
    <model name="{case['name']}">
      <pose>{x:.8f} {y:.6g} {z:.8f} 0 {pitch:.8f} 0</pose>
      <link name="cuerpo">
        <inertial>
          <mass>{float(obj['mass']):.6g}</mass>
          <inertia><ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="colision">{_box(size)}{_surface(case['mu_object'])}</collision>
        <visual name="visual">{_box(size)}</visual>
      </link>
    </model>
"""


def build_incline_world(case_list: List[Dict], obj: Dict) -> str:
    lanes = ''.join(_lane(case, i, obj) for i, case in enumerate(case_list))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{WORLD_NAME}">
    <gravity>0 0 -{G}</gravity>
    <physics name="paso_fijo" type="ignored">
      <max_step_size>{STEP_S}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
{lanes}  </world>
</sdf>
"""


def parse_pose_info(text: str) -> Dict[str, Tuple[float, float, float]]:
    """{nombre: (x, y, z)} de un mensaje de /world/<mundo>/pose/info. Gazebo omite los ceros."""
    poses = {}
    for block in re.split(r'^pose \{$', text, flags=re.MULTILINE)[1:]:
        name = re.search(r'^  name: "([^"]*)"', block, re.MULTILINE)
        position = re.search(r'^  position \{(.*?)^  \}', block, re.MULTILINE | re.DOTALL)
        if name and position:
            values = dict(re.findall(r'([xyz]): (\S+)', position.group(1)))
            poses[name.group(1)] = tuple(float(values.get(axis, 0.0)) for axis in 'xyz')
    return poses


def measure(positions: List[Tuple[float, float, float]], angle_deg: float, dt: float) -> Dict:
    """positions: tres posiciones del objeto separadas dt segundos de simulación.

    La aceleración sale de la segunda diferencia, así no depende del transitorio inicial.
    """
    theta = math.radians(angle_deg)
    down = (math.cos(theta), 0.0, -math.sin(theta))
    s0, s1, s2 = (sum(p[i] * down[i] for i in range(3)) for p in positions)
    accel = (s2 - 2.0 * s1 + s0) / (dt * dt)
    distance = s2 - s0
    if accel > SLIDING_ACCEL:
        state = 'desliza'
        mu = (G * math.sin(theta) - accel) / (G * math.cos(theta))
    else:
        state = 'quieto' if abs(distance) <= STILL_DISTANCE_M else 'indeterminado'
        mu = None
    return {'estado': state, 'aceleracion': accel, 'recorrido_m': distance, 'mu_efectiva': mu}


def rule_fit(results: List[Dict], tolerance: float = 0.05) -> Dict[str, Tuple[int, float]]:
    """Por regla: (casos compatibles, error máximo de mu en los casos que deslizan)."""
    fit = {}
    for name, rule in RULES.items():
        matches, worst = 0, 0.0
        for r in results:
            mu = rule(r['mu_object'], r['mu_plane'], r['orientation'])
            tan = math.tan(math.radians(r['angle_deg']))
            if r['estado'] == 'desliza':
                error = abs(r['mu_efectiva'] - mu)
                worst = max(worst, error)
                matches += error <= tolerance
            elif r['estado'] == 'quieto':
                matches += tan <= mu + tolerance
        fit[name] = (matches, worst)
    return fit


def report(engine: str, results: List[Dict]) -> str:
    out = [f'## {engine}', '',
           '| Orientación | μ objeto | μ plano | Ángulo (°) | Estado | Aceleración (m/s²) '
           '| Recorrido (mm) | μ efectiva |', '|---|---|---|---|---|---|---|---|']
    for r in results:
        mu = '-' if r['mu_efectiva'] is None else f"{r['mu_efectiva']:.3f}"
        out.append(f"| {r['orientation']} | {r['mu_object']} | {r['mu_plane']} "
                   f"| {r['angle_deg']} | {r['estado']} "
                   f"| {r['aceleracion']:.3f} | {1000 * r['recorrido_m']:.2f} | {mu} |")
    out += ['', '| Regla de combinación | Casos compatibles | Error máx. de μ al deslizar |',
            '|---|---|---|']
    for name, (matches, worst) in rule_fit(results).items():
        out.append(f'| {name} | {matches}/{len(results)} | {worst:.3f} |')
    return '\n'.join(out) + '\n'
