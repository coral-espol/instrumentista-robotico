"""Comprobaciones automáticas del gripper acoplado al Lite 6 (sin ROS, sobre el URDF expandido).

Cada comprobación devuelve (estado, nombre, detalle). Estados: PASA, ADVERTENCIA, FALLA, INFO.
Los umbrales de masa y distancia al punto de agarre son los objetivos preliminares del proyecto,
no valores definitivos, y por eso solo producen ADVERTENCIA.
"""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Tuple
from urllib.parse import unquote, urlparse

PASS, WARN, FAIL, INFO = 'PASA', 'ADVERTENCIA', 'FALLA', 'INFO'
MASS_TARGET_KG = 0.35               # objetivo preliminar: 300-350 g o menos
TCP_PREFERRED_M = (0.10, 0.13)      # brida -> punto de agarre, preferible
TCP_MAX_M = 0.15                    # máximo preliminar

Result = Tuple[str, str, str]
PLUGIN_GAIN_DEFAULT = 0.1      # position_proportional_gain por defecto de gz_ros2_control
GAIN_MARGIN = 0.5              # se recomienda la mitad del máximo, por seguridad


def recommended_gain(velocity: float, travel: float, rate_hz: float) -> float:
    """Ganancia máxima recomendada para que un salto de todo el recorrido no pida más velocidad
    que el límite de la articulación: velocidad pedida = ganancia * error * frecuencia."""
    return GAIN_MARGIN * velocity / (travel * rate_hz)


def _floats(text: Optional[str], default='0 0 0') -> List[float]:
    return [float(v) for v in (text or default).split()]


def _origin(element) -> Tuple[List[float], List[float]]:
    origin = element.find('origin') if element is not None else None
    if origin is None:
        return [0.0] * 3, [0.0] * 3
    return _floats(origin.get('xyz')), _floats(origin.get('rpy'))


def pose_matrix(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rot = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
           [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
           [-sp, cp * sr, cp * cr]]
    return [rot[0] + [xyz[0]], rot[1] + [xyz[1]], rot[2] + [xyz[2]], [0, 0, 0, 1]]


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


class Description:
    """Vista mínima de un URDF: eslabones, articulaciones y relaciones padre-hijo."""

    def __init__(self, urdf_xml: str):
        self.root = ET.fromstring(urdf_xml)
        self.link_elements = self.root.findall('link')
        self.joint_elements = self.root.findall('joint')
        self.links = {e.get('name'): e for e in self.link_elements}
        self.joints = {e.get('name'): e for e in self.joint_elements}
        self.parent_joint = {j.find('child').get('link'): j for j in self.joint_elements}

    def children(self, link: str) -> List[str]:
        return [j.find('child').get('link') for j in self.joint_elements
                if j.find('parent').get('link') == link]

    def subtree(self, link: str) -> List[str]:
        out, pending = [], [link]
        while pending:
            current = pending.pop()
            out.append(current)
            pending += self.children(current)
        return out

    def transform(self, ancestor: str, link: str):
        """Transformación de `link` respecto a `ancestor`, con las articulaciones en cero."""
        matrix, current = pose_matrix([0] * 3, [0] * 3), link
        while current != ancestor:
            joint = self.parent_joint.get(current)
            if joint is None:
                return None
            matrix = multiply(pose_matrix(*_origin(joint)), matrix)
            current = joint.find('parent').get('link')
        return matrix

    def signature(self) -> Dict:
        """Lo que define al robot oficial: tipos, relaciones, poses y límites."""
        links = {n: (tuple(_origin(e.find('visual'))[0]), (e.find('inertial/mass').get('value')
                     if e.find('inertial/mass') is not None else None))
                 for n, e in self.links.items()}
        joints = {}
        for n, e in self.joints.items():
            limit = e.find('limit')
            joints[n] = (e.get('type'), e.find('parent').get('link'), e.find('child').get('link'),
                         tuple(_origin(e)[0]), tuple(_origin(e)[1]),
                         tuple(sorted(limit.attrib.items())) if limit is not None else ())
        return {'links': links, 'joints': joints}


def _mesh_path(uri: str) -> Optional[str]:
    parsed = urlparse(uri)
    if parsed.scheme == 'file':
        return unquote(parsed.path)
    if parsed.scheme == 'package':
        try:
            from ament_index_python.packages import get_package_share_directory
            return os.path.join(get_package_share_directory(parsed.netloc), unquote(parsed.path.lstrip('/')))
        except Exception:   # paquete no instalado
            return None
    return unquote(uri) if os.path.isabs(uri) else None


def check_description(final_xml: str, vendor_xml: str, cfg: Dict) -> List[Result]:
    final, vendor = Description(final_xml), Description(vendor_xml)
    out: List[Result] = []
    base, parent = cfg['base_link'], cfg['parent_link']

    names = [e.get('name') for e in final.link_elements] + [e.get('name') for e in final.joint_elements]
    repeated = sorted({n for n in names if names.count(n) > 1})
    out.append((FAIL if repeated else PASS, 'nombres de eslabones y articulaciones únicos',
                ', '.join(repeated)))

    sig, ref = final.signature(), vendor.signature()
    changed = [n for n in ref['links'] if sig['links'].get(n) != ref['links'][n]]
    changed += [n for n in ref['joints'] if sig['joints'].get(n) != ref['joints'][n]]
    out.append((FAIL if changed else PASS, 'robot oficial sin modificar', ', '.join(changed)))

    if base not in final.links:
        out.append((FAIL, 'eslabón base del gripper', f'no existe {base!r}'))
        return out
    joint = final.parent_joint.get(base)
    if joint is None or joint.find('parent').get('link') != parent or joint.get('type') != 'fixed':
        found = 'sin articulación padre' if joint is None else (
            f"{joint.get('type')} desde {joint.find('parent').get('link')}")
        out.append((FAIL, f'base fija sobre {parent}', found))
    else:
        xyz, rpy = _origin(joint)
        out.append((PASS, f'base fija sobre {parent}',
                    f"xyz {' '.join(f'{v:.4f}' for v in xyz)} rpy {' '.join(f'{v:.4f}' for v in rpy)}"))

    all_links = [final.links[n] for n in final.subtree(base)]
    # Un marco (sin masa, visual ni colisión) es válido: sirve de referencia, p. ej. el punto de agarre.
    links = [l for l in all_links if any(l.find(t) is not None for t in ('inertial', 'visual', 'collision'))]
    gripper_joints = [final.joints[final.parent_joint[n.get('name')].get('name')] for n in all_links
                      if n.get('name') != base and n.get('name') in final.parent_joint]
    frames = [l.get('name') for l in all_links if l not in links]
    out.append((INFO, 'eslabones del gripper', ', '.join(n.get('name') for n in links)
                + (f" (marcos: {', '.join(frames)})" if frames else '')))

    problems, total = [], 0.0
    for link in links:
        name, inertial = link.get('name'), link.find('inertial')
        mass = inertial.find('mass') if inertial is not None else None
        if mass is None or float(mass.get('value')) <= 0.0:
            problems.append(f'{name}: sin masa positiva')
            continue
        total += float(mass.get('value'))
        i = inertial.find('inertia')
        if i is None:
            problems.append(f'{name}: sin inercia')
            continue
        ixx, iyy, izz = (float(i.get(k, 0)) for k in ('ixx', 'iyy', 'izz'))
        if min(ixx, iyy, izz) <= 0 or ixx + iyy < izz or ixx + izz < iyy or iyy + izz < ixx:
            problems.append(f'{name}: inercia no válida ({ixx:g}, {iyy:g}, {izz:g})')
    out.append((FAIL if problems else PASS, 'masa e inercia físicamente válidas', '; '.join(problems)))
    mass_text = f'{1000 * total:.0f} g (objetivo preliminar ≤ {1000 * MASS_TARGET_KG:.0f} g)'
    out.append((WARN if total > MASS_TARGET_KG else PASS, 'masa total del gripper', mass_text))

    gaps = [f"{l.get('name')}: " + ('visual sin colisión' if l.find('collision') is None else 'colisión sin visual')
            for l in links if (l.find('visual') is None) != (l.find('collision') is None)]
    missing_collision = [l.get('name') for l in links if l.find('collision') is None]
    out.append((WARN if gaps or missing_collision else PASS, 'colisión definida en cada eslabón',
                '; '.join(gaps) or ', '.join(f'{n}: sin colisión' for n in missing_collision)))

    absent = []
    for link in links:
        for mesh in link.iter('mesh'):
            path = _mesh_path(mesh.get('filename', ''))
            if path is None or not os.path.isfile(path):
                absent.append(f"{link.get('name')}: {mesh.get('filename')}")
    out.append((FAIL if absent else PASS, 'archivos de malla encontrados', '; '.join(absent)))

    bad, actuated, mimic_names = [], [], []
    for j in gripper_joints:
        name, kind = j.get('name'), j.get('type')
        if kind in ('floating', 'planar'):
            bad.append(f'{name}: tipo {kind} no soportado')
        if kind in ('revolute', 'prismatic'):
            limit = j.find('limit')
            if limit is None or float(limit.get('lower', 0)) >= float(limit.get('upper', 0)):
                bad.append(f'{name}: límites no válidos')
            elif float(limit.get('effort', 0)) <= 0 or float(limit.get('velocity', 0)) <= 0:
                bad.append(f'{name}: effort/velocity no positivos')
        mimic = j.find('mimic')
        if mimic is not None:
            mimic_names.append(name)
            if mimic.get('joint') not in final.joints:
                bad.append(f"{name}: mimic de {mimic.get('joint')} que no existe")
        elif kind != 'fixed':
            actuated.append(name)
    out.append((FAIL if bad else PASS, 'articulaciones del gripper válidas', '; '.join(bad)))
    out.append((INFO, 'articulaciones actuadas / mimic',
                f"{', '.join(actuated) or 'ninguna'} / {', '.join(mimic_names) or 'ninguna'}"))
    if len(actuated) > 1:
        out.append((WARN, 'un solo grado de libertad actuado',
                    f'hay {len(actuated)}; la propuesta de control asume uno'))

    out += check_control(final, cfg, actuated, mimic_names)

    tcp = cfg.get('tcp_frame')
    if tcp:
        matrix = final.transform(parent, tcp) if tcp in final.links else None
        if matrix is None:
            out.append((FAIL, 'marco del punto de agarre', f'{tcp!r} no cuelga de {parent}'))
        else:
            distance = math.dist([0, 0, 0], [matrix[i][3] for i in range(3)])
            low, high = TCP_PREFERRED_M
            status = PASS if low <= distance <= high else WARN
            out.append((status, f'distancia {parent} -> {tcp}',
                        f'{100 * distance:.1f} cm (preferible {100 * low:.0f}-{100 * high:.0f} cm, '
                        f'máximo preliminar {100 * TCP_MAX_M:.0f} cm)'))
    else:
        out.append((INFO, 'marco del punto de agarre', 'gripper.tcp_frame sin definir: no se comprueba'))
    return out


def mimic_relations(final: Description, joints) -> Dict[str, Tuple[str, float, float]]:
    """{articulación mimic: (articulación de referencia, multiplicador, desfase)}."""
    out = {}
    for name in joints:
        mimic = final.joints[name].find('mimic')
        out[name] = (mimic.get('joint'), float(mimic.get('multiplier', 1.0)),
                     float(mimic.get('offset', 0.0)))
    return out


def check_control(final: Description, cfg: Dict, actuated: List[str], mimic_names: List[str]) -> List[Result]:
    """Coherencia entre el URDF y la sección `control` de la configuración."""
    control = cfg.get('control') or {}
    joint = control.get('joint')
    if not joint:
        return [(INFO, 'control del gripper', 'gripper.control.joint sin definir: no se comprueba')]
    out: List[Result] = []
    if actuated != [joint]:
        out.append((FAIL, 'articulación actuada = control.joint',
                    f"el URDF tiene {', '.join(actuated) or 'ninguna'} y la configuración {joint}"))
    else:
        out.append((PASS, 'articulación actuada = control.joint', joint))
    declared = sorted(control.get('mimic_joints') or [])
    out.append((PASS if declared == sorted(mimic_names) else FAIL, 'mimic de la configuración = URDF',
                '' if declared == sorted(mimic_names) else f"URDF {sorted(mimic_names)}, configuración {declared}"))

    commanded, states = {}, {}
    for block in final.root.findall('ros2_control'):
        for element in block.findall('joint'):
            commanded.setdefault(element.get('name'), []).extend(
                c.get('name') for c in element.findall('command_interface'))
            states.setdefault(element.get('name'), []).extend(
                c.get('name') for c in element.findall('state_interface'))
    problems = []
    if 'position' not in commanded.get(joint, []):
        problems.append(f'{joint}: sin interfaz de comando position')
    if len(states.get(joint, [])) != len(set(states.get(joint, []))):
        problems.append(f'{joint}: declarada en más de un <ros2_control>')
    if joint not in states or 'position' not in states[joint]:
        problems.append(f'{joint}: sin interfaz de estado position')
    problems += [f'{m}: un mimic no debe tener interfaz de comando' for m in mimic_names if commanded.get(m)]
    out.append((FAIL if problems else PASS, 'ros2_control del gripper', '; '.join(problems)))

    limit = final.joints[joint].find('limit') if joint in final.joints else None
    for key in ('open_position', 'close_position'):
        value = control.get(key)
        if value is None:
            out.append((INFO, f'control.{key}', 'sin definir'))
        elif limit is not None and not float(limit.get('lower', 0)) <= value <= float(limit.get('upper', 0)):
            out.append((FAIL, f'control.{key} dentro de los límites',
                        f"{value} fuera de [{limit.get('lower')}, {limit.get('upper')}]"))
        else:
            out.append((PASS, f'control.{key} dentro de los límites', f'{value}'))
    if control.get('type') == 'parallel_gripper' and limit is not None:
        from surgical_cell_sim.world import STEP_S
        travel = float(limit.get('upper', 0)) - float(limit.get('lower', 0))
        limit_velocity = float(limit.get('velocity', 0))
        if travel > 0 and limit_velocity > 0:
            best = recommended_gain(limit_velocity, travel, 1.0 / STEP_S)
            gain = control.get('position_gain') or PLUGIN_GAIN_DEFAULT
            detail = (f'ganancia {gain:g} (por defecto del plugin: {PLUGIN_GAIN_DEFAULT}); '
                      f'recomendada <= {best:.3g} para recorrido {travel:g} y velocidad máx {limit_velocity:g}')
            out.append((PASS if gain <= best / GAIN_MARGIN else WARN,
                        'control.position_gain compatible con el límite de velocidad', detail))
    if control.get('max_acceleration') is None:
        out.append((WARN, 'control.max_acceleration',
                    'sin definir: MoveIt no podrá planificar el gripper (el controlador sí responde)'))
    return out


def expand(path: str, mappings: Dict[str, str]) -> str:
    import xacro
    return xacro.process_file(path, mappings=mappings).toxml()


# Argumentos con los que el launch de Gazebo construye el robot (xarm_device.urdf.xacro).
URDF_MAPPINGS = {'dof': '6', 'robot_type': 'lite', 'limited': 'true', 'attach_to': 'world',
                 'ros2_control_plugin': 'gz_ros2_control/GazeboSimSystem'}


def expanded_urdf(cfg: Dict) -> str:
    """URDF del robot con el gripper de la configuración, expandido como lo hace el launch."""
    import tempfile
    from surgical_cell_sim.gripper import build_wrapper_xacro
    with tempfile.TemporaryDirectory(prefix='gripper_') as tmp:
        path = os.path.join(tmp, 'g.urdf.xacro')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(build_wrapper_xacro(cfg))
        return expand(path, URDF_MAPPINGS)
