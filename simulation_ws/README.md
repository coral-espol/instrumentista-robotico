# simulation_ws

Workspace ROS 2 (Jazzy) para la **simulación** del asistente quirúrgico: celda de trabajo y
UFACTORY Lite 6 con MoveIt 2, en dos modalidades independientes.

| Modalidad | Launch | Qué representa |
|---|---|---|
| Fake hardware | `lite6_cell_fake.launch.py` | Sigue las órdenes sin física |
| Gazebo Harmonic | `lite6_cell_gazebo.launch.py` | Gravedad, masas del modelo y `gz_ros2_control` |

Ninguna de las dos se conecta al robot real, y sus resultados **no validan el comportamiento
físico**.

La lógica de la aplicación (voz, visión y coordinación) vive en `surgical_ws/`. Este workspace se
apoya en aquel como *overlay*: no se copia código entre ambos.

## Contenido de `surgical_cell_sim`

| Archivo | Función |
|---|---|
| `config/cell.yaml` | Mesa y zonas de trabajo; lo usan Gazebo, MoveIt, RViz2 y las pruebas |
| `config/gazebo.yaml` | Límites de velocidad de MoveIt que solo aplican en Gazebo |
| `config/grasp_object.yaml` | Objeto de prueba para el agarre (valores provisionales) |
| `launch/` | Un launch por modalidad |
| `surgical_cell_sim/world.py`, `gazebo.py` | Mundo generado desde `cell.yaml` y arranque de Gazebo |
| `surgical_cell_sim/table_scene_node.py` | Mesa como obstáculo en la escena de MoveIt |
| `surgical_cell_sim/zone_marker_node.py`, `rviz.py` | Zonas como marcas en RViz2 |
| `surgical_cell_sim/grasp_object.py`, `verify_object.py` | Objeto de prueba y comprobación de reposo (solo Gazebo) |
| `surgical_cell_sim/friction.py`, `verify_friction.py` | Fricción efectiva en planos inclinados, en los dos motores |
| `config/gripper.yaml` | Enganche del gripper del equipo (por completar) |
| `surgical_cell_sim/gripper.py`, `gripper_check.py`, `verify_gripper.py` | Xacro y SRDF envolventes y verificador del gripper |
| `surgical_cell_sim/guard.py` | Impide arrancar dos controladores a la vez |
| `surgical_cell_sim/verify_motion.py` | Prueba corta de movimientos (ambas modalidades) |
| `surgical_cell_sim/verify_control.py` | Prueba de `ros2_control` sin MoveIt (solo Gazebo) |
| `surgical_cell_sim/cell_tests.py` | Batería repetible con registro en CSV y Markdown |
| `test/` | Pruebas unitarias |

`resultados/` guarda los registros de las pruebas.

## Requisitos

Ubuntu 24.04, ROS 2 Jazzy y `surgical_ws` preparado según su README (incluye el `venv`).

Versiones usadas: MoveIt 2.12.4, ros2_control 4.50.0, ros2_controllers 4.43.1,
Gazebo Sim 8.15.0 (Harmonic), ros_gz 1.0.25, gz_ros2_control 1.2.20.

Paquetes de Gazebo:

```bash
sudo apt install ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control
```

`xarm_ros2` va en un workspace externo, fijado a un commit y sin modificaciones. En una terminal
**sin** el `venv` activo:

```bash
mkdir -p ~/xarm_ws/src && cd ~/xarm_ws/src
git clone --recursive -b jazzy https://github.com/xArm-Developer/xarm_ros2.git
cd xarm_ros2 && git checkout 1d4e87a && git submodule update --init --recursive

cd ~/xarm_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy
colcon build --packages-select xarm_msgs xarm_sdk xarm_api xarm_description uf_ros_lib \
  xarm_controller xarm_gazebo xarm_moveit_config
```

## Compilar

Desde la raíz del repositorio, en una terminal nueva:

```bash
source /opt/ros/jazzy/setup.bash
source ~/xarm_ws/install/setup.bash
source venv/bin/activate
(cd surgical_ws && python -m colcon build --symlink-install)
source surgical_ws/install/setup.bash
(cd simulation_ws && python -m colcon build --symlink-install)
```

## Cargar el entorno (en cada terminal)

Usar una terminal del sistema. La integrada de VS Code instalado como *snap* hace fallar RViz2
(`symbol lookup error ... /snap/core20`).

```bash
cd ~/instrumentista-robotico
source /opt/ros/jazzy/setup.bash
source ~/xarm_ws/install/setup.bash
source venv/bin/activate
source surgical_ws/install/setup.bash
source simulation_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export QT_QPA_PLATFORM=xcb      # usado para las ventanas en sesión Wayland
```

## Ejecutar (una modalidad a la vez)

```bash
ros2 launch surgical_cell_sim lite6_cell_gazebo.launch.py                        # Gazebo + RViz2
ros2 launch surgical_cell_sim lite6_cell_gazebo.launch.py gui:=false rviz:=false # sin ventanas
ros2 launch surgical_cell_sim lite6_cell_fake.launch.py                          # fake hardware
```

En RViz2, panel *MotionPlanning*: arrastrar el marcador, **Plan** y **Execute**. La velocidad
arranca al 10 % (pestaña *Planning*, *Velocity Scaling*).

Opciones del launch de Gazebo: `gui`, `rviz`, `moveit`, `physics_engine`, `object`, `object_file`,
`gripper` y `gripper_file`.

### Objeto de prueba

```bash
ros2 launch surgical_cell_sim lite6_cell_gazebo.launch.py object:=true
ros2 run surgical_cell_sim verify_object            # en otra terminal
```

Es una caja magenta de 150 × 15 × 8 mm y 40 g en la zona de instrumental, **desactivada por
defecto**. No representa un instrumento real. Dimensiones, masa, fricción, color y posición se
cambian en `config/grasp_object.yaml` o en otro archivo con el mismo formato
(`object_file:=/ruta/objeto.yaml`, y el mismo archivo en `verify_object --object-file`). La inercia
se calcula como la de una caja maciza.

`verify_object` considera estable el reposo si, según la pose que informa Gazebo, el error respecto
a la posición prevista es de 2 mm o menos, la deriva de 0,5 mm o menos y la inclinación de 1° o
menos (umbrales provisionales). Se comprobó en la celda con *bullet-featherstone* y con *DART*.

### Fricción

```bash
ros2 run surgical_cell_sim verify_friction --output simulation_ws/resultados   # sin otra simulación abierta
```

Usa un mundo aparte, sin ventana: copias del objeto sobre planos inclinados. De la aceleración de
deslizamiento se obtiene la fricción efectiva. Resultado (64 casos por motor):

| Motor | Etiqueta que lee | Fricción efectiva entre los cuerpos a y b |
|---|---|---|
| *DART* | `<surface><friction><ode>` | mínimo(a, b) |
| *bullet-featherstone* | `<surface><friction><bullet>` (ignora `<ode>`; sin ella usa 1,0) | (a·b)² o a·b², según el eje del eslabón en que se deslice |

El comportamiento de *bullet-featherstone* se explica por cómo gz-physics 7.9.0 aplica el valor:
como coeficiente y además como escala anisótropa `(mu, mu2, 1)` en ejes del eslabón. Solo es
independiente de la dirección cuando los coeficientes valen 1. Medido con cajas y coeficientes
iguales en `friction` y `friction2`; no se probaron mallas, direcciones oblicuas ni fricción
torsional.

## Probar

Con una modalidad en marcha, en otra terminal con el mismo entorno:

```bash
ros2 run surgical_cell_sim verify_motion                        # prueba corta
ros2 run surgical_cell_sim cell_tests --repeat 3 --output simulation_ws/resultados
ros2 run surgical_cell_sim verify_control                       # solo Gazebo
```

`verify_control` **falla a propósito de lo conocido** en los giros de J4 y J6 a 2 rad/s (ver
Limitaciones) y puede dejar la simulación inestable: reiniciarla después.

Pruebas unitarias:

```bash
cd simulation_ws && python -m colcon test && python -m colcon test-result --verbose
```

## Acoplar el gripper del equipo

El gripper lo diseña otra persona del equipo; aquí solo está la infraestructura para acoplarlo, sin
ninguna geometría suya. El robot oficial no se modifica y el gripper oficial de UFACTORY
(`add_gripper`) sigue desactivado. Con `gripper:=true`, el launch genera en `/tmp` un Xacro y un
SRDF **envolventes**: incluyen el robot oficial y, después, la macro del gripper en `link_eef`
(el extremo del grupo de planificación), y desactivan la colisión entre su base y `link6`/`link_eef`.

Pasos cuando exista el Xacro del gripper:

1. Completar `config/gripper.yaml` (`xacro_file`, `macro`, `macro_params`, `base_link`,
   `tcp_frame`, `ignore_collisions`). Mientras falten datos, `gripper:=true` falla con un mensaje.
2. `ros2 run surgical_cell_sim verify_gripper --config <archivo>`: expande el Xacro y comprueba
   robot oficial intacto, base fija sobre `link_eef`, nombres únicos, masa e inercia válidas, masa
   total (objetivo preliminar ≤ 350 g), colisión definida, mallas existentes, articulaciones
   (límites, `mimic`, cuántas son actuadas) y distancia brida → punto de agarre (preferible
   10-13 cm, máximo preliminar 15 cm). Los umbrales de masa y distancia solo avisan.
3. `ros2 launch surgical_cell_sim lite6_cell_gazebo.launch.py gripper:=true gripper_file:=<archivo>`.

Lo que se necesita del autor del gripper:

| Dato | Para qué |
|---|---|
| Xacro con una macro que reciba el padre (`parent`) y la pose respecto a él | Acoplarlo a `link_eef` |
| Marco del punto de agarre | Medir la distancia desde la brida; fijar `tcp_offset_m` |
| Mallas visuales y de colisión simples (escala y ubicación) | Visualización y contacto |
| Masa, centro de masa e inercia de cada pieza | Dinámica en Gazebo y carga en J4/J5 |
| Tipo de mecanismo, articulaciones, ejes, límites, cuál es actuada y cuáles `mimic` | Control y motor de física |
| Apertura, fuerza y velocidad máximas | Órdenes de apertura y cierre |
| Material de las puntas | Fricción del agarre |
| Comandos del ESP32, comunicación y lecturas que ofrece, si ofrece alguna | Interfaz con el controlador |

Limitaciones de esta etapa:

* Solo en Gazebo: el modo *fake hardware* usa el launch oficial y no admite el gripper.
* Supone el robot sin prefijo, como en la celda.
* No incluye controlador ni `ros2_control` del gripper (etapa siguiente). El Xacro del gripper
  puede traer los suyos, pero aún no se cargan ni se prueban.
* Gazebo fusiona los eslabones unidos por articulaciones fijas en su padre: las partes fijas del
  gripper no aparecen como eslabones propios (se comprobó con una pieza ficticia: `link6` pasó de
  0,130 a 0,180 kg). Las partes móviles sí serán eslabones separados.
* Las mallas `package://` se resuelven porque, con `gripper:=true`, `GZ_SIM_RESOURCE_PATH` incluye
  los `share` de ROS; no se probó con una malla real.
* Las pruebas usan `test/fixtures/pieza_prueba.xacro`, un bloque sin articulaciones, de medidas y
  masa arbitrarias. **No es un gripper**: solo comprueba el acoplamiento (Xacro, MoveIt y Gazebo).

## Decisiones

* Launch y mundo propios que reutilizan el Xacro, los controladores y la configuración de MoveIt
  de UFACTORY. El mundo oficial usa gravedad cero, otra mesa y modelos descargados de Internet.
* Motor de física *bullet-featherstone*, el del launch oficial.
* Controlador a 1000 Hz en Gazebo (paso de física de 1 ms) y 150 Hz en fake hardware, como en
  los launch oficiales.
* J4 y J6 limitadas a 1,0 rad/s en MoveIt **solo en Gazebo** (`gazebo.yaml`). No es un valor del
  robot físico, y no limita órdenes enviadas directamente al controlador.
* Servidor y ventana de Gazebo se lanzan como procesos directos; con
  `ros_gz_sim/gz_sim.launch.py` quedaban sueltos al cerrar RViz2.

## Limitaciones conocidas

* Medidas de la celda, zonas, postura de espera y límites de trabajo son **provisionales**. La
  zona de entrega (20 × 20 cm) es una marca elegida a falta de medidas.
* Sin gripper, cámaras, voz ni visión. La mesa no tiene suelo ni patas (altura sin definir).
* El objeto de prueba solo existe en Gazebo: MoveIt no lo conoce y puede planificar a través de
  él. Su coeficiente de fricción no tiene efecto con el motor por defecto: contra la mesa,
  *bullet-featherstone* usa 1,0.
* Las zonas son solo visuales. La colisión con la mesa se verificó en la planificación de MoveIt;
  no se probó un choque físico en Gazebo.
* En Gazebo, con *bullet-featherstone*, J4 no pasa de unos 1,14 rad/s (coincide con el esfuerzo y
  el amortiguamiento del modelo; es una inferencia) y J6 se vuelve inestable al pedir 2 rad/s
  (causa no determinada). Con *DART*, J4 se queda en unos 0,18 rad/s.
* `workspace_limits` empieza en x = 0,08 m y la zona de instrumental en x = 0,065 m.
* `move_group` ha terminado en algunas sesiones con *segmentation fault* al apagar. Causa no
  investigada.
* La mesa se publica al arrancar: si se reinicia `move_group` aparte, hay que volver a publicarla.
