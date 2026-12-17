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
| `config/camera.yaml` | Cámaras virtuales, postes y marcadores ArUco (valores provisionales) |
| `launch/` | Un launch por modalidad |
| `surgical_cell_sim/world.py`, `gazebo.py` | Mundo generado desde `cell.yaml` y arranque de Gazebo |
| `surgical_cell_sim/table_scene_node.py` | Mesa como obstáculo en la escena de MoveIt |
| `surgical_cell_sim/zone_marker_node.py`, `rviz.py` | Zonas como marcas en RViz2 |
| `surgical_cell_sim/grasp_object.py`, `verify_object.py` | Objeto de prueba y comprobación de reposo (solo Gazebo) |
| `surgical_cell_sim/friction.py`, `verify_friction.py` | Fricción efectiva en planos inclinados, en los dos motores |
| `config/gripper.yaml` | Enganche del gripper del equipo (por completar) |
| `surgical_cell_sim/gripper.py`, `gripper_check.py`, `verify_gripper.py` | Xacro y SRDF envolventes y verificador del gripper |
| `surgical_cell_sim/gripper_command.py`, `verify_gripper_control.py`, `verify_gripper_moveit.py` | Abrir y cerrar el gripper, por el controlador y por MoveIt |
| `surgical_cell_sim/gripper_tests.py`, `grasp_tests.py`, `config/grasp_criteria.yaml` | Batería de las 9 pruebas y criterios de aceptación de las pruebas de agarre |
| `surgical_cell_sim/camera.py`, `camera_check.py`, `verify_cameras.py` | Cámaras RGB virtuales: modelos de Gazebo, puente a ROS, TF y verificación |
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
`gripper`, `gripper_file`, `cameras` y `camera_file`.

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

## Cámaras virtuales

```bash
ros2 launch surgical_cell_sim lite6_cell_gazebo.launch.py cameras:=true         # o camera_file:=/ruta/camera.yaml
ros2 run surgical_cell_sim verify_cameras --save /tmp/camaras --output simulation_ws/resultados
ros2 run rqt_image_view rqt_image_view                                          # ver /cam1/image_raw
```

Dos cámaras **RGB monoculares**, sin profundidad (la Logitech MX Brio no la tiene): `cam1`, en el poste de
1,20 m de la esquina frontal izquierda, y `cam2`, en el de 0,90 m del borde derecho. Ambas miran al punto
(0,140; 0,179; 0,140) m de `link_base`. Posiciones, sensor, tópicos y marcadores están en
`config/camera.yaml`, tomados del documento de disposición del banco (2026-12-16), y son **provisionales**.
No se fija ninguna ubicación definitiva.

| Elemento | Detalle |
|---|---|
| Imagen | `/cam1/image_raw`, `/cam2/image_raw` (`sensor_msgs/Image`, `rgb8`, 1920 × 1080) |
| Información | `/cam1/camera_info`, `/cam2/camera_info`: K de la calibración, con el punto principal real; distorsión cero |
| Marcos | `link_base → cam1_link → cam1_optical_frame` (y lo mismo con `cam2`), TF estáticas. La imagen sale con el marco óptico (z adelante, x derecha, y abajo) |
| Configurable | Posición, orientación (`rpy` o `look_at`), resolución, intrínsecos (campo de visión), frecuencia, planos de recorte, tópicos y marcos |
| Adicionales | Postes (solo visuales) y cuatro marcadores ArUco `DICT_4X4_50` de 6 cm sobre la mesa (solo visuales) |

Cómo se hizo (comprobado, no supuesto):

* El sensor se declara con `<lens><intrinsics>` y `<projection>`. Solo con `horizontal_fov`, Gazebo deja el
  punto principal en el centro de la imagen: con la calibración real (cy = 486 en vez de 540) el error era de
  unos 54 px. Con los intrínsecos, un punto conocido cae a menos de 1 px de lo previsto.
* **Distorsión:** ogre2 no renderiza el modelo de distorsión (`ImageBrownDistortionModel is not supported in
  ogre2`), aunque el SDF la declare, y `CameraInfo` sí la anunciaría. Por eso la imagen es ideal y
  `CameraInfo` lleva distorsión cero. La cámara real sí tiene distorsión: lo que se pruebe aquí no incluye ese
  efecto.
* El puente es `ros_gz_bridge` (ya instalado), configurado con un archivo YAML generado. No hace falta
  `ros_gz_image`.
* Gazebo escribe una advertencia sobre `gz_frame_id` ("not defined in SDF. Copying"): es un elemento que el
  plugin lee igualmente, y es el que da el `frame_id` óptico a las imágenes.
* Con `cameras:=false` (el valor por defecto) el mundo es idéntico al anterior.

`verify_cameras` recibe las imágenes como lo haría un nodo de visión y comprueba: imagen (tamaño y
codificación), marcos, `CameraInfo`, frecuencia, TF y marcadores ArUco. Los marcadores se detectan con la
herramienta de calibración del proyecto (`surgical_assistant.extrinsics`), que también recupera la pose de la
cámara: con 4 marcadores coplanares queda a 0,9 mm y 0,05° de la configurada. Los umbrales
(`camera_check.py`) son provisionales.

Resultados medidos (sin MoveIt cargado, 10 Hz): las dos cámaras pasan todas las comprobaciones, salvo el marcador
M3 de `cam2` (ver oclusión), con errores del centro de los marcadores de 0,6 a 0,8 px (el desfase de medio píxel viene de la convención de coordenadas de
Gazebo frente a la de OpenCV).

Límites y hallazgos:

* **Frecuencia.** Gazebo publica exactamente a la frecuencia configurada (se midió con `gz topic -f`), pero con
  MoveIt en marcha el puente hacia ROS entrega solo el 80-90 %: 4,1-4,6 Hz de 5, 7,7-8,5 de 10 y 23-26 de 30.
  Sin MoveIt llegaron 9,6-9,9 Hz de 10. Ampliar las colas del puente no lo mejoró. Los nodos de visión
  procesan como máximo 5 Hz (`max_rate_hz`), por eso el valor por defecto es 5 Hz. El verificador avisa
  cuando llega menos del 90 % y falla por debajo del 70 %. La causa de fondo (carga de CPU, DDS con mensajes
  de 6 MB) no se investigó más.
* **Oclusión.** Con el robot en su postura de espera, **el brazo tapa el marcador M3 desde `cam2`**. Para la
  calibración conviene mover M3 o añadir otro marcador. El verificador lo trata como advertencia y exige al
  menos 3 marcadores detectados.
* **Visualización.** Las imágenes se inspeccionaron guardándolas con `--save` y abriéndolas. No se probó
  `rqt_image_view` ni la ventana de Gazebo con las cámaras.
* El `frame_id` de `link_base` supone que el origen del mundo de Gazebo coincide con él, como en la celda.
* El brazo y las zonas aparecen en las imágenes; no hay profundidad ni mano simulada, así que los nodos de
  detección de instrumentos y de mano no tienen aún con qué probarse (faltan sus modelos).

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

### Control del gripper

Si `gripper.control.joint` está definido en `gripper.yaml`, el launch añade, sin tocar los archivos
oficiales: un `<ros2_control>` para esa articulación (solo comando de posición; las articulaciones
`mimic` únicamente exponen su estado), un controlador en `ros2_control`, su entrada en el gestor de
controladores de MoveIt y un grupo de planificación `gripper` con los estados `open` y `close`.
Todo sale de la configuración: ningún nombre de articulación está escrito en el código.

| `control.type` | Controlador | Acción | Estado |
|---|---|---|---|
| `trajectory` (por defecto) | `joint_trajectory_controller` (ya instalado) | `/<controlador>/follow_joint_trajectory` | Probado |
| `parallel_gripper` | `parallel_gripper_action_controller/GripperActionController` (paquete `ros-jazzy-parallel-gripper-controller`, hay que instalarlo) | `/<controlador>/gripper_cmd` | Probado |

Con el controlador de trayectoria no hay fuerza máxima ni detección de bloqueo. El de gripper
paralelo ofrece `max_effort`, `allow_stalling` y `stalled`; la configuración generada activa
`allow_stalling`: si la articulación se detiene (velocidad bajo 1 mm/s durante 1 s), la acción
termina con éxito y `stalled` verdadero. Cuál usar depende de qué admita el ESP32, que no se conoce.

Comandos, con la simulación lanzada con `gripper:=true`:

```bash
ros2 run surgical_cell_sim gripper_command open          # o close, o --position 0.004
ros2 run surgical_cell_sim verify_gripper_control        # pruebas 3 y 4: abrir y cerrar, y que el mimic siga
ros2 run surgical_cell_sim verify_gripper_moveit         # lo mismo a través de MoveIt (grupo gripper)
```

Se probó con `test/fixtures/deslizadores_prueba.xacro` (base y dos deslizadores, uno `mimic` del
otro, de medidas y masas arbitrarias; **no es un gripper**) con *bullet-featherstone*:
el controlador se activa, abrir y cerrar llegan al objetivo (tolerancia 2 mm), el `mimic` sigue a
la articulación principal con su multiplicador (gz_ros2_control lo registra y el motor lo aplica)
y MoveIt planifica y ejecuta ambos movimientos. El brazo mantiene sus 20/20 de `verify_motion`.

Notas:

* **Ganancia de posición (`control.position_gain`, solo con `parallel_gripper`).** `gz_ros2_control`
  convierte la posición pedida en una velocidad: ganancia × error × frecuencia del controlador
  (1000 Hz). Si esa velocidad supera el límite de la articulación, el movimiento colapsa a unos
  0,9 mm/s, el controlador lo toma por bloqueo y termina sin llegar. Medido con el banco (recorrido
  1 cm, límite 0,1 m/s): ganancia 0,005 llega; 0,02, 0,1 (la del plugin) y 1 no. `verify_gripper`
  recomienda `ganancia <= 0,5 · velocidad máxima / (recorrido · 1000)` y avisa si no se cumple.
  El controlador de trayectoria no lo sufre porque su consigna avanza poco a poco.
* El controlador paralelo da por terminado el movimiento al detenerse, así que puede quedar a
  menos de 1 mm del objetivo (en las pruebas, entre 0,5 y 0,6 mm); la tolerancia de las pruebas es
  de 2 mm.
* Pedir una posición más allá del tope mecánico (0,02 m con tope en 0,01 m) deja la articulación en
  el tope y `gripper_command` lo informa como "se detuvo antes" (código 2).
* MoveIt necesita un límite de aceleración para la articulación del gripper
  (`control.max_acceleration`); sin él no puede planificarla, aunque el controlador sí responde.
* Cerrar sobre un objeto no está probado, solo contra el tope mecánico. Con el controlador de
  trayectoria la acción lo informaría como fallo de tolerancia; con el paralelo, como bloqueo.
* El plugin de hardware del Xacro envolvente es el de simulación (`$(arg ros2_control_plugin)`).
  Con el gripper real, el ESP32 necesitará su propia interfaz de hardware.

### Batería de pruebas del gripper

```bash
ros2 run surgical_cell_sim gripper_tests --config <gripper.yaml> --output simulation_ws/resultados
```

Con la simulación lanzada con `gripper:=true`. Ejecuta las pruebas que no dependen de la geometría
y deja el resto como `PENDIENTE`, con sus requisitos y su criterio de aceptación en el informe.

| # | Prueba | Estado | Qué comprueba |
|---|---|---|---|
| 1 | Carga del gripper con el Lite 6 | Implementada | El gripper está en `robot_description`, su controlador activo y sus articulaciones en `/joint_states` |
| 2 | Montaje | Implementada | La base está donde dice el URDF (1 mm) y la distancia brida → punto de agarre (aviso fuera de 10-13 cm) |
| 3 | Abrir | Implementada | La articulación llega a `open_position` (2 mm) y las `mimic` la siguen |
| 4 | Cerrar | Implementada | Ídem con `close_position` |
| 5 | Contacto con el objeto | Pendiente: gripper real | Al cerrar, la articulación se detiene antes de la posición cerrada |
| 6 | Agarre estable | Pendiente | El objeto no se mueve respecto a la brida durante `hold_s` ni cae |
| 7 | Elevación | Pendiente | El objeto sube `lift_height_m` sin deslizarse |
| 8 | Transporte entre zonas | Pendiente (y zona de entrega definitiva) | Llega a la zona de entrega sin deslizarse ni caer |
| 9 | Liberación | Pendiente | Tras abrir queda en reposo y no sigue a la brida |

Las pruebas 5-9 necesitan el gripper real, la pose de agarre y un instrumento. Sus criterios están
programados en `grasp_tests.py` y probados con datos sintéticos (incluidos casos que deben fallar),
pero **no se han ejecutado en Gazebo**: no hay nada con lo que ejecutarlas sin inventar un gripper.
Los umbrales de `config/grasp_criteria.yaml` son provisionales. Sin sensor de contacto, la prueba 5
usa como única evidencia que la articulación se detenga antes de cerrar; las 6-9 usan la pose del
objeto que informa Gazebo, que **el sistema real no tendrá**.

Un `PENDIENTE` no es un aprobado: mientras quede alguno, el gripper del proyecto no está integrado.

Limitaciones de esta etapa:

* Solo en Gazebo: el modo *fake hardware* usa el launch oficial y no admite el gripper.
* Supone el robot sin prefijo, como en la celda.
* Si el Xacro del gripper ya trae su propio `<ros2_control>`, poner `control.add_ros2_control: false`.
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
  zona de instrumental (34 cm al frente × 30 cm de ancho) y la de entrega (28 × 26 cm, desde x = −0,065 m)
  vienen del documento de disposición del banco (2026-12-16); la de entrega sigue siendo una marca modelada.
* La mesa no tiene suelo ni patas (altura sin definir). Voz y visión (modelos de detección, mano y ASR) no se
  ejecutan en este workspace.
* El objeto de prueba solo existe en Gazebo: MoveIt no lo conoce y puede planificar a través de
  él. Su coeficiente de fricción no tiene efecto con el motor por defecto: contra la mesa,
  *bullet-featherstone* usa 1,0.
* Las zonas son solo visuales. La colisión con la mesa se verificó en la planificación de MoveIt;
  no se probó un choque físico en Gazebo.
* En Gazebo, con *bullet-featherstone*, J4 no pasa de unos 1,14 rad/s (coincide con el esfuerzo y
  el amortiguamiento del modelo; es una inferencia) y J6 se vuelve inestable al pedir 2 rad/s
  (causa no determinada). Con *DART*, J4 se queda en unos 0,18 rad/s.
* `workspace_limits` (surgical_ws) va de x = 0,08 a 0,42 m y de y = −0,20 a 0,40 m, y no cubre toda la zona de
  entrega actual (x desde −0,065 m, y hasta 0,43 m) ni empieza en x = 0,065 m de la de instrumental. No se
  modificó: hay que decidirlo antes de usar el coordinador con movimiento.
* `move_group` ha terminado en algunas sesiones con *segmentation fault* al apagar. Causa no
  investigada.
* La mesa se publica al arrancar: si se reinicia `move_group` aparte, hay que volver a publicarla.
