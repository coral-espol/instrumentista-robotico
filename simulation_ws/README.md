# simulation_ws

Workspace ROS 2 (Jazzy) para los componentes **específicos de la simulación** del asistente
quirúrgico: descripción de la celda y del robot, mundos y archivos launch.

La lógica de la aplicación (voz, visión y coordinación) y los mensajes viven en `surgical_ws/`.
Este workspace se apoya en aquel como *overlay*: **no se copia código** entre ambos.

## Paquetes

* `surgical_cell_sim`: mesa en la escena de MoveIt 2, launch del Lite 6 con fake hardware y verificación.
  La geometría está en `src/surgical_cell_sim/config/cell.yaml` (valores provisionales).

Requiere `xarm_ros2` (rama `jazzy`, commit `1d4e87a`) compilado en `~/xarm_ws`.

## Compilar

Desde la raíz del repositorio, en una terminal nueva y con `surgical_ws` ya compilado:

```bash
source /opt/ros/jazzy/setup.bash
source ~/xarm_ws/install/setup.bash
source venv/bin/activate
source surgical_ws/install/setup.bash      # workspace base
cd simulation_ws
python3 -m colcon build --symlink-install
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## Ejecutar y verificar (solo fake hardware)

```bash
ros2 launch surgical_cell_sim lite6_cell_fake.launch.py   # terminal 1
ros2 run surgical_cell_sim verify_motion                  # terminal 2, mismo orden de carga
```

El fake hardware no simula física: no demuestra seguridad en el robot real.
