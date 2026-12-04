# simulation_ws

Workspace ROS 2 (Jazzy) para los componentes **específicos de la simulación** del asistente
quirúrgico: descripción de la celda y del robot, mundos y archivos launch.

La lógica de la aplicación (voz, visión y coordinación) y los mensajes viven en `surgical_ws/`.
Este workspace se apoya en aquel como *overlay*: **no se copia código** entre ambos.

Estado: todavía sin paquetes. Los paquetes irán en `src/`.

## Cómo se compilará (cuando haya paquetes)

Desde la raíz del repositorio, con `surgical_ws` ya compilado (ver `surgical_ws/README.md`),
en una terminal nueva:

```bash
source /opt/ros/jazzy/setup.bash
source venv/bin/activate
source surgical_ws/install/setup.bash      # workspace base
cd simulation_ws
python3 -m colcon build --symlink-install
source install/setup.bash
```
