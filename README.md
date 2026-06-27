# ur3_palletizing

Paletizado parametrizable con UR3/UR30 sobre **MoveIt 2**, **ROS 2 Jazzy** y **Gazebo Sim**.

> Trabajo 1 — Laboratorio de Robótica
> Universidad Europea de Madrid — Junio 2026
> Equipo: Adrián Santero Alonso, Johalex Arrieta Pérez, Antonio García Alcón

---

## Resumen

Esta aplicación implementa una tarea industrial de paletizado: el robot recorre, para
cada caja, un ciclo de recogida (PICK) y colocación (PLACE) sobre un pallet, siguiendo un
patrón configurable de `N filas × M columnas × K capas`. El número y la disposición de las
cajas se definen en un archivo YAML **sin tocar código**.

La planificación se realiza con **objetivos articulares** (los 6 ángulos del robot) en lugar
de poses cartesianas, lo que resulta mucho más robusto en el entorno simulado de la celda
(no depende de cinemática inversa ni de la mezcla de marcos TF entre Gazebo y MoveIt).

## Requisitos

- Ubuntu 24.04
- ROS 2 Jazzy
- MoveIt 2 (`moveit_ros_planning`)
- Gazebo Sim (versión integrada con ROS 2 Jazzy)
- Paquetes del profesor: `robot_description`, `robot_control`, `robot_cell_moveit`
- Middleware recomendado: **CycloneDDS** (`export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`)

## Estructura del paquete

```
ur3_palletizing/
├── config/
│   └── palletizing.yaml          # parámetros del patrón (filas/columnas/capas)
├── launch/
│   └── palletizing.launch.py     # launcher principal
├── ur3_palletizing/
│   ├── __init__.py
│   ├── pattern_generator.py      # función pura: genera la rejilla del pallet
│   └── palletizing_node.py       # nodo ROS 2 asíncrono (metas articulares)
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
```

## Compilación

```bash
cd ~/ros2_ws
colcon build --packages-select ur3_palletizing --symlink-install
source install/setup.bash
```

## Uso

El sistema arranca en **3 terminales** en este orden:

### Terminal 1 — Gazebo Sim con la celda
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot_description gz_cell.launch.py
```
Espera hasta `Entity creation successful` y a ver la celda en 3D.

### Terminal 2 — MoveIt 2 + RViz
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot_cell_moveit demo.launch.py
```
En RViz, Planning Group = `ur_arm`.

### Terminal 3 — Paletizado automatizado
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ur3_palletizing palletizing.launch.py
```

En la terminal verás los logs del ciclo:
```
Patron: 3x3x1 = 9 cajas.
Inicio del paletizado.
  -> HOME: [...]
    HOME OK
  -> PICK caja 1: [...]
    PICK caja 1 OK
  -> PLACE caja 1: [...]
    PLACE caja 1 OK
  ...
Paletizado COMPLETO: 9 cajas colocadas.
```

## Probar el generador de patrón sin robot

`pattern_generator.py` es una función pura sin dependencias de ROS:
```bash
ros2 run ur3_palletizing pattern_demo
```
Imprime las posiciones del pallet generadas a partir del YAML (útil para validar el patrón
antes de mover nada).

## Modificar el patrón

Edita `config/palletizing.yaml`:
```yaml
filas: 3                       # cajas en eje X
columnas: 3                    # cajas en eje Y
capas: 1                       # capas verticales
box_size_x: 0.06
box_size_y: 0.06
box_size_z: 0.04
pallet_origin: [-0.20, 0.30, 0.15]
approach_height: 0.10
rotacion_alterna: false
```
Después recompila:
```bash
cd ~/ros2_ws
colcon build --packages-select ur3_palletizing --symlink-install
```

## Diseño técnico

### Metas articulares en rejilla

Para cada caja `(fila, columna, capa)` el nodo genera una configuración articular partiendo
de una pose base validada como alcanzable, y la modifica así:

- **columna** → giro de la base (`ur30_shoulder_pan_joint`)
- **fila** → codo (`ur30_elbow_joint`)
- **capa** → elevación del hombro (`ur30_shoulder_lift_joint`)

Las muñecas se mantienen fijas. Los valores se acotan a una banda segura para que la
planificación no falle. Así cada caja produce un movimiento claramente distinto, repartido
sobre el pallet.

### Arquitectura asíncrona

El nodo implementa una máquina de estados que **no bloquea el executor de ROS 2**. Tras
enviar cada meta con `send_goal_async`, registra un callback con `add_done_callback`. Esto
evita el error `RuntimeError: Executor is already spinning`.

### `plan_only = True`

`goal.planning_options.plan_only = True` indica a MoveIt que **planifique pero no ejecute**
en un controlador real. La trayectoria se visualiza en RViz mediante el controlador interno
del demo de MoveIt. La celda standalone no incluye controladores `ros2_control` reales.

### Temporización para visualización

El temporizador entre estados está a **8 s** para que RViz pueda renderizar cada trayectoria
de forma fluida en la máquina virtual (con valores más bajos, el render puede saltarse
movimientos por falta de CPU).

## Limitaciones conocidas

| # | Limitación | Estado / workaround |
|---|------------|---------------------|
| 1 | Sin control de gripper ni `ros2_control` real en la celda | Trabajo en modo `plan_only=True`; ejecución real con `plan_only=False` devuelve error `-4` (CONTROL_FAILED) |
| 2 | Las cajas no se manipulan físicamente | Se demuestra el patrón de movimiento, no la sujeción física |
| 3 | Mimic joint del gripper no soportado por la física actual | Warning ignorable, no afecta al paletizado |

## Trabajo futuro

- [ ] Integrar control del gripper para agarre/suelta efectivos.
- [ ] Configurar `joint_trajectory_controller` de `ros2_control` para ejecución real (`plan_only=False`).
- [ ] Unificar los árboles TF de Gazebo y MoveIt.

## Lenguaje y licencia

- **Lenguaje**: Python 3.12 (rclpy).
- **Licencia**: MIT.

## Referencias

- ROS 2 Jazzy: https://docs.ros.org/en/jazzy/
- MoveIt 2: https://moveit.picknik.ai/main/index.html
- Universal Robots ROS 2 Driver: https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver
- Gazebo Sim: https://gazebosim.org/docs/
