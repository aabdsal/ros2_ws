# clase_ws: control cinemático y SLAM en ROS 2

Workspace de prácticas para las clases de **control cinemático** (Klančar et al., *Wheeled Mobile Robotics*, caps. 2 y 3) y **SLAM Toolbox**. Funciona sin Gazebo: incluye un simulador cinemático propio de un robot diferencial con LiDAR, odometría con deriva configurable y colisiones con las paredes.

Probado con **ROS 2 Jazzy** (Python 3.12). Debería funcionar igual en Lyrical; para Humble, ver el final.

```
clase_ws/
├── src/
│   ├── clase_sim/        simulador, URDF, RViz
│   ├── clase_control/    go_to_pose (ej. 3.3) y traj_tracker (ej. 3.9 y 3.10)
│   └── clase_slam/       configuración y launch de slam_toolbox
└── tools/practica0.py    práctica 0 sin ROS: discretización y lazo digital
```

## Instalación

```bash
sudo apt install ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-nav2-map-server \
                 ros-$ROS_DISTRO-teleop-twist-keyboard ros-$ROS_DISTRO-robot-state-publisher \
                 ros-$ROS_DISTRO-rviz2 python3-numpy
cd clase_ws
colcon build --symlink-install
source install/setup.bash
```

Hay que hacer `source install/setup.bash` en cada terminal nueva.

## Práctica 0: discretización, sin ROS

```bash
python3 tools/practica0.py          # tablas
python3 tools/practica0.py --plot   # y figuras (matplotlib)
```

Debe salir la tabla de la diapositiva de comparación numérica: con Ts = 0,033 s, Euler acumula 16,5 mm y la trapezoidal 0,05 mm. También aparece el lazo de orientación con K·Ts = 0,15 / 0,66 / 1,5 / 2 / 2,5: el error converge, oscila amortiguado, oscila sin converger o diverge.

## Práctica 1: control cinemático

### go_to_pose (ejemplo 3.3, punto intermedio)

```bash
ros2 launch clase_control go_to_pose.launch.py
```

El robot sale de [1, 0, 100°] y va a [4, 4, 0°]. En RViz (Fixed Frame `odom`), la herramienta **2D Goal Pose** manda objetivos nuevos.

Resultado de referencia, con el simulador por defecto: llega en unos 13 s a (3,97; 3,99) y se para a 5 cm (la tolerancia).

Experimentos:

| Comando (argumentos) | Qué se ve |
| --- | --- |
| `k_w:=1.0` | Giro lento, curvas amplias |
| `k_w:=25.0 k_v:=0.1 rate:=10.0 tau_motor:=0.0 alpha_max:=100.0` | K·Ts = 2,5: el error de orientación oscila de forma sostenida (±0,065 rad) |
| `k_w:=5.0 k_v:=0.1 rate:=10.0 tau_motor:=0.0 alpha_max:=100.0` | K·Ts = 0,5: el mismo caso, sin oscilar |
| `error_wheel_separation:=0.05` | La odometría «llega» pero el robot real (ruta verde en RViz) no |

Dos detalles que conviene descubrir en clase:

- **La saturación esconde la ganancia.** `go_to_pose` satura v y ω con la misma escala, para conservar la curvatura. Lejos del objetivo, v = k_v·D se satura mucho y ω queda dividida por el mismo factor, así que la ganancia efectiva es K/s. Por eso, para ver el efecto de K·Ts hay que bajar k_v.
- **La fase 1 del libro no es robusta.** Con `fase1: libro` en `config/control.yaml`, la fase 1 solo corrige la orientación hacia φ_ref, como en el listado 3.2. Con el retardo del motor y el ruido, el robot entra en la fase 1 desplazado algo más de 5 cm, pasa junto al objetivo y no se para nunca. Por defecto (`fase1: objetivo`) apunta al objetivo y usa la ley mejorada (ec. 3.13).

### traj_tracker (ejemplos 3.9 y 3.10, el «ocho»)

```bash
ros2 launch clase_control traj_tracker.launch.py                     # Lyapunov
ros2 launch clase_control traj_tracker.launch.py modo:=lineal
ros2 launch clase_control traj_tracker.launch.py modo:=feedforward   # lazo abierto
```

Resultados de referencia en la segunda vuelta: con `lyapunov`, error máximo de unos 6 mm; con `feedforward`, entre 0,8 y 0,9 m. La referencia sale en azul en RViz.

Para ver los errores en PlotJuggler (o con `ros2 topic echo`):

| Topic | Contenido |
| --- | --- |
| `/go_to_pose/error` | [D, e_φ, fase] |
| `/traj_tracker/error` | [e_x, e_y, e_φ, v_ref, ω_ref, error de posición] |

## Práctica 2: SLAM Toolbox

### Mapear

```bash
ros2 launch clase_slam mapeo.launch.py
# en otra terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

RViz se abre con Fixed Frame `map`. Conducir despacio, recorrer la sala y volver al punto de partida para provocar un cierre de bucle. Con `error_wheel_separation:=0.05`, la odometría (ruta naranja) acaba separada unos 1 m de la verdad (verde) tras 45 s, mientras que la pose de SLAM se queda a menos de 2 cm.

### Guardar

```bash
mkdir -p ~/mapas
# Mapa de ocupación para Nav2 / AMCL (.pgm + .yaml)
ros2 run nav2_map_server map_saver_cli -f ~/mapas/laboratorio
# Grafo para slam_toolbox (.posegraph + .data); ruta absoluta y sin extensión
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/mapas/laboratorio'}"
```

### Localizarse sobre el mapa guardado

```bash
ros2 launch clase_slam localizacion.launch.py mapa:=$HOME/mapas/laboratorio
```

El robot arranca en `map_start_pose: [0, 0, 0]`, la misma pose en la que arrancó al mapear. En modo localización, slam_toolbox no admite `map_start_at_dock`. Si la pose no encaja, corregirla con **2D Pose Estimate**.

La localización es precisa (unos milímetros) dentro de la zona por la que se condujo al mapear y empeora fuera de ella (hasta unos 0,25 m en nuestras pruebas): hay que mapear todo lo que se vaya a recorrer.

### Controlar sobre el mapa (práctica 2.3)

```bash
ros2 launch clase_slam control_en_mapa.launch.py
```

go_to_pose lee la pose de TF `map → base_link` (`pose_source: tf`). Los objetivos se mandan con 2D Goal Pose en RViz. Pregunta para la memoria: ¿qué hace el controlador cuando slam_toolbox corrige `map → odom` de golpe?

## Referencia rápida

### Simulador (`clase_sim`)

| Topic | Tipo | Notas |
| --- | --- | --- |
| `/cmd_vel` (entrada) | TwistStamped | `cmd_vel_stamped:=false` para Twist |
| `/odom` y TF `odom → base_link` | Odometry | Integración trapezoidal de los encoders, con errores de calibración y ruido |
| `/scan` | LaserScan | 360 rayos, 10 Hz, 8 m, frame `laser` |
| `/ground_truth`, `/ground_truth_path` | Odometry, Path | Pose real, en el marco `ground_truth_frame` |
| `/odom_path` | Path | Lo que cree la odometría |

Parámetros principales, en `clase_sim/config/sim.yaml`: `wheel_separation` (0,40 m), `wheel_radius` (0,08 m), `tau_motor` (0,1 s, lazo interior de primer orden), `a_max`, `alpha_max`, `error_wheel_separation`, `error_wheel_radius`, `ruido_odom` y `ruido_scan`.

Modelo del simulador:

- **Movimiento real:** integración exacta del arco (ec. 2.7, forma con sinc).
- **Lazo interior:** primer orden con límites de aceleración.
- **Odometría:** trapezoidal sobre los incrementos de rueda, con los L y r que «cree» el robot.

Al arrancar, odom coincide con la pose real. Si el robot choca, no avanza, pero la odometría sigue contando, como cuando una rueda patina.

### Controladores (`clase_control`)

Parámetros en `config/control.yaml`:

- `rate` es 1/Ts del lazo digital.
- `pose_source` vale `odom` o `tf`.
- Ganancias: `k_v`, `k_w`, `r`, `tol` (go_to_pose); `zeta`, `g`, `modo` (traj_tracker).

Las leyes están en `clase_control/leyes.py`, sin ROS, para poder probarlas aparte.

## Notas

- **Al cerrar con Ctrl+C**, slam_toolbox (Jazzy) a veces termina con `context cannot be slept with because it's invalid`. Es un fallo conocido del propio nodo al apagarse y no afecta a nada.
- **`--symlink-install`** puede fallar en entornos con setuptools muy reciente (por ejemplo, conda/RoboStack). En ese caso, compilar con `colcon build` a secas.
- **Humble:** el simulador y los nodos funcionan. En teleop no existe `stamped:=true`, así que hay que lanzar con `cmd_vel_stamped:=false` en el simulador y en `control.yaml`. Los launch de slam_toolbox de Humble no son lifecycle, pero aceptan los mismos argumentos.
- **Robot real o Gazebo:** lanzar los controladores con `sim:=false` y remapear `cmd_vel` al controlador de ruedas (`/diff_drive_controller/cmd_vel`). En `mapeo.yaml`, ajustar `base_frame` y `scan_topic`.
