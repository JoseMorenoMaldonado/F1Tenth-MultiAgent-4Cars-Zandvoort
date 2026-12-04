# F1Tenth Multi-Agent Autonomous Racing & Obstacle Avoidance (ROS 2 Humble)

Entorno de simulación multi-agente en **ROS 2 Humble** basado en `f1tenth_gym_ros` y `f110_gym` configurado para ejecutar **4 vehículos autónomos simultáneos** (`ego_racecar` + 3 oponentes dinámicos) sobre el circuito personalizado **Zandvoort con obstáculos (`Zandvoort_obs_map`)**.

---

## 1. Arquitectura del Sistema Multi-Agente

El simulador instancia cuatro vehículos independientes dentro de una misma simulación física de `f110_gym`, cada uno con su propio árbol de transformadas (`TF`), odometría, sensor LiDAR 2D, modelo URDF/Xacro diferenciado por color y tópico de control Ackermann:

| Agente | Namespace ROS 2 | Color en RViz2 | Tópico LiDAR (`LaserScan`) | Tópico Odometría (`Odometry`) | Tópico Control (`AckermannDriveStamped`) | Velocidad Máx. |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Ego Vehicle** | `ego_racecar` | Cian / Azul | `/scan` | `/ego_racecar/odom` | `/drive` | `5.5 m/s` |
| **Oponente 1** | `opp_racecar` | Naranja | `/opp_scan` | `/opp_racecar/odom` | `/opp_drive` | `3.2 m/s` |
| **Oponente 2** | `opp2_racecar` | Verde | `/opp2_scan` | `/opp2_racecar/odom` | `/opp2_drive` | `3.0 m/s` |
| **Oponente 3** | `opp3_racecar` | Magenta | `/opp3_scan` | `/opp3_racecar/odom` | `/opp3_drive` | `2.6 m/s` |

### Características Principales Implementadas
* **Escalado a 4 Agentes (`num_agent: 4`):** `gym_bridge.py` inicializa los 4 agentes en `f110_gym`, publica las transformadas `map -> <agent>/odom -> <agent>/base_link -> <agent>/laser` y sincroniza los 4 tópicos `sensor_msgs/LaserScan`.
* **Modelos Xacro/URDF Personalizados:** Modelos dedicados (`ego_racecar.xacro`, `opp_racecar.xacro`, `opp2_racecar.xacro`, `opp3_racecar.xacro`) para distinguir visualmente cada vehículo y su nube de puntos LiDAR (`FlatColor`) en RViz2.
* **Tráfico Dinámico con Velocidades Escalonadas:** Los tres oponentes ejecutan controladores reactivos autónomos (`opp_follow`, `opp2_follow`, `opp3_follow`) del paquete `controllers` con límites de velocidad diferenciados (**3.2 m/s**, **3.0 m/s** y **2.6 m/s**) para generar adelantamientos y tráfico realista en pista.
* **Protección Anticolisión en `gym_bridge.py`:** Al detectarse contacto físico contra muros u obstáculos (`in_collision`), el puente corta el empuje hacia adelante y aplica una acción segura de frenado/retroceso para impedir que los vehículos atraviesen paredes.
* **Mapa Personalizado con Obstáculos (`Zandvoort_obs_map`):** Mapa de ocupación editado con barreras y obstáculos estáticos adicionales en pista para evaluar evasión tanto frente a obstáculos fijos como móviles.

---

## 2. Arquitectura del Controlador (`Follow the Gap + Disparity Extender`)

Para resolver las limitaciones del algoritmo *Follow the Gap* convencional frente a bloques rectangulares estáticos y múltiples vehículos dinámicos en pista, se desarrolló una arquitectura reactiva en `src/controllers/controllers/gap_follow.py`:

* **Preprocesamiento LiDAR (`preprocess_lidar`):** Filtrado de lecturas `NaN`/`Inf`, acotamiento de alcance máximo (`4.0 m`) y recorte del campo de visión (FOV) a $\pm 85^\circ$ para aislar paredes laterales paralelas al chasis.
* **Extensión de Disparidades (`extend_disparities`):** Detección de saltos bruscos de distancia ($> 0.30\text{ m}$) entre rayos adyacentes del LiDAR para identificar los bordes reales de cada obstáculo y de los 3 oponentes, proyectando un margen lateral proporcional al ancho del vehículo (`CAR_WIDTH = 0.74 m`).
* **Umbral Dinámico de Brecha (`find_max_gap`):** Cálculo adaptativo (`max_visible * 0.78`) que descarta rincones cerrados y selecciona exclusivamente el pasillo navegable más amplio, apuntando a su centro geométrico.
* **Control Cinemático Acoplado:** Modulación continua de velocidad mediante un cono frontal de proximidad ($\pm 25$ rayos) y factor de curvatura de dirección:
  * **Agente Principal (`ego_racecar` — `gap_follow.py`):** `MAX_SPEED = 5.5 m/s`, `MIN_SPEED = 1.2 m/s`.
  * **Oponente 1 (`opp_racecar` — `opp_follow.py`):** `MAX_SPEED = 3.2 m/s`, `MIN_SPEED = 1.2 m/s`.
  * **Oponente 2 (`opp2_racecar` — `opp2_follow.py`):** `MAX_SPEED = 3.0 m/s`, `MIN_SPEED = 1.2 m/s`.
  * **Oponente 3 (`opp3_racecar` — `opp3_follow.py`):** `MAX_SPEED = 2.6 m/s`, `MIN_SPEED = 1.2 m/s`.

---

## 3. Estructura del Repositorio

```text
F1Tenth-MultiAgent-4Cars-Zandvoort/
├── README.md
└── src/
    ├── controllers/
    │   ├── controllers/
    │   │   ├── gap_follow.py               # Controlador principal (ego_racecar) + telemetría
    │   │   ├── opp_follow.py               # Controlador autónomo Oponente 1 (3.2 m/s)
    │   │   ├── opp2_follow.py              # Controlador autónomo Oponente 2 (3.0 m/s)
    │   │   └── opp3_follow.py              # Controlador autónomo Oponente 3 (2.6 m/s)
    │   └── setup.py
    └── f1tenth_gym_ros/
        ├── config/
        │   └── sim.yaml                    # Configuración num_agent: 4 y parrilla a 5.2 m
        ├── f1tenth_gym_ros/
        │   └── gym_bridge.py               # Puente ROS 2 multi-agente + protección anticolisión
        ├── launch/
        │   ├── gym_bridge_launch.py        # Launch de simulación, TFs y RViz2
        │   ├── gym_bridge.rviz             # Configuración visual de 4 LaserScans y 4 modelos
        │   ├── ego_racecar.xacro           # Modelo URDF/Xacro Ego (Cian)
        │   ├── opp_racecar.xacro           # Modelo URDF/Xacro Oponente 1 (Naranja)
        │   ├── opp2_racecar.xacro          # Modelo URDF/Xacro Oponente 2 (Verde)
        │   └── opp3_racecar.xacro          # Modelo URDF/Xacro Oponente 3 (Magenta)
        └── maps/
            ├── Zandvoort_obs_map.png       # Mapa editado con obstáculos estáticos en pista
            └── Zandvoort_obs_map.yaml      # Metadatos de resolución y origen del mapa
```

---

## 4. Requisitos e Instalación

### Prerrequisitos
* **Sistema Operativo:** Ubuntu 22.04 LTS
* **Distribución ROS 2:** ROS 2 Humble Hawksbill (`ros-humble-desktop`)
* **Dependencias Python y ROS:** `colcon`, `transforms3d`, `xacro`, `ackermann_msgs`, `nav2_map_server`, `rviz2`, `f110_gym`, `pillow`.

### Clonar y Compilar el Workspace
```bash
mkdir -p ~/sim_ws/src
cd ~/sim_ws/src
git clone [https://github.com/JoseMorenoMaldonado/F1Tenth-MultiAgent-4Cars-Zandvoort.git](https://github.com/JoseMorenoMaldonado/F1Tenth-MultiAgent-4Cars-Zandvoort.git)
cd ~/sim_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build
source install/setup.bash
```

---

## 5. Configuración de la Parrilla de Salida y Mapa

### Poses Iniciales (`src/f1tenth_gym_ros/config/sim.yaml`)
Los 4 vehículos parten alineados sobre la recta principal de `Zandvoort_obs_map` con orientación $\theta = 1.2435\text{ rad}$ y separación longitudinal de $5.2\text{ m}$ entre centros:

```yaml
bridge:
  ros__parameters:
    num_agent: 4
    map_path: '/home/jose/sim_ws/src/F1Tenth-MultiAgent-4Cars-Zandvoort/src/f1tenth_gym_ros/maps/Zandvoort_obs_map'
    map_img_ext: '.png'
    # Ego Racecar (Cian)
    sx: -4.77
    sy: -13.33
    stheta: 1.2435
    # Oponente 1 (Naranja)
    sx1: -3.10
    sy1: -8.40
    stheta1: 1.2435
    # Oponente 2 (Verde)
    sx2: -1.43
    sy2: -3.48
    stheta2: 1.2435
    # Oponente 3 (Magenta)
    sx3: 0.24
    sy3: 1.45
    stheta3: 1.2435
```
*(Nota: Ajusta `map_path` en `sim.yaml` y en `gym_bridge.py` si clonas el repositorio en una ruta distinta a `/home/jose/sim_ws/...`).*

### Edición del Mapa de Ocupación (`Zandvoort_obs_map.png`)
El mapa sigue el estándar de ocupación de ROS (`0` = obstáculo negro, `255` = pista libre blanca, `205` = exterior gris). Para añadir o borrar obstáculos:

1. **Abrir el mapa en Pinta:**
   ```bash
   MAPS_DIR=~/sim_ws/src/F1Tenth-MultiAgent-4Cars-Zandvoort/src/f1tenth_gym_ros/maps
   pinta "$MAPS_DIR/Zandvoort_obs_map.png" &
   ```
2. **Dibujar o limpiar:** Usa el pincel/lápiz sin *antialiasing* en **negro puro (`#000000`)** para añadir obstáculos y **blanco puro (`#FFFFFF`)** para limpiar pista. Guarda (`Ctrl + S`) y cierra Pinta.
3. **Convertir a escala de grises pura (`mode='L'`) y recompilar:**
   Editores gráficos como Pinta suelen guardar la imagen con canal alfa (`RGBA`), lo cual afecta la lectura del servidor de mapas. Ejecuta el siguiente comando para eliminar la transparencia y actualizar `install/`:
   ```bash
   python3 -c '
   import os
   from PIL import Image
   p = os.path.expanduser("~/sim_ws/src/F1Tenth-MultiAgent-4Cars-Zandvoort/src/f1tenth_gym_ros/maps/Zandvoort_obs_map.png")
   im = Image.open(p)
   if im.mode in ("RGBA", "LA"):
       bg = Image.new("RGBA", im.size, (255, 255, 255, 255))
       im = Image.alpha_composite(bg, im.convert("RGBA"))
   im.convert("L").save(p)
   ' && cd ~/sim_ws && colcon build --packages-select f1tenth_gym_ros && source install/setup.bash
   ```

---

## 6. Ejecución Paso a Paso

### Paso 1: Lanzar el Simulador y RViz2
En una primera terminal, inicia el puente de simulación, el servidor de mapas, los 4 `robot_state_publisher` y RViz2:
```bash
cd ~/sim_ws
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

En RViz2 visualizarás:
* El circuito `Zandvoort_obs_map` con los obstáculos personalizados.
* Los 4 vehículos posicionados en la recta principal.
* Los 4 barridos LiDAR en colores diferenciados (`/scan`, `/opp_scan`, `/opp2_scan`, `/opp3_scan`).

### Paso 2: Activar los 3 Oponentes Autónomos
En una segunda terminal, ejecuta los controladores de tráfico para poner en marcha a `opp_racecar`, `opp2_racecar` y `opp3_racecar`:
```bash
cd ~/sim_ws
source install/setup.bash
ros2 run controllers opp_follow &
ros2 run controllers opp2_follow &
ros2 run controllers opp3_follow &
```

### Paso 3: Controlar el Vehículo Principal (`ego_racecar`)
Puedes conducir `ego_racecar` manualmente o lanzar el controlador autónomo `gap_follow` publicando comandos `ackermann_msgs/msg/AckermannDriveStamped` en `/drive`:

* **Opción A — Controlador Autónomo (`Follow the Gap + Disparity Extender`):**
  ```bash
  source ~/sim_ws/install/setup.bash
  ros2 run controllers gap_follow
  ```
* **Opción B — Teleoperación por teclado:**
  ```bash
  source ~/sim_ws/install/setup.bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```

---

## 7. Solución de Problemas Frecuentes

* **Los cambios en el mapa, `sim.yaml` o scripts `.py` no aparecen en RViz2:**
  ROS 2 carga los archivos instalados en `install/f1tenth_gym_ros/share/f1tenth_gym_ros/`. Ejecuta siempre `colcon build --packages-select f1tenth_gym_ros && source install/setup.bash` después de cualquier edición.
* **El mapa se ve completamente blanco tras editarlo en Pinta:**
  Pinta exporta PNG en modo `RGBA` con canal alfa. Ejecuta el bloque de conversión `PIL` de la Sección 5 para convertirlo a escala de grises de 8 bits (`L`) y recompila.
* **El LiDAR de algún oponente no aparece en RViz2:**
  Revisa en el panel izquierdo *Displays* de RViz2 que los tópicos `LaserScan-OPP1` (`/opp_scan`), `LaserScan-OPP2` (`/opp2_scan`) y `LaserScan-OPP3` (`/opp3_scan`) estén activados.
* **La teleoperación con teclado no mueve el vehículo:**
  Haz clic dentro de la terminal donde corre `teleop_twist_keyboard` para darle foco al teclado y asegúrate de que `kb_teleop: True` esté habilitado en `sim.yaml`.

## 8. Validación y Telemetría Multi-Agente

https://espolec-my.sharepoint.com/:x:/g/personal/josaumor_espol_edu_ec/cQpZRTheKVnWRoP-lkHh6wd5EgUDDIZlZVf2FUXMEMMtt-P2RA

La telemetría de `telemetria_4_vehiculos.csv` (28,884 muestras en **722.12 s** totales, con inicio de marcha sincronizado en $t = 35.82\text{ s}$) confirma que los 4 vehículos completaron la prueba **sin colisiones ni detenciones** (0 muestras por debajo de $0.8\text{ m/s}$ tras arrancar) y con múltiples rebases limpios en pista.

![Resumen de Trayectorias y Velocidades](media/telemetria_4_vehiculos_resumen.png)

### Resumen Estadístico por Vehículo (en marcha: $t \in [35.82, 722.12]\text{ s}$)

| Agente | Vueltas | Tiempo Vuelta Estable (s) | Vel. Media (m/s) | Vel. Mediana (m/s) | Vel. Máx. (m/s) | Desv. Est. ($\sigma$) | Distancia Total (m) | Dist. Mín. a Ego (m) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`ego_racecar`** | **8** | `82.25 – 84.35` | **4.53** | 4.88 | 5.00 | 0.77 | **3,107.79** | — |
| **`opp_racecar`** | **5** | `132.11 – 132.23` | **2.91** | 3.02 | 3.20 | 0.36 | **1,998.94** | 0.49 ($t=63.02\text{ s}$) |
| **`opp2_racecar`** | **5** | `132.12 – 132.36` | **2.86** | 2.95 | 3.00 | 0.24 | **1,960.35** | 0.58 ($t=71.32\text{ s}$) |
| **`opp3_racecar`** | **4** | `152.36 – 152.57` | **2.48** | 2.56 | 2.60 | 0.21 | **1,701.25** | 0.51 ($t=69.32\text{ s}$) |
  
## 9. Evidencias de Validación
### Rosbag
https://espolec-my.sharepoint.com/:f:/r/personal/josaumor_espol_edu_ec/_layouts/15/onedrive.aspx?id=%2Fpersonal%2Fjosaumor%5Fespol%5Fedu%5Fec%2FDocuments%2Frosbag%5F4%5Fvehiculos&share=cgpL25H8sBHQRKBlMsezOX%5FLEgUDaNBl4X77t6EfsgQLu0S5Ag 
### Demostración en Simulación (10 Vueltas + Evasión + Rebase)
https://youtu.be/9oKsNVZu9XM?si=SmL73R-QXKHYrw5S 
