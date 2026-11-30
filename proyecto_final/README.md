# ForkBot

Proyecto final de Programación de Robots.
José Jacinto Sánchez.
IMEI - CUCEI - Universidad de Guadalajara.

## Descripción

El proyecto continúa el modelo de montacargas desarrollado
en la Actividad 4.

- V1: detección, clasificación y navegación autónoma.
- V2: ampliación para recoger, transportar y depositar
  mercancías según su color.

## Requisitos

- Ubuntu 26.04.
- ROS 2 Lyrical.
- Gazebo Sim 10.
- RViz2, Xacro y ros_gz.
- Python, NumPy, OpenCV y colcon.

## Instalación

Desde la carpeta proyecto_final:

    source /opt/ros/lyrical/setup.bash
    cd workspace
    colcon build --symlink-install
    cd ..

## Ejecución

Versión 1:

    bash INICIAR.sh v1

Versión 2:

    bash INICIAR.sh v2

Validación del transporte:

    bash VALIDAR.sh

Pruebas del código:

    bash VERIFICAR.sh

Los scripts integran la compilación y el lanzamiento
de los componentes necesarios.

## Funcionamiento

La cámara permite detectar y clasificar los objetos
mediante visión clásica HSV y un clasificador MLP.

Se utiliza TF2 para transformar las coordenadas,
A* para planificar las rutas y odometría para
realimentar el movimiento del robot.

La V1 realiza la aproximación autónoma a los objetos.

La V2 incorpora la elevación de las horquillas,
el transporte y el depósito de las mercancías.

## Máquina de estados

V1:

Inicio, detección, planificación, navegación,
llegada y finalización.

V2:

Inicio, detección, planificación, navegación,
alineación, llegada, inserción, elevación,
planificación del transporte, traslado, depósito,
retirada, verificación y finalización.

Ambas versiones contemplan recuperación ante fallas
y replanificación cuando corresponde.

## Resultados

| Indicador V2 | Corrida 1 | Corrida 2 |
|---|---:|---:|
| Objetos detectados | 3 | 3 |
| Entregas realizadas | 3 | 3 |
| Tasa de entrega | 100% | 100% |
| Colisiones no previstas registradas | 0 | 0 |
| Distancia recorrida (m) | 51.099 | 51.103 |
| Replanificaciones | 1 | 0 |
| Rosbag disponible | Sí | No |
| Validación integral | Aprobada | Incompleta |

La segunda corrida completó las entregas, pero
no cuenta con el rosbag requerido por el validador.

Las evidencias se encuentran en la carpeta evidencias.
El rosbag completo se conserva por separado.

## Limitaciones

El mapa de obstáculos es conocido.
El acoplamiento utiliza las poses del simulador.
El transporte con carga se realiza en marcha atrás.
Las pruebas se realizaron en Gazebo, no en un robot físico.

## Referencias

- https://github.com/angelparedes-lab/ProgRob2026B
- https://docs.ros.org/
- https://gazebosim.org/docs
- https://docs.opencv.org/

El clasificador MLP procede del material docente.
Las atribuciones se encuentran en CREDITS.md.
