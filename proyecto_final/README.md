# ForkBot

Sistema autonomo de navegacion, clasificacion y transporte de mercancias.

Proyecto final de Programacion de Robots.
Ingenieria en Mecatronica Inteligente.
CUCEI - Universidad de Guadalajara.
Jose Jacinto Sanchez.

## Versiones del proyecto

### V1 - Navegacion autonoma

- Modelo mecanico desarrollado a partir de la Actividad 4.
- Simulacion mediante Gazebo y ROS 2.
- Deteccion y clasificacion de objetos.
- Estimacion de coordenadas mediante vision y TF2.
- Planificacion de trayectorias mediante A*.
- Navegacion autonoma.
- Recuperacion ante fallas.
- Registro de resultados y metricas.

### V2 - Clasificacion y transporte

Amplia las funciones de la V1 mediante:

- Recogida autonoma de mercancias.
- Alineacion e insercion de horquillas.
- Elevacion mediante una articulacion prismatica.
- Transporte fisico de cargas.
- Deposito en zonas correspondientes a cada color.
- Verificacion de la posicion final.
- Planificacion considerando la carga transportada.

## Entorno de trabajo

- Ubuntu 26.04.
- ROS 2 Lyrical.
- Gazebo Sim 10.
- RViz2.
- Python.
- OpenCV.
- NumPy.
- URDF y Xacro.

## Ejecucion

Desde la carpeta proyecto_final.

Para ejecutar la V1:

    bash INICIAR.sh v1

Para ejecutar la V2:

    bash INICIAR.sh v2

Para ejecutar la validacion integral:

    bash VALIDAR.sh

Para realizar pruebas estaticas:

    bash VERIFICAR.sh

Opciones adicionales:

    bash INICIAR.sh v2 --sin-rviz
    bash INICIAR.sh v2 --sin-bag
    bash INICIAR.sh v2 --grafo

La opcion --sin-bag no genera evidencia rosbag.
Se recomienda cerrar simulaciones anteriores.

## Funcionamiento

Una camara cenital permite identificar las mercancias
mediante segmentacion HSV y un clasificador MLP.

Las coordenadas obtenidas permiten seleccionar objetivos
y calcular trayectorias mediante el algoritmo A*.

El planificador considera los obstaculos conocidos,
las mercancias detectadas y la huella del montacargas
con y sin carga.

La navegacion utiliza retroalimentacion de odometria.
La recogida emplea maniobras de alineacion, insercion,
elevacion, transporte, deposito y retirada.

Las poses reales de Gazebo se consultan en modo de
solo lectura para el acoplamiento de precision y
la verificacion fisica de las entregas.

No se utilizan teletransportes para mover las cargas.

## Modelo mecanico

El montacargas incorpora:

- Chasis.
- Mastil.
- Contrapeso.
- Cuatro ruedas.
- Carro elevador.
- Dos horquillas.
- Articulacion prismatica.

La masa nominal del robot es de 35.3 kg.

La V2 utiliza traccion diferencial delantera y
ruedas traseras pasivas.

## Maquina de estados

INICIO - DETECTAR - PLANIFICAR - NAVEGAR -
ALINEAR - LLEGADA - INSERTAR - ELEVAR -
PLANIFICAR - TRANSPORTAR - DEPOSITAR -
RETIRAR - VERIFICAR - ENTREGADO - FIN.

Los estados RECUPERACION y FALLO permiten gestionar
situaciones en las que la mision no puede continuar
de manera segura.

## Requisitos funcionales

| Requisito | Implementacion |
|---|---|
| RF1 Simulacion y control | Gazebo, URDF, Xacro y plugins |
| RF2 Camara | Imagen e informacion de camara |
| RF3 Percepcion | HSV, MLP, proyeccion y TF2 |
| RF4 Planificacion | Algoritmo A* y odometria |
| RF5 Gestion de tareas | Maquina de estados y recuperacion |
| RF6 Inteligencia artificial | Comparacion MLP y HSV |
| RF7 Diagnostico | RViz, rosbag, metricas y grafo ROS |
| RF8 Reproducibilidad | Launch y scripts de ejecucion |

Se utiliza la variante de robot movil contemplada
en el apartado 2.5 de la consigna del proyecto.

## Resultados de la V2

| Indicador | Corrida 1 | Corrida 2 |
|---|---:|---:|
| Objetos detectados | 3 | 3 |
| Llegadas exitosas | 3 | 3 |
| Depositos fisicos | 3 | 3 |
| Tasa de entrega | 100 % | 100 % |
| Colisiones no previstas registradas | 0 | 0 |
| Recorrido total (m) | 51.099 | 51.103 |
| Replanificaciones | 1 | 0 |
| Rosbag disponible | Si | No |
| Validacion integral | Aprobada | Incompleta |

La segunda corrida completo las tres entregas,
pero no dispone del registro rosbag requerido
por el validador.

## Evidencias

Las evidencias se organizan en:

- evidencias/v1/
- evidencias/v2/corrida_01/
- evidencias/v2/corrida_02/

La V1 cuenta con cinco corridas y una prueba
de recuperacion ante una falla inducida.

El rosbag completo de la primera corrida de la V2
se conserva por separado debido a su tamano.

## Limitaciones

- El mapa de obstaculos es conocido.
- La odometria corresponde al entorno simulado.
- Las tarimas tienen orientaciones de acceso definidas.
- El acoplamiento utiliza poses reales del simulador.
- El transporte con carga se realiza en marcha atras.
- No se ha validado el sistema en un robot fisico.

## Referencias

Repositorio del estudiante:

https://github.com/Jacinto-ed/ProgRob2026B_Jacinto

Material docente:

https://github.com/angelparedes-lab/ProgRob2026B

Documentacion:

https://docs.ros.org/

https://gazebosim.org/docs

https://docs.opencv.org/

El clasificador MLP procede del material docente.
Su procedencia se especifica en CREDITS.md.
