# ForkBot: percepcion, navegacion y transporte autonomo

Universidad de Guadalajara
CUCEI
Ingenieria en Mecatronica Inteligente
Programacion de Robots
Jose Jacinto Sanchez

## 1. Introduccion y objetivo

El proyecto parte del modelo mecanico del montacargas
de la Actividad 4.

El objetivo es integrar un sistema capaz de detectar
objetos, estimar sus posiciones y navegar de manera
autonoma dentro de un entorno simulado.

Seleccione la variante de robot movil establecida
en la consigna del proyecto final.

Adicionalmente, incorpore una segunda implementacion
orientada a la recogida, transporte y deposito de
mercancias.

## 2. Modelo mecanico

El modelo utiliza URDF y Xacro para representar
los componentes del montacargas.

La distribucion nominal de masas es:

| Componente | Masa (kg) |
|---|---:|
| Chasis | 18.0 |
| Contrapeso | 8.0 |
| Mastil | 3.0 |
| Ruedas | 4.0 |
| Carro elevador | 1.5 |
| Horquillas | 0.8 |
| Total | 35.3 |

El elevador utiliza una articulacion prismatica
con desplazamiento vertical.

El escenario de la V2 contiene tres mercancias
sobre tarimas, dos obstaculos y tres zonas
de deposito.

## 3. Percepcion

Utilice una camara cenital para identificar
las mercancias mediante dos metodos:

- Segmentacion por color HSV.
- Clasificador MLP del material docente.

La proyeccion de camara y las transformaciones
TF2 permiten obtener coordenadas del entorno.

## 4. Planificacion y control

La navegacion se basa en el algoritmo A*.

El sistema considera los obstaculos conocidos,
las mercancias detectadas y las dimensiones
del montacargas.

Para el seguimiento de trayectorias se utiliza
retroalimentacion de odometria.

En la V2 se consideran diferentes posiciones
de aproximacion a las tarimas.

El acoplamiento de precision utiliza informacion
de pose de Gazebo en modo de solo lectura.

## 5. Maquina de estados

La tarea se organiza mediante una maquina de
estados que integra deteccion, planificacion,
navegacion, alineacion y llegada.

La segunda implementacion agrega insercion,
elevacion, transporte, deposito, retirada
y verificacion.

Tambien se consideran estados de recuperacion
y fallo.

## 6. Inteligencia artificial

Compare el clasificador MLP del material docente
con la segmentacion HSV mediante imagenes
obtenidas de Gazebo.

Resultados de la primera corrida de la V2:

| Indicador | HSV | MLP |
|---|---:|---:|
| Cuadros procesados | 956 | 956 |
| Cuadros evaluados | 11 | 11 |
| Detecciones correctas | 33 | 33 |
| Detecciones erroneas | 0 | 0 |
| Omisiones | 0 | 0 |
| Detecciones adicionales | 0 | 0 |
| Tiempo medio (ms) | 6.207 | 4.505 |
| Error medio de posicion (m) | 0.0846 | 0.0869 |

La evaluacion de posicion corresponde al escenario
inicial, antes de mover las mercancias.

El MLP fue reutilizado del material docente;
no corresponde a un entrenamiento propio.

## 7. Resultados experimentales

Organice el proyecto en dos implementaciones.

La V1 corresponde al alcance base de navegacion
autonoma y recuperacion ante fallas.

La V2 integra una aplicacion adicional de
clasificacion y transporte fisico.

| Indicador V2 | Corrida 1 | Corrida 2 |
|---|---:|---:|
| Objetos detectados | 3 | 3 |
| Llegadas exitosas | 3 | 3 |
| Depositos verificados | 3 | 3 |
| Tasa de entrega | 100 % | 100 % |
| Colisiones no previstas registradas | 0 | 0 |
| Recorrido total (m) | 51.099 | 51.103 |
| Replanificaciones | 1 | 0 |

Resultados fisicos de la primera corrida:

| Mercancia | Elevacion (m) | Traslado (m) | Error final (m) |
|---|---:|---:|---:|
| Roja | 0.160 | 6.586 | 0.025 |
| Verde | 0.171 | 5.464 | 0.018 |
| Azul | 0.171 | 6.458 | 0.008 |

Durante las pruebas preliminares identifique
problemas de alineacion, seguimiento angular
y accesibilidad a las tarimas.

La seleccion de diferentes posiciones de
aproximacion permitio mejorar el acceso.

La primera corrida supero la validacion integral.

La segunda corrida completo la mision fisica,
aunque no cuenta con el registro rosbag.

## 8. Conclusiones

Comprobe mediante simulacion la integracion
de percepcion, planificacion, navegacion
y manipulacion de mercancias.

En las dos corridas finales de la V2 se
verificaron tres depositos por ejecucion.

No se registraron episodios de colision
no prevista durante estas dos misiones.

Entre las principales limitaciones se
encuentran la utilizacion de un mapa
conocido, la odometria ideal del simulador,
la orientacion definida de las tarimas
y el uso de poses del simulador para el acople.

Como trabajo futuro considero mejorar
la velocidad de operacion y el transporte
hacia delante, asi como disminuir la
dependencia de informacion ideal de Gazebo.

## 9. Referencias

Consigna del proyecto final de Programacion
de Robots.

Reporte de la Actividad 4.

Material docente:

https://github.com/angelparedes-lab/ProgRob2026B

Repositorio del proyecto:

https://github.com/Jacinto-ed/ProgRob2026B_Jacinto

https://docs.ros.org/

https://gazebosim.org/docs

https://docs.opencv.org/
