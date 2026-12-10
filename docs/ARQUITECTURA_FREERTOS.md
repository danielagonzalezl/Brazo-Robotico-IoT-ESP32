\# Arquitectura FreeRTOS - METAL CLASS



\*\*Responsable de la revisión:\*\* Juan David Cruz Duque.



\## Distribución de tareas



| Tarea | Núcleo | Prioridad | Pila asignada |

|---|---|---|---|

| Motion | 1 | 5 | 4096 bytes |

| Sensors | 1 | 4 | 4096 bytes |

| MQTT | 0 | 3 | 6144 bytes |

| Diagnostics | 0 | 1 | 3072 bytes |



\## Funcionamiento



La tarea Motion controla los servomotores y el motor paso a paso de la pinza. Tiene la mayor prioridad entre las cuatro tareas de aplicación.



La tarea Sensors realiza la lectura del INA219, el sensor inductivo y el estado del final de carrera.



La tarea MQTT gestiona la comunicación de telemetría mediante una conexión cifrada TLS con HiveMQ.



La tarea Diagnostics supervisa la memoria disponible y los márgenes de pila de las tareas.



\## Comunicación y sincronización



Se utilizan colas y mutex para coordinar las operaciones y proteger los recursos compartidos.



El final de carrera utiliza una interrupción mediante una rutina declarada con IRAM\_ATTR.



Las prioridades no necesitan ser consecutivas. La ausencia de una tarea de prioridad 2 no representa un error de planificación.



\## Control manual



En la versión 1.7 se eliminó la secuencia automática de movimiento, permitiendo controlar individualmente cada actuador desde el servidor web. Se conserva la referencia HOME de la pinza.

