# Validación de telemetría y comunicaciones - METAL CLASS

Responsable de la revisión: Daniela González López.

## 1. Comunicación inalámbrica

El sistema utiliza la conectividad Wi-Fi de la ESP32-U en modo APSTA, permitiendo el acceso al servidor web local y la conexión a Internet para transmitir información mediante MQTT.

## 2. Comunicación MQTT y seguridad TLS

- Broker: broker.hivemq.com.
- Puerto: 8883.
- Protocolo: MQTT sobre TLS.
- Suscripción y publicación con QoS 1.
- Recepción de telemetría mediante Python.

La conexión cifrada permite transmitir los datos del sistema mediante un canal protegido.

## 3. Sensores y adquisición de datos

El INA219 utiliza comunicación I2C mediante los GPIO 25 y 26 para obtener información de voltaje, corriente y potencia.

El sensor inductivo conectado al GPIO 34 permite detectar elementos metálicos y actualizar el contador del sistema.

El final de carrera conectado al GPIO 33 permite establecer la referencia de apertura de la pinza.

## 4. Interfaz web

La interfaz permite:

- Controlar individualmente los servomotores.
- Controlar la apertura y cierre de la pinza.
- Consultar el estado de los sensores.
- Visualizar voltaje, corriente y potencia.
- Consultar información de las tareas FreeRTOS.
- Supervisar el estado de la comunicación MQTT.

## 5. Protocolo de validación

- Verificar la conexión Wi-Fi de la ESP32.
- Comprobar el establecimiento de la conexión MQTT/TLS.
- Ejecutar el monitor de telemetría en Python.
- Comparar las lecturas del INA219 en la interfaz web y MQTT.
- Comprobar la detección de elementos metálicos.
- Evaluar la recuperación ante una desconexión de Internet.

Los resultados y evidencias deben registrarse después de realizar cada prueba.

## 6. Versión definitiva

La versión 1.7 conserva el control manual de los actuadores, la adquisición de datos mediante sensores y la comunicación cifrada con HiveMQ.

Se elimina el MPU6050 y la ejecución automática de secuencias de movimiento.
