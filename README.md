# METAL CLASS v1.7 — ESP32-U, control directo

Proyecto ESP-IDF 6.1 basado en v1.5 y en el cambio a HiveMQ que el equipo verificó. No usa Arduino ni MPU6050. El INA219 conserva calibración y pines. No hay movimiento automático al arrancar; la primera orden habilita PWM. Mantener apoyo mecánico y corte de alimentación accesible.

## Conexiones

| Dispositivo | Señal | ESP32 |
|---|---|---|
| Servo 1 base | PWM | GPIO18 |
| Servo 2 codo | PWM | GPIO13 |
| Servo 3 muñeca | PWM | GPIO23 |
| ULN2003 | IN1/IN2/IN3/IN4 | GPIO16/17/27/32 |
| Final de carrera | contacto a GND | GPIO33, activo bajo |
| Inductivo PNP | salida adaptada | GPIO34 |
| INA219 | SDA/SCL | GPIO25/26 |
| INA219 | VCC/GND | 3V3/GND |

Retirar los cuatro cables del módulo inercial con todas las fuentes apagadas. GPIO21 y 22 quedan libres. No desconectar el INA. Servos y ULN2003 reciben alimentación externa regulada adecuada a sus especificaciones, nunca desde la ESP32. Todas las tierras comunes. No conectar el positivo de la fuente externa al USB/5V de la placa mientras está alimentada por USB salvo que se haya verificado su circuito de alimentación. El inductivo PNP de salida 0–5 V puede usar divisor 6,8 kΩ arriba y 10 kΩ a GND; si su salida es de otra tensión no utilizar este divisor sin rediseñarlo. GPIO34 no tiene pull interno. No medir la corriente de los tres servos con un INA219 R100 si supera el rango de su módulo (aprox. 3,2 A por rango de shunt, sujeto a límites térmicos del módulo). VIN+ y VIN- en serie con rama compatible.

## Cargar

Abrir esta carpeta (contiene CMakeLists.txt y main). Copiar main/mc_secrets.example.h a main/mc_secrets.h y completar allí el nombre y contraseña Wi-Fi. Nunca publicar ese archivo. Activar compartir Internet y maximizar compatibilidad en iPhone. Con motores desconectados, abrir ESP-IDF Terminal:

```powershell
python "$env:IDF_PATH/tools/idf.py" build
python "$env:IDF_PATH/tools/idf.py" -p COM3 flash
python "$env:IDF_PATH/tools/idf.py" -p COM3 monitor
```

Confirmar puerto actual; COM3 fue el último utilizado. No borrar NVS. Conectar al AP METAL_CLASS_IOT (MetalClass2026), abrir http://192.168.4.1 y Ctrl+F5. El pie dice v1.7. No exponer HTTP a Internet ni redes no confiables.

## Codo

GPIO13 se conserva. LEDC 50 Hz, 1000–2000 us, paso de consigna 3 grados cada 40 ms, asentamiento 500 ms. S1/S3 conservan su perfil. No se aumenta torque máximo ni corriente mediante software. La prioridad de Motion ya era 5; se conserva. Una orden activa como máximo: el servidor rechaza otra con HTTP 503 hasta terminar. No se ejecutan órdenes antiguas acumuladas. Los ángulos son consignas sin encoder. Si el servo zumba o no se mueve, corta potencia; revisa tensión en sus bornes bajo carga, fuente, cables, bloqueo mecánico y servo. Prueba sin carga y con soporte, solo cerca de 90 grados. No aumentes tensión fuera de especificaciones ni mantengas el motor bloqueado.

## Tareas y comunicaciones

Motion core1 prioridad5, Sensors core1 prioridad4, MQTT core0 prioridad3, Diagnostics core0 prioridad1. La cola serializa movimientos; mutex protege estado; ISR GPIO33 cuenta flancos. HOME pinza abre en sentido positivo hasta final, luego recorrido máximo 600 medios pasos. Control manual: el usuario elige cualquier actuador y no hay secuencia automática. HOME solo referencia la pinza. NVS conserva arranques y metal cada diez detecciones. MQTT TLS HiveMQ puerto 8883, CA pública, SNTP, QoS1; tema anterior conservado. No acepta movimientos desde MQTT. Broker público sin privacidad ni autenticación de publicadores; solo datos de prueba.

## Validación

La v1.5 fue ejecutada por el usuario con HiveMQ y recibió telemetría; el usuario reporta INA operativo. La v1.7 no está compilada ni probada físicamente en este entorno. Se verifican estructura y sintaxis JS/Python; no se garantiza reparación física del servo. La rúbrica requiere al menos un periférico externo; el INA219 por I2C satisface ese tipo de interfaz. La plataforma exigida es ESP32-S3; este proyecto usa ESP32-U clásica y requiere aceptación del docente. Consultar docs/PRUEBAS.md.
