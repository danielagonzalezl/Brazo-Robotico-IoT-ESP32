"""Receptor de telemetría METAL CLASS; no controla actuadores."""
import json
import ssl
import threading
import uuid
from datetime import datetime
import paho.mqtt.client as mqtt

TOPIC = 'metalclass/lab-6ec31e0baded154b/status'
ready = threading.Event()
connected = False

def on_connect(client, userdata, flags, reason_code, properties):
    global connected
    connected = reason_code == 0
    print('MQTT/TLS:', reason_code, flush=True)
    if connected:
        client.subscribe(TOPIC, qos=1)
    ready.set()

def on_subscribe(client, userdata, mid, reason_codes, properties):
    print('SUBACK:', reason_codes, flush=True)

def on_message(client, userdata, msg):
    print('\n' + '=' * 50, '\nMETAL CLASS - TELEMETRIA REAL', datetime.now().strftime('%H:%M:%S'), flush=True)
    try:
        data = json.loads(msg.payload.decode())
        for key in ('s1', 's2', 's3', 'grip', 'homed', 'busy', 'metal', 'metal_total', 'limit', 'limit_irq', 'ina_ok', 'voltage_v', 'current_ma', 'power_mw'):
            if key in data:
                value = data[key]
                if key in ('voltage_v', 'current_ma', 'power_mw') and not data.get('ina_ok'):
                    value = 'SIN LECTURA VALIDA'
                print(f'{key}: {value}', flush=True)
    except (ValueError, TypeError):
        print('Mensaje no valido', flush=True)

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id='metalclass-pc-' + uuid.uuid4().hex[:12])
client.on_connect = on_connect
client.on_subscribe = on_subscribe
client.on_message = on_message
client.tls_set_context(ssl.create_default_context())
client.connect_timeout = 10
print('Conectando a HiveMQ TLS...', flush=True)
try:
    client.connect_async('broker.hivemq.com', 8883, 60)
    client.loop_start()
    if not ready.wait(15) or not connected:
        print('No se confirmo conexion MQTT', flush=True)
    else:
        print('Esperando telemetria; Ctrl+C para salir', flush=True)
        threading.Event().wait()
except KeyboardInterrupt:
    pass
finally:
    client.disconnect()
    client.loop_stop()
