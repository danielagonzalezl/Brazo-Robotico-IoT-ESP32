#pragma once
/* METAL CLASS: mapa exclusivo de ESP32 clásica (ESP32-WROOM-32U/DevKit).
 * AVISO: comparar el nombre GPIO impreso en la placa antes de cablear.
 * Nunca inyectar 5 V directamente en un GPIO de la ESP32.
 */
#define MC_PIN_SERVO_BASE       18  // Señal PWM del MG996R de base.
#define MC_PIN_SERVO_HOMBRO     13  // Señal PWM del MG996R de codo (servo 2).
#define MC_PIN_SERVO_CODO       23  // Señal PWM del MG996R de muñeca (servo 3).
#define MC_PIN_STEP_IN1         16  // ULN2003 IN1, bobina de la pinza.
#define MC_PIN_STEP_IN2         17  // ULN2003 IN2.
#define MC_PIN_STEP_IN3         27  // ULN2003 IN3.
#define MC_PIN_STEP_IN4         32  // ULN2003 IN4.
#define MC_PIN_FINAL            33  // Final de carrera: contacto a GND, activo LOW.
#define MC_PIN_METAL            34  // PNP a través de adaptación 5 V -> 3,3 V; entrada sin pull interno.
#define MC_INA_SDA              25  // Bus I2C 1; INA219.
#define MC_INA_SCL              26  // Bus I2C 1.
#define MC_INA_ADDR           0x40  // Dirección estándar del INA219.
#define MC_SHUNT_OHMS         0.1f  // SOLO si el módulo lleva resistencia R100.
#define MC_GRIP_MAX_STEPS      600  // Recorrido original de pinza, no modificar sin calibrar.
#define MC_GRIP_HOME_LIMIT     680  // Máximo preventivo de pasos para localizar final.
#define MC_STEP_DELAY_MS        12  // >= 1 tick con FreeRTOS a 100 Hz; evita secuencia excesivamente rápida.
#define MC_SERVO_MIN_US       1000  // Valor inicial conservador, NO equivale a calibración.
#define MC_SERVO_MAX_US       2000  // NO ampliar sin verificar topes mecánicos.
#define MC_SERVO2_STEP_DEG       3  // Codo: incremento de consigna, no aumento de torque.
#define MC_SERVO2_STEP_MS       40  // Pausa para dar tiempo a la carga mecánica.
#define MC_SERVO_STEP_MS        25  // Interpolación suave entre grados solicitados.
#define MC_AP_SSID "METAL_CLASS_IOT" // Punto de acceso local del robot.
#define MC_AP_PASSWORD "MetalClass2026" // Cambiar contraseña antes de exponer el equipo.

/* Credenciales de red externa y MQTT: NO se incluyen en el repositorio.
 * Copiar mc_secrets.example.h a mc_secrets.h en esta misma carpeta.
 */
#if __has_include("mc_secrets.h")
#include "mc_secrets.h"
#endif
#ifndef MC_STA_SSID
#define MC_STA_SSID ""             // Vacío: panel local funciona sin Internet.
#endif
#ifndef MC_STA_PASSWORD
#define MC_STA_PASSWORD ""
#endif
#ifndef MC_MQTT_URI
#define MC_MQTT_URI "mqtts://broker.hivemq.com:8883" // Broker público de laboratorio, TLS con CA pública.
#endif
#ifndef MC_MQTT_USER
#define MC_MQTT_USER ""
#endif
#ifndef MC_MQTT_PASSWORD
#define MC_MQTT_PASSWORD ""
#endif
#ifndef MC_TOPIC_BASE
#define MC_TOPIC_BASE "metalclass/lab-6ec31e0baded154b"
#endif
