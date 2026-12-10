/* ============================================================================
 * METAL CLASS — ESP32-U DIRECTA, ESP-IDF 6.1 (sin Arduino, sin conversor UART)
 * Autores del proyecto: completar datos reales del equipo antes de entregar.
 *
 * DISEÑO PARA SUSTENTAR:
 * 1. La TAREA_MOVIMIENTO es la única que escribe PWM y bobinas; recibe una COLA.
 *    Así no se mezclan dos movimientos; cada orden selecciona un actuador.
 * 2. La TAREA_SENSORES mide metal/INA mientras se mueve el brazo.
 * 3. La ISR del final de carrera cuenta flancos; NO mueve motores en interrupción.
 * 4. La TAREA_MQTT publica datos reales por TLS; nunca mueve motores desde Internet.
 * 5. NVS guarda arranques y conteos (sin escribir en cada lectura).
 *
 * IMPORTANTE: Serializar comandos NO implica que FreeRTOS no interrumpa la tarea.
 * FreeRTOS sigue planificando tareas; la cola evita órdenes SIMULTÁNEAS al motor.
 * Los MG996R no tienen realimentación de posición: se espera un tiempo estimado.
 * ============================================================================ */
#include <stdio.h>                   // snprintf para mensajes JSON.
#include <stdlib.h>                  // strtol y funciones básicas.
#include <stdint.h>                  // Enteros de tamaño fijo.
#include <stdbool.h>                 // bool para estados lógicos.
#include <string.h>                  // Comparar/copy mensajes y credenciales.
#include <time.h>                    // Hora sincronizada necesaria para verificar TLS.
#include "freertos/FreeRTOS.h"      // Núcleo del sistema operativo.
#include "freertos/task.h"          // Tareas con prioridades y núcleos.
#include "freertos/queue.h"         // Cola de órdenes de movimiento.
#include "freertos/semphr.h"        // Mutex de acceso al estado global.
#include "driver/gpio.h"           // Salidas ULN2003 y entradas digitales.
#include "driver/ledc.h"           // PWM hardware de los servos.
#include "driver/i2c_master.h"     // Bus I2C del INA219.
#include "esp_intr_alloc.h"        // ESP_INTR_FLAG_IRAM para interrupciones.
#include "esp_event.h"             // Eventos Wi-Fi y DHCP.
#include "esp_netif.h"             // Infraestructura de red.
#include "esp_netif_sntp.h"        // Tiempo correcto para TLS.
#include "esp_wifi.h"              // Modo APSTA; panel local + conexión a broker.
#include "esp_http_server.h"       // Servidor HTTP del navegador.
#include "esp_crt_bundle.h"        // Verifica CA del broker MQTT/TLS.
#include "mqtt_client.h"           // Componente espressif/mqtt para ESP-IDF 6.
#include "nvs_flash.h"             // Memoria no volátil.
#include "nvs.h"                   // Lectura/escritura de parámetros.
#include "esp_log.h"               // Eventos en monitor serial.
#include "esp_heap_caps.h"           // Capacidad real del heap interno accesible.
#include "esp_system.h"            // esp_get_free_heap_size().
#include "esp_timer.h"             // Tiempo en microsegundos/segundos.
#include "mc_config.h"             // Todos los pines en un archivo.

static const char *TAG = "METAL_CLASS"; // Etiqueta del monitor serie.

/* index.html queda dentro del firmware mediante EMBED_TXTFILES en CMakeLists. */
extern const char _binary_index_html_start[] asm("_binary_index_html_start");
extern const char _binary_index_html_end[]   asm("_binary_index_html_end");

/* Cada orden usa solo este registro: nunca ejecutamos PWM desde un callback web. */
typedef enum { CMD_SERVO, CMD_GRIP, CMD_GRIP_HOME } mc_cmd_type_t;
typedef struct { mc_cmd_type_t type; int joint; int angle[3]; int grip; } mc_cmd_t;
static QueueHandle_t q_motion = NULL;                 // Ordena solicitudes HTTP.
static SemaphoreHandle_t lock_state = NULL;          // Evita lecturas a medio escribir.
static TaskHandle_t motion_task_handle = NULL, mqtt_task_handle = NULL;
static TaskHandle_t sensor_task_handle = NULL;       // Identifica tarea de muestreo.
static volatile uint32_t limit_irq_count = 0;       // La ISR actualiza solamente este contador.

/* Estado que envía /api/state; NO es posición medida mediante encoder. */
typedef struct {
    int angle[3]; int grip_steps; bool grip_homed; bool busy; char stage[32];
    bool metal_raw; bool metal_stable; uint32_t metal_total; bool limit_pressed;
    bool ina_ok; // Validez de la última lectura eléctrica.
    float voltage_v, current_ma, power_mw, shunt_mv;
    uint32_t boots; bool wifi_sta; bool mqtt_online; bool mqtt_configured;
} mc_state_t;
static mc_state_t st = {
    .angle = {90, 90, 90}, .grip_steps = 0, .grip_homed = false,
    .stage = "LISTO - SIN CONSIGNA"
};

/* Compartimos los datos por copia; jamás mantenemos el mutex durante un movimiento. */
static mc_state_t snapshot(void) {
    mc_state_t out; xSemaphoreTake(lock_state, portMAX_DELAY);
    out = st; xSemaphoreGive(lock_state); return out;
}
static void set_stage(const char *message, bool busy) {
    xSemaphoreTake(lock_state, portMAX_DELAY);
    snprintf(st.stage, sizeof(st.stage), "%s", message);
    st.busy = busy; xSemaphoreGive(lock_state);
}
static int64_t ms_now(void) { return esp_timer_get_time() / 1000; }

/* -------------------------- CONTROL DE SERVOS ----------------------------- */
static const int servo_pins[3] = {
    MC_PIN_SERVO_BASE, MC_PIN_SERVO_HOMBRO, MC_PIN_SERVO_CODO
};
static bool servo_enabled[3] = {false, false, false}; // PWM apagado hasta orden del usuario.

/* El PWM de LEDC se actualiza solo desde TAREA_MOVIMIENTO.
 * Fórmula: 50 Hz = periodo de 20000 us; resolución de 16 bits = 65536 cuentas.
 */
static void pwm_angle(int joint, int angle) {
    angle = angle < 0 ? 0 : (angle > 180 ? 180 : angle);  // Límite lógico.
    const uint32_t width_us = (uint32_t)(MC_SERVO_MIN_US +
              (MC_SERVO_MAX_US - MC_SERVO_MIN_US) * angle / 180);
    const uint32_t duty = (width_us * 65536UL) / 20000UL;  // PWM al 50 Hz.
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)joint, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)joint));
    servo_enabled[joint] = true;                            // Señal PWM activada.
}
static void init_servo_pwm(void) {
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_16_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));             // Configura temporizador PWM.
    for (int i = 0; i < 3; ++i) {
        ledc_channel_config_t ch = {
            .gpio_num = servo_pins[i], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i, .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch));          // Prepara canal, sin movimiento al arranque.
    }
}

/* La ESP32 no tiene sensor de posición del MG996R.
 * Cada paso permite una aproximación suave; se añade reposo al llegar al destino.
 */
static void move_servo(int joint, int target) {
    mc_state_t ss = snapshot(); int a = ss.angle[joint];
    ESP_LOGI(TAG, "PWM S%d GPIO%d: %d -> %d grados", joint+1, servo_pins[joint], a, target);
    if (!servo_enabled[joint]) pwm_angle(joint, a);          // Habilita PWM bajo una orden explícita.
    // Codo: saltos de 3 grados para que el error de posición no quede demasiado pequeño.
    // No cambia el torque máximo del servo; sigue limitado por alimentación y mecánica.
    const int stride = joint == 1 ? MC_SERVO2_STEP_DEG : 1;
    const int delay_ms = joint == 1 ? MC_SERVO2_STEP_MS : MC_SERVO_STEP_MS;
    while (a != target) {
        int delta = target - a;
        a += delta > stride ? stride : (delta < -stride ? -stride : delta);
        pwm_angle(joint, a); // La consigna se aproxima sin sobrepasar el objetivo.
        xSemaphoreTake(lock_state, portMAX_DELAY);
        st.angle[joint] = a; xSemaphoreGive(lock_state);
        vTaskDelay(pdMS_TO_TICKS(delay_ms));         // Libera CPU para otros sensores.
    }
    vTaskDelay(pdMS_TO_TICKS(joint == 1 ? 500 : 150));                          // Tiempo extra de asentamiento.
}

/* ------------------------- MOTOR 28BYJ + ULN2003 ------------------------- */
static const int motor_pins[4] = {
    MC_PIN_STEP_IN1, MC_PIN_STEP_IN2, MC_PIN_STEP_IN3, MC_PIN_STEP_IN4
};
/* Medio paso: misma secuencia de ocho fases del Arduino que funcionaba. */
static const uint8_t half_step[8][4] = {
    {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
    {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};
static int motor_phase = 0;                                // Fase rotativa para conservar dirección.
static bool end_switch(void) { return gpio_get_level(MC_PIN_FINAL) == 0; } // Interruptor a GND.
static void motor_release(void) {
    for (int i = 0; i < 4; ++i) gpio_set_level(motor_pins[i], 0); // Evita bobinas energizadas en reposo.
}
static void motor_step(int direction) {
    motor_phase = (motor_phase + (direction > 0 ? 1 : 7)) & 7;
    for (int i = 0; i < 4; ++i)
        gpio_set_level(motor_pins[i], half_step[motor_phase][i]); // ULN2003 energiza secuencia.
    vTaskDelay(pdMS_TO_TICKS(MC_STEP_DELAY_MS));              // Velocidad aproximada de la pinza.
}
/* Búsqueda limitada: se mueve SOLO cuando el usuario solicita HOME.
 * Con final no detectado: no inventa referencia y mantiene gripper_homed=false.
 */
static bool gripper_home(void) {
    set_stage("PINZA: BUSCANDO FINAL", true);
    xSemaphoreTake(lock_state, portMAX_DELAY); st.grip_homed = false; xSemaphoreGive(lock_state);
    bool found = end_switch(); int steps = 0;
    const int64_t started = ms_now();
    while (!found && steps < MC_GRIP_HOME_LIMIT && (ms_now() - started) < 12000) {
        motor_step(+1); ++steps; found = end_switch();    // Mismo sentido de apertura del Arduino original.
    }
    motor_release();
    xSemaphoreTake(lock_state, portMAX_DELAY);
    st.grip_homed = found; if (found) st.grip_steps = 0;
    xSemaphoreGive(lock_state);
    if (!found) ESP_LOGE(TAG, "PINZA: final NO detectado (máximo %d pasos)", steps);
    return found;
}
/* El contador de pasos es estimado, no encoder. No acepta cierre sin HOME. */
static bool gripper_to(int target) {
    mc_state_t s = snapshot(); if (!s.grip_homed) return false;
    if (target < 0 || target > MC_GRIP_MAX_STEPS) return false;
    int pos = s.grip_steps; const int dir = target > pos ? 1 : -1;
    while (pos != target) {
        if (dir < 0 && end_switch()) { pos = 0; break; } // Final encontrado al abrir.
        motor_step(-dir); pos += dir; // Cierre lógico positivo = fase física negativa (Arduino original).
        xSemaphoreTake(lock_state, portMAX_DELAY);
        st.grip_steps = pos; xSemaphoreGive(lock_state);
    }
    motor_release();
    xSemaphoreTake(lock_state, portMAX_DELAY);
    st.grip_steps = pos; xSemaphoreGive(lock_state); // Corrige posición si el final paró la apertura.
    return true;
}

/* ----------------------- CONTROL POR COLA ----------------------- */
/* Esta tarea tiene prioridad 5 y está fijada al núcleo 1.
 * La cola garantiza una orden a la vez sin bloquear el servidor ni el monitoreo.
 */
static void task_motion(void *arg) {
    (void)arg; mc_cmd_t cmd;
    for (;;) {
        if (xQueueReceive(q_motion, &cmd, portMAX_DELAY) != pdTRUE) continue;
        set_stage("EJECUTANDO", true);
        bool success = true; // Conserva el resultado real de HOME/posicionamiento.
        switch (cmd.type) {
        case CMD_SERVO:
            set_stage("SERVO INDIVIDUAL", true);
            move_servo(cmd.joint, cmd.angle[cmd.joint]); break;
        case CMD_GRIP:
            set_stage("PINZA: OBJETIVO", true);
            success = gripper_to(cmd.grip);
            if (!success) set_stage("PINZA: HACER HOME PRIMERO", false);
            break;
        case CMD_GRIP_HOME:
            success = gripper_home();
            if (!success) set_stage("ERROR HOME: SIN FINAL", false);
            break;

        }
        if (success) set_stage("LISTO", false);
    }
}

/* ---------------------- INTERRUPCION FINAL DE CARRERA ------------------- */
/* IRAM_ATTR: ISR mínima; no hay printf, I2C ni motores dentro de la interrupción.
 * El contador prueba que el pin generó flancos. La tarea consulta el nivel real.
 */
static void IRAM_ATTR final_isr(void *arg) {
    (void)arg; ++limit_irq_count;
}
static void init_digital_io(void) {
    const uint64_t output_mask = (1ULL << MC_PIN_STEP_IN1) | (1ULL << MC_PIN_STEP_IN2) |
            (1ULL << MC_PIN_STEP_IN3) | (1ULL << MC_PIN_STEP_IN4);
    gpio_config_t out = { .pin_bit_mask = output_mask, .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE, .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE };
    ESP_ERROR_CHECK(gpio_config(&out)); motor_release();    // Apaga bobinas desde el inicio.
    gpio_config_t sw = {.pin_bit_mask = 1ULL << MC_PIN_FINAL, .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE};
    ESP_ERROR_CHECK(gpio_config(&sw));                      // Final a GND con pull-up 3.3 V.
    gpio_config_t metal = {.pin_bit_mask = 1ULL << MC_PIN_METAL, .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&metal));                   // GPIO34 requiere pull-down externo.
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
    ESP_ERROR_CHECK(gpio_isr_handler_add(MC_PIN_FINAL, final_isr, NULL));
}

/* ------------------------- SENSORES I2C ----------------------------- */
static i2c_master_bus_handle_t bus_ina = NULL;
static i2c_master_dev_handle_t dev_ina = NULL;
static bool ina_present = false;
static esp_err_t get_reg(i2c_master_dev_handle_t d, uint8_t r, uint8_t *buf, size_t n) {
    return i2c_master_transmit_receive(d, &r, 1, buf, n, 150); // Lee un registro remoto.
}
static esp_err_t write_u16(i2c_master_dev_handle_t d, uint8_t reg, uint16_t v) {
    const uint8_t b[3] = {reg, (uint8_t)(v >> 8), (uint8_t)v};
    return i2c_master_transmit(d, b, sizeof(b), 150);        // Configuración de INA219.
}
static int16_t signed_be(const uint8_t *b) {
    return (int16_t)(((uint16_t)b[0] << 8) | b[1]);         // Dato I2C de 16 bits, big endian.
}
static void init_i2c(void) {
    // Se conserva I2C1 y la calibración eléctrica que ya funciona.
    i2c_master_bus_config_t b1 = {.i2c_port = I2C_NUM_1, .sda_io_num = MC_INA_SDA,
        .scl_io_num = MC_INA_SCL, .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true};
    if (i2c_new_master_bus(&b1, &bus_ina) == ESP_OK &&
        i2c_master_probe(bus_ina, MC_INA_ADDR, 150) == ESP_OK) {
        i2c_device_config_t d = {.dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MC_INA_ADDR, .scl_speed_hz = 100000};
        if (i2c_master_bus_add_device(bus_ina, &d, &dev_ina) == ESP_OK) {
            /* Cal=4096 cuando shunt=0.1 ohm, Current_LSB=100 uA, Power_LSB=2 mW.
             * NO modifica el rango físico del módulo. Verificar R100 y corriente máxima.
             */
            ina_present = (write_u16(dev_ina, 0x00, 0x399F) == ESP_OK &&
                           write_u16(dev_ina, 0x05, 4096) == ESP_OK);
        }
    }
    ESP_LOGI(TAG, "INA219 disponible=%d", (int)ina_present);
}

static void read_ina(void) {
    if (!ina_present) return;
    uint8_t a[2], b[2], c[2], d[2];
    bool ok = (get_reg(dev_ina, 0x01, a, 2) == ESP_OK &&
               get_reg(dev_ina, 0x02, b, 2) == ESP_OK &&
               get_reg(dev_ina, 0x04, c, 2) == ESP_OK &&
               get_reg(dev_ina, 0x03, d, 2) == ESP_OK);
    xSemaphoreTake(lock_state, portMAX_DELAY); st.ina_ok = ok && !(b[1] & 1U); // OVF: no presentar corriente saturada como válida.
    if (ok) {
        st.shunt_mv = signed_be(a) * 0.01f;            // 10 uV por bit, mV.
        st.voltage_v = (((uint16_t)b[0]<<8 | b[1]) >> 3) * 0.004f;
        st.current_ma = signed_be(c) * 0.1f;          // Registro calibrado, mA.
        st.power_mw = (((uint16_t)d[0]<<8) | d[1]) * 2.0f;
    }
    xSemaphoreGive(lock_state);
}

/* ------------------------- NVS PERSISTENTE ----------------------------- */
static void nvs_save_stats(bool save_count) {
    nvs_handle_t h;
    if (nvs_open("metalclass", NVS_READWRITE, &h) != ESP_OK) return;
    mc_state_t s = snapshot();
    if (save_count) (void)nvs_set_u32(h, "metal_total", s.metal_total);
    (void)nvs_commit(h); nvs_close(h);                 // Commit hace persistentes los datos.
}
static void nvs_load(void) {
    nvs_handle_t h;
    if (nvs_open("metalclass", NVS_READWRITE, &h) != ESP_OK) return;
    uint32_t boots = 0, metal = 0;
    (void)nvs_get_u32(h, "boots", &boots); (void)nvs_get_u32(h, "metal_total", &metal);
    boots++; (void)nvs_set_u32(h, "boots", boots); (void)nvs_commit(h); nvs_close(h);
    st.boots = boots; st.metal_total = metal;
}

/* ------------------------ TAREA DE SENSORES ----------------------------- */
/* Prioridad 4, núcleo 1. Sensor inductivo cada 20 ms y confirmación 40 ms.
 * No hay mensajes STATUS sobre UART: esta ESP32 lee D34 directamente.
 */
static void task_sensors(void *arg) {
    (void)arg; bool raw_prev = gpio_get_level(MC_PIN_METAL) == 1;
    bool stable = raw_prev; int64_t changed_ms = ms_now(), last_ina = 0;
    xSemaphoreTake(lock_state, portMAX_DELAY);
    st.metal_raw = raw_prev; st.metal_stable = stable; xSemaphoreGive(lock_state);
    for (;;) {
        int64_t now = ms_now(); const bool raw = (gpio_get_level(MC_PIN_METAL) == 1);
        if (raw != raw_prev) { raw_prev = raw; changed_ms = now; } // Reinicia antirrebote.
        xSemaphoreTake(lock_state, portMAX_DELAY);
        st.metal_raw = raw; st.limit_pressed = end_switch();
        if ((now - changed_ms) >= 40 && stable != raw) {
            stable = raw; st.metal_stable = stable;
            if (stable) st.metal_total++;                 // Una detección por flanco confirmado.
        }
        uint32_t count = st.metal_total;
        xSemaphoreGive(lock_state);
        if (count > 0 && count % 10 == 0) {              // Evita escribir flash en cada evento.
            static uint32_t last_saved = 0;
            if (last_saved != count) { last_saved = count; nvs_save_stats(true); }
        }
        if (now - last_ina >= 700) { read_ina(); last_ina = now; }
        vTaskDelay(pdMS_TO_TICKS(20));                    // Cede CPU a los movimientos.
    }
}

/* ------------------------ HTTP LOCAL -------------------------- */
static esp_err_t serve_page(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, _binary_index_html_start,
                           _binary_index_html_end - _binary_index_html_start);
}
static esp_err_t send_json(httpd_req_t *req, const char *s) {
    httpd_resp_set_type(req, "application/json"); httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, s);
}
static esp_err_t api_state(httpd_req_t *req) {
    mc_state_t s = snapshot(); char json[1100];
    snprintf(json, sizeof(json),
        "{\"s1\":%d,\"s2\":%d,\"s3\":%d,\"grip\":%d,\"homed\":%s,"
        "\"busy\":%s,\"stage\":\"%s\",\"metal_raw\":%s,\"metal\":%s,"
        "\"metal_total\":%lu,\"limit\":%s,\"limit_irq\":%lu,"
        "\"ina_ok\":%s,"
        "\"voltage\":%.3f,\"current\":%.2f,\"power\":%.2f,\"shunt\":%.3f,"
        "\"boots\":%lu,\"heap\":%lu,\"heap_total\":%lu,\"pwm2_us\":%lu,\"wifi_sta\":%s,\"mqtt\":%s,\"mqtt_config\":%s}"
        ,s.angle[0],s.angle[1],s.angle[2],s.grip_steps,s.grip_homed?"true":"false",
        s.busy?"true":"false",s.stage,s.metal_raw?"true":"false",
        s.metal_stable?"true":"false",(unsigned long)s.metal_total,
        s.limit_pressed?"true":"false",(unsigned long)limit_irq_count,
        s.ina_ok?"true":"false",s.voltage_v,s.current_ma,s.power_mw,s.shunt_mv,
        (unsigned long)s.boots,(unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        (unsigned long)heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        (unsigned long)((ledc_get_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1) * 20000UL) / 65536UL),
        s.wifi_sta?"true":"false",s.mqtt_online?"true":"false",
        s.mqtt_configured?"true":"false");
    return send_json(req, json);
}
/* HTTP 503 es un estado HTTP válido, pero ESP-IDF 6.1 no define
 * HTTPD_503_SERVICE_UNAVAILABLE dentro de httpd_err_code_t.
 * Se envía mediante la cadena de estado HTTP, sin usar un enum inexistente.
 */
static esp_err_t send_http_503(httpd_req_t *req, const char *message) {
    httpd_resp_set_status(req, "503 Service Unavailable"); // Estado HTTP de indisponibilidad temporal.
    httpd_resp_set_type(req, "text/plain");                 // Texto legible para el cliente web.
    return httpd_resp_send(req, message, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_cmd(httpd_req_t *req) {
    char body[96] = {0}; const int n = httpd_req_recv(req, body, sizeof(body)-1);
    if (n <= 0) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Body empty");
    body[n] = '\0'; mc_cmd_t cmd = {0};
    int j=0,a=0,g=0;
    /* Se aceptan formatos pequeños y verificables, no eval()/JSON libre. */
    if (sscanf(body, "S%d:%d", &j, &a) == 2 && j >= 1 && j <= 3 && a >= 0 && a <= 180) {
        cmd.type = CMD_SERVO; cmd.joint = j-1; cmd.angle[cmd.joint] = a;
    } else if (sscanf(body, "G:%d", &g) == 1 && g >= 0 && g <= MC_GRIP_MAX_STEPS) {
        cmd.type = CMD_GRIP; cmd.grip = g;
    } else if (!strcmp(body,"GHOME")) {
        cmd.type = CMD_GRIP_HOME;
    } else {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown/out-of-range command");
    }
    // Reserva atómica antes de encolar: rechaza una segunda orden, no la ejecuta tarde.
    xSemaphoreTake(lock_state, portMAX_DELAY);
    if (st.busy) {
        xSemaphoreGive(lock_state);
        return send_http_503(req, "Movimiento activo; espere a LISTO");
    }
    st.busy = true;
    snprintf(st.stage, sizeof(st.stage), "ORDEN ACEPTADA");
    xSemaphoreGive(lock_state);
    if (xQueueSend(q_motion, &cmd, 0) != pdTRUE) {
        set_stage("COLA NO DISPONIBLE", false);
        return send_http_503(req, "Motion queue full");
    }
    httpd_resp_set_status(req, "202 Accepted"); // En cola NO significa que el motor ya llegó.
    return send_json(req, "{\"queued\":true}");
}
static void start_http(void) {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG(); cfg.stack_size = 8192;
    cfg.max_uri_handlers = 8; cfg.lru_purge_enable = true; cfg.max_open_sockets = 4; httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &cfg));
    const httpd_uri_t endpoints[] = {
        { .uri="/", .method=HTTP_GET, .handler=serve_page },
        { .uri="/api/state", .method=HTTP_GET, .handler=api_state },
        { .uri="/api/cmd", .method=HTTP_POST, .handler=api_cmd }
    };
    for (size_t i=0; i<sizeof(endpoints)/sizeof(endpoints[0]); ++i)
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &endpoints[i]));
}

/* ------------------------- WIFI AP + STA ------------------------- */
static bool sta_enabled(void) { return strlen(MC_STA_SSID) > 0; }
static void wifi_handler(void *arg, esp_event_base_t event, int32_t id, void *data) {
    (void)arg; (void)data;
    if (event == WIFI_EVENT && id == WIFI_EVENT_STA_START) (void)esp_wifi_connect();
    if (event == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xSemaphoreTake(lock_state, portMAX_DELAY); st.wifi_sta=false; st.mqtt_online=false;
        xSemaphoreGive(lock_state); (void)esp_wifi_connect(); // Reintento, el AP local sigue vivo.
    }
    if (event == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xSemaphoreTake(lock_state, portMAX_DELAY); st.wifi_sta=true;
        xSemaphoreGive(lock_state); ESP_LOGI(TAG, "Wi-Fi de Internet listo");
    }
}
static void init_wifi(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    (void)esp_netif_create_default_wifi_ap();
    if (sta_enabled()) (void)esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT(); ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_handler, NULL));
    wifi_config_t ap = {0};
    snprintf((char*)ap.ap.ssid, sizeof(ap.ap.ssid), "%s", MC_AP_SSID);
    snprintf((char*)ap.ap.password, sizeof(ap.ap.password), "%s", MC_AP_PASSWORD);
    ap.ap.ssid_len = strlen(MC_AP_SSID); ap.ap.channel=1; ap.ap.max_connection=4;
    ap.ap.authmode=WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(sta_enabled()?WIFI_MODE_APSTA:WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    if (sta_enabled()) {
        wifi_config_t sta_cfg = {0};
        snprintf((char*)sta_cfg.sta.ssid, sizeof(sta_cfg.sta.ssid), "%s", MC_STA_SSID);
        snprintf((char*)sta_cfg.sta.password, sizeof(sta_cfg.sta.password), "%s", MC_STA_PASSWORD);
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    }
    ESP_ERROR_CHECK(esp_wifi_start()); ESP_LOGI(TAG, "Panel Wi-Fi AP: http://192.168.4.1");
}

/* --------------------------- MQTT SOBRE TLS ------------------------------- */
/* Se publica telemetría, NO se aceptan comandos de motor desde Internet.
 * Se suscribe a /request y permite solicitar otra foto del estado (SNAPSHOT).
 */
static esp_mqtt_client_handle_t mqtt = NULL;
static volatile bool mqtt_snapshot_requested = false;
static char topic_status[128], topic_request[128];
static void mqtt_event(void *arg, esp_event_base_t base, int32_t eid, void *data) {
    (void)arg; (void)base;
    esp_mqtt_event_handle_t e = (esp_mqtt_event_handle_t)data;
    if (eid == MQTT_EVENT_CONNECTED) {
        xSemaphoreTake(lock_state, portMAX_DELAY); st.mqtt_online=true; xSemaphoreGive(lock_state);
        (void)esp_mqtt_client_subscribe(e->client, topic_request, 1);
        ESP_LOGI(TAG, "MQTT/TLS CONECTADO; solicitud de suscripcion: %s", topic_request);
    } else if (eid == MQTT_EVENT_SUBSCRIBED) {
        ESP_LOGI(TAG, "MQTT SUBACK: suscripcion confirmada por broker");
    } else if (eid == MQTT_EVENT_PUBLISHED) {
        ESP_LOGI(TAG, "MQTT PUBACK: publicacion QoS 1 confirmada");
    } else if (eid == MQTT_EVENT_DISCONNECTED) {
        xSemaphoreTake(lock_state, portMAX_DELAY); st.mqtt_online=false; xSemaphoreGive(lock_state);
        ESP_LOGW(TAG, "MQTT desconectado; control local independiente");
    } else if (eid == MQTT_EVENT_ERROR) {
        ESP_LOGW(TAG, "MQTT/TLS error; revisar hora, CA, red y credenciales");
    } else if (eid == MQTT_EVENT_DATA && e->topic_len == (int)strlen(topic_request) &&
               !memcmp(e->topic, topic_request, e->topic_len) &&
               e->data_len == 8 && !memcmp(e->data, "SNAPSHOT", 8)) {
        mqtt_snapshot_requested = true;                 // Nunca mueve motores desde MQTT.
        ESP_LOGI(TAG, "MQTT RX: SNAPSHOT recibido");
    }
}
static void mqtt_publish_status(void) {
    if (!mqtt || !snapshot().mqtt_online) return;
    mc_state_t s = snapshot(); char json[430];
    snprintf(json, sizeof(json),
        "{\"s1\":%d,\"s2\":%d,\"s3\":%d,\"grip\":%d,\"busy\":%s,"
        "\"metal\":%s,\"metal_total\":%lu,\"ina_ok\":%s,"
        "\"voltage_v\":%.3f,\"current_ma\":%.1f,\"power_mw\":%.1f,"
        "\"homed\":%s,\"limit\":%s,\"limit_irq\":%lu}"
        ,s.angle[0],s.angle[1],s.angle[2],s.grip_steps,
        s.busy?"true":"false",s.metal_stable?"true":"false",
        (unsigned long)s.metal_total,s.ina_ok?"true":"false",
        s.voltage_v,s.current_ma,s.power_mw,s.grip_homed?"true":"false",
        s.limit_pressed?"true":"false",(unsigned long)limit_irq_count);
    (void)esp_mqtt_client_publish(mqtt, topic_status, json, 0, 1, 0);
}
/* Prioridad 3 en núcleo 0; TLS no bloquea la tarea de motores del núcleo 1.
 * El certificado CA y la hora se validan antes de usar el broker.
 */
static void task_mqtt(void *arg) {
    (void)arg; bool started=false, sntp_started=false;
    for (;;) {
        mc_state_t s = snapshot();
        if (s.mqtt_configured && s.wifi_sta && !started) {
            if (!sntp_started) {
                esp_sntp_config_t ntp = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
                if (esp_netif_sntp_init(&ntp) == ESP_OK) {
                    sntp_started=true;
                    ESP_LOGI(TAG, "SNTP iniciado; esperando hora valida para TLS");
                }
            }
            time_t utc = time(NULL);
            if (utc > 1700000000) { // No iniciar TLS con fecha 1970.
                esp_mqtt_client_config_t config = {
                    .broker.address.uri = MC_MQTT_URI,
#ifdef MC_MQTT_CA_PEM
                    .broker.verification.certificate = MC_MQTT_CA_PEM, // CA PEM propia del broker.
#else
                    .broker.verification.crt_bundle_attach = esp_crt_bundle_attach, // CA publicas de confianza.
#endif
                    .credentials.username = strlen(MC_MQTT_USER) ? MC_MQTT_USER : NULL,
                    .credentials.authentication.password = strlen(MC_MQTT_PASSWORD) ? MC_MQTT_PASSWORD : NULL
                };
                mqtt = esp_mqtt_client_init(&config);
                if (mqtt) {
                    ESP_ERROR_CHECK(esp_mqtt_client_register_event(mqtt, ESP_EVENT_ANY_ID, mqtt_event, NULL));
                    if (esp_mqtt_client_start(mqtt) == ESP_OK) started=true;
                    else { esp_mqtt_client_destroy(mqtt); mqtt=NULL; } // Liberar cliente si falla el arranque.
                }
            }
        }
        if (snapshot().mqtt_online || mqtt_snapshot_requested) {
            mqtt_publish_status(); mqtt_snapshot_requested=false;
        }
        vTaskDelay(pdMS_TO_TICKS(3000));                 // Publicación cada 3 segundos.
    }
}
/* Registros observables para defender prioridades, núcleos y márgenes de pila. */
static void task_diagnostics(void *arg) {
    (void)arg;
    for (;;) {
        ESP_LOGI(TAG, "FreeRTOS | nucleo=%d heap=%lu pila_disponible=%lu irq_final=%lu",
            xPortGetCoreID(), (unsigned long)esp_get_free_heap_size(),
            (unsigned long)uxTaskGetStackHighWaterMark(NULL), (unsigned long)limit_irq_count);
        ESP_LOGI(TAG, "Pila minima libre (bytes): motion=%lu sensors=%lu mqtt=%lu",
            (unsigned long)uxTaskGetStackHighWaterMark(motion_task_handle),
            (unsigned long)uxTaskGetStackHighWaterMark(sensor_task_handle),
            (unsigned long)uxTaskGetStackHighWaterMark(mqtt_task_handle));
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

/* --------------------------- INICIO GLOBAL ----------------------------- */
void app_main(void) {
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase()); e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    lock_state = xSemaphoreCreateMutex(); q_motion = xQueueCreate(1, sizeof(mc_cmd_t));
    ESP_ERROR_CHECK((lock_state && q_motion) ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_LOGI(TAG, "Causa de reinicio (esp_reset_reason): %d", (int)esp_reset_reason());
    nvs_load(); init_digital_io(); init_servo_pwm(); init_i2c();
    st.mqtt_configured = sta_enabled() && strncmp(MC_MQTT_URI, "mqtts://", 8) == 0;
    if (!st.mqtt_configured)
        ESP_LOGW(TAG, "MQTT pendiente: completar Wi-Fi en main/mc_secrets.h");
    snprintf(topic_status, sizeof(topic_status), "%s/status", MC_TOPIC_BASE);
    snprintf(topic_request, sizeof(topic_request), "%s/request", MC_TOPIC_BASE);
    ESP_LOGI(TAG, "MQTT topic status: %s", topic_status);
    ESP_LOGI(TAG, "MQTT topic request: %s", topic_request);
    /* Inicialización en orden: control físico -> sensores -> red -> servidor. */
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_motion, "motion", 4096, NULL, 5, &motion_task_handle, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_sensors, "sensors", 4096, NULL, 4, &sensor_task_handle, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    init_wifi(); start_http();
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_mqtt, "mqtt_telemetry", 6144, NULL, 3, &mqtt_task_handle, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(task_diagnostics, "diagnostics", 3072, NULL, 1, NULL, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_LOGI(TAG, "METAL CLASS FINAL V1.7 listo; Arduino y UART NO se usan");
}
