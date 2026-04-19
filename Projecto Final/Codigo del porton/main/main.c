#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include "driver/gpio.h"

// ======================= ESTADOS =======================
#define Inicio          0
#define desconocido     1
#define cerrando        2
#define abriendo        3
#define cerrado         4
#define abierto         5
#define Parado_Objeto   6
#define Parado_Usuario  7
#define Error           8

// ======================= IO LÓGICO =======================
struct IO {
    unsigned int fca;     // Final de carrera abierto
    unsigned int fcc;     // Final de carrera cerrado
    unsigned int ftc;     // Fotocelda
    unsigned int bc;      // Botón remoto cerrar (no usado en esta FSM actual)
    unsigned int ba;      // Botón remoto abrir  (no usado en esta FSM actual)
    unsigned int bs;      // Stop (no usado en esta FSM actual)
    unsigned int be;      // Emergencia/Error reset
    unsigned int pp;      // Push-Push (toggle)
    unsigned int mc;      // Motor cerrar (salida)
    unsigned int ma;      // Motor abrir  (salida)
    unsigned int lamp;    // Lámpara (salida)
    unsigned int buzzer;  // Buzzer (salida)
} io;

// ======================= GPIO MAP (EJEMPLO) =======================
// Ajusta estos pines a tu cableado real.
#define GPIO_FCA     GPIO_NUM_34   // input only
#define GPIO_FCC     GPIO_NUM_35   // input only
#define GPIO_FTC     GPIO_NUM_32
#define GPIO_BE      GPIO_NUM_33
#define GPIO_PP      GPIO_NUM_25

#define GPIO_MC      GPIO_NUM_26   // salida motor cerrar
#define GPIO_MA      GPIO_NUM_27   // salida motor abrir
#define GPIO_LAMP    GPIO_NUM_14
#define GPIO_BUZZER  GPIO_NUM_12

// ======================= CONSTANTES =======================
#define Motor_ON     1
#define Motor_OFF    0
#define Lamp_ON      1
#define Lamp_OFF     0
#define Buzzer_ON    1
#define Buzzer_OFF   0

// 30s (solicitado)
#define MOVE_TIMEOUT_MS   30000

// Tick de la FSM (polling)
#define FSM_PERIOD_MS     20

// ======================= VARIABLES DE ESTADO =======================
static int pp_prev = 0;
static int flanco_pp = 0;

static int Estado_Actual = Inicio;
static int Estado_Siguiente = Inicio;
static int Estado_Anterior = Parado_Usuario;

// Recuperación por timeout
static volatile bool open_timeout_flag  = false;
static volatile bool close_timeout_flag = false;
static bool recovery_mode = false; // indica que se está revirtiendo por timeout

// Timers FreeRTOS
static TimerHandle_t tmr_open  = NULL;
static TimerHandle_t tmr_close = NULL;

// ======================= PROTOTIPOS =======================
static void TimerIO(void);

static void Func_inicio(void);
static void Func_desconocido(void);
static void Func_cerrando(void);
static void Func_abriendo(void);
static void Func_cerrado(void);
static void Func_abierto(void);
static void Func_Parado_Objeto(void);
static void Func_Parado_Usuario(void);
static void Func_error(void);

static void gpio_init_all(void);
static void io_read_inputs(void);
static void io_write_outputs(void);

static void start_open_timeout(void);
static void stop_open_timeout(void);
static void start_close_timeout(void);
static void stop_close_timeout(void);

// ======================= CALLBACKS DE TIMERS =======================
// Nota: se ejecutan en el contexto de la Timer Service Task.
// Solo se setean flags (no se toca GPIO aquí).
static void open_timeout_cb(TimerHandle_t xTimer)
{
    (void)xTimer;
    open_timeout_flag = true;
}

static void close_timeout_cb(TimerHandle_t xTimer)
{
    (void)xTimer;
    close_timeout_flag = true;
}

// ======================= TIMER CONTROL =======================
static void start_open_timeout(void)
{
    open_timeout_flag = false;
    if (tmr_open) {
        xTimerStop(tmr_open, 0);
        xTimerChangePeriod(tmr_open, pdMS_TO_TICKS(MOVE_TIMEOUT_MS), 0);
        xTimerStart(tmr_open, 0);
    }
}

static void stop_open_timeout(void)
{
    open_timeout_flag = false;
    if (tmr_open) xTimerStop(tmr_open, 0);
}

static void start_close_timeout(void)
{
    close_timeout_flag = false;
    if (tmr_close) {
        xTimerStop(tmr_close, 0);
        xTimerChangePeriod(tmr_close, pdMS_TO_TICKS(MOVE_TIMEOUT_MS), 0);
        xTimerStart(tmr_close, 0);
    }
}

static void stop_close_timeout(void)
{
    close_timeout_flag = false;
    if (tmr_close) xTimerStop(tmr_close, 0);
}

// ======================= FSM TICK =======================
static void TimerIO(void)
{
    // Leer entradas reales
    io_read_inputs();

    Estado_Siguiente = Estado_Actual;

    flanco_pp = (io.pp == 1 && pp_prev == 0);
    pp_prev = io.pp;

    switch (Estado_Actual)
    {
    case Inicio:         Func_inicio();          break;
    case desconocido:    Func_desconocido();     break;
    case cerrando:       Func_cerrando();        break;
    case abriendo:       Func_abriendo();        break;
    case cerrado:        Func_cerrado();         break;
    case abierto:        Func_abierto();         break;
    case Parado_Objeto:  Func_Parado_Objeto();   break;
    case Parado_Usuario: Func_Parado_Usuario();  break;
    case Error:          Func_error();           break;
    default:             Estado_Siguiente = Error; break;
    }

    Estado_Anterior = Estado_Actual;
    Estado_Actual = Estado_Siguiente;

    // Escribir salidas reales
    io_write_outputs();
}

// ======================= FUNCIONES DE ESTADOS =======================

// Inicio
static void Func_inicio(void)
{
    io.mc = Motor_OFF;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_OFF;

    recovery_mode = false;
    stop_open_timeout();
    stop_close_timeout();

    Estado_Siguiente = desconocido;
}

// Desconocido (se va a cerrar hasta tocar FCC; si no, Error)
static void Func_desconocido(void)
{
    io.mc = Motor_ON;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_ON;

    // Usa timeout de cierre para proteger también este movimiento inicial
    start_close_timeout();

    if (io.fcc) {
        Estado_Siguiente = cerrado;
        stop_close_timeout();
        recovery_mode = false;
    } else if (close_timeout_flag) {
        stop_close_timeout();
        Estado_Siguiente = Error;
    }
}

// Cerrando
static void Func_cerrando(void)
{
    io.mc = Motor_ON;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_ON;

    // Si acabas de entrar a CERRANDO (desde otro estado), aseguras timer arrancado.
    // (Esto funciona porque se llama en cada tick; si ya está corriendo, no afecta)
    if (!xTimerIsTimerActive(tmr_close)) start_close_timeout();

    // Caso normal: llegó a final de carrera cerrado
    if (io.fcc) {
        Estado_Siguiente = cerrado;
        stop_close_timeout();
        stop_open_timeout();
        recovery_mode = false;
    }
    // Fotocelda: paro por objeto
    else if (io.ftc) {
        Estado_Siguiente = Parado_Objeto;
        stop_close_timeout();
    }
    // Push-Push: paro usuario
    else if (flanco_pp) {
        Estado_Siguiente = Parado_Usuario;
        stop_close_timeout();
    }
    // Timeout de 30s en cierre -> revertir a ABRIENDO y luego quedarse ABIERTO
    else if (close_timeout_flag) {
        // Revertir
        stop_close_timeout();
        recovery_mode = true;
        Estado_Siguiente = abriendo;

        // Preparar el timer de apertura para el movimiento de reversa
        start_open_timeout();
    }
}

// Abriendo
static void Func_abriendo(void)
{
    io.mc = Motor_OFF;
    io.ma = Motor_ON;
    io.lamp = Lamp_ON;
    io.buzzer = Buzzer_ON;

    if (!xTimerIsTimerActive(tmr_open)) start_open_timeout();

    // Caso normal: llegó a final de carrera abierto
    if (io.fca) {
        Estado_Siguiente = abierto;
        stop_open_timeout();
        stop_close_timeout();
        recovery_mode = false;
    }
    // Push-Push: paro usuario
    else if (flanco_pp) {
        Estado_Siguiente = Parado_Usuario;
        stop_open_timeout();
    }
    // Timeout de 30s en apertura -> revertir a CERRANDO y luego quedarse CERRADO
    else if (open_timeout_flag) {
        stop_open_timeout();
        recovery_mode = true;
        Estado_Siguiente = cerrando;

        start_close_timeout();
    }
}

// Cerrado
static void Func_cerrado(void)
{
    io.mc = Motor_OFF;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_OFF;

    stop_open_timeout();
    stop_close_timeout();

    if (flanco_pp) {
        recovery_mode = false;
        Estado_Siguiente = abriendo;
        start_open_timeout();
    }
}

// Abierto
static void Func_abierto(void)
{
    io.mc = Motor_OFF;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_OFF;

    stop_open_timeout();
    stop_close_timeout();

    if (flanco_pp) {
        recovery_mode = false;
        Estado_Siguiente = cerrando;
        start_close_timeout();
    }
}

// Parado Objeto
static void Func_Parado_Objeto(void)
{
    io.mc = Motor_OFF;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_OFF;

    stop_open_timeout();
    stop_close_timeout();

    if (flanco_pp) {
        recovery_mode = false;
        Estado_Siguiente = abriendo;
        start_open_timeout();
    }
}

// Parado Usuario
static void Func_Parado_Usuario(void)
{
    io.mc = Motor_OFF;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_OFF;

    stop_open_timeout();
    stop_close_timeout();

    if (flanco_pp) {
        recovery_mode = false;
        if (Estado_Anterior == cerrando) {
            Estado_Siguiente = abriendo;
            start_open_timeout();
        } else {
            Estado_Siguiente = cerrando;
            start_close_timeout();
        }
    }
}

// Error
static void Func_error(void)
{
    io.mc = Motor_OFF;
    io.ma = Motor_OFF;
    io.lamp = Lamp_OFF;
    io.buzzer = Buzzer_OFF;

    stop_open_timeout();
    stop_close_timeout();
    recovery_mode = false;

    if (io.be) {
        Estado_Siguiente = Inicio;
    }
}

// ======================= GPIO (ESP-IDF) =======================
static void gpio_init_all(void)
{
    // Entradas
    gpio_config_t in_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask =
            (1ULL << GPIO_FCA) |
            (1ULL << GPIO_FCC) |
            (1ULL << GPIO_FTC) |
            (1ULL << GPIO_BE)  |
            (1ULL << GPIO_PP),
        // Si tus sensores/botones son a GND cuando activan, usa PULLUP.
        // Si son a 3V3 cuando activan, usa PULLDOWN.
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE
    };
    gpio_config(&in_cfg);

    // Salidas
    gpio_config_t out_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask =
            (1ULL << GPIO_MC) |
            (1ULL << GPIO_MA) |
            (1ULL << GPIO_LAMP) |
            (1ULL << GPIO_BUZZER),
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE
    };
    gpio_config(&out_cfg);

    // Estados iniciales
    gpio_set_level(GPIO_MC, 0);
    gpio_set_level(GPIO_MA, 0);
    gpio_set_level(GPIO_LAMP, 0);
    gpio_set_level(GPIO_BUZZER, 0);
}

static void io_read_inputs(void)
{
    // Con PULLUP: normalmente 1, activo cuando va a 0 (GND).
    // Si tu lógica es activa-alta, invierte estos !.
    io.fca = !gpio_get_level(GPIO_FCA);
    io.fcc = !gpio_get_level(GPIO_FCC);
    io.ftc = !gpio_get_level(GPIO_FTC);
    io.be  = !gpio_get_level(GPIO_BE);
    io.pp  = !gpio_get_level(GPIO_PP);

    // No usados en esta FSM actual
    io.bc = 0;
    io.ba = 0;
    io.bs = 0;
}

static void io_write_outputs(void)
{
    // Seguridad mínima: nunca energizar abrir y cerrar a la vez
    int mc = (io.mc ? 1 : 0);
    int ma = (io.ma ? 1 : 0);
    if (mc && ma) { mc = 0; ma = 0; }

    gpio_set_level(GPIO_MC, mc);
    gpio_set_level(GPIO_MA, ma);
    gpio_set_level(GPIO_LAMP,   (io.lamp   ? 1 : 0));
    gpio_set_level(GPIO_BUZZER, (io.buzzer ? 1 : 0));
}

// ======================= TAREA FSM =======================
static void fsm_task(void *arg)
{
    (void)arg;
    while (1) {
        TimerIO();
        vTaskDelay(pdMS_TO_TICKS(FSM_PERIOD_MS));
    }
}

// ======================= app_main =======================
void app_main(void)
{
    gpio_init_all();

    // Crear timers (xTimerCreate) - 30s
    tmr_open = xTimerCreate(
        "tmr_open",
        pdMS_TO_TICKS(MOVE_TIMEOUT_MS),
        pdFALSE,     // one-shot
        NULL,
        open_timeout_cb
    );

    tmr_close = xTimerCreate(
        "tmr_close",
        pdMS_TO_TICKS(MOVE_TIMEOUT_MS),
        pdFALSE,     // one-shot
        NULL,
        close_timeout_cb
    );

    // Arranque FSM
    xTaskCreate(fsm_task, "fsm_task", 4096, NULL, 10, NULL);
}
