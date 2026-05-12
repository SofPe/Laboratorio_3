#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "driver/timer.h"

//  Pines 
#define MTR_P1  GPIO_NUM_18
#define MTR_P2  GPIO_NUM_19
#define MTR_P3  GPIO_NUM_21
#define MTR_P4  GPIO_NUM_22
#define CALEF   GPIO_NUM_23
#define LED_OUT 4

//  UART 
#define U_PORT  UART_NUM_0
#define U_BAUD  9600
#define U_BUF   1024

//  PWM 
#define LED_FREQ 2000
#define LED_BITS LEDC_TIMER_12_BIT
#define DUTY_MAX 4095

// Tabla de secuencias full-step [sentido][paso][bobina]
static const int seq[2][4][4] = {
    // antihorario
    { {1,0,1,0}, {0,1,1,0}, {0,1,0,1}, {1,0,0,1} },
    // horario
    { {1,0,0,1}, {0,1,0,1}, {0,1,1,0}, {1,0,1,0} }
};

volatile int v_sentido = 0;
volatile int v_paso    = 0;

// ISR
bool IRAM_ATTR on_timer(void *arg) {
    const int *p = seq[v_sentido][v_paso];
    gpio_set_level(MTR_P1, p[0]);
    gpio_set_level(MTR_P2, p[1]);
    gpio_set_level(MTR_P3, p[2]);
    gpio_set_level(MTR_P4, p[3]);
    v_paso = (v_paso + 1) % 4;
    return false;
}

// Apaga todas las bobinas y detiene el timer
static void motor_off(void) {
    timer_pause(TIMER_GROUP_0, TIMER_0);
    gpio_set_level(MTR_P1, 0);
    gpio_set_level(MTR_P2, 0);
    gpio_set_level(MTR_P3, 0);
    gpio_set_level(MTR_P4, 0);
}

// Arranca el motor con sentido y velocidad dados (periodo en µs)
static void motor_on(int sentido, uint64_t periodo_us) {
    v_sentido = sentido;
    timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, periodo_us);
    timer_start(TIMER_GROUP_0, TIMER_0);
}

static void led_duty(uint32_t duty) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void init_uart(void) {
    uart_config_t c = {
        .baud_rate  = U_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    uart_param_config(U_PORT, &c);
    uart_driver_install(U_PORT, U_BUF, U_BUF, 0, NULL, 0);
}

static void init_pwm(void) {
    ledc_timer_config_t t = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = LED_BITS,
        .freq_hz         = LED_FREQ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&t);

    ledc_channel_config_t ch = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = LED_OUT,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&ch);
}

static void init_gpio(void) {
    gpio_config_t g = {
        .pin_bit_mask = (1ULL<<MTR_P1)|(1ULL<<MTR_P2)|
                        (1ULL<<MTR_P3)|(1ULL<<MTR_P4)|(1ULL<<CALEF),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    gpio_config(&g);
}

static void init_timer(void) {
    timer_config_t t = {
        .divider     = 80,          // 1 tick = 1µs
        .counter_dir = TIMER_COUNT_UP,
        .counter_en  = TIMER_PAUSE,
        .alarm_en    = TIMER_ALARM_EN,
        .auto_reload = true
    };
    timer_init(TIMER_GROUP_0, TIMER_0, &t);
    timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0);
    timer_isr_callback_add(TIMER_GROUP_0, TIMER_0, on_timer, NULL, 0);
    timer_enable_intr(TIMER_GROUP_0, TIMER_0);
}

static void init_adc(adc_oneshot_unit_handle_t *hdl, adc_cali_handle_t *cali) {
    adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = ADC_UNIT_1 };
    adc_oneshot_new_unit(&ucfg, hdl);

    adc_oneshot_chan_cfg_t ccfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten    = ADC_ATTEN_DB_12,
    };
    adc_oneshot_config_channel(*hdl, ADC_CHANNEL_6, &ccfg);
    adc_oneshot_config_channel(*hdl, ADC_CHANNEL_7, &ccfg);

    adc_cali_line_fitting_config_t lcfg = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_cali_create_scheme_line_fitting(&lcfg, cali);
}

// Lógica de control 

static void ctrl_temperatura(int t, int obj) {
    int delta = t - obj;

    if (delta < -1) {
        gpio_set_level(CALEF, 1);
        motor_on(1, 10000);         // horario lento
    } else if (delta <= 1) {
        gpio_set_level(CALEF, 0);
        motor_off();
    } else if (delta <= 3) {
        gpio_set_level(CALEF, 0);
        motor_on(0, 10000);         // antihorario lento
    } else if (delta <= 5) {
        gpio_set_level(CALEF, 0);
        motor_on(0, 3333);          // antihorario medio
    } else {
        gpio_set_level(CALEF, 0);
        motor_on(0, 1666);          // antihorario máximo
    }
}

// Devuelve duty (0-4095) y escribe el % en out_pct
static uint32_t duty_segun_luz(int luz_pct, int *out_pct) {
    // tabla: [limite_superior, porcentaje_leds, duty]
    static const int tabla[][3] = {
        { 20,  100, 4095 },
        { 29,   80, 3276 },
        { 40,   60, 2457 },
        { 59,   50, 2048 },
        { 80,   30, 1229 },
        { 100,   0,    0 },
    };
    for (int i = 0; i < 6; i++) {
        if (luz_pct <= tabla[i][0]) {
            *out_pct = tabla[i][1];
            return (uint32_t)tabla[i][2];
        }
    }
    *out_pct = 0;
    return 0;
}

// Punto de entrada 

void app_main(void) {
    init_uart();
    init_pwm();
    init_gpio();
    init_timer();

    adc_oneshot_unit_handle_t adc_hdl;
    adc_cali_handle_t         cali_hdl;
    init_adc(&adc_hdl, &cali_hdl);

    int     temp_medida = 0;
    int     temp_target = 0;
    int     raw = 0, mv = 0;
    int     luz_amb = 0, luz_leds = 0;
    bool    sin_target = true;
    uint8_t rxbuf[12];
    char    txbuf[50];
    int     n;

    while (1) {

        // Espera SET_TEMP:XX antes de arrancar el control
        while (sin_target) {
            int got = uart_read_bytes(U_PORT, rxbuf, 11, portMAX_DELAY);
            if (got != 11) continue;

            rxbuf[11] = '\0';
            if (sscanf((char*)rxbuf, "SET_TEMP:%d", &temp_target) == 1) {
                n = snprintf(txbuf, sizeof(txbuf), "Temperatura recibida: %d\n", temp_target);
                uart_write_bytes(U_PORT, txbuf, n);
                sin_target = false;
            } else {
                char *e = "Error: Formato incorrecto. Use SET_TEMP:XX\n";
                uart_write_bytes(U_PORT, e, strlen(e));
            }
        }

        // Lectura temperatura (LM35: 10mV/°C)
        adc_oneshot_read(adc_hdl, ADC_CHANNEL_6, &raw);
        adc_cali_raw_to_voltage(cali_hdl, raw, &mv);
        temp_medida = mv / 10;

        // Lectura luz ambiente
        adc_oneshot_read(adc_hdl, ADC_CHANNEL_7, &raw);
        luz_amb = (raw * 100) / DUTY_MAX;

        // Envío datos por UART
        n = snprintf(txbuf, sizeof(txbuf), "Temperatura: %d\n", temp_medida);
        uart_write_bytes(U_PORT, txbuf, n);

        n = snprintf(txbuf, sizeof(txbuf), "Temperatura_control: %d\n", temp_target);
        uart_write_bytes(U_PORT, txbuf, n);

        n = snprintf(txbuf, sizeof(txbuf), "Luz ambiente: %d%%\n", luz_amb);
        uart_write_bytes(U_PORT, txbuf, n);

        n = snprintf(txbuf, sizeof(txbuf), "Luz LEDs: %d%%\n", luz_leds);
        uart_write_bytes(U_PORT, txbuf, n);

        // Acciones de control
        ctrl_temperatura(temp_medida, temp_target);

        uint32_t duty = duty_segun_luz(luz_amb, &luz_leds);
        led_duty(duty);

        vTaskDelay(pdMS_TO_TICKS(800));
    }
}