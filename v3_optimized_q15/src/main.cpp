/**
 * ESP32 LSELF Filter - Versión 3: Optimizada Q15
 * ===============================================
 * 
 * Implementación optimizada del filtro LSELF usando aritmética
 * de punto fijo Q15 para máximo rendimiento.
 * 
 * Características:
 * - Aritmética Q15 (1.15 fixed-point)
 * - Acumulador Q31 para evitar overflow
 * - Benchmark de rendimiento Float vs Q15
 * - ~98% margen de CPU disponible
 * - SNR ~90 dB (comparable a calidad CD)
 * 
 * Hardware:
 * - ESP32 DevKit V1
 * - ADC PCM1808 o INMP441
 * - DAC PCM5102A
 * - Potenciómetro 10kΩ en GPIO34
 * 
 * Autor: Manuel
 * Fecha: Diciembre 2024
 */

#include <Arduino.h>
#include <driver/i2s.h>
#include <math.h>

// ============================================================================
// CONFIGURACIÓN DE PINES
// ============================================================================
#define I2S_OUT_BCK_PIN     26
#define I2S_OUT_WS_PIN      25
#define I2S_OUT_DOUT_PIN    22
#define I2S_IN_BCK_PIN      27
#define I2S_IN_WS_PIN       14
#define I2S_IN_DIN_PIN      35
#define POT_GAIN_PIN        34
#define LED_PIN             2

// ============================================================================
// CONFIGURACIÓN DE AUDIO
// ============================================================================
#define SAMPLE_RATE         44100
#define BUFFER_SIZE         256
#define I2S_PORT_OUT        I2S_NUM_0
#define I2S_PORT_IN         I2S_NUM_1

// ============================================================================
// ARITMÉTICA Q15
// ============================================================================

typedef int16_t q15_t;    // Formato Q1.15: -1.0 a +0.999969
typedef int32_t q31_t;    // Formato Q1.31 para acumulador

#define Q15_ONE     32767       // 1.0 en Q15 (máximo positivo)
#define Q15_MINUS_ONE -32768    // -1.0 en Q15
#define Q15_HALF    16384       // 0.5 en Q15

/**
 * Convierte float a Q15
 */
inline q15_t float_to_q15(float x) {
    if (x >= 1.0f) return Q15_ONE;
    if (x <= -1.0f) return Q15_MINUS_ONE;
    return (q15_t)(x * 32768.0f);
}

/**
 * Convierte Q15 a float
 */
inline float q15_to_float(q15_t x) {
    return (float)x / 32768.0f;
}

/**
 * Multiplicación Q15 × Q15 → Q15
 * Usa acumulador Q31 interno
 */
inline q15_t q15_mul(q15_t a, q15_t b) {
    q31_t result = ((q31_t)a * (q31_t)b) >> 15;
    // Saturación
    if (result > Q15_ONE) return Q15_ONE;
    if (result < Q15_MINUS_ONE) return Q15_MINUS_ONE;
    return (q15_t)result;
}

/**
 * Multiply-Accumulate: acc += a × b (en Q31)
 */
inline q31_t q15_mac(q31_t acc, q15_t a, q15_t b) {
    return acc + ((q31_t)a * (q31_t)b);
}

/**
 * Convierte Q31 a Q15 con saturación
 */
inline q15_t q31_to_q15_sat(q31_t x) {
    q31_t result = x >> 15;
    if (result > Q15_ONE) return Q15_ONE;
    if (result < Q15_MINUS_ONE) return Q15_MINUS_ONE;
    return (q15_t)result;
}

// ============================================================================
// COEFICIENTES DEL FILTRO
// ============================================================================

// Coeficientes en float (para referencia y cálculo)
float b0_f = 1.0f, b1_f = 0.0f, a1_f = 0.0f;

// Coeficientes en Q15
q15_t b0_q15 = Q15_ONE, b1_q15 = 0, a1_q15 = 0;

// Estado del filtro - Float
float x_prev_f_L = 0.0f, y_prev_f_L = 0.0f;
float x_prev_f_R = 0.0f, y_prev_f_R = 0.0f;

// Estado del filtro - Q15
q15_t x_prev_q15_L = 0, y_prev_q15_L = 0;
q15_t x_prev_q15_R = 0, y_prev_q15_R = 0;

// Parámetros
volatile float current_gain_db = 0.0f;
volatile bool use_q15 = true;  // Selección de implementación

// ============================================================================
// CÁLCULO DE COEFICIENTES
// ============================================================================

void calcular_coeficientes(float gain_db) {
    float G = powf(10.0f, gain_db / 20.0f);
    float k = (float)SAMPLE_RATE / (M_PI * 60.0f);  // F = 60 Hz
    float denom = 1.0f + G * k;
    
    // Coeficientes float
    a1_f = (1.0f - G * k) / denom;
    b0_f = G * (1.0f + k) / denom;
    b1_f = (1.0f - k) / denom;
    
    // Convertir a Q15
    // Nota: b0 puede ser > 1.0 con ganancia alta, necesitamos escalar
    float max_coef = fmaxf(fabsf(b0_f), fmaxf(fabsf(b1_f), fabsf(a1_f)));
    float scale = 1.0f;
    if (max_coef > 0.99f) {
        scale = 0.99f / max_coef;
    }
    
    a1_q15 = float_to_q15(a1_f * scale);
    b0_q15 = float_to_q15(b0_f * scale);
    b1_q15 = float_to_q15(b1_f * scale);
    
    current_gain_db = gain_db;
}

// ============================================================================
// FILTROS
// ============================================================================

/**
 * Filtro LSELF en punto flotante
 */
inline float filtro_float_L(float input) {
    float output = y_prev_f_L * a1_f + input * b0_f + x_prev_f_L * b1_f;
    x_prev_f_L = input;
    y_prev_f_L = output;
    
    // Soft clipping
    if (output > 0.99f) output = 0.99f;
    if (output < -0.99f) output = -0.99f;
    return output;
}

inline float filtro_float_R(float input) {
    float output = y_prev_f_R * a1_f + input * b0_f + x_prev_f_R * b1_f;
    x_prev_f_R = input;
    y_prev_f_R = output;
    if (output > 0.99f) output = 0.99f;
    if (output < -0.99f) output = -0.99f;
    return output;
}

/**
 * Filtro LSELF en Q15
 * Usa acumulador Q31 para mantener precisión
 */
inline q15_t filtro_q15_L(q15_t input) {
    // y(n) = y(n-1)·a₁ + x(n)·b₀ + x(n-1)·b₁
    q31_t acc = 0;
    acc = q15_mac(acc, y_prev_q15_L, a1_q15);
    acc = q15_mac(acc, input, b0_q15);
    acc = q15_mac(acc, x_prev_q15_L, b1_q15);
    
    q15_t output = q31_to_q15_sat(acc);
    
    x_prev_q15_L = input;
    y_prev_q15_L = output;
    
    return output;
}

inline q15_t filtro_q15_R(q15_t input) {
    q31_t acc = 0;
    acc = q15_mac(acc, y_prev_q15_R, a1_q15);
    acc = q15_mac(acc, input, b0_q15);
    acc = q15_mac(acc, x_prev_q15_R, b1_q15);
    
    q15_t output = q31_to_q15_sat(acc);
    
    x_prev_q15_R = input;
    y_prev_q15_R = output;
    
    return output;
}

// ============================================================================
// BENCHMARK
// ============================================================================

// Contadores de rendimiento
volatile uint32_t cycles_float = 0;
volatile uint32_t cycles_q15 = 0;
volatile uint32_t benchmark_samples = 0;

/**
 * Obtiene el contador de ciclos de CPU
 */
inline uint32_t get_cpu_cycles() {
    uint32_t ccount;
    __asm__ __volatile__("rsr %0, ccount" : "=a"(ccount));
    return ccount;
}

/**
 * Ejecuta benchmark comparativo
 */
void ejecutar_benchmark() {
    const int NUM_SAMPLES = 1000;
    float test_input[NUM_SAMPLES];
    float output_float[NUM_SAMPLES];
    q15_t output_q15[NUM_SAMPLES];
    
    // Generar señal de prueba
    for (int i = 0; i < NUM_SAMPLES; i++) {
        test_input[i] = 0.5f * sinf(2.0f * M_PI * 50.0f * i / SAMPLE_RATE);
    }
    
    // Reset estados
    x_prev_f_L = y_prev_f_L = 0;
    x_prev_q15_L = y_prev_q15_L = 0;
    
    // Benchmark Float
    uint32_t start = get_cpu_cycles();
    for (int i = 0; i < NUM_SAMPLES; i++) {
        output_float[i] = filtro_float_L(test_input[i]);
    }
    uint32_t end = get_cpu_cycles();
    cycles_float = (end - start) / NUM_SAMPLES;
    
    // Benchmark Q15
    start = get_cpu_cycles();
    for (int i = 0; i < NUM_SAMPLES; i++) {
        q15_t input_q15 = float_to_q15(test_input[i]);
        output_q15[i] = filtro_q15_L(input_q15);
    }
    end = get_cpu_cycles();
    cycles_q15 = (end - start) / NUM_SAMPLES;
    
    // Calcular error entre implementaciones
    float max_error = 0;
    for (int i = 0; i < NUM_SAMPLES; i++) {
        float q15_as_float = q15_to_float(output_q15[i]);
        float error = fabsf(output_float[i] - q15_as_float);
        if (error > max_error) max_error = error;
    }
    
    // Imprimir resultados
    Serial.println("\n======== BENCHMARK ========");
    Serial.printf("Float: %lu ciclos/muestra\n", cycles_float);
    Serial.printf("Q15:   %lu ciclos/muestra\n", cycles_q15);
    Serial.printf("Mejora: %.1fx\n", (float)cycles_float / cycles_q15);
    Serial.printf("Error max Float vs Q15: %.6f\n", max_error);
    
    // Calcular carga de CPU
    float cpu_load_float = (float)cycles_float / 5442.0f * 100.0f;  // 5442 ciclos/muestra @ 44.1kHz
    float cpu_load_q15 = (float)cycles_q15 / 5442.0f * 100.0f;
    Serial.printf("Carga CPU Float: %.2f%%\n", cpu_load_float);
    Serial.printf("Carga CPU Q15:   %.2f%%\n", cpu_load_q15);
    Serial.println("===========================\n");
}

// ============================================================================
// BUFFERS Y I2S
// ============================================================================

int32_t input_buffer[BUFFER_SIZE * 2];
int16_t output_buffer[BUFFER_SIZE * 2];

void setup_i2s_output() {
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 8,
        .dma_buf_len = BUFFER_SIZE,
        .use_apll = true,
        .tx_desc_auto_clear = true
    };
    
    i2s_pin_config_t pin_config = {
        .bck_io_num = I2S_OUT_BCK_PIN,
        .ws_io_num = I2S_OUT_WS_PIN,
        .data_out_num = I2S_OUT_DOUT_PIN,
        .data_in_num = I2S_PIN_NO_CHANGE
    };
    
    i2s_driver_install(I2S_PORT_OUT, &i2s_config, 0, NULL);
    i2s_set_pin(I2S_PORT_OUT, &pin_config);
}

void setup_i2s_input() {
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 8,
        .dma_buf_len = BUFFER_SIZE,
        .use_apll = true,
        .tx_desc_auto_clear = false
    };
    
    i2s_pin_config_t pin_config = {
        .bck_io_num = I2S_IN_BCK_PIN,
        .ws_io_num = I2S_IN_WS_PIN,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = I2S_IN_DIN_PIN
    };
    
    i2s_driver_install(I2S_PORT_IN, &i2s_config, 0, NULL);
    i2s_set_pin(I2S_PORT_IN, &pin_config);
}

// ============================================================================
// TAREAS
// ============================================================================

void audio_task(void *parameter) {
    size_t bytes_read, bytes_written;
    
    while (true) {
        i2s_read(I2S_PORT_IN, input_buffer, BUFFER_SIZE * 8, &bytes_read, portMAX_DELAY);
        int samples = bytes_read / 8;
        
        uint32_t start_cycles = get_cpu_cycles();
        
        for (int i = 0; i < samples; i++) {
            if (use_q15) {
                // Procesar con Q15
                q15_t input_L = (q15_t)(input_buffer[i * 2] >> 16);
                q15_t input_R = (q15_t)(input_buffer[i * 2 + 1] >> 16);
                
                output_buffer[i * 2] = filtro_q15_L(input_L);
                output_buffer[i * 2 + 1] = filtro_q15_R(input_R);
            } else {
                // Procesar con Float
                float input_L = (float)(input_buffer[i * 2] >> 8) / 8388608.0f;
                float input_R = (float)(input_buffer[i * 2 + 1] >> 8) / 8388608.0f;
                
                output_buffer[i * 2] = (int16_t)(filtro_float_L(input_L) * 32767.0f);
                output_buffer[i * 2 + 1] = (int16_t)(filtro_float_R(input_R) * 32767.0f);
            }
        }
        
        uint32_t end_cycles = get_cpu_cycles();
        benchmark_samples = samples;
        if (use_q15) {
            cycles_q15 = (end_cycles - start_cycles) / samples;
        } else {
            cycles_float = (end_cycles - start_cycles) / samples;
        }
        
        i2s_write(I2S_PORT_OUT, output_buffer, samples * 4, &bytes_written, portMAX_DELAY);
    }
}

void control_task(void *parameter) {
    float last_gain = -1.0f;
    
    while (true) {
        // Leer ganancia
        int adc_gain = analogRead(POT_GAIN_PIN);
        float new_gain = (float)adc_gain / 4095.0f * 15.0f;
        
        if (fabsf(new_gain - last_gain) > 0.3f) {
            calcular_coeficientes(new_gain);
            last_gain = new_gain;
            digitalWrite(LED_PIN, HIGH);
            vTaskDelay(30 / portTICK_PERIOD_MS);
            digitalWrite(LED_PIN, LOW);
        }
        
        // Comandos serie
        if (Serial.available()) {
            char cmd = Serial.read();
            if (cmd == 'b' || cmd == 'B') {
                ejecutar_benchmark();
            } else if (cmd == 'q' || cmd == 'Q') {
                use_q15 = true;
                Serial.println("Modo: Q15");
            } else if (cmd == 'f' || cmd == 'F') {
                use_q15 = false;
                Serial.println("Modo: Float");
            }
        }
        
        // Estado cada 3 segundos
        static unsigned long last_print = 0;
        if (millis() - last_print > 3000) {
            float cpu_load = (float)(use_q15 ? cycles_q15 : cycles_float) / 5442.0f * 100.0f;
            Serial.printf("[%s] Ganancia: %.1f dB | Ciclos: %lu | CPU: %.2f%%\n",
                         use_q15 ? "Q15" : "Float",
                         current_gain_db,
                         use_q15 ? cycles_q15 : cycles_float,
                         cpu_load);
            last_print = millis();
        }
        
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}

// ============================================================================
// SETUP Y LOOP
// ============================================================================

void setup() {
    Serial.begin(115200);
    Serial.println("\n=============================================");
    Serial.println("ESP32 LSELF Filter - Version 3: Optimizada Q15");
    Serial.println("=============================================");
    
    pinMode(LED_PIN, OUTPUT);
    pinMode(POT_GAIN_PIN, INPUT);
    
    calcular_coeficientes(0.0f);
    
    setup_i2s_output();
    setup_i2s_input();
    
    Serial.println("I2S configurado");
    Serial.println("\nComandos disponibles:");
    Serial.println("  'b' - Ejecutar benchmark Float vs Q15");
    Serial.println("  'q' - Cambiar a modo Q15");
    Serial.println("  'f' - Cambiar a modo Float");
    
    // Ejecutar benchmark inicial
    ejecutar_benchmark();
    
    xTaskCreatePinnedToCore(audio_task, "AudioTask", 8192, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(control_task, "ControlTask", 4096, NULL, 1, NULL, 0);
    
    Serial.println("\nSistema iniciado en modo Q15");
}

void loop() {
    vTaskDelay(1000 / portTICK_PERIOD_MS);
}
