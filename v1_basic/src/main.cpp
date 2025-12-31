/**
 * ESP32 LSELF Filter - Versión 1: Básica
 * ======================================
 * 
 * Implementación básica del filtro Low Shelf (LSELF) para ESP32
 * con señal de prueba interna (sweep) y control de ganancia por potenciómetro.
 * 
 * Características:
 * - Filtro IIR de primer orden
 * - Frecuencia de corte: 60 Hz
 * - Ganancia ajustable: 0-15 dB
 * - Señal de prueba: sweep 20 Hz - 2 kHz
 * - Salida: DAC I2S PCM5102
 * 
 * Hardware:
 * - ESP32 DevKit V1
 * - DAC PCM5102A (GPIO26=BCK, GPIO25=LCK, GPIO22=DIN)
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
#define I2S_BCK_PIN     26    // Bit Clock
#define I2S_WS_PIN      25    // Word Select (LRCK)
#define I2S_DOUT_PIN    22    // Data Out
#define POT_GAIN_PIN    34    // Potenciómetro de ganancia
#define LED_PIN         2     // LED indicador

// ============================================================================
// CONFIGURACIÓN DE AUDIO
// ============================================================================
#define SAMPLE_RATE     44100
#define BUFFER_SIZE     256
#define I2S_PORT        I2S_NUM_0

// ============================================================================
// CONFIGURACIÓN DEL FILTRO LSELF
// ============================================================================
#define FILTER_FREQ     60.0f   // Frecuencia de corte (Hz)
#define MIN_GAIN_DB     0.0f    // Ganancia mínima (dB)
#define MAX_GAIN_DB     15.0f   // Ganancia máxima (dB)

// ============================================================================
// VARIABLES GLOBALES
// ============================================================================

// Coeficientes del filtro
float b0 = 1.0f, b1 = 0.0f, a1 = 0.0f;

// Estado del filtro (memoria)
float x_prev = 0.0f;  // x(n-1)
float y_prev = 0.0f;  // y(n-1)

// Ganancia actual
float current_gain_db = 0.0f;
float current_gain_linear = 1.0f;

// Generador de señal de prueba
float sweep_phase = 0.0f;
float sweep_freq = 20.0f;
const float SWEEP_MIN_FREQ = 20.0f;
const float SWEEP_MAX_FREQ = 2000.0f;
const float SWEEP_DURATION = 5.0f;  // segundos

// Buffer de audio
int16_t audio_buffer[BUFFER_SIZE * 2];  // Estéreo

// ============================================================================
// FUNCIONES DEL FILTRO
// ============================================================================

/**
 * Calcula los coeficientes del filtro LSELF
 * Basado en la transformada Z bilineal
 * 
 * H(s) = (s + 2πFG) / (s + 2πF)
 * 
 * @param gain_db Ganancia en dB (0-15)
 */
void calcular_coeficientes(float gain_db) {
    // Convertir ganancia de dB a lineal
    float G = powf(10.0f, gain_db / 20.0f);
    
    // Calcular k = Fm / (π·F)
    float k = (float)SAMPLE_RATE / (M_PI * FILTER_FREQ);
    
    // Calcular coeficientes
    // a1 = (1 - G·k) / (1 + G·k)
    // b0 = G·(1 + k) / (1 + G·k)
    // b1 = (1 - k) / (1 + G·k)
    
    float denom = 1.0f + G * k;
    
    a1 = (1.0f - G * k) / denom;
    b0 = G * (1.0f + k) / denom;
    b1 = (1.0f - k) / denom;
    
    current_gain_db = gain_db;
    current_gain_linear = G;
}

/**
 * Aplica el filtro LSELF a una muestra
 * y(n) = y(n-1)·a₁ + x(n)·b₀ + x(n-1)·b₁
 * 
 * @param input Muestra de entrada
 * @return Muestra filtrada
 */
float aplicar_filtro(float input) {
    // Ecuación de diferencias
    float output = y_prev * a1 + input * b0 + x_prev * b1;
    
    // Actualizar memoria
    x_prev = input;
    y_prev = output;
    
    // Soft clipping para evitar saturación
    if (output > 1.0f) output = 1.0f - expf(1.0f - output);
    if (output < -1.0f) output = -1.0f + expf(-1.0f - output);
    
    return output;
}

/**
 * Resetea el estado del filtro
 */
void reset_filtro() {
    x_prev = 0.0f;
    y_prev = 0.0f;
}

// ============================================================================
// GENERADOR DE SEÑAL DE PRUEBA
// ============================================================================

/**
 * Genera una muestra de la señal de sweep logarítmico
 * @return Muestra normalizada [-1, 1]
 */
float generar_sweep() {
    // Incrementar frecuencia logarítmicamente
    static unsigned long sample_count = 0;
    float t = (float)sample_count / SAMPLE_RATE;
    
    // Sweep logarítmico
    float freq = SWEEP_MIN_FREQ * powf(SWEEP_MAX_FREQ / SWEEP_MIN_FREQ, t / SWEEP_DURATION);
    
    // Reset al final del sweep
    if (t >= SWEEP_DURATION) {
        sample_count = 0;
        t = 0;
    }
    
    // Generar sinusoide
    float sample = 0.5f * sinf(2.0f * M_PI * sweep_phase);
    
    // Actualizar fase
    sweep_phase += freq / SAMPLE_RATE;
    if (sweep_phase >= 1.0f) sweep_phase -= 1.0f;
    
    sample_count++;
    
    return sample;
}

/**
 * Genera un tono puro a frecuencia fija
 * @param freq Frecuencia en Hz
 * @return Muestra normalizada [-1, 1]
 */
float generar_tono(float freq) {
    static float phase = 0.0f;
    float sample = 0.5f * sinf(2.0f * M_PI * phase);
    phase += freq / SAMPLE_RATE;
    if (phase >= 1.0f) phase -= 1.0f;
    return sample;
}

// ============================================================================
// CONFIGURACIÓN I2S
// ============================================================================

/**
 * Configura la interfaz I2S para salida de audio
 */
void setup_i2s() {
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 8,
        .dma_buf_len = BUFFER_SIZE,
        .use_apll = false,
        .tx_desc_auto_clear = true
    };
    
    i2s_pin_config_t pin_config = {
        .bck_io_num = I2S_BCK_PIN,
        .ws_io_num = I2S_WS_PIN,
        .data_out_num = I2S_DOUT_PIN,
        .data_in_num = I2S_PIN_NO_CHANGE
    };
    
    i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
    i2s_set_pin(I2S_PORT, &pin_config);
    i2s_zero_dma_buffer(I2S_PORT);
}

// ============================================================================
// CONTROL DE GANANCIA
// ============================================================================

/**
 * Lee el potenciómetro y actualiza la ganancia
 * @return true si la ganancia cambió significativamente
 */
bool actualizar_ganancia() {
    static float last_gain = -1.0f;
    
    // Leer ADC (0-4095)
    int adc_value = analogRead(POT_GAIN_PIN);
    
    // Mapear a 0-15 dB
    float new_gain = (float)adc_value / 4095.0f * MAX_GAIN_DB;
    
    // Aplicar histéresis (evitar cambios pequeños)
    if (fabsf(new_gain - last_gain) > 0.3f) {
        calcular_coeficientes(new_gain);
        last_gain = new_gain;
        return true;
    }
    
    return false;
}

// ============================================================================
// TAREA DE AUDIO (Core 1)
// ============================================================================

void audio_task(void *parameter) {
    size_t bytes_written;
    
    while (true) {
        // Generar y procesar buffer de audio
        for (int i = 0; i < BUFFER_SIZE; i++) {
            // Generar señal de prueba
            float input = generar_sweep();
            
            // Aplicar filtro LSELF
            float output = aplicar_filtro(input);
            
            // Convertir a 16 bits
            int16_t sample_16 = (int16_t)(output * 32767.0f);
            
            // Escribir en ambos canales (mono → estéreo)
            audio_buffer[i * 2] = sample_16;      // Canal izquierdo
            audio_buffer[i * 2 + 1] = sample_16;  // Canal derecho
        }
        
        // Enviar al DAC I2S
        i2s_write(I2S_PORT, audio_buffer, BUFFER_SIZE * 4, &bytes_written, portMAX_DELAY);
    }
}

// ============================================================================
// TAREA DE CONTROL (Core 0)
// ============================================================================

void control_task(void *parameter) {
    while (true) {
        // Actualizar ganancia desde potenciómetro
        if (actualizar_ganancia()) {
            // Parpadear LED al cambiar ganancia
            digitalWrite(LED_PIN, HIGH);
            vTaskDelay(50 / portTICK_PERIOD_MS);
            digitalWrite(LED_PIN, LOW);
        }
        
        // Imprimir estado cada 2 segundos
        static unsigned long last_print = 0;
        if (millis() - last_print > 2000) {
            Serial.printf("Ganancia: %.1f dB (G=%.2f) | Coef: a1=%.4f, b0=%.4f, b1=%.4f\n",
                         current_gain_db, current_gain_linear, a1, b0, b1);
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
    Serial.println("\n========================================");
    Serial.println("ESP32 LSELF Filter - Version 1: Basica");
    Serial.println("========================================");
    
    // Configurar pines
    pinMode(LED_PIN, OUTPUT);
    pinMode(POT_GAIN_PIN, INPUT);
    
    // Inicializar filtro con ganancia 0 dB
    calcular_coeficientes(0.0f);
    
    // Configurar I2S
    setup_i2s();
    
    Serial.println("I2S configurado");
    Serial.printf("Frecuencia muestreo: %d Hz\n", SAMPLE_RATE);
    Serial.printf("Frecuencia corte: %.0f Hz\n", FILTER_FREQ);
    Serial.printf("Rango ganancia: %.0f - %.0f dB\n", MIN_GAIN_DB, MAX_GAIN_DB);
    
    // Crear tarea de audio en Core 1 (alta prioridad)
    xTaskCreatePinnedToCore(
        audio_task,
        "AudioTask",
        4096,
        NULL,
        2,          // Prioridad alta
        NULL,
        1           // Core 1
    );
    
    // Crear tarea de control en Core 0 (baja prioridad)
    xTaskCreatePinnedToCore(
        control_task,
        "ControlTask",
        4096,
        NULL,
        1,          // Prioridad baja
        NULL,
        0           // Core 0
    );
    
    Serial.println("Tareas creadas - Sistema iniciado");
    Serial.println("Ajuste el potenciometro para cambiar la ganancia de graves");
}

void loop() {
    // Las tareas FreeRTOS manejan todo
    vTaskDelay(1000 / portTICK_PERIOD_MS);
}
