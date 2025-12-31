/**
 * ESP32 LSELF Filter - Versión 2: Entrada Externa
 * ================================================
 * 
 * Implementación del filtro LSELF con entrada de audio I2S externa
 * para procesamiento de audio en tiempo real.
 * 
 * Características:
 * - Entrada de audio I2S (PCM1808 o INMP441)
 * - Salida de audio I2S (PCM5102)
 * - Procesamiento en tiempo real
 * - Control de ganancia por potenciómetro
 * - Latencia mínima (~6ms con buffer 256)
 * 
 * Hardware:
 * - ESP32 DevKit V1
 * - ADC PCM1808 o INMP441 (GPIO27=BCK, GPIO14=LCK, GPIO35=DOUT)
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
// CONFIGURACIÓN DE PINES - SALIDA (DAC)
// ============================================================================
#define I2S_OUT_BCK_PIN     26
#define I2S_OUT_WS_PIN      25
#define I2S_OUT_DOUT_PIN    22

// ============================================================================
// CONFIGURACIÓN DE PINES - ENTRADA (ADC)
// ============================================================================
#define I2S_IN_BCK_PIN      27
#define I2S_IN_WS_PIN       14
#define I2S_IN_DIN_PIN      35

// ============================================================================
// CONFIGURACIÓN DE PINES - CONTROL
// ============================================================================
#define POT_GAIN_PIN        34
#define POT_FREQ_PIN        32    // Opcional: control de frecuencia
#define LED_PIN             2

// ============================================================================
// CONFIGURACIÓN DE AUDIO
// ============================================================================
#define SAMPLE_RATE         44100
#define BUFFER_SIZE         256
#define I2S_PORT_OUT        I2S_NUM_0
#define I2S_PORT_IN         I2S_NUM_1

// ============================================================================
// CONFIGURACIÓN DEL FILTRO LSELF
// ============================================================================
#define DEFAULT_FILTER_FREQ 60.0f
#define MIN_GAIN_DB         0.0f
#define MAX_GAIN_DB         15.0f

// ============================================================================
// VARIABLES GLOBALES
// ============================================================================

// Coeficientes del filtro
volatile float b0 = 1.0f, b1 = 0.0f, a1 = 0.0f;

// Estado del filtro para cada canal
float x_prev_L = 0.0f, y_prev_L = 0.0f;  // Canal izquierdo
float x_prev_R = 0.0f, y_prev_R = 0.0f;  // Canal derecho

// Parámetros actuales
volatile float current_gain_db = 0.0f;
volatile float current_freq = DEFAULT_FILTER_FREQ;

// Buffers de audio
int32_t input_buffer[BUFFER_SIZE * 2];   // Entrada I2S (32 bits)
int16_t output_buffer[BUFFER_SIZE * 2];  // Salida I2S (16 bits)

// Estadísticas
volatile uint32_t samples_processed = 0;
volatile float peak_level = 0.0f;

// ============================================================================
// FUNCIONES DEL FILTRO
// ============================================================================

/**
 * Calcula los coeficientes del filtro LSELF
 * @param gain_db Ganancia en dB (0-15)
 * @param freq Frecuencia de corte en Hz
 */
void calcular_coeficientes(float gain_db, float freq) {
    float G = powf(10.0f, gain_db / 20.0f);
    float k = (float)SAMPLE_RATE / (M_PI * freq);
    float denom = 1.0f + G * k;
    
    // Actualizar coeficientes de forma atómica
    portDISABLE_INTERRUPTS();
    a1 = (1.0f - G * k) / denom;
    b0 = G * (1.0f + k) / denom;
    b1 = (1.0f - k) / denom;
    current_gain_db = gain_db;
    current_freq = freq;
    portENABLE_INTERRUPTS();
}

/**
 * Aplica el filtro al canal izquierdo
 */
inline float aplicar_filtro_L(float input) {
    float output = y_prev_L * a1 + input * b0 + x_prev_L * b1;
    x_prev_L = input;
    y_prev_L = output;
    
    // Soft clipping
    if (output > 0.99f) output = 0.99f - 0.01f * expf(99.0f * (0.99f - output));
    if (output < -0.99f) output = -0.99f + 0.01f * expf(99.0f * (-0.99f - output));
    
    return output;
}

/**
 * Aplica el filtro al canal derecho
 */
inline float aplicar_filtro_R(float input) {
    float output = y_prev_R * a1 + input * b0 + x_prev_R * b1;
    x_prev_R = input;
    y_prev_R = output;
    
    // Soft clipping
    if (output > 0.99f) output = 0.99f - 0.01f * expf(99.0f * (0.99f - output));
    if (output < -0.99f) output = -0.99f + 0.01f * expf(99.0f * (-0.99f - output));
    
    return output;
}

/**
 * Resetea el estado de los filtros
 */
void reset_filtros() {
    x_prev_L = y_prev_L = 0.0f;
    x_prev_R = y_prev_R = 0.0f;
}

// ============================================================================
// CONFIGURACIÓN I2S
// ============================================================================

/**
 * Configura I2S para salida (DAC)
 */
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
        .use_apll = true,  // Usar APLL para mejor sincronización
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
    i2s_zero_dma_buffer(I2S_PORT_OUT);
}

/**
 * Configura I2S para entrada (ADC)
 */
void setup_i2s_input() {
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,  // PCM1808 envía 24 bits en formato 32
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
// TAREA DE AUDIO (Core 1)
// ============================================================================

void audio_task(void *parameter) {
    size_t bytes_read, bytes_written;
    
    while (true) {
        // Leer audio de entrada
        i2s_read(I2S_PORT_IN, input_buffer, BUFFER_SIZE * 8, &bytes_read, portMAX_DELAY);
        
        int samples = bytes_read / 8;  // 4 bytes por canal, 2 canales
        float local_peak = 0.0f;
        
        // Procesar cada muestra
        for (int i = 0; i < samples; i++) {
            // Convertir de 32 bits a float normalizado
            // PCM1808 envía datos de 24 bits alineados a la izquierda en 32 bits
            float input_L = (float)(input_buffer[i * 2] >> 8) / 8388608.0f;
            float input_R = (float)(input_buffer[i * 2 + 1] >> 8) / 8388608.0f;
            
            // Aplicar filtro LSELF
            float output_L = aplicar_filtro_L(input_L);
            float output_R = aplicar_filtro_R(input_R);
            
            // Medir nivel pico
            float level = fmaxf(fabsf(output_L), fabsf(output_R));
            if (level > local_peak) local_peak = level;
            
            // Convertir a 16 bits
            output_buffer[i * 2] = (int16_t)(output_L * 32767.0f);
            output_buffer[i * 2 + 1] = (int16_t)(output_R * 32767.0f);
        }
        
        // Actualizar estadísticas
        samples_processed += samples;
        peak_level = local_peak;
        
        // Escribir audio de salida
        i2s_write(I2S_PORT_OUT, output_buffer, samples * 4, &bytes_written, portMAX_DELAY);
    }
}

// ============================================================================
// TAREA DE CONTROL (Core 0)
// ============================================================================

void control_task(void *parameter) {
    float last_gain = -1.0f;
    
    while (true) {
        // Leer potenciómetro de ganancia
        int adc_gain = analogRead(POT_GAIN_PIN);
        float new_gain = (float)adc_gain / 4095.0f * MAX_GAIN_DB;
        
        // Actualizar si cambió significativamente
        if (fabsf(new_gain - last_gain) > 0.3f) {
            calcular_coeficientes(new_gain, current_freq);
            last_gain = new_gain;
            
            // Indicar cambio con LED
            digitalWrite(LED_PIN, HIGH);
            vTaskDelay(30 / portTICK_PERIOD_MS);
            digitalWrite(LED_PIN, LOW);
        }
        
        // Imprimir estado cada 2 segundos
        static unsigned long last_print = 0;
        if (millis() - last_print > 2000) {
            Serial.printf("Ganancia: %.1f dB | Freq: %.0f Hz | Nivel pico: %.2f | Muestras: %lu\n",
                         current_gain_db, current_freq, peak_level, samples_processed);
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
    Serial.println("\n==============================================");
    Serial.println("ESP32 LSELF Filter - Version 2: Entrada Externa");
    Serial.println("==============================================");
    
    // Configurar pines
    pinMode(LED_PIN, OUTPUT);
    pinMode(POT_GAIN_PIN, INPUT);
    
    // Inicializar filtro
    calcular_coeficientes(0.0f, DEFAULT_FILTER_FREQ);
    
    // Configurar I2S
    setup_i2s_output();
    setup_i2s_input();
    
    Serial.println("I2S configurado (entrada + salida)");
    Serial.printf("Frecuencia muestreo: %d Hz\n", SAMPLE_RATE);
    Serial.printf("Buffer: %d muestras (latencia ~%.1f ms)\n", 
                  BUFFER_SIZE, (float)BUFFER_SIZE / SAMPLE_RATE * 1000.0f);
    
    // Crear tarea de audio en Core 1
    xTaskCreatePinnedToCore(audio_task, "AudioTask", 8192, NULL, 2, NULL, 1);
    
    // Crear tarea de control en Core 0
    xTaskCreatePinnedToCore(control_task, "ControlTask", 4096, NULL, 1, NULL, 0);
    
    Serial.println("Sistema iniciado - Conecte audio a la entrada I2S");
}

void loop() {
    vTaskDelay(1000 / portTICK_PERIOD_MS);
}
