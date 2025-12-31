/**
 * ESP32 LSELF Filter - Versión 4: Analizador FFT con Servidor Web
 * ===============================================================
 * 
 * Sistema completo de análisis de filtros digitales con:
 * - Servidor web para configuración de filtros
 * - Generación de ruido blanco de prueba
 * - Múltiples tipos de filtros (LSELF, Peak/Bell Biquad)
 * - Análisis FFT antes y después del filtrado
 * - Visualización de respuesta en frecuencia
 * 
 * Funcionamiento:
 * 1. Conectar al WiFi del ESP32 (AP) o red local
 * 2. Acceder a la interfaz web (http://192.168.4.1)
 * 3. Configurar tipo de filtro y parámetros
 * 4. Ejecutar análisis con ruido blanco
 * 5. Visualizar FFT comparativa
 * 
 * Hardware:
 * - ESP32 DevKit V1
 * - DAC PCM5102A (opcional para escucha)
 * 
 * Autor: Manuel
 * Fecha: Diciembre 2024
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <SPIFFS.h>
#include <ArduinoJson.h>
#include <driver/i2s.h>
#include <math.h>

// ============================================================================
// CONFIGURACIÓN WIFI
// ============================================================================
#define WIFI_AP_MODE        true        // true = Access Point, false = Cliente
#define WIFI_SSID           "ESP32_FilterAnalyzer"
#define WIFI_PASSWORD       "filter1234"
// Para modo cliente, definir credenciales de red:
// #define WIFI_STA_SSID    "TuRedWiFi"
// #define WIFI_STA_PASS    "TuPassword"

// ============================================================================
// CONFIGURACIÓN DE AUDIO
// ============================================================================
#define SAMPLE_RATE         44100
#define FFT_SIZE            1024        // Debe ser potencia de 2
#define BUFFER_SIZE         256

// ============================================================================
// CONFIGURACIÓN I2S (opcional para salida de audio)
// ============================================================================
#define I2S_BCK_PIN         26
#define I2S_WS_PIN          25
#define I2S_DOUT_PIN        22
#define I2S_PORT            I2S_NUM_0

// ============================================================================
// TIPOS DE FILTRO
// ============================================================================
enum FilterType {
    FILTER_NONE = 0,
    FILTER_LSELF,           // Low Shelf (ecualizador de graves)
    FILTER_HSHELF,          // High Shelf (ecualizador de agudos)
    FILTER_PEAK,            // Peak/Bell (paramétrico)
    FILTER_LOWPASS,         // Paso bajo
    FILTER_HIGHPASS         // Paso alto
};

const char* filter_names[] = {
    "Ninguno",
    "Low Shelf (Graves)",
    "High Shelf (Agudos)",
    "Peak/Bell (Parametrico)",
    "Paso Bajo",
    "Paso Alto"
};

// ============================================================================
// ESTRUCTURA DE CONFIGURACIÓN DEL FILTRO
// ============================================================================
struct FilterConfig {
    FilterType type;
    float frequency;        // Frecuencia de corte o central (Hz)
    float gain_db;          // Ganancia (dB) para shelf y peak
    float Q;                // Factor de calidad (para peak, lowpass, highpass)
};

// Configuración actual
FilterConfig currentFilter = {
    .type = FILTER_LSELF,
    .frequency = 60.0f,
    .gain_db = 6.0f,
    .Q = 0.707f
};

// ============================================================================
// COEFICIENTES DEL FILTRO BIQUAD
// ============================================================================
// Todos los filtros se implementan como biquad:
// H(z) = (b0 + b1*z^-1 + b2*z^-2) / (a0 + a1*z^-1 + a2*z^-2)

float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
float a0 = 1.0f, a1 = 0.0f, a2 = 0.0f;

// Estado del filtro
float x1 = 0, x2 = 0;  // x(n-1), x(n-2)
float y1 = 0, y2 = 0;  // y(n-1), y(n-2)

// ============================================================================
// FFT - Implementación simple (Cooley-Tukey Radix-2)
// ============================================================================

float fft_real[FFT_SIZE];
float fft_imag[FFT_SIZE];
float fft_magnitude[FFT_SIZE / 2];

// Tabla de senos precalculada
float sin_table[FFT_SIZE];
float cos_table[FFT_SIZE];

void init_fft_tables() {
    for (int i = 0; i < FFT_SIZE; i++) {
        float angle = -2.0f * M_PI * i / FFT_SIZE;
        sin_table[i] = sinf(angle);
        cos_table[i] = cosf(angle);
    }
}

// Bit-reversal permutation
int bit_reverse(int n, int bits) {
    int result = 0;
    for (int i = 0; i < bits; i++) {
        result = (result << 1) | (n & 1);
        n >>= 1;
    }
    return result;
}

// FFT Cooley-Tukey Radix-2
void compute_fft(float* real, float* imag, int n) {
    int bits = 0;
    int temp = n;
    while (temp > 1) { bits++; temp >>= 1; }
    
    // Bit-reversal reordering
    for (int i = 0; i < n; i++) {
        int j = bit_reverse(i, bits);
        if (j > i) {
            float tr = real[i]; real[i] = real[j]; real[j] = tr;
            float ti = imag[i]; imag[i] = imag[j]; imag[j] = ti;
        }
    }
    
    // FFT
    for (int size = 2; size <= n; size *= 2) {
        int halfsize = size / 2;
        int step = n / size;
        
        for (int i = 0; i < n; i += size) {
            int k = 0;
            for (int j = i; j < i + halfsize; j++) {
                float twr = cos_table[k];
                float twi = sin_table[k];
                k += step;
                
                int jp = j + halfsize;
                float tr = real[jp] * twr - imag[jp] * twi;
                float ti = real[jp] * twi + imag[jp] * twr;
                
                real[jp] = real[j] - tr;
                imag[jp] = imag[j] - ti;
                real[j] += tr;
                imag[j] += ti;
            }
        }
    }
}

// Calcula magnitud en dB
void compute_magnitude_db(float* mag, float* real, float* imag, int n) {
    for (int i = 0; i < n / 2; i++) {
        float power = real[i] * real[i] + imag[i] * imag[i];
        mag[i] = 10.0f * log10f(power + 1e-10f);  // +1e-10 para evitar log(0)
    }
}

// ============================================================================
// GENERADOR DE RUIDO BLANCO
// ============================================================================

// LFSR para generación de ruido pseudo-aleatorio
uint32_t lfsr = 0xACE1u;

float generate_white_noise() {
    // Galois LFSR de 32 bits
    uint32_t bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1;
    lfsr = (lfsr >> 1) | (bit << 31);
    
    // Convertir a float [-1, 1]
    return (float)(lfsr & 0xFFFF) / 32768.0f - 1.0f;
}

// Buffer de ruido blanco
float noise_buffer[FFT_SIZE];
float filtered_buffer[FFT_SIZE];

void generate_noise_buffer() {
    lfsr = 0xACE1u;  // Reset para reproducibilidad
    for (int i = 0; i < FFT_SIZE; i++) {
        noise_buffer[i] = generate_white_noise() * 0.5f;  // Reducir amplitud
    }
}

// ============================================================================
// CÁLCULO DE COEFICIENTES DE FILTRO
// ============================================================================

/**
 * Calcula coeficientes para filtro LSELF (Low Shelf de primer orden adaptado a biquad)
 */
void calc_lself_coeffs(float freq, float gain_db) {
    float G = powf(10.0f, gain_db / 20.0f);
    float k = (float)SAMPLE_RATE / (M_PI * freq);
    float denom = 1.0f + G * k;
    
    // Convertir a forma biquad (segundo orden con a2=b2=0)
    a0 = 1.0f;
    a1 = (1.0f - G * k) / denom;
    a2 = 0.0f;
    b0 = G * (1.0f + k) / denom;
    b1 = (1.0f - k) / denom;
    b2 = 0.0f;
}

/**
 * Calcula coeficientes para filtro Peak/Bell (paramétrico)
 * Basado en Audio EQ Cookbook de Robert Bristow-Johnson
 */
void calc_peak_coeffs(float freq, float gain_db, float Q) {
    float A = powf(10.0f, gain_db / 40.0f);
    float w0 = 2.0f * M_PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * Q);
    
    b0 = 1.0f + alpha * A;
    b1 = -2.0f * cosf(w0);
    b2 = 1.0f - alpha * A;
    a0 = 1.0f + alpha / A;
    a1 = -2.0f * cosf(w0);
    a2 = 1.0f - alpha / A;
    
    // Normalizar
    b0 /= a0; b1 /= a0; b2 /= a0;
    a1 /= a0; a2 /= a0; a0 = 1.0f;
}

/**
 * Calcula coeficientes para filtro Low Shelf de segundo orden
 */
void calc_lowshelf_coeffs(float freq, float gain_db, float Q) {
    float A = powf(10.0f, gain_db / 40.0f);
    float w0 = 2.0f * M_PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * Q);
    float cosw0 = cosf(w0);
    float sqrtA = sqrtf(A);
    
    b0 = A * ((A + 1.0f) - (A - 1.0f) * cosw0 + 2.0f * sqrtA * alpha);
    b1 = 2.0f * A * ((A - 1.0f) - (A + 1.0f) * cosw0);
    b2 = A * ((A + 1.0f) - (A - 1.0f) * cosw0 - 2.0f * sqrtA * alpha);
    a0 = (A + 1.0f) + (A - 1.0f) * cosw0 + 2.0f * sqrtA * alpha;
    a1 = -2.0f * ((A - 1.0f) + (A + 1.0f) * cosw0);
    a2 = (A + 1.0f) + (A - 1.0f) * cosw0 - 2.0f * sqrtA * alpha;
    
    // Normalizar
    b0 /= a0; b1 /= a0; b2 /= a0;
    a1 /= a0; a2 /= a0; a0 = 1.0f;
}

/**
 * Calcula coeficientes para filtro High Shelf de segundo orden
 */
void calc_highshelf_coeffs(float freq, float gain_db, float Q) {
    float A = powf(10.0f, gain_db / 40.0f);
    float w0 = 2.0f * M_PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * Q);
    float cosw0 = cosf(w0);
    float sqrtA = sqrtf(A);
    
    b0 = A * ((A + 1.0f) + (A - 1.0f) * cosw0 + 2.0f * sqrtA * alpha);
    b1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cosw0);
    b2 = A * ((A + 1.0f) + (A - 1.0f) * cosw0 - 2.0f * sqrtA * alpha);
    a0 = (A + 1.0f) - (A - 1.0f) * cosw0 + 2.0f * sqrtA * alpha;
    a1 = 2.0f * ((A - 1.0f) - (A + 1.0f) * cosw0);
    a2 = (A + 1.0f) - (A - 1.0f) * cosw0 - 2.0f * sqrtA * alpha;
    
    // Normalizar
    b0 /= a0; b1 /= a0; b2 /= a0;
    a1 /= a0; a2 /= a0; a0 = 1.0f;
}

/**
 * Calcula coeficientes para filtro paso bajo
 */
void calc_lowpass_coeffs(float freq, float Q) {
    float w0 = 2.0f * M_PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * Q);
    float cosw0 = cosf(w0);
    
    b0 = (1.0f - cosw0) / 2.0f;
    b1 = 1.0f - cosw0;
    b2 = (1.0f - cosw0) / 2.0f;
    a0 = 1.0f + alpha;
    a1 = -2.0f * cosw0;
    a2 = 1.0f - alpha;
    
    // Normalizar
    b0 /= a0; b1 /= a0; b2 /= a0;
    a1 /= a0; a2 /= a0; a0 = 1.0f;
}

/**
 * Calcula coeficientes para filtro paso alto
 */
void calc_highpass_coeffs(float freq, float Q) {
    float w0 = 2.0f * M_PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * Q);
    float cosw0 = cosf(w0);
    
    b0 = (1.0f + cosw0) / 2.0f;
    b1 = -(1.0f + cosw0);
    b2 = (1.0f + cosw0) / 2.0f;
    a0 = 1.0f + alpha;
    a1 = -2.0f * cosw0;
    a2 = 1.0f - alpha;
    
    // Normalizar
    b0 /= a0; b1 /= a0; b2 /= a0;
    a1 /= a0; a2 /= a0; a0 = 1.0f;
}

/**
 * Actualiza coeficientes según configuración actual
 */
void update_filter_coeffs() {
    switch (currentFilter.type) {
        case FILTER_NONE:
            b0 = 1.0f; b1 = 0; b2 = 0;
            a0 = 1.0f; a1 = 0; a2 = 0;
            break;
        case FILTER_LSELF:
            calc_lself_coeffs(currentFilter.frequency, currentFilter.gain_db);
            break;
        case FILTER_HSHELF:
            calc_highshelf_coeffs(currentFilter.frequency, currentFilter.gain_db, currentFilter.Q);
            break;
        case FILTER_PEAK:
            calc_peak_coeffs(currentFilter.frequency, currentFilter.gain_db, currentFilter.Q);
            break;
        case FILTER_LOWPASS:
            calc_lowpass_coeffs(currentFilter.frequency, currentFilter.Q);
            break;
        case FILTER_HIGHPASS:
            calc_highpass_coeffs(currentFilter.frequency, currentFilter.Q);
            break;
    }
    
    // Reset estado
    x1 = x2 = y1 = y2 = 0;
}

// ============================================================================
// APLICAR FILTRO BIQUAD
// ============================================================================

float apply_biquad(float input) {
    float output = b0 * input + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    
    // Actualizar estado
    x2 = x1;
    x1 = input;
    y2 = y1;
    y1 = output;
    
    // Saturación suave
    if (output > 0.99f) output = 0.99f;
    if (output < -0.99f) output = -0.99f;
    
    return output;
}

// ============================================================================
// ANÁLISIS: PROCESAR Y CALCULAR FFT
// ============================================================================

// Buffers para resultados
float fft_before[FFT_SIZE / 2];   // FFT del ruido original
float fft_after[FFT_SIZE / 2];    // FFT después del filtrado
float freq_response[FFT_SIZE / 2]; // Respuesta en frecuencia (diferencia)

void run_analysis() {
    Serial.println("Ejecutando análisis FFT...");
    
    // 1. Generar ruido blanco
    generate_noise_buffer();
    
    // 2. FFT del ruido original
    for (int i = 0; i < FFT_SIZE; i++) {
        fft_real[i] = noise_buffer[i];
        fft_imag[i] = 0;
    }
    compute_fft(fft_real, fft_imag, FFT_SIZE);
    compute_magnitude_db(fft_before, fft_real, fft_imag, FFT_SIZE);
    
    // 3. Aplicar filtro al ruido
    update_filter_coeffs();  // Asegurar coeficientes actualizados
    x1 = x2 = y1 = y2 = 0;   // Reset estado
    
    for (int i = 0; i < FFT_SIZE; i++) {
        filtered_buffer[i] = apply_biquad(noise_buffer[i]);
    }
    
    // 4. FFT del ruido filtrado
    for (int i = 0; i < FFT_SIZE; i++) {
        fft_real[i] = filtered_buffer[i];
        fft_imag[i] = 0;
    }
    compute_fft(fft_real, fft_imag, FFT_SIZE);
    compute_magnitude_db(fft_after, fft_real, fft_imag, FFT_SIZE);
    
    // 5. Calcular respuesta en frecuencia (diferencia)
    for (int i = 0; i < FFT_SIZE / 2; i++) {
        freq_response[i] = fft_after[i] - fft_before[i];
    }
    
    Serial.println("Análisis completado");
}

// ============================================================================
// SERVIDOR WEB
// ============================================================================

WebServer server(80);

// Página HTML principal (embebida para no depender de SPIFFS)
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>ESP32 Filter Analyzer</title>
    <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
    <style>
        * { box-sizing: border-box; margin: 0; padding: 0; }
        body { font-family: 'Segoe UI', Arial, sans-serif; background: #1a1a2e; color: #eee; padding: 20px; }
        .container { max-width: 1200px; margin: 0 auto; }
        h1 { text-align: center; color: #00d4ff; margin-bottom: 20px; }
        .card { background: #16213e; border-radius: 10px; padding: 20px; margin-bottom: 20px; }
        .card h2 { color: #00d4ff; margin-bottom: 15px; font-size: 1.2em; }
        .form-group { margin-bottom: 15px; }
        label { display: block; margin-bottom: 5px; color: #aaa; }
        select, input { width: 100%; padding: 10px; border: 1px solid #0f3460; border-radius: 5px; 
                       background: #0f3460; color: #fff; font-size: 16px; }
        select:focus, input:focus { outline: none; border-color: #00d4ff; }
        .slider-container { display: flex; align-items: center; gap: 10px; }
        .slider-container input[type="range"] { flex: 1; }
        .slider-value { min-width: 60px; text-align: right; color: #00d4ff; font-weight: bold; }
        button { background: #00d4ff; color: #1a1a2e; border: none; padding: 12px 24px; 
                border-radius: 5px; cursor: pointer; font-size: 16px; font-weight: bold; 
                transition: background 0.3s; }
        button:hover { background: #00a8cc; }
        button:disabled { background: #555; cursor: not-allowed; }
        .btn-analyze { width: 100%; margin-top: 10px; background: #e94560; }
        .btn-analyze:hover { background: #c73e54; }
        .chart-container { height: 300px; position: relative; }
        .status { padding: 10px; border-radius: 5px; margin-top: 10px; text-align: center; }
        .status.success { background: #1e5631; }
        .status.info { background: #0f3460; }
        .status.error { background: #5c1a1a; }
        .coeffs { font-family: monospace; background: #0f3460; padding: 10px; border-radius: 5px; 
                 font-size: 12px; overflow-x: auto; }
        .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 20px; }
        @media (max-width: 768px) { .grid { grid-template-columns: 1fr; } }
    </style>
</head>
<body>
    <div class="container">
        <h1>🎛️ ESP32 Filter Analyzer</h1>
        
        <div class="grid">
            <div class="card">
                <h2>⚙️ Configuración del Filtro</h2>
                <div class="form-group">
                    <label>Tipo de Filtro</label>
                    <select id="filterType" onchange="updateUI()">
                        <option value="0">Ninguno (Bypass)</option>
                        <option value="1" selected>Low Shelf (Graves)</option>
                        <option value="2">High Shelf (Agudos)</option>
                        <option value="3">Peak/Bell (Paramétrico)</option>
                        <option value="4">Paso Bajo</option>
                        <option value="5">Paso Alto</option>
                    </select>
                </div>
                
                <div class="form-group">
                    <label>Frecuencia (Hz)</label>
                    <div class="slider-container">
                        <input type="range" id="frequency" min="20" max="20000" value="60" 
                               oninput="updateSliderValue('frequency', 'freqValue', ' Hz')">
                        <span class="slider-value" id="freqValue">60 Hz</span>
                    </div>
                </div>
                
                <div class="form-group" id="gainGroup">
                    <label>Ganancia (dB)</label>
                    <div class="slider-container">
                        <input type="range" id="gain" min="-15" max="15" value="6" step="0.5"
                               oninput="updateSliderValue('gain', 'gainValue', ' dB')">
                        <span class="slider-value" id="gainValue">6 dB</span>
                    </div>
                </div>
                
                <div class="form-group" id="qGroup">
                    <label>Q (Factor de Calidad)</label>
                    <div class="slider-container">
                        <input type="range" id="qfactor" min="0.1" max="10" value="0.707" step="0.1"
                               oninput="updateSliderValue('qfactor', 'qValue', '')">
                        <span class="slider-value" id="qValue">0.707</span>
                    </div>
                </div>
                
                <button onclick="applyFilter()">Aplicar Configuración</button>
                <button class="btn-analyze" onclick="runAnalysis()">🔬 Ejecutar Análisis FFT</button>
                
                <div id="status" class="status info">Listo para analizar</div>
            </div>
            
            <div class="card">
                <h2>📊 Coeficientes del Filtro</h2>
                <div class="coeffs" id="coefficients">
                    Aplique configuración para ver coeficientes
                </div>
                
                <h2 style="margin-top: 20px;">📈 Información</h2>
                <div id="info" style="color: #aaa; font-size: 14px;">
                    <p>• Frecuencia de muestreo: 44100 Hz</p>
                    <p>• Tamaño FFT: 1024 puntos</p>
                    <p>• Resolución: ~43 Hz/bin</p>
                </div>
            </div>
        </div>
        
        <div class="card">
            <h2>📉 Respuesta en Frecuencia (FFT)</h2>
            <div class="chart-container">
                <canvas id="fftChart"></canvas>
            </div>
        </div>
        
        <div class="card">
            <h2>🎯 Comparación: Antes vs Después</h2>
            <div class="chart-container">
                <canvas id="compareChart"></canvas>
            </div>
        </div>
    </div>

    <script>
        // Configuración de gráficos
        let fftChart, compareChart;
        
        function initCharts() {
            const ctx1 = document.getElementById('fftChart').getContext('2d');
            fftChart = new Chart(ctx1, {
                type: 'line',
                data: {
                    labels: [],
                    datasets: [{
                        label: 'Respuesta del Filtro (dB)',
                        data: [],
                        borderColor: '#00d4ff',
                        backgroundColor: 'rgba(0, 212, 255, 0.1)',
                        fill: true,
                        tension: 0.4,
                        pointRadius: 0
                    }]
                },
                options: {
                    responsive: true,
                    maintainAspectRatio: false,
                    scales: {
                        x: { 
                            type: 'logarithmic',
                            title: { display: true, text: 'Frecuencia (Hz)', color: '#aaa' },
                            grid: { color: '#333' },
                            ticks: { color: '#aaa' }
                        },
                        y: { 
                            title: { display: true, text: 'Ganancia (dB)', color: '#aaa' },
                            grid: { color: '#333' },
                            ticks: { color: '#aaa' },
                            min: -20,
                            max: 20
                        }
                    },
                    plugins: { legend: { labels: { color: '#aaa' } } }
                }
            });
            
            const ctx2 = document.getElementById('compareChart').getContext('2d');
            compareChart = new Chart(ctx2, {
                type: 'line',
                data: {
                    labels: [],
                    datasets: [
                        {
                            label: 'Antes (Ruido Blanco)',
                            data: [],
                            borderColor: '#888',
                            backgroundColor: 'transparent',
                            tension: 0.4,
                            pointRadius: 0
                        },
                        {
                            label: 'Después (Filtrado)',
                            data: [],
                            borderColor: '#e94560',
                            backgroundColor: 'rgba(233, 69, 96, 0.1)',
                            fill: true,
                            tension: 0.4,
                            pointRadius: 0
                        }
                    ]
                },
                options: {
                    responsive: true,
                    maintainAspectRatio: false,
                    scales: {
                        x: { 
                            type: 'logarithmic',
                            title: { display: true, text: 'Frecuencia (Hz)', color: '#aaa' },
                            grid: { color: '#333' },
                            ticks: { color: '#aaa' }
                        },
                        y: { 
                            title: { display: true, text: 'Magnitud (dB)', color: '#aaa' },
                            grid: { color: '#333' },
                            ticks: { color: '#aaa' }
                        }
                    },
                    plugins: { legend: { labels: { color: '#aaa' } } }
                }
            });
        }
        
        function updateSliderValue(sliderId, valueId, suffix) {
            const slider = document.getElementById(sliderId);
            const display = document.getElementById(valueId);
            display.textContent = slider.value + suffix;
        }
        
        function updateUI() {
            const type = parseInt(document.getElementById('filterType').value);
            const gainGroup = document.getElementById('gainGroup');
            const qGroup = document.getElementById('qGroup');
            
            // Mostrar/ocultar controles según tipo de filtro
            if (type === 0) {
                gainGroup.style.display = 'none';
                qGroup.style.display = 'none';
            } else if (type === 1) {
                // LSELF: solo ganancia
                gainGroup.style.display = 'block';
                qGroup.style.display = 'none';
            } else if (type === 4 || type === 5) {
                // Lowpass/Highpass: solo Q
                gainGroup.style.display = 'none';
                qGroup.style.display = 'block';
            } else {
                // Shelf y Peak: ganancia y Q
                gainGroup.style.display = 'block';
                qGroup.style.display = 'block';
            }
        }
        
        async function applyFilter() {
            const config = {
                type: parseInt(document.getElementById('filterType').value),
                frequency: parseFloat(document.getElementById('frequency').value),
                gain: parseFloat(document.getElementById('gain').value),
                q: parseFloat(document.getElementById('qfactor').value)
            };
            
            try {
                const response = await fetch('/api/config', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(config)
                });
                
                const result = await response.json();
                
                if (result.success) {
                    document.getElementById('status').className = 'status success';
                    document.getElementById('status').textContent = 'Configuración aplicada';
                    document.getElementById('coefficients').innerHTML = 
                        `b0 = ${result.b0.toFixed(6)}<br>` +
                        `b1 = ${result.b1.toFixed(6)}<br>` +
                        `b2 = ${result.b2.toFixed(6)}<br>` +
                        `a1 = ${result.a1.toFixed(6)}<br>` +
                        `a2 = ${result.a2.toFixed(6)}`;
                }
            } catch (error) {
                document.getElementById('status').className = 'status error';
                document.getElementById('status').textContent = 'Error: ' + error.message;
            }
        }
        
        async function runAnalysis() {
            document.getElementById('status').className = 'status info';
            document.getElementById('status').textContent = 'Ejecutando análisis...';
            
            try {
                // Primero aplicar configuración
                await applyFilter();
                
                // Luego ejecutar análisis
                const response = await fetch('/api/analyze');
                const data = await response.json();
                
                if (data.success) {
                    // Generar etiquetas de frecuencia
                    const freqLabels = [];
                    const binWidth = 44100 / 1024;
                    for (let i = 1; i < data.response.length; i++) {
                        freqLabels.push(Math.round(i * binWidth));
                    }
                    
                    // Actualizar gráfico de respuesta
                    fftChart.data.labels = freqLabels;
                    fftChart.data.datasets[0].data = data.response.slice(1);
                    fftChart.update();
                    
                    // Actualizar gráfico comparativo
                    compareChart.data.labels = freqLabels;
                    compareChart.data.datasets[0].data = data.before.slice(1);
                    compareChart.data.datasets[1].data = data.after.slice(1);
                    compareChart.update();
                    
                    document.getElementById('status').className = 'status success';
                    document.getElementById('status').textContent = 'Análisis completado';
                }
            } catch (error) {
                document.getElementById('status').className = 'status error';
                document.getElementById('status').textContent = 'Error: ' + error.message;
            }
        }
        
        // Inicializar
        window.onload = function() {
            initCharts();
            updateUI();
        };
    </script>
</body>
</html>
)rawliteral";

// Handlers del servidor web
void handleRoot() {
    server.send(200, "text/html", index_html);
}

void handleConfig() {
    if (server.method() == HTTP_POST) {
        String body = server.arg("plain");
        StaticJsonDocument<256> doc;
        deserializeJson(doc, body);
        
        currentFilter.type = (FilterType)doc["type"].as<int>();
        currentFilter.frequency = doc["frequency"].as<float>();
        currentFilter.gain_db = doc["gain"].as<float>();
        currentFilter.Q = doc["q"].as<float>();
        
        update_filter_coeffs();
        
        // Responder con coeficientes
        StaticJsonDocument<256> response;
        response["success"] = true;
        response["b0"] = b0;
        response["b1"] = b1;
        response["b2"] = b2;
        response["a1"] = a1;
        response["a2"] = a2;
        
        String jsonStr;
        serializeJson(response, jsonStr);
        server.send(200, "application/json", jsonStr);
        
        Serial.printf("Filtro configurado: tipo=%d, freq=%.1f, gain=%.1f, Q=%.2f\n",
                     currentFilter.type, currentFilter.frequency, 
                     currentFilter.gain_db, currentFilter.Q);
    }
}

void handleAnalyze() {
    run_analysis();
    
    // Crear respuesta JSON con datos FFT
    // Usamos un tamaño más pequeño para la respuesta (cada 4 bins)
    const int step = 4;
    const int numPoints = (FFT_SIZE / 2) / step;
    
    DynamicJsonDocument doc(16384);
    doc["success"] = true;
    
    JsonArray beforeArr = doc.createNestedArray("before");
    JsonArray afterArr = doc.createNestedArray("after");
    JsonArray responseArr = doc.createNestedArray("response");
    
    for (int i = 0; i < FFT_SIZE / 2; i += step) {
        // Promediar step bins para suavizar
        float avgBefore = 0, avgAfter = 0, avgResp = 0;
        for (int j = 0; j < step && (i + j) < FFT_SIZE / 2; j++) {
            avgBefore += fft_before[i + j];
            avgAfter += fft_after[i + j];
            avgResp += freq_response[i + j];
        }
        beforeArr.add(avgBefore / step);
        afterArr.add(avgAfter / step);
        responseArr.add(avgResp / step);
    }
    
    String jsonStr;
    serializeJson(doc, jsonStr);
    server.send(200, "application/json", jsonStr);
}

void handleNotFound() {
    server.send(404, "text/plain", "Not Found");
}

// ============================================================================
// SETUP WIFI
// ============================================================================

void setup_wifi() {
    if (WIFI_AP_MODE) {
        // Modo Access Point
        WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
        Serial.println("WiFi AP iniciado");
        Serial.print("SSID: "); Serial.println(WIFI_SSID);
        Serial.print("IP: "); Serial.println(WiFi.softAPIP());
    } else {
        // Modo Cliente (conectar a red existente)
        // WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);
        // Serial.print("Conectando a WiFi");
        // while (WiFi.status() != WL_CONNECTED) {
        //     delay(500);
        //     Serial.print(".");
        // }
        // Serial.println("\nConectado!");
        // Serial.print("IP: "); Serial.println(WiFi.localIP());
    }
}

void setup_webserver() {
    server.on("/", handleRoot);
    server.on("/api/config", handleConfig);
    server.on("/api/analyze", handleAnalyze);
    server.onNotFound(handleNotFound);
    server.begin();
    Serial.println("Servidor web iniciado");
}

// ============================================================================
// SETUP Y LOOP
// ============================================================================

void setup() {
    Serial.begin(115200);
    Serial.println("\n================================================");
    Serial.println("ESP32 LSELF Filter - Version 4: Web FFT Analyzer");
    Serial.println("================================================");
    
    // Inicializar tablas FFT
    init_fft_tables();
    Serial.println("Tablas FFT inicializadas");
    
    // Inicializar filtro
    update_filter_coeffs();
    Serial.println("Filtro inicializado");
    
    // Configurar WiFi y servidor web
    setup_wifi();
    setup_webserver();
    
    Serial.println("\n=== INSTRUCCIONES ===");
    Serial.println("1. Conecte a la red WiFi: " WIFI_SSID);
    Serial.println("2. Password: " WIFI_PASSWORD);
    Serial.println("3. Abra navegador: http://192.168.4.1");
    Serial.println("4. Configure filtro y ejecute análisis FFT");
    Serial.println("=====================\n");
}

void loop() {
    server.handleClient();
    delay(1);
}
