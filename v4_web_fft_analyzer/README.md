# ESP32 LSELF Filter - v4: Web FFT Analyzer

## 📋 Descripción

Esta versión implementa un **analizador de filtros con servidor web embebido** que permite:

1. **Configurar filtros** mediante interfaz web intuitiva
2. **Generar ruido blanco** de prueba internamente
3. **Aplicar diferentes tipos de filtros** en tiempo real
4. **Calcular y visualizar FFT** antes y después del filtrado
5. **Comparar respuestas espectrales** gráficamente

## 🎛️ Tipos de Filtro Soportados

| Filtro | Descripción | Parámetros |
|--------|-------------|------------|
| **Low Shelf (LSELF)** | Ecualizador de graves | Frecuencia, Ganancia |
| **High Shelf** | Ecualizador de agudos | Frecuencia, Ganancia, Q |
| **Peak/Bell** | Paramétrico | Frecuencia, Ganancia, Q |
| **Paso Bajo** | Corta agudos | Frecuencia, Q |
| **Paso Alto** | Corta graves | Frecuencia, Q |

## 🔧 Hardware Necesario

- ESP32 DevKit V1
- (Opcional) DAC PCM5102A para salida de audio

## 🚀 Instalación

```bash
cd v4_web_fft_analyzer

# Compilar y subir
pio run -t upload

# Monitor serie (opcional)
pio device monitor
```

## 📱 Uso

### 1. Conectar al WiFi del ESP32

- **SSID:** `ESP32_FilterAnalyzer`
- **Password:** `filter1234`

### 2. Acceder a la Interfaz Web

Abrir navegador y navegar a: `http://192.168.4.1`

### 3. Configurar el Filtro

1. Seleccionar tipo de filtro
2. Ajustar frecuencia con el slider
3. Ajustar ganancia (si aplica)
4. Ajustar Q (si aplica)
5. Click en "Aplicar Configuración"

### 4. Ejecutar Análisis

1. Click en "🔬 Ejecutar Análisis FFT"
2. Esperar procesamiento (~1 segundo)
3. Visualizar gráficos de respuesta

## 📊 Interfaz Web

La interfaz muestra:

- **Panel de configuración:** Selección de filtro y parámetros
- **Coeficientes:** Valores b0, b1, b2, a1, a2 del biquad
- **Gráfico de Respuesta:** Muestra la respuesta en frecuencia del filtro
- **Gráfico Comparativo:** FFT antes vs después del filtrado

## 🔬 Funcionamiento Interno

### Análisis FFT

1. Se genera un buffer de **ruido blanco** (1024 muestras)
2. Se calcula la **FFT del ruido original**
3. Se aplica el **filtro biquad** al ruido
4. Se calcula la **FFT del ruido filtrado**
5. Se calcula la **diferencia** = respuesta del filtro

### Implementación de Filtros

Todos los filtros se implementan como **biquad de segundo orden**:

```
H(z) = (b0 + b1·z⁻¹ + b2·z⁻²) / (a0 + a1·z⁻¹ + a2·z⁻²)
```

Los coeficientes se calculan según el **Audio EQ Cookbook** de Robert Bristow-Johnson.

## 📐 Especificaciones Técnicas

| Parámetro | Valor |
|-----------|-------|
| Frecuencia de muestreo | 44100 Hz |
| Tamaño FFT | 1024 puntos |
| Resolución de frecuencia | ~43 Hz/bin |
| Rango de frecuencia | 20 Hz - 20 kHz |
| Rango de ganancia | -15 dB a +15 dB |
| Rango de Q | 0.1 a 10 |

## 🔌 API REST

### POST /api/config

Configura el filtro actual.

**Request:**
```json
{
    "type": 1,
    "frequency": 60,
    "gain": 6,
    "q": 0.707
}
```

**Response:**
```json
{
    "success": true,
    "b0": 1.234567,
    "b1": -1.234567,
    "b2": 0.123456,
    "a1": -1.234567,
    "a2": 0.123456
}
```

### GET /api/analyze

Ejecuta análisis FFT y retorna datos.

**Response:**
```json
{
    "success": true,
    "before": [-40.2, -39.8, ...],
    "after": [-35.1, -34.5, ...],
    "response": [5.1, 5.3, ...]
}
```

## 🛠️ Personalización

### Cambiar a Modo Cliente WiFi

Editar en `main.cpp`:

```cpp
#define WIFI_AP_MODE        false
#define WIFI_STA_SSID       "TuRedWiFi"
#define WIFI_STA_PASS       "TuPassword"
```

### Cambiar Tamaño FFT

```cpp
#define FFT_SIZE            2048  // Más resolución, más memoria
```

## 📚 Referencias

- [Audio EQ Cookbook](https://www.w3.org/2011/audio/audio-eq-cookbook.html) - Robert Bristow-Johnson
- [ESP32 Technical Reference](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf)
- [Cooley-Tukey FFT Algorithm](https://en.wikipedia.org/wiki/Cooley%E2%80%93Tukey_FFT_algorithm)
