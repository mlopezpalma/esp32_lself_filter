# ESP32 LSELF Filter - Ecualizador de Graves Digital

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Platform: ESP32](https://img.shields.io/badge/Platform-ESP32-blue.svg)](https://www.espressif.com/en/products/socs/esp32)

Implementación de un filtro digital Low Shelf (LSELF) para ESP32, diseñado como ecualizador de graves basado en las especificaciones de una mesa analógica de estudio de sonido.

## 📋 Descripción

Este proyecto implementa un filtro IIR de primer orden que permite reforzar frecuencias graves (0-15 dB) con frecuencia de corte de 60 Hz. Incluye múltiples versiones con diferentes funcionalidades y optimizaciones.

### Función de Transferencia

```
H(s) = (s + 2πFG) / (s + 2πF)
```

Donde:
- **F** = 60 Hz (frecuencia de corte)
- **G** = 1.0 a 5.62 (ganancia lineal, equivalente a 0-15 dB)

### Ecuación de Diferencias (IIR)

```
y(n) = y(n-1)·a₁ + x(n)·b₀ + x(n-1)·b₁
```

## 📁 Estructura del Proyecto

```
esp32_lself_filter/
│
├── README.md                    # Este archivo
├── LICENSE                      # Licencia MIT
│
├── v1_basic/                    # Versión básica con señal de prueba
│   ├── src/main.cpp
│   ├── platformio.ini
│   └── README.md
│
├── v2_external_input/           # Versión con entrada de audio I2S
│   ├── src/main.cpp
│   ├── platformio.ini
│   └── README.md
│
├── v3_optimized_q15/            # Versión optimizada con aritmética Q15
│   ├── src/main.cpp
│   ├── platformio.ini
│   └── README.md
│
├── v4_web_fft_analyzer/         # Versión con servidor web y análisis FFT
│   ├── src/main.cpp
│   ├── data/                    # Archivos web (SPIFFS)
│   │   ├── index.html
│   │   ├── style.css
│   │   └── app.js
│   ├── platformio.ini
│   └── README.md
│
├── docs/                        # Documentación técnica
│   └── Informe_Tecnico.pdf
│
└── test_signals/                # Señales de prueba
    ├── white_noise_44100.raw
    └── generate_test_signals.py
```

## 🔧 Versiones Disponibles

| Versión | Descripción | Características |
|---------|-------------|-----------------|
| **v1_basic** | Versión básica | Señal de prueba interna, control por potenciómetro |
| **v2_external_input** | Entrada externa | Audio I2S real (PCM1808/INMP441), procesamiento en tiempo real |
| **v3_optimized_q15** | Optimizada | Aritmética Q15, benchmark de rendimiento, ~98% margen CPU |
| **v4_web_fft_analyzer** | Análisis FFT | Servidor web, configuración de filtros, análisis espectral |

## 🛠️ Hardware Necesario

### Componentes Básicos (8-15€)

| Componente | Modelo | Precio AliExpress |
|------------|--------|-------------------|
| MCU | ESP32 DevKit V1 | 3,50 - 5,00 € |
| DAC I2S | PCM5102A | 2,00 - 4,00 € |
| Potenciómetro | 10kΩ lineal | 0,30 - 0,80 € |
| Cables | Dupont kit | 1,00 - 2,00 € |

### Componentes Adicionales (para v2+)

| Componente | Modelo | Precio AliExpress |
|------------|--------|-------------------|
| ADC I2S (línea) | PCM1808 | 2,50 - 5,00 € |
| ADC I2S (mic) | INMP441 | 2,00 - 3,00 € |

### Conexiones

```
ESP32          DAC PCM5102      ADC PCM1808
─────          ───────────      ───────────
GPIO26    ───► BCK              GPIO27 ◄─── BCK
GPIO25    ───► LCK              GPIO14 ◄─── LCK  
GPIO22    ───► DIN              GPIO35 ◄─── DOUT
3.3V      ───► VCC              3.3V   ───► VCC
GND       ───► GND              GND    ───► GND

GPIO34    ◄─── Potenciómetro (cursor)
```

## 🚀 Instalación

### Requisitos

- [PlatformIO](https://platformio.org/) (recomendado) o Arduino IDE
- ESP32 board support

### Usando PlatformIO

```bash
# Clonar el repositorio
git clone https://github.com/tu-usuario/esp32_lself_filter.git
cd esp32_lself_filter

# Compilar y subir una versión específica
cd v1_basic
pio run -t upload

# Para v4 (con SPIFFS)
cd v4_web_fft_analyzer
pio run -t uploadfs  # Subir archivos web
pio run -t upload    # Subir firmware
```

### Usando Arduino IDE

1. Instalar ESP32 board support
2. Abrir el archivo `.ino` de la versión deseada
3. Seleccionar "ESP32 Dev Module"
4. Compilar y subir

## 📊 Rendimiento

| Métrica | Float | Q15 |
|---------|-------|-----|
| Ciclos/muestra | 80-150 | 20-40 |
| Carga CPU (estéreo) | 3-6% | 0.8-1.5% |
| SNR | ~120 dB | ~90 dB |
| Margen disponible | ~94% | ~98% |

## 📈 Escalabilidad Multibanda

El ESP32 puede manejar múltiples filtros simultáneos:

| Implementación | Máx. Recomendado | Máx. Absoluto |
|----------------|------------------|---------------|
| Float (estéreo) | 10 bandas | 15 bandas |
| Q15 (estéreo) | 31 bandas | 50+ bandas |

## 📖 Documentación

- [Informe Técnico Completo](docs/Informe_Tecnico.pdf)
- [Documento fuente: Ecualizador de graves de la mesa analógica](docs/Filtro_digital_LSELF1.pdf)

## 🔬 Versión 4: Analizador FFT con Servidor Web

La versión 4 incluye un servidor web embebido que permite:

1. **Configurar filtros** mediante interfaz web
2. **Generar ruido blanco** de prueba
3. **Aplicar filtros** en tiempo real
4. **Visualizar FFT** antes y después del filtrado
5. **Comparar respuestas** espectrales

### Acceso al servidor web

1. Conectar a la red WiFi del ESP32 (AP mode) o configurar credenciales
2. Acceder a `http://192.168.4.1` (AP) o la IP asignada
3. Seleccionar tipo de filtro y parámetros
4. Ejecutar análisis y visualizar resultados

## 📄 Licencia

Este proyecto está bajo la Licencia MIT - ver el archivo [LICENSE](LICENSE) para más detalles.

## 🙏 Referencias

1. Documento fuente: "Ecualizador de graves de la mesa analógica del estudio de sonido"
2. ESP32 Technical Reference Manual - Espressif Systems
3. Audio EQ Cookbook - Robert Bristow-Johnson
4. Digital Signal Processing - Proakis & Manolakis

## 👤 Autor

Manuel - Proyecto de procesamiento de audio digital con ESP32

---

⭐ Si este proyecto te ha sido útil, ¡considera darle una estrella!
