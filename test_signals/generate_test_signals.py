#!/usr/bin/env python3
"""
Generador de Señales de Prueba para ESP32 LSELF Filter
======================================================

Este script genera archivos de audio para pruebas del filtro:
- Ruido blanco
- Tonos puros a diferentes frecuencias
- Sweep logarítmico

Los archivos se generan en formato RAW (PCM 16-bit, mono, 44100 Hz)
para facilitar su carga en el ESP32.

Autor: Manuel
Fecha: Diciembre 2024
"""

import numpy as np
import struct
import os

# Configuración
SAMPLE_RATE = 44100
DURATION = 5.0  # segundos
OUTPUT_DIR = "."

def generate_white_noise(duration=DURATION, amplitude=0.5):
    """Genera ruido blanco"""
    num_samples = int(SAMPLE_RATE * duration)
    noise = np.random.uniform(-amplitude, amplitude, num_samples)
    return noise.astype(np.float32)

def generate_tone(frequency, duration=DURATION, amplitude=0.5):
    """Genera un tono puro sinusoidal"""
    t = np.linspace(0, duration, int(SAMPLE_RATE * duration), endpoint=False)
    tone = amplitude * np.sin(2 * np.pi * frequency * t)
    return tone.astype(np.float32)

def generate_sweep(f_start=20, f_end=20000, duration=DURATION, amplitude=0.5):
    """Genera un sweep logarítmico de frecuencias"""
    t = np.linspace(0, duration, int(SAMPLE_RATE * duration), endpoint=False)
    # Sweep logarítmico
    phase = 2 * np.pi * f_start * duration / np.log(f_end/f_start) * \
            (np.power(f_end/f_start, t/duration) - 1)
    sweep = amplitude * np.sin(phase)
    return sweep.astype(np.float32)

def generate_multitone(frequencies, duration=DURATION, amplitude=0.3):
    """Genera múltiples tonos superpuestos"""
    t = np.linspace(0, duration, int(SAMPLE_RATE * duration), endpoint=False)
    signal = np.zeros_like(t)
    for freq in frequencies:
        signal += amplitude / len(frequencies) * np.sin(2 * np.pi * freq * t)
    return signal.astype(np.float32)

def save_raw_16bit(filename, data):
    """Guarda datos como RAW PCM 16-bit"""
    # Normalizar y convertir a 16-bit
    data_normalized = np.clip(data, -1.0, 1.0)
    data_16bit = (data_normalized * 32767).astype(np.int16)
    
    filepath = os.path.join(OUTPUT_DIR, filename)
    with open(filepath, 'wb') as f:
        f.write(data_16bit.tobytes())
    
    print(f"Generado: {filepath} ({len(data_16bit)} muestras, {len(data_16bit)/SAMPLE_RATE:.2f}s)")

def save_wav(filename, data):
    """Guarda datos como archivo WAV"""
    import wave
    
    data_normalized = np.clip(data, -1.0, 1.0)
    data_16bit = (data_normalized * 32767).astype(np.int16)
    
    filepath = os.path.join(OUTPUT_DIR, filename)
    with wave.open(filepath, 'wb') as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(SAMPLE_RATE)
        wav.writeframes(data_16bit.tobytes())
    
    print(f"Generado: {filepath} ({len(data_16bit)} muestras, {len(data_16bit)/SAMPLE_RATE:.2f}s)")

def main():
    print("=" * 60)
    print("Generador de Señales de Prueba - ESP32 LSELF Filter")
    print("=" * 60)
    print(f"Frecuencia de muestreo: {SAMPLE_RATE} Hz")
    print(f"Duración: {DURATION} segundos")
    print()
    
    # 1. Ruido blanco
    print("Generando ruido blanco...")
    noise = generate_white_noise()
    save_raw_16bit("white_noise_44100.raw", noise)
    
    # 2. Tonos puros a frecuencias de prueba
    test_frequencies = [50, 60, 100, 200, 500, 1000, 2000, 5000, 10000]
    print("\nGenerando tonos puros...")
    for freq in test_frequencies:
        tone = generate_tone(freq, duration=2.0)
        save_raw_16bit(f"tone_{freq}Hz.raw", tone)
    
    # 3. Sweep logarítmico
    print("\nGenerando sweep logarítmico (20 Hz - 20 kHz)...")
    sweep = generate_sweep()
    save_raw_16bit("sweep_20_20k.raw", sweep)
    
    # 4. Multitono (frecuencias típicas de ecualizador)
    print("\nGenerando multitono (graves)...")
    bass_freqs = [40, 60, 80, 100, 120]
    bass_multi = generate_multitone(bass_freqs)
    save_raw_16bit("multitone_bass.raw", bass_multi)
    
    # 5. Archivo de prueba combinado
    print("\nGenerando archivo de prueba combinado...")
    combined = np.concatenate([
        generate_tone(50, duration=1.0),    # 1s de 50 Hz
        generate_tone(100, duration=1.0),   # 1s de 100 Hz
        generate_tone(500, duration=1.0),   # 1s de 500 Hz
        generate_tone(1000, duration=1.0),  # 1s de 1 kHz
        generate_sweep(duration=3.0),       # 3s de sweep
        generate_white_noise(duration=2.0)  # 2s de ruido
    ])
    save_raw_16bit("test_combined.raw", combined)
    
    print("\n" + "=" * 60)
    print("Generación completada!")
    print("=" * 60)
    print("\nFormato de archivos RAW:")
    print("  - PCM 16-bit signed")
    print("  - Mono")
    print("  - 44100 Hz")
    print("  - Little-endian")
    print("\nPara cargar en ESP32, use SPIFFS o SD card.")

if __name__ == "__main__":
    main()
