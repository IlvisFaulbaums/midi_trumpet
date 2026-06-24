/*
  Raspberry Pi Pico + KY-037/KY-038/LM393 microphone module
  Casio Casiotone CT-S300 mono FFT note/frequency detector

  Arduino IDE:
    - Board: Raspberry Pi Pico / RP2040
    - Serial Monitor: 115200 baud

  Test setup:
    - Play ONE key at a time on the CT-S300.
    - Turn accompaniment/chords off.
    - For easiest testing use a simple tone: organ, flute, sine-like pad, etc.
    - Put the microphone near the speaker and use medium/high keyboard volume.

  Wiring:
    - Sensor AO  -> Pico GP26 / ADC0
    - Sensor GND -> Pico GND
    - Sensor VCC -> Pico 3V3

  Important:
    - Pico ADC is not 5 V tolerant. Do not power the module from 5 V if AO
      goes to Pico ADC.
    - Use AO analog output. DO/LM393 digital output is not suitable for FFT.
*/

#include <Arduino.h>
#include <math.h>

const int MIC_PIN = 26;  // GP26 = ADC0

// 1024 samples at 8 kHz gives 7.8125 Hz bins and about 128 ms latency.
// That is a good compromise for CT-S300 mono note tests.
const uint16_t SAMPLE_RATE = 8000;
const uint16_t FFT_SIZE = 1024;  // must be power of two
const uint16_t PRINT_PERIOD_MS = 60;

// CT-S300 has a 61-key range around C2..C7. Keep a little margin.
const float MIN_NOTE_FREQ = 60.0f;
const float MAX_NOTE_FREQ = 2200.0f;

// Gate output only when the signal is clearly above room noise.
// Value is ADC-count RMS after removing DC offset.
const float MIN_RMS_GATE = 22.0f;
const float NOISE_GATE_MULTIPLIER = 3.0f;

// FFT quality thresholds. Increase these if silence/noise still prints notes.
const float SCORE_TO_NOISE_MIN = 6.0f;
const float PEAK_TO_NOISE_MIN = 5.0f;
const float NON_HARMONIC_RATIO_MAX = 0.58f;

const uint8_t HARMONIC_COUNT = 4;
const float HARMONIC_WEIGHTS[HARMONIC_COUNT] = {1.0f, 0.62f, 0.38f, 0.24f};
const float PI_F = 3.14159265358979323846f;

float windowTable[FFT_SIZE];
float realPart[FFT_SIZE];
float imagPart[FFT_SIZE];
float magnitude[FFT_SIZE / 2];

float noiseRms = MIN_RMS_GATE / NOISE_GATE_MULTIPLIER;
float smoothedFreq = 0.0f;
bool haveSmoothedFreq = false;
uint32_t lastPrintMs = 0;

struct MonoFftResult {
  bool valid;
  float freq;
  float scoreToNoise;
  float peakToNoise;
  float nonHarmonicRatio;
};

void buildWindowTable() {
  for (uint16_t i = 0; i < FFT_SIZE; i++) {
    // Hamming window: stable spectrum for note detection.
    windowTable[i] = 0.54f - 0.46f * cosf((2.0f * PI_F * i) / (FFT_SIZE - 1));
  }
}

float currentRmsGate() {
  float adaptiveGate = noiseRms * NOISE_GATE_MULTIPLIER;
  return adaptiveGate > MIN_RMS_GATE ? adaptiveGate : MIN_RMS_GATE;
}

float captureAudioFrame() {
  const uint32_t periodUs = 1000000UL / SAMPLE_RATE;
  uint32_t nextSampleAt = micros();
  uint16_t rawSamples[FFT_SIZE];
  uint32_t sum = 0;

  for (uint16_t i = 0; i < FFT_SIZE; i++) {
    while ((int32_t)(micros() - nextSampleAt) < 0) {
      // Wait for the next exact sampling slot.
    }

    uint16_t raw = analogRead(MIC_PIN);
    rawSamples[i] = raw;
    sum += raw;
    nextSampleAt += periodUs;
  }

  float avg = (float)sum / FFT_SIZE;
  float sumSquares = 0.0f;

  for (uint16_t i = 0; i < FFT_SIZE; i++) {
    float centered = (float)rawSamples[i] - avg;
    sumSquares += centered * centered;

    realPart[i] = centered * windowTable[i];
    imagPart[i] = 0.0f;
  }

  return sqrtf(sumSquares / FFT_SIZE);
}

void updateNoiseFloor(float rms) {
  // Learn the room/sensor noise only from quiet frames.
  noiseRms = (noiseRms * 0.98f) + (rms * 0.02f);
}

void calibrateNoiseFloor() {
  Serial.println("Calibrating silence... keep the keyboard quiet for about 1 s.");

  float total = 0.0f;
  const uint8_t frames = 8;

  for (uint8_t i = 0; i < frames; i++) {
    total += captureAudioFrame();
    delay(10);
  }

  noiseRms = total / frames;
  if (noiseRms < 1.0f) {
    noiseRms = 1.0f;
  }

  Serial.print("Noise RMS: ");
  Serial.print(noiseRms, 1);
  Serial.print("  Note gate RMS: ");
  Serial.println(currentRmsGate(), 1);
}

void computeFft(float* real, float* imag, uint16_t n) {
  uint16_t j = 0;

  for (uint16_t i = 1; i < n; i++) {
    uint16_t bit = n >> 1;
    while (j & bit) {
      j ^= bit;
      bit >>= 1;
    }
    j ^= bit;

    if (i < j) {
      float tmp = real[i];
      real[i] = real[j];
      real[j] = tmp;

      tmp = imag[i];
      imag[i] = imag[j];
      imag[j] = tmp;
    }
  }

  for (uint16_t len = 2; len <= n; len <<= 1) {
    float angle = -2.0f * PI_F / len;
    float wLenReal = cosf(angle);
    float wLenImag = sinf(angle);

    for (uint16_t i = 0; i < n; i += len) {
      float wReal = 1.0f;
      float wImag = 0.0f;

      for (uint16_t k = 0; k < len / 2; k++) {
        uint16_t even = i + k;
        uint16_t odd = even + (len / 2);

        float oddReal = real[odd] * wReal - imag[odd] * wImag;
        float oddImag = real[odd] * wImag + imag[odd] * wReal;

        real[odd] = real[even] - oddReal;
        imag[odd] = imag[even] - oddImag;
        real[even] += oddReal;
        imag[even] += oddImag;

        float nextWReal = wReal * wLenReal - wImag * wLenImag;
        wImag = wReal * wLenImag + wImag * wLenReal;
        wReal = nextWReal;
      }
    }
  }
}

uint16_t minNoteBin() {
  uint16_t bin = (uint16_t)ceilf((MIN_NOTE_FREQ * FFT_SIZE) / SAMPLE_RATE);
  return bin < 1 ? 1 : bin;
}

uint16_t maxNoteBin() {
  uint16_t bin = (uint16_t)floorf((MAX_NOTE_FREQ * FFT_SIZE) / SAMPLE_RATE);
  uint16_t limit = (FFT_SIZE / 2) - 3;
  return bin > limit ? limit : bin;
}

float localMagnitudeMax(uint16_t bin) {
  float best = magnitude[bin];

  if (bin > 0 && magnitude[bin - 1] > best) {
    best = magnitude[bin - 1];
  }
  if (bin + 1 < FFT_SIZE / 2 && magnitude[bin + 1] > best) {
    best = magnitude[bin + 1];
  }

  return best;
}

float harmonicScore(uint16_t fundamentalBin) {
  float score = 0.0f;
  float weightSum = 0.0f;

  for (uint8_t h = 1; h <= HARMONIC_COUNT; h++) {
    uint16_t harmonicBin = fundamentalBin * h;
    if (harmonicBin >= FFT_SIZE / 2) {
      break;
    }

    float weight = HARMONIC_WEIGHTS[h - 1];
    score += weight * localMagnitudeMax(harmonicBin);
    weightSum += weight;
  }

  if (weightSum <= 0.0f) {
    return 0.0f;
  }

  return score / weightSum;
}

bool binIsHarmonicOf(uint16_t bin, uint16_t fundamentalBin) {
  for (uint8_t h = 1; h <= HARMONIC_COUNT + 1; h++) {
    uint16_t harmonicBin = fundamentalBin * h;
    if (harmonicBin >= FFT_SIZE / 2) {
      break;
    }

    uint16_t distance = bin > harmonicBin ? bin - harmonicBin : harmonicBin - bin;
    if (distance <= 2) {
      return true;
    }
  }

  return false;
}

float refinedFrequencyFromBin(uint16_t bin) {
  uint16_t bestBin = bin;
  float bestMag = magnitude[bin];

  for (int8_t offset = -2; offset <= 2; offset++) {
    int16_t candidate = (int16_t)bin + offset;
    if (candidate < 1 || candidate >= (FFT_SIZE / 2) - 1) {
      continue;
    }

    if (magnitude[candidate] > bestMag) {
      bestMag = magnitude[candidate];
      bestBin = candidate;
    }
  }

  float interpolatedBin = bestBin;
  if (bestBin > 0 && bestBin < (FFT_SIZE / 2) - 1) {
    float left = magnitude[bestBin - 1];
    float center = magnitude[bestBin];
    float right = magnitude[bestBin + 1];
    float denom = left - (2.0f * center) + right;

    if (fabsf(denom) > 0.0001f) {
      float correction = 0.5f * (left - right) / denom;
      if (correction > -1.0f && correction < 1.0f) {
        interpolatedBin += correction;
      }
    }
  }

  return (interpolatedBin * SAMPLE_RATE) / FFT_SIZE;
}

MonoFftResult findMonoFftNote() {
  computeFft(realPart, imagPart, FFT_SIZE);

  for (uint16_t bin = 0; bin < FFT_SIZE / 2; bin++) {
    magnitude[bin] = sqrtf(realPart[bin] * realPart[bin] + imagPart[bin] * imagPart[bin]);
  }

  uint16_t minBin = minNoteBin();
  uint16_t maxBin = maxNoteBin();

  float noiseTotal = 0.0f;
  float rawPeak = 0.0f;
  uint16_t rawPeakBin = minBin;
  uint16_t bandBins = 0;

  for (uint16_t bin = minBin; bin <= maxBin; bin++) {
    float mag = magnitude[bin];
    noiseTotal += mag;
    bandBins++;

    if (mag > rawPeak) {
      rawPeak = mag;
      rawPeakBin = bin;
    }
  }

  float noiseAverage = bandBins > 0 ? noiseTotal / bandBins : 1.0f;
  if (noiseAverage < 1.0f) {
    noiseAverage = 1.0f;
  }

  float bestScore = 0.0f;
  uint16_t bestBin = minBin;

  for (uint16_t bin = minBin; bin <= maxBin; bin++) {
    float score = harmonicScore(bin);
    if (score > bestScore) {
      bestScore = score;
      bestBin = bin;
    }
  }

  float scoreToNoise = bestScore / noiseAverage;
  float peakToNoise = rawPeak / noiseAverage;

  if (scoreToNoise < SCORE_TO_NOISE_MIN || peakToNoise < PEAK_TO_NOISE_MIN) {
    return {false, 0.0f, scoreToNoise, peakToNoise, 1.0f};
  }

  float strongestNonHarmonic = 0.0f;
  for (uint16_t bin = minBin; bin <= maxBin; bin++) {
    if (binIsHarmonicOf(bin, bestBin)) {
      continue;
    }

    if (magnitude[bin] > strongestNonHarmonic) {
      strongestNonHarmonic = magnitude[bin];
    }
  }

  float nonHarmonicRatio = rawPeak > 0.0f ? strongestNonHarmonic / rawPeak : 1.0f;
  if (nonHarmonicRatio > NON_HARMONIC_RATIO_MAX) {
    return {false, 0.0f, scoreToNoise, peakToNoise, nonHarmonicRatio};
  }

  float freq = refinedFrequencyFromBin(bestBin);
  if (freq < MIN_NOTE_FREQ || freq > MAX_NOTE_FREQ) {
    return {false, 0.0f, scoreToNoise, peakToNoise, nonHarmonicRatio};
  }

  // If the raw peak is already at the chosen fundamental, use the refined raw
  // peak bin. This improves clean sine/organ tones without breaking HPS cases.
  if (binIsHarmonicOf(rawPeakBin, bestBin) && rawPeakBin <= bestBin + 2) {
    freq = refinedFrequencyFromBin(rawPeakBin);
  }

  return {true, freq, scoreToNoise, peakToNoise, nonHarmonicRatio};
}

float relativeDiff(float a, float b) {
  float bigger = fabsf(a) > fabsf(b) ? fabsf(a) : fabsf(b);
  if (bigger < 0.001f) {
    return 1.0f;
  }
  return fabsf(a - b) / bigger;
}

int freqToMidi(float freq) {
  if (freq < MIN_NOTE_FREQ || freq > MAX_NOTE_FREQ) {
    return -1;
  }

  return (int)lroundf(69.0f + 12.0f * logf(freq / 440.0f) / logf(2.0f));
}

float midiToFreq(int midi) {
  return 440.0f * powf(2.0f, ((float)midi - 69.0f) / 12.0f);
}

void printNoteName(int midi) {
  const char* names[] = {
    "C", "C#", "D", "D#", "E", "F",
    "F#", "G", "G#", "A", "A#", "B"
  };

  if (midi < 0) {
    Serial.print("---");
    return;
  }

  Serial.print(names[midi % 12]);
  Serial.print((midi / 12) - 1);
}

bool detectCurrentNote(float rms, float* detectedFreq, int* detectedMidi, int* centsError, MonoFftResult* result) {
  float gate = currentRmsGate();

  if (rms < gate) {
    updateNoiseFloor(rms);
    haveSmoothedFreq = false;
    return false;
  }

  MonoFftResult fft = findMonoFftNote();
  if (!fft.valid) {
    return false;
  }

  float freq = fft.freq;
  if (haveSmoothedFreq && relativeDiff(freq, smoothedFreq) < 0.12f) {
    smoothedFreq = (smoothedFreq * 0.70f) + (freq * 0.30f);
  } else {
    smoothedFreq = freq;
    haveSmoothedFreq = true;
  }

  int midi = freqToMidi(smoothedFreq);
  if (midi < 0) {
    return false;
  }

  float nearestNoteFreq = midiToFreq(midi);
  int cents = (int)lroundf(1200.0f * logf(smoothedFreq / nearestNoteFreq) / logf(2.0f));

  *detectedFreq = smoothedFreq;
  *detectedMidi = midi;
  *centsError = cents;
  *result = fft;

  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  analogReadResolution(12);  // Pico ADC 0..4095
  buildWindowTable();

  Serial.println("CT-S300 mono FFT frequency detector");
  Serial.println("Play one key at a time. Chords/accompaniment should be off.");
  calibrateNoiseFloor();
}

void loop() {
  float rms = captureAudioFrame();
  float freq = 0.0f;
  int midi = -1;
  int cents = 0;
  MonoFftResult result = {false, 0.0f, 0.0f, 0.0f, 0.0f};

  if (detectCurrentNote(rms, &freq, &midi, &cents, &result)) {
    uint32_t now = millis();
    if (now - lastPrintMs >= PRINT_PERIOD_MS) {
      lastPrintMs = now;

      Serial.print(freq, 1);
      Serial.print(" Hz  ");
      printNoteName(midi);
      Serial.print("  ");
      Serial.print(cents >= 0 ? "+" : "");
      Serial.print(cents);
      Serial.print(" cents  RMS=");
      Serial.print(rms, 1);
      Serial.print("  Q=");
      Serial.print(result.scoreToNoise, 1);
      Serial.print("  Mono=");
      Serial.println(1.0f - result.nonHarmonicRatio, 2);
    }
  }
}
