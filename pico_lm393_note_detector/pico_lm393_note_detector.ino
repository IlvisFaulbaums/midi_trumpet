/*
  Raspberry Pi Pico + KY-037/KY-038/LM393 microphone module
  Trompetes munstuka skanosas frekvences/nots noteiksana

  Arduino IDE:
    - Board: Raspberry Pi Pico / RP2040
    - Serial Monitor: 115200 baud

  Pieslegums:
    - Sensora AO -> Pico GP26 / ADC0
    - Sensora GND -> Pico GND
    - Sensora VCC -> Pico 3V3

  Svarigi:
    - Pico ADC ieeja nav 5 V toleranta. Nebaro moduli no 5 V, ja AO iet uz Pico.
    - Izmanto AO analogo izeju. DO/LM393 digitala izeja neder frekvences noteiksanai.
    - Ja klusuma laika joprojam drukajas notis, palielini MIN_RMS_GATE vai pagriez
      modula potenciometru mazak jutigu.
*/

#include <Arduino.h>
#include <math.h>

const int MIC_PIN = 26;  // GP26 = ADC0

const uint16_t SAMPLE_RATE = 8000;  // Hz
const uint16_t FFT_SIZE = 512;      // jabut 2 pakapei
const uint16_t PRINT_PERIOD_MS = 80;

const float MIN_NOTE_FREQ = 80.0f;
const float MAX_NOTE_FREQ = 1000.0f;

// Slegt "noti" tikai tad, ja signals ir skaidri virs klusuma.
// Vertiba ir ADC skaitu RMS pec DC nobides nonemsanas.
const float MIN_RMS_GATE = 28.0f;
const float NOISE_GATE_MULTIPLIER = 3.2f;

// Spektra un autokorelacijas kvalitates slieksni.
const float PEAK_TO_NOISE_MIN = 5.0f;
const float AUTOCORR_MIN = 0.55f;

const float PI_F = 3.14159265358979323846f;

int16_t centeredSamples[FFT_SIZE];
float windowTable[FFT_SIZE];
float realPart[FFT_SIZE];
float imagPart[FFT_SIZE];
float magnitude[FFT_SIZE / 2];
float corrTable[(SAMPLE_RATE / 80) + 2];  // lags 0..101 pie 8 kHz

float noiseRms = MIN_RMS_GATE / NOISE_GATE_MULTIPLIER;
float smoothedFreq = 0.0f;
bool haveSmoothedFreq = false;
uint32_t lastPrintMs = 0;

struct FftPeak {
  bool valid;
  float freq;
  float peakToNoise;
};

struct AutoPeak {
  bool valid;
  float freq;
  float confidence;
};

void buildWindowTable() {
  for (uint16_t i = 0; i < FFT_SIZE; i++) {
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
  int32_t rawSamples[FFT_SIZE];
  int64_t sum = 0;

  for (uint16_t i = 0; i < FFT_SIZE; i++) {
    while ((int32_t)(micros() - nextSampleAt) < 0) {
      // Precizai paraugosanai gaidam nakamo 125 us soli.
    }

    int32_t raw = analogRead(MIC_PIN);
    rawSamples[i] = raw;
    sum += raw;
    nextSampleAt += periodUs;
  }

  float avg = (float)sum / FFT_SIZE;
  float sumSquares = 0.0f;

  for (uint16_t i = 0; i < FFT_SIZE; i++) {
    float centered = (float)rawSamples[i] - avg;
    centeredSamples[i] = (int16_t)centered;
    sumSquares += centered * centered;

    realPart[i] = centered * windowTable[i];
    imagPart[i] = 0.0f;
  }

  return sqrtf(sumSquares / FFT_SIZE);
}

void updateNoiseFloor(float rms) {
  // Lenam pielagojamies tikai klusiem kadriem, lai skanosa nots nepacel slieksni.
  noiseRms = (noiseRms * 0.98f) + (rms * 0.02f);
}

void calibrateNoiseFloor() {
  Serial.println("Kalibre klusumu... 1 sekundi neklausies/skani pec iespejas klusu.");

  float total = 0.0f;
  const uint8_t frames = 14;

  for (uint8_t i = 0; i < frames; i++) {
    total += captureAudioFrame();
    delay(10);
  }

  noiseRms = total / frames;
  if (noiseRms < 1.0f) {
    noiseRms = 1.0f;
  }

  Serial.print("Klusuma RMS: ");
  Serial.print(noiseRms, 1);
  Serial.print("  Nots slieksnis RMS: ");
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

FftPeak findFftPeak() {
  computeFft(realPart, imagPart, FFT_SIZE);

  uint16_t minBin = (uint16_t)ceilf((MIN_NOTE_FREQ * FFT_SIZE) / SAMPLE_RATE);
  uint16_t maxBin = (uint16_t)floorf((MAX_NOTE_FREQ * FFT_SIZE) / SAMPLE_RATE);

  if (minBin < 1) {
    minBin = 1;
  }
  if (maxBin > (FFT_SIZE / 2) - 2) {
    maxBin = (FFT_SIZE / 2) - 2;
  }

  uint16_t peakBin = minBin;
  float peakMag = 0.0f;

  for (uint16_t bin = 0; bin < FFT_SIZE / 2; bin++) {
    magnitude[bin] = sqrtf(realPart[bin] * realPart[bin] + imagPart[bin] * imagPart[bin]);
  }

  for (uint16_t bin = minBin; bin <= maxBin; bin++) {
    if (magnitude[bin] > peakMag) {
      peakMag = magnitude[bin];
      peakBin = bin;
    }
  }

  float noiseTotal = 0.0f;
  uint16_t noiseBins = 0;

  for (uint16_t bin = minBin; bin <= maxBin; bin++) {
    int16_t distance = (int16_t)bin - (int16_t)peakBin;
    if (abs(distance) <= 2) {
      continue;
    }
    noiseTotal += magnitude[bin];
    noiseBins++;
  }

  float noiseAverage = noiseBins > 0 ? noiseTotal / noiseBins : 1.0f;
  if (noiseAverage < 1.0f) {
    noiseAverage = 1.0f;
  }

  float peakToNoise = peakMag / noiseAverage;
  if (peakToNoise < PEAK_TO_NOISE_MIN) {
    return {false, 0.0f, peakToNoise};
  }

  float interpolatedBin = peakBin;
  if (peakBin > 0 && peakBin < (FFT_SIZE / 2) - 1) {
    float left = magnitude[peakBin - 1];
    float center = magnitude[peakBin];
    float right = magnitude[peakBin + 1];
    float denom = left - (2.0f * center) + right;

    if (fabsf(denom) > 0.0001f) {
      float offset = 0.5f * (left - right) / denom;
      if (offset > -1.0f && offset < 1.0f) {
        interpolatedBin += offset;
      }
    }
  }

  float freq = (interpolatedBin * SAMPLE_RATE) / FFT_SIZE;
  return {true, freq, peakToNoise};
}

float normalizedCorrelationAtLag(uint16_t lag) {
  double corr = 0.0;
  double energyA = 0.0;
  double energyB = 0.0;
  uint16_t limit = FFT_SIZE - lag;

  for (uint16_t i = 0; i < limit; i++) {
    float a = centeredSamples[i];
    float b = centeredSamples[i + lag];
    corr += a * b;
    energyA += a * a;
    energyB += b * b;
  }

  if (energyA <= 0.0 || energyB <= 0.0) {
    return 0.0f;
  }

  return (float)(corr / sqrt(energyA * energyB));
}

AutoPeak findAutocorrelationPeak() {
  uint16_t minLag = (uint16_t)floorf(SAMPLE_RATE / MAX_NOTE_FREQ);
  uint16_t maxLag = (uint16_t)ceilf(SAMPLE_RATE / MIN_NOTE_FREQ);

  if (minLag < 2) {
    minLag = 2;
  }
  if (maxLag > FFT_SIZE - 2) {
    maxLag = FFT_SIZE - 2;
  }

  float bestCorr = 0.0f;
  uint16_t bestLag = 0;

  for (uint16_t lag = minLag - 1; lag <= maxLag + 1; lag++) {
    corrTable[lag] = normalizedCorrelationAtLag(lag);
  }

  for (uint16_t lag = minLag; lag <= maxLag; lag++) {
    float prev = corrTable[lag - 1];
    float curr = corrTable[lag];
    float next = corrTable[lag + 1];

    if (curr > prev && curr >= next && curr > bestCorr) {
      bestCorr = curr;
      bestLag = lag;
    }
  }

  if (bestLag == 0 || bestCorr < AUTOCORR_MIN) {
    return {false, 0.0f, bestCorr};
  }

  // Izvelamies pirmo gandriz tikpat stipro lokalas korelacijas piki.
  // Tas samazina risku paradit oktavu/harmoniku pamata frekvences vieta.
  float usableCorr = bestCorr * 0.85f;
  if (usableCorr < AUTOCORR_MIN) {
    usableCorr = AUTOCORR_MIN;
  }

  for (uint16_t lag = minLag; lag <= maxLag; lag++) {
    float prev = corrTable[lag - 1];
    float curr = corrTable[lag];
    float next = corrTable[lag + 1];

    if (curr > prev && curr >= next && curr >= usableCorr) {
      bestLag = lag;
      bestCorr = curr;
      break;
    }
  }

  float refinedLag = bestLag;
  if (bestLag > minLag && bestLag < maxLag) {
    float left = corrTable[bestLag - 1];
    float center = corrTable[bestLag];
    float right = corrTable[bestLag + 1];
    float denom = left - (2.0f * center) + right;

    if (fabsf(denom) > 0.0001f) {
      float offset = 0.5f * (left - right) / denom;
      if (offset > -1.0f && offset < 1.0f) {
        refinedLag += offset;
      }
    }
  }

  return {true, SAMPLE_RATE / refinedLag, bestCorr};
}

float relativeDiff(float a, float b) {
  float bigger = fabsf(a) > fabsf(b) ? fabsf(a) : fabsf(b);
  if (bigger < 0.001f) {
    return 1.0f;
  }
  return fabsf(a - b) / bigger;
}

bool fftSupportsAutocorr(float fftFreq, float autoFreq) {
  if (relativeDiff(fftFreq, autoFreq) < 0.18f) {
    return true;
  }

  // Biezi spektra stiprakais pikis ir 2. vai 3. harmonika.
  if (relativeDiff(fftFreq / 2.0f, autoFreq) < 0.10f) {
    return true;
  }
  if (relativeDiff(fftFreq / 3.0f, autoFreq) < 0.08f) {
    return true;
  }

  return false;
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

bool detectCurrentNote(float rms, float* detectedFreq, int* detectedMidi, int* centsError) {
  float gate = currentRmsGate();

  if (rms < gate) {
    updateNoiseFloor(rms);
    haveSmoothedFreq = false;
    return false;
  }

  FftPeak fft = findFftPeak();
  if (!fft.valid) {
    return false;
  }

  AutoPeak autocorr = findAutocorrelationPeak();
  if (!autocorr.valid) {
    return false;
  }

  if (!fftSupportsAutocorr(fft.freq, autocorr.freq)) {
    return false;
  }

  float freq = autocorr.freq;
  if (haveSmoothedFreq && relativeDiff(freq, smoothedFreq) < 0.20f) {
    smoothedFreq = (smoothedFreq * 0.65f) + (freq * 0.35f);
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

  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  analogReadResolution(12);  // Pico ADC 0..4095
  buildWindowTable();

  Serial.println("Trompetes frekvences analizators");
  Serial.println("Druka tikai tad, ja signals ir pietiekami skals un tonalitate ir stabila.");
  calibrateNoiseFloor();
}

void loop() {
  float rms = captureAudioFrame();
  float freq = 0.0f;
  int midi = -1;
  int cents = 0;

  if (detectCurrentNote(rms, &freq, &midi, &cents)) {
    uint32_t now = millis();
    if (now - lastPrintMs >= PRINT_PERIOD_MS) {
      lastPrintMs = now;

      Serial.print(freq, 1);
      Serial.print(" Hz  ");
      printNoteName(midi);
      Serial.print("  ");
      Serial.print(cents >= 0 ? "+" : "");
      Serial.print(cents);
      Serial.print(" centi  RMS=");
      Serial.println(rms, 1);
    }
  }
}
