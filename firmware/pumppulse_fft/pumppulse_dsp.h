// PumpPulse signal processing (pure C++, no Arduino calls, so it can be tested on a PC).
//
// Everything here works on ONE axis of acceleration data at a time.
// Units in, units out: give it acceleration in m/s^2, it gives back m/s^2 and mm/s.

#pragma once
#include <math.h>
#include <stdint.h>

namespace pp {

// ---------------------------------------------------------------------------
// 1. Remove the average (the "DC" part).
//    A sensor sitting still reads gravity plus its zero-g offset (your Z axis read ~1.24 g).
//    That constant part is not vibration, so we subtract it. What is left is only the shaking.
// ---------------------------------------------------------------------------
inline float removeMean(float* x, int n) {
  double sum = 0;
  for (int i = 0; i < n; i++) sum += x[i];
  float mean = (float)(sum / n);
  for (int i = 0; i < n; i++) x[i] -= mean;
  return mean;
}

// ---------------------------------------------------------------------------
// 2. Time-domain features (one number each, computed on the mean-removed signal).
//    RMS      = overall vibration energy:          sqrt( average of x^2 )
//    Peak     = biggest single swing:              max |x|
//    Crest    = Peak / RMS.  Pure sine = 1.41.     Rising crest = sharp impacts (looseness, bearing damage)
//    Kurtosis = "spikiness": average(x^4)/RMS^4.   Pure sine = 1.5, random noise = 3, impacts >> 3
// ---------------------------------------------------------------------------
struct TimeFeatures { float rms, peak, crest, kurtosis; };

inline TimeFeatures timeFeatures(const float* x, int n) {
  double s2 = 0, s4 = 0, pk = 0;
  for (int i = 0; i < n; i++) {
    double v = x[i], v2 = v * v;
    s2 += v2;
    s4 += v2 * v2;
    if (fabs(v) > pk) pk = fabs(v);
  }
  double ms = s2 / n;                 // mean square
  TimeFeatures f;
  f.rms = (float)sqrt(ms);
  f.peak = (float)pk;
  f.crest = f.rms > 0 ? f.peak / f.rms : 0;
  f.kurtosis = ms > 0 ? (float)((s4 / n) / (ms * ms)) : 0;
  return f;
}

// ---------------------------------------------------------------------------
// 3. FFT (Fast Fourier Transform), radix-2, in place.
//    Turns n samples in time into n/2 frequency "bins". Bin k is frequency k * fs / n.
//    n must be a power of 2 (we use 2048).
// ---------------------------------------------------------------------------
inline void fft(float* re, float* im, int n) {
  // (a) Bit-reversal reorder: the classic trick that lets the FFT combine pairs in place.
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }
  // (b) Butterflies: combine 2-point DFTs into 4, 4 into 8, ... up to n.
  for (int len = 2; len <= n; len <<= 1) {
    double ang = -2.0 * M_PI / len;
    float wr = (float)cos(ang), wi = (float)sin(ang);
    for (int i = 0; i < n; i += len) {
      float cr = 1.0f, ci = 0.0f;                    // current twiddle factor e^(-j*2*pi*k/len)
      for (int k = 0; k < len / 2; k++) {
        int a = i + k, b = i + k + len / 2;
        float tr = re[b] * cr - im[b] * ci;
        float ti = re[b] * ci + im[b] * cr;
        re[b] = re[a] - tr; im[b] = im[a] - ti;
        re[a] += tr;        im[a] += ti;
        float ncr = cr * wr - ci * wi;               // rotate twiddle
        ci = cr * wi + ci * wr;
        cr = ncr;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// 4. Amplitude spectrum.
//    - Multiply by a Hann window first. Without it, a frequency that falls between two bins
//      "leaks" energy across the whole spectrum and smears the peaks.
//    - The Hann window halves the average signal level (coherent gain = 0.5), so we scale back up.
//    - Result amp[k] = amplitude (zero-to-peak) of the sine at bin k, same units as the input.
//      For a pure sine of amplitude A sitting exactly on a bin, amp[k] = A.
//    re and im are scratch buffers of length n. amp must hold n/2 + 1 values.
// ---------------------------------------------------------------------------
inline void amplitudeSpectrum(const float* x, int n, float* re, float* im, float* amp) {
  for (int i = 0; i < n; i++) {
    float w = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i / n));   // Hann window
    re[i] = x[i] * w;
    im[i] = 0.0f;
  }
  fft(re, im, n);
  // Single-sided amplitude: 2/N for one side, divided by coherent gain 0.5 -> 4/N.
  float scale = 4.0f / n;
  for (int k = 0; k <= n / 2; k++) amp[k] = sqrtf(re[k] * re[k] + im[k] * im[k]) * scale;
  amp[0] *= 0.5f;        // DC and Nyquist bins are not doubled
  amp[n / 2] *= 0.5f;
}

// ---------------------------------------------------------------------------
// 5. Velocity RMS in mm/s, the number refinery reliability teams actually use (ISO 20816).
//    For a sine, velocity = acceleration / (2*pi*f). We convert every bin, then add up energy:
//        v_rms = sqrt( sum over bins of (v_peak^2 / 2) ) / sqrt(1.5)
//    The /1.5 undoes the Hann window spreading one tone's energy over ~1.5 bins (its "ENBW").
//    Band 10 to 1000 Hz is the standard ISO band.
// ---------------------------------------------------------------------------
inline float velocityRmsMmS(const float* amp_ms2, int n, float fs, float fLo = 10.0f, float fHi = 1000.0f) {
  float df = fs / n;
  double sum = 0;
  for (int k = 1; k < n / 2; k++) {
    float f = k * df;
    if (f < fLo || f > fHi) continue;
    double v = amp_ms2[k] / (2.0 * M_PI * f);    // m/s, zero-to-peak
    sum += v * v / 2.0;
  }
  return (float)(sqrt(sum / 1.5) * 1000.0);      // m/s -> mm/s
}

// ---------------------------------------------------------------------------
// 6. ISO 20816 / 10816-1 severity zone for small machines (Class I, up to 15 kW).
//    A = new machine, B = fine for long-term running, C = fix soon, D = damage likely.
//    Our bench motor is not an ISO machine, so treat this as a reference scale, not a verdict.
// ---------------------------------------------------------------------------
inline char isoZoneClassI(float v_mms) {
  if (v_mms < 0.71f) return 'A';
  if (v_mms < 1.8f)  return 'B';
  if (v_mms < 4.5f)  return 'C';
  return 'D';
}

// ---------------------------------------------------------------------------
// 7. Find the tallest peaks in the spectrum (local maxima above minHz).
//    Returns how many were found; their bin numbers go into idx[], tallest first.
// ---------------------------------------------------------------------------
inline int topPeaks(const float* amp, int nBins, float df, float minHz, int* idx, int maxPeaks) {
  int found = 0;
  int kStart = (int)ceilf(minHz / df);
  if (kStart < 1) kStart = 1;
  for (int k = kStart; k < nBins - 1; k++) {
    if (amp[k] > amp[k - 1] && amp[k] >= amp[k + 1]) {
      // insert k into idx[] keeping it sorted, tallest first
      int pos = found;
      while (pos > 0 && amp[idx[pos - 1]] < amp[k]) pos--;
      if (pos >= maxPeaks) continue;
      int last = (found < maxPeaks) ? found : maxPeaks - 1;
      for (int j = last; j > pos; j--) idx[j] = idx[j - 1];
      idx[pos] = k;
      if (found < maxPeaks) found++;
    }
  }
  return found;
}

// Refine a peak's frequency using the bins on either side (parabolic interpolation).
// Gets you well below the 1.56 Hz bin spacing.
inline float peakFrequency(const float* amp, int k, float df) {
  float a = amp[k - 1], b = amp[k], c = amp[k + 1];
  float denom = a - 2 * b + c;
  float shift = (denom != 0) ? 0.5f * (a - c) / denom : 0.0f;
  return (k + shift) * df;
}

}  // namespace pp
