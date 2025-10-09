#include "kalman_filter.h"
#include <math.h>

// hard math goes here
KalmanFilter::KalmanFilter(float q, float r)
    : processNoise(q), measurementNoise(r), estimate(0), errorEstimate(1), initialized(false) {}

float KalmanFilter::updateEstimate(float measurement) {
  if (!initialized) {
    estimate = measurement;
    initialized = true;
  }

  float kalmanGain = errorEstimate / (errorEstimate + measurementNoise);
  estimate += kalmanGain * (measurement - estimate);
  errorEstimate = (1 - kalmanGain) * errorEstimate + abs(estimate - measurement) * processNoise;
  return estimate;
}
