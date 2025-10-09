#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

class KalmanFilter {
public:
  KalmanFilter(float processNoise, float measurementNoise);
  float updateEstimate(float measurement);

private:
  float processNoise;
  float measurementNoise;
  float estimate;
  float errorEstimate;
  bool initialized;
};

#endif
