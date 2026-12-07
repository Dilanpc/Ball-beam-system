





class PID
{
public:
  PID() {};

  int kp = 200;
  int ki = 3;
  int kd = 450;
  float e_p = 0; 
  float e_i = 0;
  float e_d = 0;

  int calc(float e, int T) {
    static const float MIN_ERROR = 5;
    static int last_e;

    if (e <= MIN_ERROR && e >= -MIN_ERROR) e = 0;

    e_p = e * kp / 1000.f;
    e_i += ki * e * T / 10'000.f;
    e_d = kd * (e - last_e) / (T * 10);

    int angle = 90 - e_p - e_i - e_d;
    angle = constrain(angle, 0, 180);
  

    last_e = e;
    return angle;

  }
};