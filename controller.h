
#include <math.h>


class Controller
{
private:
  const int b1 = 40;
  const int b2 = 105;
  const int b3 = 403;
  const int cy = 98;



  // Limites aproximados que resultan al limitar phi
  const float hMin = -0.079;
  const float hMax = 0.11;

  

public:
  double h = 0;
  int kp = 380;
  int ki = 12;
  int kd = 250;
  double e_p = 0;
  double e_i = 0;
  double e_d = 0;
  double aux;

  bool set_linearize = true;

  Controller() {};

  double linearize(double h) {
    if (h <= hMin) {
      h = hMin;
    }
    if (h >= hMax) {
      h = hMax;
    }

    // Serial.print("h: ");
    // Serial.print(h);

    // Calculo del termino auxiliar
    aux = b3 * h + cy;
    // Serial.print("\t Aux: ");

    // Evitar division por cero
    if (fabsf(aux) < 1e-6) {
      aux = 0.001;
    }
    // Serial.print(aux);

    // Argumento de arcsin
    double argumento =
      (b1 * b1 + aux * aux - b2 * b2) /
       (2.0 * b1 * aux);

    // Serial.print("\t Arg: ");
    // Serial.print(argumento);

    // Serial.print("\t Asin: ");
    // Serial.print(asin(argumento) * 180 / 3.1415);

    // Serial.print("\t Angulo: ");
    // Serial.println(90 + asin(argumento) * 180 / 3.1415);

    // Calculo del angulo
    return 90 + asin(argumento) * 180 / 3.1415;
  }


  double calc(float e, int T) {
    static const float MIN_ERROR = 5;
    static const float MIN_D_ERROR = 0.04;
    static float last_e = 0;
    static double last_delta_e = 0;

    // Evita acumar error cuando es muy pequeno
    if (e <= MIN_ERROR && e >= -MIN_ERROR) e = 0;


    // Filtro para derivada
    double delta_e = (e - last_e) / T; // [mm / ms] = [m / s]
    if (delta_e <= MIN_D_ERROR && delta_e >= - MIN_D_ERROR) delta_e = 0;

    static const float alpha = 0.7;
    delta_e = alpha * last_delta_e + (1 - alpha) * delta_e;
    last_delta_e = delta_e;
    last_e = e;

    e_p = kp * e / 1'000.0;
    e_i += T * ki * e / 100'000.0;
    e_d = kd * delta_e / 1.0;

    if (set_linearize) {
      h = - (e_p
        + e_i
        + e_d)
        / 1000; // Para solo manejar valores pequenos hasta el final
      return linearize(h);
    }
    else {
      return constrain(90 - (e_p + e_i + e_d), 0, 180);
    }


  }


  void rst() {
    e_i = 0;
  }




};