
#include <math.h>


class Controller
{
private:
  const int b1 = 40;
  const int b2 = 105;
  const int b3 = 403;
  const int cy = 98;

  // Limites aproximados que resultan al limitar phi
  const float hMin = -0.796;
  const float hMax = 0.118;



public:
  Controller();

  double calc(double h) {
    if (h <= hMin) {
        return hMin;
    }
    if (h >= hMax) {
        return hMax;
    }

    // Calculo del termino auxiliar
    float y = b3 * h + cy;

    // Evitar division por cero
    if (fabsf(y) < 1e-6f) {
        y = 0.001;
    }

    // Argumento de arcsin
    double argumento =
        (b1 * b1 + y * y - b2 * b2) /
        (2.0 * b1 * y);


    // Calculo del angulo
    return asinf(argumento);
  }


}