// The engine's own maths for the page's pilots (docs/how-it-was-checked.md).
#include "pmath.h"

extern "C" {
double lab_sin(double x) { return pm::sin(x); }
double lab_cos(double x) { return pm::cos(x); }
double lab_atan2(double y, double x) { return pm::atan2(y, x); }
double lab_hypot(double x, double y) { return pm::hypot(x, y); }
double lab_exp(double x) { return pm::exp(x); }
double lab_log(double x) { return pm::log(x); }
}
