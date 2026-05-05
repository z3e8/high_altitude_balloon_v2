#ifndef HAB_MATH_H
#define HAB_MATH_H

// compute altitude from pressure ratio
float hab_pressure_altitude_m(float pressure_pa, float reference_pressure_pa);
// compute pressure from altitude
float hab_pressure_from_altitude_m(float altitude_m, float reference_pressure_pa);
// one-pole low-pass filter helper
float hab_low_pass_filter(float previous, float sample, float alpha);

#endif
