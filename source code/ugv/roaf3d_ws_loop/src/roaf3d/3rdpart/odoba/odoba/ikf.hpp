#pragma once

#include "odoba/IKFoM_toolkit/esekfom/esekfom.hpp"

typedef MTK::vect<3, double> vect3;
typedef MTK::SO3<double> SO3;
typedef MTK::S2<double, 98090, 10000, 1> S2;
typedef MTK::vect<1, double> vect1;
typedef MTK::vect<2, double> vect2;

MTK_BUILD_MANIFOLD(state_ikfom, ((vect3, pos))((SO3, rot))((SO3, offset_R_L_I))(
                                    (vect3, offset_T_L_I))((vect3, vel))(
                                    (vect3, bg))((vect3, ba))((S2, grav)));

MTK_BUILD_MANIFOLD(input_ikfom, ((vect3, acc))((vect3, gyro)));

MTK_BUILD_MANIFOLD(process_noise_ikfom,
                   ((vect3, ng))((vect3, na))((vect3, nbg))((vect3, nba)));

using ikf_t = esekfom::esekf<state_ikfom, 12, input_ikfom>;

MTK::get_cov<process_noise_ikfom>::type process_noise_cov();
Eigen::Matrix<double, 24, 1> get_f(state_ikfom &s, const input_ikfom &in);
Eigen::Matrix<double, 24, 23> df_dx(state_ikfom &s, const input_ikfom &in);
Eigen::Matrix<double, 24, 12> df_dw(state_ikfom &s, const input_ikfom &in);
vect3 so32euler(const SO3 &orient);

inline std::string in_state_to_str(const input_ikfom &ist) {
  std::stringstream ss;
  ss << ist.acc << " - " << ist.gyro;
  return ss.str();
}

inline std::string state_to_str(const state_ikfom &st) {
  std::stringstream ss;
  ss << st.pos << "- " << st.vel << "- " << st.rot << "- " << st.grav;
  return ss.str();
}