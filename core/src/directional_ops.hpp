#ifndef CHITRI_DIRECTIONAL_OPS_HPP
#define CHITRI_DIRECTIONAL_OPS_HPP

#include <Eigen/Core>

// The only bridge to Directional: its v3 headers define non-inline functions, so one TU includes them.
namespace chitri {

constexpr int cross_n = 4;

// Unit u direction per triangle (#F x 3) of an N=4 power field with soft alignment.
Eigen::MatrixXd cross_field_u(const Eigen::MatrixXd& V, const Eigen::MatrixXi& F,
                              const Eigen::VectorXi& const_faces, const Eigen::MatrixXd& const_vectors,
                              const Eigen::VectorXd& weights);

// Seamless integration of a cross field given as unit u, v per triangle (#F x 4).
// Returns #F x 3N corner values: corner j of face i in columns N*j .. N*j+N-1, as [U, V, -U, -V].
Eigen::MatrixXd integrate_cross_field(const Eigen::MatrixXd& V, const Eigen::MatrixXi& F,
                                      const Eigen::MatrixXd& dirs, double length_ratio);

}  // namespace chitri

#endif  // CHITRI_DIRECTIONAL_OPS_HPP
