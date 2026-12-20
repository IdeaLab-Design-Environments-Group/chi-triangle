#include "directional_ops.hpp"

#include <directional/CartesianField.h>
#include <directional/PCFaceTangentBundle.h>
#include <directional/TriMesh.h>
#include <directional/integrate.h>
#include <directional/power_field.h>
#include <directional/power_to_raw.h>
#include <directional/principal_matching.h>
#include <directional/setup_integration.h>

namespace chitri {

Eigen::MatrixXd cross_field_u(const Eigen::MatrixXd& V, const Eigen::MatrixXi& F,
                              const Eigen::VectorXi& const_faces, const Eigen::MatrixXd& const_vectors,
                              const Eigen::VectorXd& weights)
{
    directional::TriMesh mesh;
    mesh.set_mesh(V, F);
    directional::PCFaceTangentBundle tb;
    tb.init(mesh);
    directional::CartesianField power;
    directional::CartesianField raw;
    directional::power_field(tb, const_faces, const_vectors, weights, cross_n, power, true);
    directional::power_to_raw(power, cross_n, raw, true);
    return raw.extField.leftCols<3>();
}

Eigen::MatrixXd integrate_cross_field(const Eigen::MatrixXd& V, const Eigen::MatrixXi& F,
                                      const Eigen::MatrixXd& dirs, double length_ratio)
{
    directional::TriMesh mesh;
    mesh.set_mesh(V, F);
    directional::PCFaceTangentBundle tb;
    tb.init(mesh);

    Eigen::MatrixXd ext = Eigen::MatrixXd::Zero(F.rows(), 3 * cross_n);
    for (int t = 0; t < F.rows(); ++t) {
        ext.block<1, 2>(t, 0) = dirs.block<1, 2>(t, 0);
        ext.block<1, 2>(t, 3) = dirs.block<1, 2>(t, 2);
        ext.block<1, 2>(t, 6) = -dirs.block<1, 2>(t, 0);
        ext.block<1, 2>(t, 9) = -dirs.block<1, 2>(t, 2);
    }
    directional::CartesianField raw;
    raw.init(tb, directional::fieldTypeEnum::RAW_FIELD, cross_n);
    raw.set_extrinsic_field(ext);
    directional::principal_matching(raw);

    directional::IntegrationData data(cross_n);
    data.lengthRatio = length_ratio;
    data.integralSeamless = true;
    data.roundSeams = false;
    directional::TriMesh mesh_cut;
    directional::CartesianField combed;
    directional::setup_integration(raw, data, mesh_cut, combed);
    Eigen::MatrixXd n_function;
    Eigen::MatrixXd n_corner;
    directional::integrate(combed, data, mesh_cut, n_function, n_corner);
    return n_corner;
}

}  // namespace chitri
