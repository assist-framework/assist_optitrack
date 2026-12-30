#include <assist/optitrack/MarkerPrincipalFrame.h>

#include <assist/core/ObjectFactory.h>

#include <Eigen/Eigenvalues>

#include <cmath>

namespace assist::optitrack {

MarkerPrincipalFrame::MarkerPrincipalFrame()
{
    addInputModification({&d_points});
}

MarkerPrincipalFrame::~MarkerPrincipalFrame()
{
    get_modification_policy().delInput(&d_points);
}

void MarkerPrincipalFrame::on_modification(core::TaskEvent_Modification*) { compute(); }
void MarkerPrincipalFrame::on_validation(core::TaskEvent_TaskValidation*) { compute(); }

void MarkerPrincipalFrame::compute()
{
    std::vector<Rigid> frames;
    if (!d_points.isConnected()) {
        d_frames.setValue(std::move(frames));
        return;
    }

    const auto& points = d_points.getValue();
    if (points.size() < 3) {
        d_frames.setValue(std::move(frames));
        return;
    }

    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (const auto& p : points)
        center += Eigen::Vector3d(p[0], p[1], p[2]);
    center /= static_cast<double>(points.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& p : points) {
        const Eigen::Vector3d delta(p[0] - center.x(), p[1] - center.y(), p[2] - center.z());
        covariance.noalias() += delta * delta.transpose();
    }
    covariance /= static_cast<double>(points.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    if (eig.info() != Eigen::Success || eig.eigenvalues()[1] <= 1e-14
        || eig.eigenvalues()[2] <= 1e-14) {
        d_frames.setValue(std::move(frames));
        return;
    }

    // Keep MirDetect's orientation convention: the middle principal axis
    // points toward +X, the major axis toward +Z, then Y = Z cross X.
    Eigen::Vector3d x = eig.eigenvectors().col(1);
    Eigen::Vector3d z = eig.eigenvectors().col(2);
    if (x.x() < 0.0) x = -x;
    if (z.z() < 0.0) z = -z;
    const Eigen::Vector3d y = z.cross(x).normalized();
    Eigen::Matrix3d rotation;
    rotation.col(0) = x;
    rotation.col(1) = y;
    rotation.col(2) = z;
    const Eigen::Quaterniond q(rotation);

    frames.emplace_back(Vec3d(center.x(), center.y(), center.z()),
                        Quatd(q.x(), q.y(), q.z(), q.w()));
    d_frames.setValue(std::move(frames));
}

int MarkerPrincipalFrameClass = core::ObjectFactory::RegisterObject()
    .add<MarkerPrincipalFrame>("Generic PCA frame from tracked marker positions");

} // namespace assist::optitrack
