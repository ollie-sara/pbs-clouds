#include "../PBDApp.h"

void PBDApp::projectConstraints()
{
    for (int iter = 0; iter < m_iterations; ++iter)
    {
        // stretching constraints
        for (int e = 0; e < edge_indices.rows(); ++e)
        {
            int v0 = edge_indices(e, 0);
            int v1 = edge_indices(e, 1);
            Vector3F p0 = x.row(v0);
            Vector3F p1 = x.row(v1);

            Vector3F dir = p1 - p0;
            double len = dir.norm();
            dir /= len;

            double C = (len - edge_rest_lengths(e));
            Vector3F dCdp0 = -dir;
            Vector3F dCdp1 = dir;

            double w0 = 1.0 / m_mass(v0);
            double w1 = 1.0 / m_mass(v1);

            double s = w0 * dCdp0.squaredNorm() + w1 * dCdp1.squaredNorm();
            Vector3F dp0 = -w0 * C / s * dCdp0;
            Vector3F dp1 = -w1 * C / s * dCdp1;

            x.row(v0) += dp0;
            x.row(v1) += dp1;
        }

        // bending constraints
        for (int h = 0; h < hinge_indices.rows(); ++h)
        {
            int v0 = hinge_indices(h, 0);
            int v1 = hinge_indices(h, 1);
            int v2 = hinge_indices(h, 2);
            int v3 = hinge_indices(h, 3);
            Vector3F p0 = x.row(v0);
            Vector3F p1 = x.row(v1);
            Vector3F p2 = x.row(v2);
            Vector3F p3 = x.row(v3);

            Vector3F e00 = p1 - p0;
            Vector3F e01 = p2 - p0;
            Vector3F e10 = p3 - p0;
            Vector3F e11 = p1 - p0;
            Vector3F n0 = e00.cross(e01).normalized();
            Vector3F n1 = e10.cross(e11).normalized();
            double dot = n0.dot(n1);
            if (dot < -1.0)
                dot = -1.0;
            if (dot > 1.0)
                dot = 1.0;
            double angle = std::acos(dot);

            double C = angle - hinge_rest_angles(h);

            if (std::fabs(C) < 1e-6)
                continue;

            Matrix3F e00_cross = Matrix3F::Zero();
            e00_cross(0, 1) = -e00(2);
            e00_cross(0, 2) = e00(1);
            e00_cross(1, 0) = e00(2);
            e00_cross(1, 2) = -e00(0);
            e00_cross(2, 0) = -e00(1);
            e00_cross(2, 1) = e00(0);
            Matrix3F e01_cross = Matrix3F::Zero();
            e01_cross(0, 1) = -e01(2);
            e01_cross(0, 2) = e01(1);
            e01_cross(1, 0) = e01(2);
            e01_cross(1, 2) = -e01(0);
            e01_cross(2, 0) = -e01(1);
            e01_cross(2, 1) = e01(0);
            Matrix3F e10_cross = Matrix3F::Zero();
            e10_cross(0, 1) = -e10(2);
            e10_cross(0, 2) = e10(1);
            e10_cross(1, 0) = e10(2);
            e10_cross(1, 2) = -e10(0);
            e10_cross(2, 0) = -e10(1);
            e10_cross(2, 1) = e10(0);
            Matrix3F e11_cross = e00_cross;

            Matrix3F dn0dp1 = 1.0 / (e00.cross(e01)).norm() * (-e01_cross + n0 * (n0.cross(e01)).transpose());
            Matrix3F dn0dp2 = -1.0 / (e00.cross(e01)).norm() * (-e00_cross + n0 * (n0.cross(e00)).transpose());
            Matrix3F dn1dp3 = 1.0 / (e10.cross(e11)).norm() * (-e11_cross + n1 * (n1.cross(e11)).transpose());
            Matrix3F dn1dp1 = -1.0 / (e10.cross(e11)).norm() * (-e10_cross + n1 * (n1.cross(e10)).transpose());

            Vector3F dCdp2 = -1.0 / std::sqrt(1 - dot * dot) * dn0dp2.transpose() * n1;
            Vector3F dCdp3 = -1.0 / std::sqrt(1 - dot * dot) * dn1dp3.transpose() * n0;
            Vector3F dCdp1 = -1.0 / std::sqrt(1 - dot * dot) * (dn0dp1.transpose() * n1 + dn1dp1.transpose() * n0);
            Vector3F dCdp0 = -(dCdp1 + dCdp2 + dCdp3);

            double w0 = 1.0 / m_mass(v0);
            double w1 = 1.0 / m_mass(v1);
            double w2 = 1.0 / m_mass(v2);
            double w3 = 1.0 / m_mass(v3);

            double s = w0 * dCdp0.squaredNorm() + w1 * dCdp1.squaredNorm() + w2 * dCdp2.squaredNorm() + w3 * dCdp3.squaredNorm();

            Vector3F dp0 = -w0 * C / s * dCdp0;
            Vector3F dp1 = -w1 * C / s * dCdp1;
            Vector3F dp2 = -w2 * C / s * dCdp2;
            Vector3F dp3 = -w3 * C / s * dCdp3;

            x.row(v0) += dp0;
            x.row(v1) += dp1;
            x.row(v2) += dp2;
            x.row(v3) += dp3;
        }
    }
}