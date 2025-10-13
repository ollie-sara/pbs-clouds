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

            // TODO: Implement constraint projection.

            // Hint: Nodal masses are stored in m_mass, e.g.
            // double m0 = m_mass(v0);

            Vector3F dp0 = Vector3F::Zero();
            Vector3F dp1 = Vector3F::Zero();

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

            // TODO: Implement constraint projection.

            Vector3F dp0 = Vector3F::Zero();
            Vector3F dp1 = Vector3F::Zero();
            Vector3F dp2 = Vector3F::Zero();
            Vector3F dp3 = Vector3F::Zero();

            x.row(v0) += dp0;
            x.row(v1) += dp1;
            x.row(v2) += dp2;
            x.row(v3) += dp3;
        }
    }
}