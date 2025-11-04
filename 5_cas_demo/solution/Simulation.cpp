#include "../CASDemoApp.h"

#include "Optimization.h"

bool CASDemoApp::step()
{
    Optimization optimization;
    optimization.optimizer = Optimization::NEWTON;
    optimization.objective_function = [&](const VectorXF &y, double &E)
    {
        setDOFVector(y);
        E = computeTotalEnergy();
        return true;
    };
    optimization.gradient_function = [&](const VectorXF &y, double &E, VectorXF &g)
    {
        setDOFVector(y);
        E = computeTotalEnergy();
        g = computeTotalGradient();
        return true;
    };
    optimization.hessian_function = [&](const VectorXF &y, double &E, VectorXF &g, TripletListF &H)
    {
        setDOFVector(y);
        E = computeTotalEnergy();
        g = computeTotalGradient();
        computeTotalHessian(H);
        return true;
    };

    VectorXF prev_x = getDOFVector();
    VectorXF x = prev_x;
    Optimization::OptimizationStatus status = optimization.step(x);
    if (status == Optimization::SUCCESS || status == Optimization::CONVERGED)
    {
        setDOFVector(x);
    }
    else
    {
        // optimization step failed, keep previous state
        std::cerr << "CASDemoApp::step: optimization step failed." << std::endl;
        setDOFVector(prev_x);
    }

    return status == Optimization::SUCCESS || status == Optimization::CONVERGED;
}

VectorXF CASDemoApp::getDOFVector() const
{
    VectorXF dof = VectorXF::Zero(spring_nodes_deformed.rows() * 3);
    for (int i = 0; i < spring_nodes_deformed.rows(); ++i)
    {
        dof.segment<3>(i * 3) = spring_nodes_deformed.row(i).transpose();
    }
    return dof;
}

void CASDemoApp::setDOFVector(const VectorXF &dof)
{
    for (int i = 0; i < spring_nodes_deformed.rows(); ++i)
    {
        spring_nodes_deformed.row(i) = dof.segment<3>(i * 3).transpose();
    }
}

double CASDemoApp::computeTotalEnergy() { return computeStretchEnergy() + computeContactEnergy(); }

VectorXF CASDemoApp::computeTotalGradient()
{
    VectorXF g = computeStretchGradient() + computeContactGradient();

    for (int i = 0; i < fixed_nodes.rows(); i++)
    {
        for (int j = 0; j < 3; j++)
        {
            g(fixed_nodes[i] * 3 + j) = 0.0;
        }
    }

    return g;
}

void CASDemoApp::computeTotalHessian(TripletListF &triplets)
{
    TripletListF unconstrained_triplets;
    computeStretchHessian(unconstrained_triplets);
    computeContactHessian(unconstrained_triplets);

    auto constrained = [&](int dof_index)
    {
        int node_index = dof_index / 3;
        for (int i = 0; i < fixed_nodes.rows(); i++)
        {
            if (fixed_nodes[i] == node_index)
            {
                return true;
            }
        }
        return false;
    };

    for (TripletF &triplet : unconstrained_triplets)
    {
        if (!constrained(triplet.row()) && !constrained(triplet.col()))
        {
            triplets.emplace_back(triplet);
        }
    }

    for (int i = 0; i < fixed_nodes.rows(); i++)
    {
        for (int j = 0; j < 3; j++)
        {
            triplets.emplace_back(fixed_nodes[i] * 3 + j, fixed_nodes[i] * 3 + j, 1.0);
        }
    }
}

double CASDemoApp::computeStretchEnergy()
{
    auto maple_energy = [](const Eigen::Vector3d &p1, const Eigen::Vector3d &p2, const Eigen::Vector3d &q1, const Eigen::Vector3d &q2, double E)
    {
        double energy;

        // TODO Fill with Maple
        double t4 = pow(q2[0] - q1[0], 0.2e1);
        double t8 = pow(q2[1] - q1[1], 0.2e1);
        double t12 = pow(q2[2] - q1[2], 0.2e1);
        double t14 = sqrt(t4 + t8 + t12);
        double t18 = pow(p2[0] - p1[0], 0.2e1);
        double t22 = pow(p2[1] - p1[1], 0.2e1);
        double t26 = pow(p2[2] - p1[2], 0.2e1);
        double t28 = sqrt(t18 + t22 + t26);
        double t30 = pow(t14 - t28, 0.2e1);
        energy = t30 * E / 0.2e1;

        return energy;
    };

    double energy = 0.;

    for (int i = 0; i < spring_edges.rows(); ++i)
    {
        const Eigen::Vector2i &e = spring_edges.row(i).transpose();
        Eigen::Vector3d p1 = spring_nodes_undeformed.row(e[0]).transpose();
        Eigen::Vector3d p2 = spring_nodes_undeformed.row(e[1]).transpose();
        Eigen::Vector3d q1 = spring_nodes_deformed.row(e[0]).transpose();
        Eigen::Vector3d q2 = spring_nodes_deformed.row(e[1]).transpose();

        double e_energy = maple_energy(p1, p2, q1, q2, spring_k);

        energy += e_energy;
    }

    return energy;
}

VectorXF CASDemoApp::computeStretchGradient()
{
    auto maple_gradient = [](const Eigen::Vector3d &p1, const Eigen::Vector3d &p2, const Eigen::Vector3d &q1, const Eigen::Vector3d &q2, double E)
    {
        Eigen::Matrix<double, 6, 1> gradient;

        // TODO Fill with maple
        double t1 = q2[0] - q1[0];
        double t2 = q1[1] - q2[1];
        double t3 = q2[2] - q1[2];
        double t4 = pow(t1, 0.2e1) + pow(t2, 0.2e1) + pow(t3, 0.2e1);
        double t5 = pow(t4, -0.1e1 / 0.2e1);
        double t6 = p2[0] - p1[0];
        double t7 = p2[1] - p1[1];
        double t8 = p1[2] - p2[2];
        t6 = pow(t6, 0.2e1) + pow(t7, 0.2e1) + pow(t8, 0.2e1);
        t4 = E * (-t4 * t5 + sqrt(t6)) * t5;
        t1 = t4 * t1;
        t2 = t4 * t2;
        t3 = t4 * t3;
        gradient[0] = t1;
        gradient[1] = -t2;
        gradient[2] = t3;
        gradient[3] = -t1;
        gradient[4] = t2;
        gradient[5] = -t3;

        return gradient;
    };

    Eigen::VectorXd gradient(spring_nodes_deformed.rows() * 3);
    gradient.setZero();

    for (int i = 0; i < spring_edges.rows(); ++i)
    {
        const Eigen::Vector2i &e = spring_edges.row(i).transpose();
        Eigen::Vector3d p1 = spring_nodes_undeformed.row(e[0]).transpose();
        Eigen::Vector3d p2 = spring_nodes_undeformed.row(e[1]).transpose();
        Eigen::Vector3d q1 = spring_nodes_deformed.row(e[0]).transpose();
        Eigen::Vector3d q2 = spring_nodes_deformed.row(e[1]).transpose();

        Eigen::Matrix<double, 6, 1> e_gradient = maple_gradient(p1, p2, q1, q2, spring_k);

        for (int x = 0; x < 2; ++x)
            for (int y = 0; y < 3; ++y)
                gradient[e[x] * 3 + y] += e_gradient[x * 3 + y];
    }

    return gradient;
}

void CASDemoApp::computeStretchHessian(TripletListF &triplets)
{
    auto maple_hessian = [](const Eigen::Vector3d &p1, const Eigen::Vector3d &p2, const Eigen::Vector3d &q1, const Eigen::Vector3d &q2, double E)
    {
        double hessian[36];

        // TODO Fill with maple
        double t1 = q2[0] - q1[0];
        double t2 = q1[1] - q2[1];
        double t3 = q2[2] - q1[2];
        double t4 = pow(t2, 0.2e1);
        double t5 = pow(t3, 0.2e1);
        double t6 = pow(t1, 0.2e1);
        double t7 = t4 + t5 + t6;
        double t8 = pow(t7, -0.3e1 / 0.2e1);
        double t9 = p2[0] - p1[0];
        double t10 = p2[1] - p1[1];
        double t11 = p1[2] - p2[2];
        t9 = pow(t10, 0.2e1) + pow(t11, 0.2e1) + pow(t9, 0.2e1);
        t9 = pow(t7, 0.2e1) * t8 - sqrt(t9);
        t10 = t7 * t8;
        t7 = 0.1e1 / t7;
        t6 = E * (t6 * t7 + t9 * (-t6 * t8 + t10));
        t11 = t8 * t9 - t7;
        t2 = E * t2;
        double t12 = t2 * t1 * t11;
        t1 = E * t3 * t1 * t11;
        t4 = E * (-t4 * t7 + t9 * (t4 * t8 - t10));
        t2 = t2 * t3 * t11;
        t3 = E * (-t5 * t7 + t9 * (t5 * t8 - t10));
        hessian[0] = t6;
        hessian[1] = t12;
        hessian[2] = -t1;
        hessian[3] = -t6;
        hessian[4] = -t12;
        hessian[5] = t1;
        hessian[6] = t12;
        hessian[7] = -t4;
        hessian[8] = t2;
        hessian[9] = -t12;
        hessian[10] = t4;
        hessian[11] = -t2;
        hessian[12] = -t1;
        hessian[13] = t2;
        hessian[14] = -t3;
        hessian[15] = t1;
        hessian[16] = -t2;
        hessian[17] = t3;
        hessian[18] = -t6;
        hessian[19] = -t12;
        hessian[20] = t1;
        hessian[21] = t6;
        hessian[22] = t12;
        hessian[23] = -t1;
        hessian[24] = -t12;
        hessian[25] = t4;
        hessian[26] = -t2;
        hessian[27] = t12;
        hessian[28] = -t4;
        hessian[29] = t2;
        hessian[30] = t1;
        hessian[31] = -t2;
        hessian[32] = t3;
        hessian[33] = -t1;
        hessian[34] = t2;
        hessian[35] = -t3;

        return Eigen::Matrix<double, 6, 6>(Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::ColMajor>>(hessian));
    };

    for (int i = 0; i < spring_edges.rows(); ++i)
    {
        const Eigen::Vector2i &e = spring_edges.row(i).transpose();
        Eigen::Vector3d p1 = spring_nodes_undeformed.row(e[0]).transpose();
        Eigen::Vector3d p2 = spring_nodes_undeformed.row(e[1]).transpose();
        Eigen::Vector3d q1 = spring_nodes_deformed.row(e[0]).transpose();
        Eigen::Vector3d q2 = spring_nodes_deformed.row(e[1]).transpose();

        Eigen::Matrix<double, 6, 6> e_hessian = maple_hessian(p1, p2, q1, q2, spring_k);

        for (int x1 = 0; x1 < 2; ++x1)
            for (int y1 = 0; y1 < 3; ++y1)
                for (int x2 = 0; x2 < 2; ++x2)
                    for (int y2 = 0; y2 < 3; ++y2)
                        triplets.push_back(Eigen::Triplet<double>(e[x1] * 3 + y1, e[x2] * 3 + y2, e_hessian(x1 * 3 + y1, x2 * 3 + y2)));
    }
}

double ComputeDistance(const Eigen::Vector3d &q, double r, const Eigen::Vector3d &pos)
{
    double distance;

    double t4 = pow(q[0] - pos[0], 0.2e1);
    double t8 = pow(q[1] - pos[1], 0.2e1);
    double t12 = pow(q[2] - pos[2], 0.2e1);
    double t13 = r * r;
    distance = t4 + t8 + t12 - t13;

    return distance;
}

double CASDemoApp::computeContactEnergy()
{
    auto maple_energy = [](const Eigen::Vector3d &q, double E, double r, const Eigen::Vector3d &pos)
    {
        double energy;

        // TODO Fill with Maple
        double t4 = pow(q[0] - pos[0], 0.2e1);
        double t8 = pow(q[1] - pos[1], 0.2e1);
        double t12 = pow(q[2] - pos[2], 0.2e1);
        double t13 = r * r;
        double t15 = pow(t4 + t8 + t12 - t13, 0.2e1);
        energy = t15 * E;

        return energy;
    };

    double energy = 0.;

    for (int i = 0; i < spring_nodes_deformed.rows(); ++i)
    {
        const Eigen::Vector3d &q = spring_nodes_deformed.row(i).transpose();

        double distance = ComputeDistance(q, sphere_radius, sphere_position);

        if (distance < 0.)
        {
            double e_energy = maple_energy(q, contact_k, sphere_radius, sphere_position);

            energy += e_energy;
        }
    }

    return energy;
}

VectorXF CASDemoApp::computeContactGradient()
{
    auto maple_gradient = [](const Eigen::Vector3d &q, double E, double r, const Eigen::Vector3d &pos)
    {
        Eigen::Matrix<double, 3, 1> gradient;

        // TODO Fill with maple
        double t1 = pos[0] - q[0];
        double t2 = q[1] - pos[1];
        double t3 = q[2] - pos[2];
        double t4 = 0.4e1 * E * (-r * r + pow(t1, 0.2e1) + pow(t2, 0.2e1) + pow(t3, 0.2e1));
        gradient[0] = -t4 * t1;
        gradient[1] = t4 * t2;
        gradient[2] = t4 * t3;

        return gradient;
    };

    Eigen::VectorXd gradient(spring_nodes_deformed.rows() * 3);
    gradient.setZero();

    for (int i = 0; i < spring_nodes_deformed.rows(); ++i)
    {
        const Eigen::Vector3d q = spring_nodes_deformed.row(i).transpose();

        double distance = ComputeDistance(q, sphere_radius, sphere_position);

        if (distance < 0.)
        {
            Eigen::Matrix<double, 3, 1> e_gradient = maple_gradient(q, contact_k, sphere_radius, sphere_position);

            for (int x = 0; x < 3; ++x)
                gradient[i * 3 + x] += e_gradient[x];
        }
    }

    return gradient;
}

void CASDemoApp::computeContactHessian(TripletListF &triplets)
{
    auto maple_hessian = [](const Eigen::Vector3d &q, double E, double r, const Eigen::Vector3d &pos)
    {
        double hessian[9];

        // TODO Fill with maple
        double t1 = pos[0] - q[0];
        double t2 = q[1] - pos[1];
        double t3 = q[2] - pos[2];
        double t4 = pow(t2, 0.2e1);
        double t5 = pow(t1, 0.2e1);
        double t6 = pow(t3, 0.2e1);
        double t7 = 0.4e1;
        t7 = t7 * (-r * r + t4 + t5 + t6);
        double t8 = 0.8e1 * E;
        double t9 = t8 * t2 * t1;
        t3 = t8 * t3;
        t1 = t3 * t1;
        t2 = t3 * t2;
        hessian[0] = E * (0.8e1 * t5 + t7);
        hessian[1] = -t9;
        hessian[2] = -t1;
        hessian[3] = -t9;
        hessian[4] = E * (0.8e1 * t4 + t7);
        hessian[5] = t2;
        hessian[6] = -t1;
        hessian[7] = t2;
        hessian[8] = E * (0.8e1 * t6 + t7);

        return Eigen::Matrix<double, 3, 3>(Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::ColMajor>>(hessian));
    };

    for (int i = 0; i < spring_nodes_deformed.rows(); ++i)
    {
        const Eigen::Vector3d &q = spring_nodes_deformed.row(i).transpose();

        double distance = ComputeDistance(q, sphere_radius, sphere_position);

        if (distance < 0.)
        {
            Eigen::Matrix<double, 3, 3> e_hessian = maple_hessian(q, contact_k, sphere_radius, sphere_position);

            for (int x = 0; x < 3; ++x)
                for (int y = 0; y < 3; ++y)
                    triplets.push_back(Eigen::Triplet<double>(i * 3 + x, i * 3 + y, e_hessian(x, y)));
        }
    }
}