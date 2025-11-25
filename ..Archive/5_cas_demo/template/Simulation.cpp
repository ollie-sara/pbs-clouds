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
        double energy = 0.0;

        // TODO Fill with Maple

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
        gradient.setZero();

        // TODO Fill with maple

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
        double hessian[36] = {0};

        // TODO Fill with maple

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
        double energy = 0;

        // TODO Fill with Maple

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
        gradient.setZero();

        // TODO Fill with maple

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
        double hessian[9] = {0};

        // TODO Fill with maple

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