#include "FluidApp.h"

void FluidApp::addBuoyancyForce()
{
    double scaling = 64.0 / m_res_x;

    // add buoyancy
    for (int k = 0; k < p_force.y().size(2); ++k)
    {
        for (int i = 0; i < p_force.y().size(0); ++i)
        {
            for (int j = 1; j < p_force.y().size(1) - 1; ++j)
            {
                p_force.y()(i, j, k) += 0.1 * (p_density.x()(i, j - 1, k) + p_density.x()(i, j, k)) / 2.0 * scaling;
            }
        }
    }
}

void FluidApp::addWindForce()
{
    double scaling = 64.0 / m_res_x;

    static double r = 0.0;
    r += 1;

    const double fx = 2e-2 * cos(5e-2 * r) * cos(3e-2 * r) * scaling;

    // add wind
    for (int k = 0; k < p_force.x().size(2); ++k)
    {
        for (int i = 0; i < p_force.x().size(0); ++i)
        {
            for (int j = 0; j < p_force.x().size(1); ++j)
            {
                p_force.x()(i, j, k) += fx;
            }
        }
    }
}

void FluidApp::applyForce()
{
    for (int k = 0; k < p_velocity.x().size(2); ++k)
        for (int i = 0; i < p_velocity.x().size(0); ++i)
            for (int j = 0; j < p_velocity.x().size(1); ++j)
                p_velocity.x()(i, j, k) += m_dt * p_force.x()(i, j, k);

    for (int k = 0; k < p_velocity.y().size(2); ++k)
        for (int i = 0; i < p_velocity.y().size(0); ++i)
            for (int j = 0; j < p_velocity.y().size(1); ++j)
                p_velocity.y()(i, j, k) += m_dt * p_force.y()(i, j, k);

    for (int k = 0; k < p_velocity.z().size(2); ++k)
        for (int i = 0; i < p_velocity.z().size(0); ++i)
            for (int j = 0; j < p_velocity.z().size(1); ++j)
                p_velocity.z()(i, j, k) += m_dt * p_force.z()(i, j, k);
}