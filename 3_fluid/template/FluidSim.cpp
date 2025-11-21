#include "../FluidApp.h"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"

void FluidApp::solvePoisson()
{
    double dx2 = m_dx * m_dx;
    double residual = m_tolerance + 1.0; // initialize > tolerance
    double rho = 1.0;

    Array2d &p = p_pressure.x();

    for (int it = 0; residual > m_tolerance && it < m_max_iter; ++it)
    {
        // --- Gauss–Seidel iteration ---
        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double b = p_divergence.x()(x, y) / m_dt * rho;

                // Update pressure using 5-point stencil
                p(x, y) = 0.25 * (
                    p(x + 1, y) +
                    p(x - 1, y) +
                    p(x, y + 1) +
                    p(x, y - 1) -
                    b * dx2
                );
            }
        }

        // --- Compute residual (L2-norm) ---
        residual = 0.0;

        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double b = -p_divergence.x()(x, y) / m_dt * rho;

                // Discrete Laplacian of current pressure
                double laplaceP = (p(x + 1, y) + p(x - 1, y) +
                                   p(x, y + 1) + p(x, y - 1) -
                                   4.0 * p(x, y)) / dx2;

                // Residual at this cell (how far we are from satisfying ∇²p = b)
                double cellResidual = laplaceP - b;

                residual += cellResidual * cellResidual;
            }
        }

        // Convert to L2-norm per cell
        residual = sqrt(residual);
        residual /= (m_res_x - 2) * (m_res_y - 2);

        //std::cout << "Pressure solver: iter=" << it << ", res=" << residual << std::endl;
    }
}

void FluidApp::correctVelocity()
{
    Array2d &p = p_pressure.x();
    Array2d &u = p_velocity.x();
    Array2d &v = p_velocity.y();

    double rho = 1.0; // if constant density
    double invRho = 1.0 / rho;

    // Correct horizontal velocity (u)
    for (int y = 1; y < m_res_y - 1; ++y)
    {
        for (int x = 1; x < m_res_x; ++x) // note: x goes to m_res_x, not -1
        {
            double dpdx = (p(x, y) - p(x - 1, y)) / m_dx;
            u(x, y) -= m_dt * invRho * dpdx;
        }
    }

    // Correct vertical velocity (v)
    for (int y = 1; y < m_res_y; ++y) // note: y goes to m_res_y
    {
        for (int x = 1; x < m_res_x - 1; ++x)
        {
            double dpdy = (p(x, y) - p(x, y - 1)) / m_dx; // assuming dx = dy
            v(x, y) -= m_dt * invRho * dpdy;
        }
    }
}

void FluidApp::advectValues()
{
    // store original values
    Array2d d(p_density.x());
    Array2d u(p_velocity.x());
    Array2d v(p_velocity.y());
    // move forward
    advectDensitySL(u, v);
    advectVelocitySL(u, v);


    // ADDITION: Decreasing density with height --> modeling fall in temperature as water vapor rises 
    double k_h = 0.4;
    double factor;

    for (int y = 1; y < m_res_y - 1; ++y)
    {
        double height = y * m_dy;
        factor = exp(-k_h * height * m_dt);
        

        for (int x = 1; x < m_res_x - 1; ++x)
        {
            p_density.x()(x, y) *= factor;
            if (d(x, y) < 0.0) p_density.x()(x, y) = 0.0; 
            
        }
    }


    
    if (m_use_maccormack)
    {
        // store forward advection
        Array2d d_forward(p_density.x());
        Array2d u_forward(p_velocity.x());
        Array2d v_forward(p_velocity.y());
        MacCormackUpdate(d, d_forward, u, u_forward, v, v_forward);
        MacCormackClamp(d, d_forward, u, u_forward, v, v_forward);
    }
}

void FluidApp::advectDensitySL(const Array2d &u, const Array2d &v)
{
    Array2d &d = p_density.x();
    Array2d d_tmp(d.size(0), d.size(1));

    for (int y = 1; y < m_res_y - 1; ++y)
    {
        for (int x = 1; x < m_res_x - 1; ++x)
        {
            // Get velocity at this cell (centered)
            double last_x_velocity = 0.5 * (u(x, y) + u(x + 1, y));
            double last_y_velocity = 0.5 * (v(x, y) + v(x, y + 1));

            // Backtrace
            double last_x = x - m_dt * last_x_velocity / m_dx;
            double last_y = y - m_dt * last_y_velocity / m_dx;

            // Clamp to interior
            last_x = std::max(1.0, std::min(last_x, m_res_x - 2.0));
            last_y = std::max(1.0, std::min(last_y, m_res_y - 2.0));

            int x_low = (int)last_x;
            int y_low = (int)last_y;
            int x_high = x_low + 1;
            int y_high = y_low + 1;

            double x_weight = last_x - x_low;
            double y_weight = last_y - y_low;

            // Bilinear interpolation
            d_tmp(x, y) =
                (1 - x_weight) * (1 - y_weight) * d(x_low, y_low) +
                x_weight * (1 - y_weight) * d(x_high, y_low) +
                (1 - x_weight) * y_weight * d(x_low, y_high) +
                x_weight * y_weight * d(x_high, y_high);
        }
    }

    d = d_tmp;
}


void FluidApp::advectVelocitySL(const Array2d &u, const Array2d &v)
{
    Array2d &u_in = p_velocity.x();
    Array2d &v_in = p_velocity.y();

    Array2d u_tmp(u_in.size(0), u_in.size(1));
    Array2d v_tmp(v_in.size(0), v_in.size(1));

    // Velocities (u), MAC grid
    for (int y = 1; y < m_res_y - 1; ++y)
{
    for (int x = 1; x < m_res_x; ++x)
    {
        double last_x_velocity = u(x, y);
        double last_y_velocity = 0.25 * (v(x-1, y) + v(x, y) + v(x-1, y+1) + v(x, y+1));

        double last_x = x - m_dt * last_x_velocity / m_dx;
        double last_y = y - m_dt * last_y_velocity / m_dx;

        last_x = std::max(1.5, std::min(last_x, m_res_x - 1.5));
        last_y = std::max(1.5, std::min(last_y, m_res_y - 2.5));

        int x_low = (int)last_x;
        int y_low = (int)last_y;
        int x_high = x_low + 1;
        int y_high = y_low + 1;

        double x_weight = last_x - x_low;
        double y_weight = last_y - y_low;

        u_tmp(x, y) =
            (1 - x_weight) * (1 - y_weight) * u_in(x_low, y_low) +
            x_weight * (1 - y_weight) * u_in(x_high, y_low) +
            (1 - x_weight) * y_weight * u_in(x_low, y_high) +
            x_weight * y_weight * u_in(x_high, y_high);
    }
}

// Advect v (similar, staggered in y)
for (int y = 1; y < m_res_y; ++y)
{
    for (int x = 1; x < m_res_x - 1; ++x)
    {
        double last_x_velocity = 0.25 * (u(x, y-1) + u(x+1, y-1) + u(x, y) + u(x+1, y));
        double last_y_velocity = v(x, y);

        double last_x = x - m_dt * last_x_velocity / m_dx;
        double last_y = y - m_dt * last_y_velocity / m_dx;

        last_x = std::max(1.5, std::min(last_x, m_res_x - 2.5));
        last_y = std::max(1.5, std::min(last_y, m_res_y - 1.5));

        int x_low = (int)last_x;
        int y_low = (int)last_y;
        int x_high = x_low + 1;
        int y_high = y_low + 1;

        double x_weight = last_x - x_low;
        double y_weight = last_y - y_low;

        v_tmp(x, y) =
            (1 - x_weight) * (1 - y_weight) * v_in(x_low, y_low) +
            x_weight * (1 - y_weight) * v_in(x_high, y_low) +
            (1 - x_weight) * y_weight * v_in(x_low, y_high) +
            x_weight * y_weight * v_in(x_high, y_high);
    }
}

u_in = u_tmp;
v_in = v_tmp;
}

void FluidApp::MacCormackUpdate(const Array2d &d, const Array2d &d_forward, const Array2d &u, const Array2d &u_forward, const Array2d &v, const Array2d &v_forward)
{
    // move backward
    m_dt *= -1;
    advectDensitySL(u, v);
    advectVelocitySL(u, v);

    // store backward advection
    Array2d d_backward(p_density.x());
    Array2d u_backward(p_velocity.x());
    Array2d v_backward(p_velocity.y());
    m_dt *= -1;

    Array2d d_tmp(d_forward);
    Array2d u_tmp(u_forward);
    Array2d v_tmp(v_forward);
    // MacCormack Update
    for (int y = 1; y < m_res_y - 1; ++y)
        for (int x = 1; x < m_res_x - 1; ++x)
            // TODO: update d
            d_tmp(x, y) = d_tmp(x, y);

    for (int y = 1; y < m_res_y - 1; ++y)
        for (int x = 1; x < m_res_x; ++x)
            // TODO: update u
            u_tmp(x, y) = u_tmp(x, y);

    for (int y = 1; y < m_res_y; ++y)
        for (int x = 1; x < m_res_x - 1; ++x)
            // TODO: update v
            v_tmp(x, y) = v_tmp(x, y);

    p_density.x() = d_tmp;
    p_velocity.x() = u_tmp;
    p_velocity.y() = v_tmp;
}

void FluidApp::MacCormackClamp(const Array2d &d, const Array2d &d_forward, const Array2d &u, const Array2d &u_forward, const Array2d &v, const Array2d &v_forward)
{
    Array2d d_tmp(p_density.x());
    Array2d u_tmp(p_velocity.x());
    Array2d v_tmp(p_velocity.y());
    // Clamp density
    for (int y = 1; y < m_res_y - 1; ++y)
    {
        for (int x = 1; x < m_res_x - 1; ++x)
        {
            // TODO: Compute the velocity
            double last_x_velocity = 0.;
            double last_y_velocity = 0.;

            // TODO: Find the last position of the particle (in grid coordinates)
            double last_x = 0.;
            double last_y = 0.;

            // Make sure the coordinates are inside the boundaries
            // Densities are known between 1 and res-2
            if (last_x < 1)
                last_x = 1;
            if (last_y < 1)
                last_y = 1;
            if (last_x > m_res_x - 2)
                last_x = m_res_x - 2;
            if (last_y > m_res_y - 2)
                last_y = m_res_y - 2;

            // Determine corners for bilinear interpolation
            int x_low = (int)last_x;
            int y_low = (int)last_y;
            int x_high = x_low + 1;
            int y_high = y_low + 1;

            double d_min = 1e10;
            double d_max = -1e10;

            d_min = std::min(d(x_low, y_low), d_min);
            d_min = std::min(d(x_low, y_high), d_min);
            d_min = std::min(d(x_high, y_low), d_min);
            d_min = std::min(d(x_high, y_high), d_min);

            d_max = std::max(d(x_low, y_low), d_max);
            d_max = std::max(d(x_low, y_high), d_max);
            d_max = std::max(d(x_high, y_low), d_max);
            d_max = std::max(d(x_high, y_high), d_max);

            // TODO: clamp d
            d_tmp(x, y) = d_tmp(x, y);
        }
    }

    // Clamp velocities (u), MAC grid
    for (int y = 1; y < m_res_y - 1; ++y)
    {
        for (int x = 1; x < m_res_x; ++x)
        {
            // TODO: Compute the velocity
            double last_x_velocity = 0.;
            double last_y_velocity = 0.;

            // TODO: Find the last position of the particle (in grid coordinates)
            double last_x = 0.;
            double last_y = 0.;

            // Make sure the coordinates are inside the boundaries
            // Being conservative, one can say that the velocities are known between 1.5 and res-2.5
            // (the MAC grid is inside the known densities, which are between 1 and res - 2)
            if (last_x < 1.5)
                last_x = 1.5;
            if (last_y < 1.5)
                last_y = 1.5;
            if (last_x > m_res_x - 1.5)
                last_x = m_res_x - 1.5;
            if (last_y > m_res_y - 2.5)
                last_y = m_res_y - 2.5;

            // Determine corners for bilinear interpolation
            int x_low = (int)last_x;
            int y_low = (int)last_y;
            int x_high = x_low + 1;
            int y_high = y_low + 1;

            double u_min = 1e10;
            double u_max = -1e10;

            u_min = std::min(u(x_low, y_low), u_min);
            u_min = std::min(u(x_low, y_high), u_min);
            u_min = std::min(u(x_high, y_low), u_min);
            u_min = std::min(u(x_high, y_high), u_min);

            u_max = std::max(u(x_low, y_low), u_max);
            u_max = std::max(u(x_low, y_high), u_max);
            u_max = std::max(u(x_high, y_low), u_max);
            u_max = std::max(u(x_high, y_high), u_max);

            // TODO: clamp u
            u_tmp(x, y) = u_tmp(x, y);
        }
    }

    // Clamp velocities (v), MAC grid
    for (int y = 1; y < m_res_y; ++y)
    {
        for (int x = 1; x < m_res_x - 1; ++x)
        {
            // TODO: Compute the velocity
            double last_x_velocity = 0.;
            double last_y_velocity = 0.;

            // TODO: Find the last position of the particle (in grid coordinates)
            double last_x = 0.;
            double last_y = 0.;

            // Make sure the coordinates are inside the boundaries
            // Being conservative, one can say that the velocities are known between 1.5 and res-2.5
            // (the MAC grid is inside the known densities, which are between 1 and res - 2)
            if (last_x < 1.5)
                last_x = 1.5;
            if (last_y < 1.5)
                last_y = 1.5;
            if (last_x > m_res_x - 2.5)
                last_x = m_res_x - 2.5;
            if (last_y > m_res_y - 1.5)
                last_y = m_res_y - 1.5;

            // Determine corners for bilinear interpolation
            double x_low = (int)last_x;
            double y_low = (int)last_y;
            double x_high = x_low + 1;
            double y_high = y_low + 1;

            double v_min = 1e10;
            double v_max = -1e10;

            v_min = std::min(v(x_low, y_low), v_min);
            v_min = std::min(v(x_low, y_high), v_min);
            v_min = std::min(v(x_high, y_low), v_min);
            v_min = std::min(v(x_high, y_high), v_min);

            v_max = std::max(v(x_low, y_low), v_max);
            v_max = std::max(v(x_low, y_high), v_max);
            v_max = std::max(v(x_high, y_low), v_max);
            v_max = std::max(v(x_high, y_high), v_max);

            // TODO: clamp v
            v_tmp(x, y) = v_tmp(x, y);
        }
    }

    p_density.x() = d_tmp;
    p_velocity.x() = u_tmp;
    p_velocity.y() = v_tmp;
}

#pragma GCC diagnostic pop