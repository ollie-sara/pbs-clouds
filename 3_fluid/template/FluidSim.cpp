#include "../FluidApp.h"

void FluidApp::solvePoisson()
{
    double dx2 = m_dx * m_dx;
    double residual = m_tolerance + 1; // initial residual
    double rho = 1;

    Array3d &p = p_pressure.x();

    for (int it = 0; residual > m_tolerance && it < m_max_iter; ++it)
    {
        for (int z = 1; z < m_res_z - 1; ++z)
        {
            for (int y = 1; y < m_res_y - 1; ++y)
            {
                for (int x = 1; x < m_res_x - 1; ++x)
                {
                    double b = -p_divergence.x()(x, y, z) / m_dt * rho;
                    
                    double p_sum = p(x + 1, y, z) + p(x - 1, y, z) +
                                   p(x, y + 1, z) + p(x, y - 1, z) +
                                   p(x, y, z + 1) + p(x, y, z - 1);

                    p(x, y, z) = (b * dx2 + p_sum) / 6.0;
                }
            }
        }

        residual = 0;
        for (int z = 1; z < m_res_z - 1; ++z)
        {
            for (int y = 1; y < m_res_y - 1; ++y)
            {
                for (int x = 1; x < m_res_x - 1; ++x)
                {
                    double b = -p_divergence.x()(x, y, z) / m_dt * rho;
                    
                    double p_sum = p(x + 1, y, z) + p(x - 1, y, z) +
                                   p(x, y + 1, z) + p(x, y - 1, z) +
                                   p(x, y, z + 1) + p(x, y, z - 1);
                                   
                    double cellResidual = b - (6.0 * p(x, y, z) - p_sum) / dx2;
                    residual += cellResidual * cellResidual;
                }
            }
        }

        residual = sqrt(residual);
        residual /= (m_res_x - 2) * (m_res_y - 2) * (m_res_z - 2);
    }
}

void FluidApp::correctVelocity()
{
    Array3d &p = p_pressure.x();
    Array3d &u = p_velocity.x();
    Array3d &v = p_velocity.y();
    Array3d &w = p_velocity.z();

    for (int z = 1; z < m_res_z - 1; ++z)
        for (int y = 1; y < m_res_y - 1; ++y)
            for (int x = 1; x < m_res_x; ++x)
                u(x, y, z) -= m_dt * (p(x, y, z) - p(x - 1, y, z)) / m_dx;

    for (int z = 1; z < m_res_z - 1; ++z)
        for (int y = 1; y < m_res_y; ++y)
            for (int x = 1; x < m_res_x - 1; ++x)
                v(x, y, z) -= m_dt * (p(x, y, z) - p(x, y - 1, z)) / m_dx;

    for (int z = 1; z < m_res_z; ++z)
        for (int y = 1; y < m_res_y - 1; ++y)
            for (int x = 1; x < m_res_x - 1; ++x)
                w(x, y, z) -= m_dt * (p(x, y, z) - p(x, y, z - 1)) / m_dx;
}

void FluidApp::advectValues()
{
    Array3d d(p_density.x());
    Array3d u(p_velocity.x());
    Array3d v(p_velocity.y());
    Array3d w(p_velocity.z());

    advectDensitySL(u, v, w);
    advectVelocitySL(u, v, w);

    if (m_use_maccormack)
    {
        Array3d d_forward(p_density.x());
        Array3d u_forward(p_velocity.x());
        Array3d v_forward(p_velocity.y());
        Array3d w_forward(p_velocity.z());
        
        MacCormackUpdate(d, d_forward, u, u_forward, v, v_forward, w, w_forward);
        MacCormackClamp(d, d_forward, u, u_forward, v, v_forward, w, w_forward);
    }
}

void FluidApp::advectDensitySL(const Array3d &u, const Array3d &v, const Array3d &w)
{
    Array3d &d = p_density.x();
    Array3d d_tmp(d.size(0), d.size(1), d.size(2));

    for (int z = 1; z < m_res_z - 1; ++z)
    {
        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double last_x_vel = (u(x, y, z) + u(x + 1, y, z)) / 2;
                double last_y_vel = (v(x, y, z) + v(x, y + 1, z)) / 2;
                double last_z_vel = (w(x, y, z) + w(x, y, z + 1)) / 2;

                double last_x = x - m_dt / m_dx * last_x_vel;
                double last_y = y - m_dt / m_dx * last_y_vel;
                double last_z = z - m_dt / m_dx * last_z_vel;

                last_x = std::max(1.0, std::min(last_x, (double)(m_res_x - 2)));
                last_y = std::max(1.0, std::min(last_y, (double)(m_res_y - 2)));
                last_z = std::max(1.0, std::min(last_z, (double)(m_res_z - 2)));

                int x_low = (int)last_x;
                int y_low = (int)last_y;
                int z_low = (int)last_z;
                int x_high = x_low + 1;
                int y_high = y_low + 1;
                int z_high = z_low + 1;

                double x_weight = last_x - x_low;
                double y_weight = last_y - y_low;
                double z_weight = last_z - z_low;

                double c00 = d(x_low, y_low, z_low) * (1 - x_weight) + d(x_high, y_low, z_low) * x_weight;
                double c01 = d(x_low, y_low, z_high) * (1 - x_weight) + d(x_high, y_low, z_high) * x_weight;
                double c10 = d(x_low, y_high, z_low) * (1 - x_weight) + d(x_high, y_high, z_low) * x_weight;
                double c11 = d(x_low, y_high, z_high) * (1 - x_weight) + d(x_high, y_high, z_high) * x_weight;

                double c0 = c00 * (1 - y_weight) + c10 * y_weight;
                double c1 = c01 * (1 - y_weight) + c11 * y_weight;

                d_tmp(x, y, z) = c0 * (1 - z_weight) + c1 * z_weight;
            }
        }
    }
    d = d_tmp;
}

void FluidApp::advectVelocitySL(const Array3d &u, const Array3d &v, const Array3d &w)
{
    Array3d &u_in = p_velocity.x();
    Array3d &v_in = p_velocity.y();
    Array3d &w_in = p_velocity.z();

    Array3d u_tmp(u_in.size(0), u_in.size(1), u_in.size(2));
    Array3d v_tmp(v_in.size(0), v_in.size(1), v_in.size(2));
    Array3d w_tmp(w_in.size(0), w_in.size(1), w_in.size(2));

    // Advect u
    for (int z = 1; z < m_res_z - 1; ++z)
    {
        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x; ++x)
            {
                double last_x_vel = u(x, y, z);
                double last_y_vel = (v(x, y, z) + v(x - 1, y, z) + v(x - 1, y + 1, z) + v(x, y + 1, z)) / 4;
                double last_z_vel = (w(x, y, z) + w(x - 1, y, z) + w(x - 1, y, z + 1) + w(x, y, z + 1)) / 4;

                double last_x = x - m_dt / m_dx * last_x_vel;
                double last_y = y - m_dt / m_dx * last_y_vel;
                double last_z = z - m_dt / m_dx * last_z_vel;

                last_x = std::max(1.5, std::min(last_x, m_res_x - 1.5));
                last_y = std::max(1.5, std::min(last_y, m_res_y - 2.5));
                last_z = std::max(1.5, std::min(last_z, m_res_z - 2.5));

                int x_low = (int)last_x; 
                int y_low = (int)last_y; 
                int z_low = (int)last_z;
                int x_high = x_low + 1; 
                int y_high = y_low + 1; 
                int z_high = z_low + 1;
                double xw = last_x - x_low; 
                double yw = last_y - y_low; 
                double zw = last_z - z_low;

                double c00 = u(x_low, y_low, z_low) * (1 - xw) + u(x_high, y_low, z_low) * xw;
                double c01 = u(x_low, y_low, z_high) * (1 - xw) + u(x_high, y_low, z_high) * xw;
                double c10 = u(x_low, y_high, z_low) * (1 - xw) + u(x_high, y_high, z_low) * xw;
                double c11 = u(x_low, y_high, z_high) * (1 - xw) + u(x_high, y_high, z_high) * xw;
                double c0 = c00 * (1 - yw) + c10 * yw;
                double c1 = c01 * (1 - yw) + c11 * yw;
                u_tmp(x, y, z) = c0 * (1 - zw) + c1 * zw;
            }
        }
    }

    // Advect v
    for (int z = 1; z < m_res_z - 1; ++z)
    {
        for (int y = 1; y < m_res_y; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double last_x_vel = (u(x, y, z) + u(x + 1, y, z) + u(x+1, y - 1, z) + u(x, y - 1, z)) / 4;
                double last_y_vel = v(x, y, z);
                double last_z_vel = (w(x, y, z) + w(x, y - 1, z) + w(x, y, z + 1) + w(x, y - 1, z + 1)) / 4;

                double last_x = x - m_dt / m_dx * last_x_vel;
                double last_y = y - m_dt / m_dx * last_y_vel;
                double last_z = z - m_dt / m_dx * last_z_vel;

                last_x = std::max(1.5, std::min(last_x, m_res_x - 2.5));
                last_y = std::max(1.5, std::min(last_y, m_res_y - 1.5));
                last_z = std::max(1.5, std::min(last_z, m_res_z - 2.5));

                int x_low = (int)last_x; 
                int y_low = (int)last_y; 
                int z_low = (int)last_z;
                int x_high = x_low + 1; 
                int y_high = y_low + 1; 
                int z_high = z_low + 1;
                double xw = last_x - x_low; 
                double yw = last_y - y_low; 
                double zw = last_z - z_low;

                double c00 = v(x_low, y_low, z_low) * (1 - xw) + v(x_high, y_low, z_low) * xw;
                double c01 = v(x_low, y_low, z_high) * (1 - xw) + v(x_high, y_low, z_high) * xw;
                double c10 = v(x_low, y_high, z_low) * (1 - xw) + v(x_high, y_high, z_low) * xw;
                double c11 = v(x_low, y_high, z_high) * (1 - xw) + v(x_high, y_high, z_high) * xw;
                double c0 = c00 * (1 - yw) + c10 * yw;
                double c1 = c01 * (1 - yw) + c11 * yw;
                v_tmp(x, y, z) = c0 * (1 - zw) + c1 * zw;
            }
        }
    }

    // Advect w
    for (int z = 1; z < m_res_z; ++z)
    {
        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double last_x_vel = (u(x, y, z) + u(x + 1, y, z) + u(x + 1, y, z - 1) + u(x, y, z - 1)) / 4;
                double last_y_vel = (v(x, y, z) + v(x, y + 1, z) + v(x, y + 1, z - 1) + v(x, y, z - 1)) / 4;
                double last_z_vel = w(x, y, z);

                double last_x = x - m_dt / m_dx * last_x_vel;
                double last_y = y - m_dt / m_dx * last_y_vel;
                double last_z = z - m_dt / m_dx * last_z_vel;

                last_x = std::max(1.5, std::min(last_x, m_res_x - 2.5));
                last_y = std::max(1.5, std::min(last_y, m_res_y - 2.5));
                last_z = std::max(1.5, std::min(last_z, m_res_z - 1.5));

                int x_low = (int)last_x; 
                int y_low = (int)last_y; 
                int z_low = (int)last_z;
                int x_high = x_low + 1; 
                int y_high = y_low + 1; 
                int z_high = z_low + 1;
                double xw = last_x - x_low; 
                double yw = last_y - y_low; 
                double zw = last_z - z_low;

                double c00 = w(x_low, y_low, z_low) * (1 - xw) + w(x_high, y_low, z_low) * xw;
                double c01 = w(x_low, y_low, z_high) * (1 - xw) + w(x_high, y_low, z_high) * xw;
                double c10 = w(x_low, y_high, z_low) * (1 - xw) + w(x_high, y_high, z_low) * xw;
                double c11 = w(x_low, y_high, z_high) * (1 - xw) + w(x_high, y_high, z_high) * xw;
                double c0 = c00 * (1 - yw) + c10 * yw;
                double c1 = c01 * (1 - yw) + c11 * yw;
                w_tmp(x, y, z) = c0 * (1 - zw) + c1 * zw;
            }
        }
    }

    u_in = u_tmp;
    v_in = v_tmp;
    w_in = w_tmp;
}

void FluidApp::MacCormackUpdate(const Array3d &d, const Array3d &d_forward, const Array3d &u, const Array3d &u_forward, const Array3d &v, const Array3d &v_forward, const Array3d &w, const Array3d &w_forward)
{
    m_dt *= -1;
    advectDensitySL(u, v, w);
    advectVelocitySL(u, v, w);

    Array3d d_backward(p_density.x());
    Array3d u_backward(p_velocity.x());
    Array3d v_backward(p_velocity.y());
    Array3d w_backward(p_velocity.z());
    m_dt *= -1;

    Array3d d_tmp(d_forward);
    Array3d u_tmp(u_forward);
    Array3d v_tmp(v_forward);
    Array3d w_tmp(w_forward);

    for (int z = 1; z < m_res_z - 1; ++z)
        for (int y = 1; y < m_res_y - 1; ++y)
            for (int x = 1; x < m_res_x - 1; ++x)
                d_tmp(x, y, z) += 0.5 * (d(x, y, z) - d_backward(x, y, z));

    for (int z = 1; z < m_res_z - 1; ++z)
        for (int y = 1; y < m_res_y - 1; ++y)
            for (int x = 1; x < m_res_x; ++x)
                u_tmp(x, y, z) += 0.5 * (u(x, y, z) - u_backward(x, y, z));

    for (int z = 1; z < m_res_z - 1; ++z)
        for (int y = 1; y < m_res_y; ++y)
            for (int x = 1; x < m_res_x - 1; ++x)
                v_tmp(x, y, z) += 0.5 * (v(x, y, z) - v_backward(x, y, z));

    for (int z = 1; z < m_res_z; ++z)
        for (int y = 1; y < m_res_y - 1; ++y)
            for (int x = 1; x < m_res_x - 1; ++x)
                w_tmp(x, y, z) += 0.5 * (w(x, y, z) - w_backward(x, y, z));

    p_density.x() = d_tmp;
    p_velocity.x() = u_tmp;
    p_velocity.y() = v_tmp;
    p_velocity.z() = w_tmp;
}

void FluidApp::MacCormackClamp(const Array3d &d, const Array3d &d_forward, const Array3d &u, const Array3d &u_forward, const Array3d &v, const Array3d &v_forward, const Array3d &w, const Array3d &w_forward)
{
    Array3d d_tmp(p_density.x());
    Array3d u_tmp(p_velocity.x());
    Array3d v_tmp(p_velocity.y());
    Array3d w_tmp(p_velocity.z());

    // Clamp density
    for (int z = 1; z < m_res_z - 1; ++z)
    {
        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double last_x_vel = (u(x, y, z) + u(x + 1, y, z)) / 2;
                double last_y_vel = (v(x, y, z) + v(x, y + 1, z)) / 2;
                double last_z_vel = (w(x, y, z) + w(x, y, z + 1)) / 2;

                double last_x = x - m_dt / m_dx * last_x_vel;
                double last_y = y - m_dt / m_dx * last_y_vel;
                double last_z = z - m_dt / m_dx * last_z_vel;

                last_x = std::max(1.0, std::min(last_x, (double)(m_res_x - 2)));
                last_y = std::max(1.0, std::min(last_y, (double)(m_res_y - 2)));
                last_z = std::max(1.0, std::min(last_z, (double)(m_res_z - 2)));

                int x_low = (int)last_x; 
                int y_low = (int)last_y; 
                int z_low = (int)last_z;
                
                double d_min = 1e10;
                double d_max = -1e10;

                for(int kz=0; kz<2; ++kz)
                    for(int ky=0; ky<2; ++ky)
                        for(int kx=0; kx<2; ++kx) {
                            double val = d(x_low+kx, y_low+ky, z_low+kz);
                            d_min = std::min(d_min, val);
                            d_max = std::max(d_max, val);
                        }

                d_tmp(x, y, z) = std::max(d_min, std::min(d_max, d_tmp(x, y, z)));
            }
        }
    }
    
    // Clamp u
    for (int z = 1; z < m_res_z - 1; ++z)
    {
        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x; ++x)
            {
                double last_x_vel = u(x, y, z);
                double last_y_vel = (v(x, y, z) + v(x - 1, y, z) + v(x, y + 1, z) + v(x - 1, y + 1, z)) / 4;
                double last_z_vel = (w(x, y, z) + w(x - 1, y, z) + w(x, y, z + 1) + w(x - 1, y, z + 1)) / 4;

                double last_x = x - m_dt / m_dx * last_x_vel;
                double last_y = y - m_dt / m_dx * last_y_vel;
                double last_z = z - m_dt / m_dx * last_z_vel;

                last_x = std::max(1.5, std::min(last_x, m_res_x - 1.5));
                last_y = std::max(1.5, std::min(last_y, m_res_y - 2.5));
                last_z = std::max(1.5, std::min(last_z, m_res_z - 2.5));

                int x_low = (int)last_x; 
                int y_low = (int)last_y; 
                int z_low = (int)last_z;
                
                double u_min = 1e10;
                double u_max = -1e10;

                for(int kz=0; kz<2; ++kz)
                    for(int ky=0; ky<2; ++ky)
                        for(int kx=0; kx<2; ++kx) {
                            double val = u(x_low+kx, y_low+ky, z_low+kz);
                            u_min = std::min(u_min, val);
                            u_max = std::max(u_max, val);
                        }

                u_tmp(x, y, z) = std::max(u_min, std::min(u_max, u_tmp(x, y, z)));
            }
        }
    }

    // Clamp v
    for (int z = 1; z < m_res_z - 1; ++z)
    {
        for (int y = 1; y < m_res_y; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double last_x_vel = (u(x, y, z) + u(x + 1, y, z) + u(x, y - 1, z) + u(x + 1, y - 1, z)) / 4;
                double last_y_vel = v(x, y, z);
                double last_z_vel = (w(x, y, z) + w(x, y - 1, z) + w(x, y, z + 1) + w(x, y - 1, z + 1)) / 4;

                double last_x = x - m_dt / m_dx * last_x_vel;
                double last_y = y - m_dt / m_dx * last_y_vel;
                double last_z = z - m_dt / m_dx * last_z_vel;

                last_x = std::max(1.5, std::min(last_x, m_res_x - 2.5));
                last_y = std::max(1.5, std::min(last_y, m_res_y - 1.5));
                last_z = std::max(1.5, std::min(last_z, m_res_z - 2.5));

                int x_low = (int)last_x; int y_low = (int)last_y; int z_low = (int)last_z;
                
                double v_min = 1e10;
                double v_max = -1e10;

                for(int kz=0; kz<=1; ++kz)
                    for(int ky=0; ky<=1; ++ky)
                        for(int kx=0; kx<=1; ++kx) {
                            double val = v(x_low+kx, y_low+ky, z_low+kz);
                            v_min = std::min(v_min, val);
                            v_max = std::max(v_max, val);
                        }

                v_tmp(x, y, z) = std::max(v_min, std::min(v_max, v_tmp(x, y, z)));
            }
        }
    }

    // Clamp w
    for (int z = 1; z < m_res_z; ++z)
    {
        for (int y = 1; y < m_res_y - 1; ++y)
        {
            for (int x = 1; x < m_res_x - 1; ++x)
            {
                double last_x_vel = (u(x, y, z) + u(x + 1, y, z) + u(x, y, z - 1) + u(x + 1, y, z - 1)) / 4;
                double last_y_vel = (v(x, y, z) + v(x, y + 1, z) + v(x, y, z - 1) + v(x, y + 1, z - 1)) / 4;
                double last_z_vel = w(x, y, z);

                double last_x = x - last_x_vel * m_dt / m_dx;
                double last_y = y - last_y_vel * m_dt / m_dx;
                double last_z = z - last_z_vel * m_dt / m_dx;

                last_x = std::max(1.5, std::min(last_x, m_res_x - 2.5));
                last_y = std::max(1.5, std::min(last_y, m_res_y - 2.5));
                last_z = std::max(1.5, std::min(last_z, m_res_z - 1.5));

                int x_low = (int)last_x; 
                int y_low = (int)last_y; 
                int z_low = (int)last_z;
                
                double w_min = 1e10;
                double w_max = -1e10;

                for(int kz=0; kz<2; ++kz)
                    for(int ky=0; ky<2; ++ky)
                        for(int kx=0; kx<2; ++kx) {
                            double val = w(x_low+kx, y_low+ky, z_low+kz);
                            w_min = std::min(w_min, val);
                            w_max = std::max(w_max, val);
                        }

                w_tmp(x, y, z) = std::max(w_min, std::min(w_max, w_tmp(x, y, z)));
            }
        }
    }

    p_density.x() = d_tmp;
    p_velocity.x() = u_tmp;
    p_velocity.y() = v_tmp;
    p_velocity.z() = w_tmp;
}