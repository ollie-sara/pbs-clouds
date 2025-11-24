#ifndef MACGRID3_H
#define MACGRID3_H

#include <igl/colormap.h>
#include <Eigen/Core>
#include "Array3T.h"

class MACGrid3
{
public:
    MACGrid3() {}

    MACGrid3(int res_x, int res_y, int res_z, double dx)
    {
        m_res_x = res_x;
        m_res_y = res_y;
        m_res_z = res_z;
        m_dx = dx;

        m_x = Array3d(res_x + 1, res_y, res_z);
        m_y = Array3d(res_x, res_y + 1, res_z);
        m_z = Array3d(res_x, res_y, res_z + 1);
        
        buildGrid();
    }

    Array3d &x() { return m_x; }
    Array3d &y() { return m_y; }
    Array3d &z() { return m_z; }

    const Eigen::MatrixXd &s() { return m_start; }
    const Eigen::MatrixXd &e() { return m_end; }
    const Eigen::MatrixXd &vs() { return m_vs; }
    const Eigen::MatrixXd &ve() { return m_ve; }
    const Eigen::MatrixXd &vc() { return m_vc; }

    // Builds a grid wireframe for the middle Z-slice
    void buildGrid()
    {
        int num_edges = 2 * m_res_x * m_res_y + m_res_x + m_res_y;
        m_start = Eigen::MatrixXd(num_edges, 3);
        m_end = Eigen::MatrixXd(num_edges, 3);

        // Position the slice in the middle of the volume
        double z_pos = (m_res_z / 2) * m_dx;

        int i = 0;
        for (int y = 0; y <= m_res_y; ++y)
            for (int x = 0; x <= m_res_x; ++x)
            {
                if (x < m_res_x)
                {
                    m_start.row(i) = Eigen::RowVector3d(x, y, 0) * m_dx;
                    m_end.row(i) = Eigen::RowVector3d(x + 1, y, 0) * m_dx;
                    
                    m_start.row(i)[2] += z_pos;
                    m_end.row(i)[2] += z_pos;
                    i++;
                }
                if (y < m_res_y)
                {
                    m_start.row(i) = Eigen::RowVector3d(x, y, 0) * m_dx;
                    m_end.row(i) = Eigen::RowVector3d(x, y + 1, 0) * m_dx;

                    m_start.row(i)[2] += z_pos;
                    m_end.row(i)[2] += z_pos;
                    i++;
                }
            }
    }

    // Updates velocity vectors for the middle Z-slice
    void updateEdges(double scale = 1)
    {
        int num_edges = (m_res_x + 1) * m_res_y + m_res_x * (m_res_y + 1) + m_res_x * m_res_y;
        if (m_vs.rows() == 0)
        {
            m_vs = Eigen::MatrixXd(num_edges, 3);
            m_ve = Eigen::MatrixXd(num_edges, 3);
            m_vc = Eigen::MatrixXd(num_edges, 3);
        }

        int z_idx = m_res_z / 2;
        double z_pos = z_idx * m_dx;

        int i = 0;
        for (int y = 0; y <= m_res_y; ++y)
        {
            for (int x = 0; x <= m_res_x; ++x)
            {
                if (y < m_res_y)
                {
                    m_vc.row(i) = Eigen::RowVector3d(1, 0, 0);
                    
                    Eigen::RowVector3d start = Eigen::RowVector3d(x, y + 0.5, 0) * m_dx;
                    start[2] += z_pos;
                    m_vs.row(i) = start;

                    Eigen::RowVector3d end = Eigen::RowVector3d(x + m_x(x, y, z_idx) * scale, y + 0.5, 0) * m_dx;
                    end[2] += z_pos;
                    m_ve.row(i++) = end;
                }

                if (x < m_res_x)
                {
                    m_vc.row(i) = Eigen::RowVector3d(0, 0, 1);
                    
                    Eigen::RowVector3d start = Eigen::RowVector3d(x + 0.5, y, 0) * m_dx;
                    start[2] += z_pos;
                    m_vs.row(i) = start;

                    Eigen::RowVector3d end = Eigen::RowVector3d(x + 0.5, y + m_y(x, y, z_idx) * scale, 0) * m_dx;
                    end[2] += z_pos;
                    m_ve.row(i++) = end;
                }

                if (y < m_res_y && x < m_res_x)
                {
                    double vx = (m_x(x, y, z_idx) + m_x(x + 1, y, z_idx)) * 0.5;
                    double vy = (m_y(x, y, z_idx) + m_y(x, y + 1, z_idx)) * 0.5;

                    m_vc.row(i) = Eigen::RowVector3d(0, 1, 0);

                    Eigen::RowVector3d start = Eigen::RowVector3d(x + 0.5, y + 0.5, 0) * m_dx;
                    start[2] += z_pos;
                    m_vs.row(i) = start;

                    Eigen::RowVector3d end = Eigen::RowVector3d(x + 0.5 + vx * scale, y + 0.5 + vy * scale, 0) * m_dx;
                    end[2] += z_pos;
                    m_ve.row(i++) = end;
                }
            }
        }
    }

    void reset()
    {
        m_x.zero();
        m_y.zero();
        m_z.zero();
    }

    inline int getResolutionX() const { return m_res_x; }
    inline int getResolutionY() const { return m_res_y; }
    inline int getResolutionZ() const { return m_res_z; }
    inline double getGridSpacing() const { return m_dx; }

protected:
    int m_res_x, m_res_y, m_res_z;
    double m_dx;
    Array3d m_x;
    Array3d m_y;
    Array3d m_z;
    Eigen::MatrixXd m_start;
    Eigen::MatrixXd m_end;
    Eigen::MatrixXd m_vs;
    Eigen::MatrixXd m_ve;
    Eigen::MatrixXd m_vc;
};

#endif // MACGRID3_H