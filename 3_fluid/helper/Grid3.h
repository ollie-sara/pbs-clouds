#ifndef GRID3_H
#define GRID3_H

#include <igl/colormap.h>
#include <Eigen/Core>
#include <vector>
#include "Array3T.h"

class Grid3
{
public:
    Grid3() {}

    Grid3(int res_x, int res_y, int res_z, double dx)
    {
        m_res_x = res_x;
        m_res_y = res_y;
        m_res_z = res_z;
        m_dx = dx;
        m_x = Array3d(res_x, res_y, res_z);
        
        buildMesh();
    }

    Array3d &x() { return m_x; }

    const Array3d &x() const { return m_x; }

    // Builds a 2D plane mesh for visualizing a slice of the 3D volume
    void buildMesh()
    {
        int num_vertices = (m_res_x + 1) * (m_res_y + 1);
        int num_faces = m_res_x * m_res_y * 2; // 2 triangles per cell

        m_V = Eigen::MatrixXd(num_vertices, 3);
        m_F = Eigen::MatrixXi(num_faces, 3);

        // We position the mesh at the physical middle of the Z-axis
        double z_pos = (m_res_z / 2) * m_dx;

        int i = 0;
        for (int y = 0; y <= m_res_y; ++y)
        {
            for (int x = 0; x <= m_res_x; ++x)
            {
                m_V.row(i++) = Eigen::RowVector3d(x * m_dx, y * m_dx, z_pos);
            }
        }

        i = 0;
        for (int y = 0; y < m_res_y; ++y)
        {
            for (int x = 0; x < m_res_x; ++x)
            {
                int vid = y * (m_res_x + 1) + x;
                int vid_right = vid + 1;
                int vid_right_up = vid_right + (m_res_x + 1);
                int vid_up = vid + (m_res_x + 1);
                
                m_F.row(i++) = Eigen::RowVector3i(vid, vid_right, vid_right_up);
                m_F.row(i++) = Eigen::RowVector3i(vid, vid_right_up, vid_up);
            }
        }
    }

    void reset()
    {
        m_x.zero();
    }

    void applySource(double xmin, double xmax, double ymin, double ymax, double zmin, double zmax)
    {
        int i_zmin = (int)(zmin * m_res_z);
        int i_zmax = (int)(zmax * m_res_z);
        int i_ymin = (int)(ymin * m_res_y);
        int i_ymax = (int)(ymax * m_res_y);
        int i_xmin = (int)(xmin * m_res_x);
        int i_xmax = (int)(xmax * m_res_x);

        i_zmin = std::max(0, i_zmin); i_zmax = std::min(m_res_z, i_zmax);
        i_ymin = std::max(0, i_ymin); i_ymax = std::min(m_res_y, i_ymax);
        i_xmin = std::max(0, i_xmin); i_xmax = std::min(m_res_x, i_xmax);

        for (int z = i_zmin; z < i_zmax; z++)
        {
            for (int y = i_ymin; y < i_ymax; y++)
            {
                for (int x = i_xmin; x < i_xmax; x++)
                {
                    m_x(x, y, z) = 1.0;
                }
            }
        }
    }

    void getMesh(Eigen::MatrixXd &V, Eigen::MatrixXi &F) const
    {
        V = m_V;
        F = m_F;
    }

    void getVolumetricPoints(Eigen::MatrixXd &V, Eigen::MatrixXd &C, double threshold = 0.25) const
    {
        std::vector<Eigen::RowVector3d> points;
        std::vector<double> values;

        for (int z = 0; z < m_res_z; ++z)
        {
            for (int y = 0; y < m_res_y; ++y)
            {
                for (int x = 0; x < m_res_x; ++x)
                {
                    double val = m_x(x, y, z);
                    if (val > threshold)
                    {
                        points.push_back(Eigen::RowVector3d((x + 0.5) * m_dx, (y + 0.5) * m_dx, (z + 0.5) * m_dx));
                        values.push_back(val);
                    }
                }
            }
        }

        V.resize(points.size(), 3);
        C.resize(points.size(), 3);

        for (size_t i = 0; i < points.size(); ++i)
        {
            V.row(i) = points[i];
            
            // Map density to color brightness for opacity effect
            // Higher density = darker 
            // Lower density = lighter
            double density = values[i];
            double brightness = std::max(0.0, 1.0 - density);
            
            C.row(i) = Eigen::RowVector3d(brightness, brightness, brightness);
        }
    }

    // Original slice rendering
    void getColors(Eigen::MatrixXd &C, int z_slice, bool normalize = false, bool faceColor = true) const
    {
        if (z_slice < 0) z_slice = 0;
        if (z_slice >= m_res_z) z_slice = m_res_z - 1;

        if (faceColor)
        {
            if (C.rows() == 0)
            {
                int num_faces = m_res_x * m_res_y * 2; 
                C = Eigen::MatrixXd(num_faces, 3);
            }
            int i = 0;
            double cmin = m_x(0, 0, z_slice);
            double cmax = cmin;

            for (int y = 0; y < m_res_y; ++y)
            {
                for (int x = 0; x < m_res_x; ++x)
                {
                    double c = m_x(x, y, z_slice);
                    if (normalize)
                    {
                        if (c > cmax) cmax = c;
                        if (c < cmin) cmin = c;
                    }
                    else
                    {
                        C.row(i++).setConstant(c);
                        C.row(i++).setConstant(c);
                    }
                }
            }

            if (!normalize) return;
            else if (cmin == cmax)
            {
                C.setZero();
                return;
            }

            i = 0; 
            for (int y = 0; y < m_res_y; ++y)
            {
                for (int x = 0; x < m_res_x; ++x)
                {
                    double c = m_x(x, y, z_slice);
                    c = (c - cmin) / (cmax - cmin); 
                    double r, g, b;
                    igl::colormap(igl::COLOR_MAP_TYPE_VIRIDIS, c, r, g, b);
                    C.row(i++) = Eigen::RowVector3d(r, g, b);
                    C.row(i++) = Eigen::RowVector3d(r, g, b);
                }
            }
        }
        else
        {
            // vertex color
            if (C.rows() == 0)
            {
                int num_vertices = (m_res_x + 1) * (m_res_y + 1);
                C = Eigen::MatrixXd(num_vertices, 3);
            }
            int i = 0;
            double cmin = m_x(0, 0, z_slice);
            double cmax = cmin;

            for (int y = 0; y <= m_res_y; ++y)
            {
                for (int x = 0; x <= m_res_x; ++x)
                {
                    int x0 = std::max(x - 1, 0);
                    int x1 = std::min(x, m_res_x - 1);
                    int y0 = std::max(y - 1, 0);
                    int y1 = std::min(y, m_res_y - 1);

                    double c00 = m_x(x0, y0, z_slice);
                    double c01 = m_x(x0, y1, z_slice);
                    double c10 = m_x(x1, y0, z_slice);
                    double c11 = m_x(x1, y1, z_slice);
                    double c = (c00 + c01 + c10 + c11) / 4;

                    if (normalize)
                    {
                        if (c > cmax) cmax = c;
                        if (c < cmin) cmin = c;
                    }
                    C.row(i++).setConstant(c);
                }
            }

            if (!normalize) return;
            else if (cmin == cmax)
            {
                C.setZero();
                return;
            }

            i = 0;
            for (int y = 0; y <= m_res_y; ++y)
            {
                for (int x = 0; x <= m_res_x; ++x)
                {
                    double c = (C(i, 0) - cmin) / (cmax - cmin);
                    double r, g, b;
                    igl::colormap(igl::COLOR_MAP_TYPE_VIRIDIS, c, r, g, b);
                    C.row(i++) = Eigen::RowVector3d(r, g, b);
                }
            }
        }
    }

    inline int getResolutionX() const { return m_res_x; }
    inline int getResolutionY() const { return m_res_y; }
    inline int getResolutionZ() const { return m_res_z; }
    inline double getGridSpacing() const { return m_dx; }

protected:
    int m_res_x, m_res_y, m_res_z;
    double m_dx;
    Array3d m_x;
    Eigen::MatrixXd m_V;
    Eigen::MatrixXi m_F;
};

#endif // GRID3_H