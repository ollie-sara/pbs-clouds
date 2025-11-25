#pragma once

#include "PBSSubApp.h"
#include "ImGuiHelpers.h"
#include "VecMatDef.h"
#include "CameraHelper.h"
#include <iostream>
#include <set>

#define CAMERA_PAN_SENSITIVITY 0.003f
#define CAMERA_ROTATE_SENSITIVITY 0.003f
#define CAMERA_ZOOM_SENSITIVITY 0.02f

class PBDApp : public PBSSubApp
{
public:
    bool m_simulating = false;
    bool m_single_step = false;

    MatrixXF x, x_prev, v; // node positions and velocities
    MatrixXI tri;          // triangle indices

    MatrixXI edge_indices;      // indices of nodes for edge constraints
    VectorXF edge_rest_lengths; // rest lengths of edges
    MatrixXI hinge_indices;     // indices of nodes for bending constraints
    VectorXF hinge_rest_angles; // rest angles of hinges
    VectorXI pin_indices;       // indices of pinned nodes

    // Simulation parameters
    int m_iterations = 10; // constraint projection iterations per timestep
    double m_dt = 1e-2;    // timestep
    double m_gravity = 9.81;
    double mass_per_area = 1.0;
    VectorXF m_mass; // nodal masses
    double m_damping = 0.01;

    /// Camera state
    PBSCamera app_camera;

    /// Mesh parameters
    int n = 25;         // number of nodes along one side of square mesh
    double width = 1.0; // width of square mesh

    /// Implementation correctness checking
    std::string m_check_info;

    void mainLoop() override
    {
        if (m_simulating || m_single_step)
        {
            m_single_step = false;
            step();
        }
    }

    void resetSimulation()
    {
        int n_nodes = n * n;
        int n_tri = (n - 1) * (n - 1) * 2;

        x = MatrixXF::Zero(n_nodes, 3);
        v = MatrixXF::Zero(n_nodes, 3);
        tri = MatrixXI::Zero(n_tri, 3);

        // create grid mesh
        for (int j = 0; j < n; ++j)
        {
            for (int i = 0; i < n; ++i)
            {
                int node = j * n + i;
                double px = width * (1.0 * i / (n - 1) - 0.5);
                double py = width * (1.0 * j / (n - 1) - 0.5);
                x(node, 0) = px;
                x(node, 1) = py;
                x(node, 2) = 0;
            }
        }
        x_prev = x;

        // create triangles
        for (int j = 0; j < n - 1; ++j)
        {
            for (int i = 0; i < n - 1; ++i)
            {
                int index = (j * (n - 1) + i) * 2;
                int n0 = j * n + i;
                int n1 = j * n + (i + 1);
                int n2 = (j + 1) * n + i;
                int n3 = (j + 1) * n + (i + 1);
                tri.row(index) << n0, n1, n2;
                tri.row(index + 1) << n1, n3, n2;
            }
        }

        // nodal masses
        m_mass = VectorXF::Zero(n_nodes);
        for (int i = 0; i < tri.rows(); ++i)
        {
            // compute area of triangle element
            int v0 = tri(i, 0);
            int v1 = tri(i, 1);
            int v2 = tri(i, 2);
            Vector3F p0 = x.row(v0);
            Vector3F p1 = x.row(v1);
            Vector3F p2 = x.row(v2);
            double area = 0.5 * ((p1 - p0).cross(p2 - p0)).norm();
            for (int j = 0; j < 3; ++j)
            {
                // each node gets 1/3 of element mass
                int vertex = tri(i, j);
                m_mass(vertex) += mass_per_area * area / 3.0;
            }
        }

        // create edge constraints
        std::set<std::pair<int, int>> edge_set;
        for (int i = 0; i < tri.rows(); ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                int v0 = tri(i, j);
                int v1 = tri(i, (j + 1) % 3);
                if (v0 > v1)
                    std::swap(v0, v1);
                edge_set.insert(std::make_pair(v0, v1));
            }
        }
        edge_indices = MatrixXI::Zero(edge_set.size(), 2);
        edge_rest_lengths = VectorXF::Zero(edge_set.size());
        int e = 0;
        for (const auto &edge : edge_set)
        {
            int v0 = edge.first;
            int v1 = edge.second;
            edge_indices(e, 0) = v0;
            edge_indices(e, 1) = v1;
            edge_rest_lengths(e) = (x.row(v0) - x.row(v1)).norm();
            e++;
        }

        // create hinge constraints
        std::vector<std::tuple<int, int, int, int>> hinge_set;
        for (int j = 0; j < n - 1; j++)
        {
            for (int i = 0; i < n - 1; i++)
            {
                int v0 = j * n + i;
                int v1 = j * n + (i + 1);
                int v2 = j * n + (i + 2);
                int v3 = (j + 1) * n + i;
                int v4 = (j + 1) * n + (i + 1);
                int v5 = (j + 2) * n + i;
                // drawing of geometry:
                // v5                 //
                // | t3\              //
                // v3 ---- v4         //
                // | t0\t1 | t2\      //
                // v0 ---- v1 ---- v2 //

                hinge_set.emplace_back(v1, v3, v0, v4); // t0-t1
                if (i < n - 2)
                    hinge_set.emplace_back(v1, v4, v3, v2); // t1-t2
                if (j < n - 2)
                    hinge_set.emplace_back(v3, v4, v5, v1); // t3-t1
            }
        }
        hinge_indices = MatrixXI::Zero(hinge_set.size(), 4);
        hinge_rest_angles = VectorXF::Zero(hinge_set.size());
        for (int i = 0; i < (int)hinge_set.size(); ++i)
        {
            int v0 = std::get<0>(hinge_set[i]);
            int v1 = std::get<1>(hinge_set[i]);
            int v2 = std::get<2>(hinge_set[i]);
            int v3 = std::get<3>(hinge_set[i]);
            hinge_indices(i, 0) = v0;
            hinge_indices(i, 1) = v1;
            hinge_indices(i, 2) = v2;
            hinge_indices(i, 3) = v3;
            Vector3F p0 = x.row(v0);
            Vector3F p1 = x.row(v1);
            Vector3F p2 = x.row(v2);
            Vector3F p3 = x.row(v3);
            Vector3F n1 = (p1 - p0).cross(p2 - p0).normalized();
            Vector3F n2 = (p3 - p0).cross(p1 - p0).normalized();

            double dot = n1.dot(n2);
            if (dot < -1.0)
                dot = -1.0;
            if (dot > 1.0)
                dot = 1.0;
            hinge_rest_angles(i) = std::acos(dot);
        }

        // pin some nodes
        pin_indices = Vector2I(0, n - 1);
        // add infinite mass to pinned nodes
        for (int i = 0; i < pin_indices.size(); ++i)
        {
            int v = pin_indices(i);
            m_mass(v) = 1e10;
        }
    }

    void makeAnalysisWindow() override
    {
        if (ImGui::Button("Check Assignment"))
        {
            m_check_info = m_check();
        }
        ImGui::PushStyleColor(ImGuiCol_ChildBg, IM_COL32(10, 10, 10, 255));
        ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(255, 255, 255, 255));
        ImGui::BeginChild("ScrollingRegion", ImVec2(0, 0), false, ImGuiWindowFlags_HorizontalScrollbar);
        ImGui::TextWrapped("%s", m_check_info.c_str());
        ImGui::EndChild();
        ImGui::PopStyleColor(2);
    }


    void makeConfigWindow() override
    {
        if (ImGui::CollapsingHeader("Simulation Control", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Checkbox("Simulate", &m_simulating);
            if (ImGui::Button("Single Step"))
            {
                m_single_step = true;
            }
            if (ImGui::Button("Reset Simulation"))
            {
                resetSimulation();
            }
        }

        if (ImGui::CollapsingHeader("Simulation Parameters", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::InputInt("Iterations", &m_iterations, 1, 10);
            ImGui::InputDouble("Timestep", &m_dt, 0.001, 0.01);
            ImGui::InputDouble("Damping", &m_damping, 0.01, 0.1);
            ImGui::InputDouble("Gravity", &m_gravity, 0.1, 1.0);
        }
    }

    PBDApp()
    {
        /// Initialize camera.
        app_camera.eye = Vector3F(-1.3, 4, 1);
        app_camera.center = Vector3F(0, 0, 0);
        app_camera.set_up_direction(Vector3F(0, 0, 1));
        app_camera.height = 0.6;

        /// Initialize simulation state.
        resetSimulation();
    }

    void getViewerData(std::vector<PBSViewerData> &viewer_data, PBSCamera &viewer_camera) override
    {
        viewer_data.clear();

        /// Draw simulation mesh.
        viewer_data.emplace_back();
        PBSViewerData &data_mesh = viewer_data.back();

        int n_triangles = tri.rows();
        data_mesh.mesh_v = x;
        data_mesh.mesh_f = tri;
        data_mesh.mesh_c = MatrixXF::Zero(n_triangles, 3);
        data_mesh.mesh_c.rowwise() = Vector3F(0.1, 0.3, 0.7).transpose();

        data_mesh.lines_v = MatrixXF::Zero(3 * n_triangles, 3);
        data_mesh.lines_e = MatrixXI::Zero(3 * n_triangles, 2);
        data_mesh.lines_c = MatrixXF::Constant(3 * n_triangles, 3, 0.0);
        data_mesh.show_lines = true;

        /// Draw pins.
        viewer_data.emplace_back();
        PBSViewerData &data_pins = viewer_data.back();
        int n_pins = pin_indices.rows();
        data_pins.points = MatrixXF::Zero(n_pins, 3);
        data_pins.points_c = MatrixXF::Zero(n_pins, 3);
        data_pins.point_size = 0.01;
        for (int i = 0; i < n_pins; ++i)
        {
            data_pins.points.row(i) = x.row(pin_indices(i));
        }

        /// Copy camera state.
        viewer_camera = app_camera;
    }

    bool callbackKeyPressed(const PBSControlState &control_state, int key) override
    {
        switch (key)
        {
        case ImGuiKey_Space:
            m_simulating = !m_simulating;
            break;
        default:
            break;
        }
        return false;
    }

    bool callbackMouseDown(const PBSControlState &control_state, int button, const Vector2F &mouse_pos) override
    {
        return false;
    }

    bool callbackMouseMove(const PBSControlState &control_state, const Vector2F &mouse_pos,
                           const Vector2F &mouse_delta) override
    {
        if (control_state.modifiers[MOUSE_LEFT])
        {
            if (control_state.modifiers[KEY_SHIFT])
            {
                CameraHelper::panCameraFromDrag(app_camera, mouse_delta, CAMERA_PAN_SENSITIVITY);
            }
            else
            {
                CameraHelper::rotateCameraFromDrag(app_camera, mouse_delta, CAMERA_ROTATE_SENSITIVITY);
            }
        }

        return false;
    }

    bool callbackMouseUp(const PBSControlState &control_state, int button, const Vector2F &mouse_pos) override
    {
        return false;
    }

    bool callbackMouseScroll(const PBSControlState &control_state, float t) override
    {
        Vector3F camera_dist = app_camera.eye - app_camera.center;
        app_camera.eye = app_camera.center + camera_dist * (1.0 - CAMERA_ZOOM_SENSITIVITY * t);
        app_camera.height = app_camera.height * (1.0 - CAMERA_ZOOM_SENSITIVITY * t);

        return false;
    }

    bool step()
    {
        x_prev = x;

        applyGravity();

        dampVelocities();

        advancePositions();

        projectConstraints();

        updateVelocities();

        return true;
    }

    void applyGravity()
    {
        // apply gravity to all nodes
        Vector3F gravity = Vector3F(0, 0, -m_gravity);
        v.rowwise() += m_dt * gravity.transpose();

        // remove velocity from pinned nodes
        enforcePinnedNodes();
    }

    void dampVelocities()
    {
        // damp velocities to remove energy
        v *= (1.0 - m_damping);
    }

    void advancePositions()
    {
        // integrate
        x += m_dt * v;
    }

    void enforcePinnedNodes()
    {
        for (int i = 0; i < pin_indices.rows(); ++i)
        {
            int node = pin_indices(i);
            if (node >= 0 && node < x.rows())
            {
                v.row(node).setZero();
            }
        }
    }

    void updateVelocities()
    {
        // update velocities from position changes
        v = (x - x_prev) / m_dt;
        // end of step, store positions for next step
        x_prev = x;
    }

public:
    // ConstraintProjection.cpp
    void projectConstraints();

public:
    // Test.cpp
    std::string m_check();
};