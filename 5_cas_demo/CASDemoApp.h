#pragma once

#include "PBSSubApp.h"
#include "ImGuiHelpers.h"
#include "VecMatDef.h"
#include "CameraHelper.h"
#include <iostream>

#define CAMERA_PAN_SENSITIVITY 0.003f
#define CAMERA_ROTATE_SENSITIVITY 0.003f
#define CAMERA_ZOOM_SENSITIVITY 0.02f

class CASDemoApp : public PBSSubApp
{
public:
    bool m_simulating = false;

    MatrixXF spring_nodes_undeformed;
    MatrixXF spring_nodes_deformed;
    MatrixXI spring_edges;
    VectorXI fixed_nodes;

    double sphere_radius = 0.25;
    Vector3F sphere_position;

    /// Spring network parameters
    double rx = 0.5;
    double ry = 0.5;
    int nx = 31;
    int ny = 31;

    // Material parameters
    double spring_k = 1e2;
    double contact_k = 1e2;
    double pin_k = 1e2;

    /// Camera state
    PBSCamera app_camera;

    void mainLoop() override
    {
        if (m_simulating)
        {
            step();
        }
    }

    void resetSimulation()
    {
        int n_nodes = nx * ny;
        int n_edges = (nx - 1) * (ny - 1) * 3 + (nx - 1) + (ny - 1);

        spring_nodes_undeformed.resize(n_nodes, 3);
        spring_edges.resize(n_edges, 2);

        // create grid network
        for (int j = 0; j < ny; ++j)
        {
            for (int i = 0; i < nx; ++i)
            {
                int node = j * nx + i;
                double px = rx * (2.0 * i / (nx - 1) - 1.0);
                double py = ry * (2.0 * j / (ny - 1) - 1.0);
                spring_nodes_undeformed.row(node) << px, py, 0.0;
            }
        }
        spring_nodes_deformed = spring_nodes_undeformed;

        spring_nodes_undeformed *= 0.8; // Put the springs in tension, to remove indefiniteness.

        // create edges
        int edge_index = 0;
        for (int j = 0; j < ny - 1; ++j)
        {
            for (int i = 0; i < nx - 1; ++i)
            {
                int n0 = j * nx + i;
                int n1 = j * nx + (i + 1);
                int n2 = (j + 1) * nx + i;
                int n3 = (j + 1) * nx + (i + 1);
                spring_edges.row(edge_index++) << n0, n1;
                spring_edges.row(edge_index++) << n1, n2;
                spring_edges.row(edge_index++) << n2, n0;
                if (i == nx - 2)
                    spring_edges.row(edge_index++) << n1, n3;
                if (j == ny - 2)
                    spring_edges.row(edge_index++) << n3, n2;
            }
        }

        sphere_position = Vector3F(0, 0, 0.1);

        fixed_nodes.resize(4);
        fixed_nodes << 0, nx - 1, (ny - 1) * nx, (ny - 1) * nx + (nx - 1);
    }

    void makeConfigWindow() override
    {
        ImGui::Checkbox("Simulate", &m_simulating);

        ImGui::InputDouble("Sphere Radius", &sphere_radius);
        ImGui::Text("Sphere Position");
        ImGui::SetNextItemWidth(150);
        ImGui::InputDouble("## Sphere X", &sphere_position.x(), 0.01, 0.1, "%.2f");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(150);
        ImGui::InputDouble("## Sphere Y", &sphere_position.y(), 0.01, 0.1, "%.2f");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(150);
        ImGui::InputDouble("## Sphere Z", &sphere_position.z(), 0.01, 0.1, "%.2f");

        ImGui::Spacing();
        ImGui::Spacing();

        ImGui::Text("Spring Network Grid");
        ImGui::SetNextItemWidth(150);
        ImGui::InputInt("## Res X", &nx);
        ImGui::SameLine();
        ImGui::Text("x");
        ImGui::SetNextItemWidth(150);
        ImGui::SameLine();
        ImGui::InputInt("## Res Y", &ny);

        if (ImGui::Button("Reset Simulation"))
        {
            resetSimulation();
        }

        ImGui::Spacing();
        ImGui::Spacing();

        if (ImGui::Button("Check Gradient"))
        {
            // checkGradient();
        }
        if (ImGui::Button("Check Hessian"))
        {
            // checkHessian();
        }
    }

    CASDemoApp()
    {
        /// Initialize camera.
        app_camera.eye = Vector3F(0.25, -0.75, 0.2);
        app_camera.center = Vector3F(0, 0, 0);
        app_camera.set_up_direction(Vector3F(0, 0, 1));
        app_camera.height = 1;

        /// Initialize simulation state.
        resetSimulation();
    }

    void getViewerData(std::vector<PBSViewerData> &viewer_data, PBSCamera &viewer_camera) override
    {
        viewer_data.clear();

        viewer_data.emplace_back();
        PBSViewerData &data = viewer_data.back();

        data.lines_v = spring_nodes_deformed;
        data.lines_e = spring_edges;
        data.lines_c = MatrixXF::Constant(spring_edges.rows(), 3, 0.0);
        data.edge_width = 0.003;

        data.points.resize(1, 3);
        data.points << sphere_position.x(), sphere_position.y(), sphere_position.z();
        data.points_c.resize(1, 3);
        data.points_c << 0.0, 0.0, 0.0;
        data.point_size = sphere_radius;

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

    bool callbackMouseScroll(const PBSControlState &control_state, float t) override
    {
        Vector3F camera_dist = app_camera.eye - app_camera.center;
        app_camera.eye = app_camera.center + camera_dist * (1.0 - CAMERA_ZOOM_SENSITIVITY * t);
        app_camera.height = app_camera.height * (1.0 - CAMERA_ZOOM_SENSITIVITY * t);

        return false;
    }

    // Simulation.cpp
public:
    bool step();

    double computeTotalEnergy();
    VectorXF computeTotalGradient();
    void computeTotalHessian(TripletListF &triplets);

    double computeStretchEnergy();
    VectorXF computeStretchGradient();
    void computeStretchHessian(TripletListF &triplets);

    double computeContactEnergy();
    VectorXF computeContactGradient();
    void computeContactHessian(TripletListF &triplets);

    VectorXF getDOFVector() const;
    void setDOFVector(const VectorXF &dof);
};