#include "PBDApp.h"

#include <iostream>
#include <iomanip> 
#include <random>
#include <fstream>
#include <filesystem>
#include <optional>


namespace fs = std::filesystem;


std::optional<fs::path> find_file_in_subpaths() {

    const std::vector<fs::path> search_candidates = {
        "TestCases.dat",
        "4_pbd/TestCases.dat",
        "build/4_pbd/TestCases.dat",
        "pbs25_admin/build/4_pbd/TestCases.dat",
        "pbs25/build/4_pbd/TestCases.dat",
    };
    
    for (const auto& relative_path : search_candidates) {
        fs::path full_path = relative_path;

        if (fs::exists(full_path)) {
            return full_path;
        }
    
    }    
    return std::nullopt;
}


class TestCase {
public:
    std::string test_name;

    int m_iterations;
    double m_dt;
    double m_gravity;
    double mass_per_area;
    VectorXF m_mass;
    double m_damping;
    int n;
    double width;

    MatrixXF x, x_prev, v;
    MatrixXI tri;

    MatrixXF x_next;

    MatrixXI edge_indices;
    VectorXF edge_rest_lengths;
    MatrixXI hinge_indices;
    VectorXF hinge_rest_angles;
    VectorXI pin_indices;

    void save_vector(std::ostream &out, const VectorXF &vec) const {
        out << vec.size() << " ";
        for (int i = 0; i < vec.size(); ++i) {
            out << std::setprecision(17) << vec(i) << " ";
        }
        out << " | ";
    }

    void save_vector(std::ostream &out, const VectorXI &vec) const {
        out << vec.size() << " ";
        for (int i = 0; i < vec.size(); ++i) {
            out << std::setprecision(17) << vec(i) << " ";
        }
        out << " | ";
    }

    void load_vector(std::istream &in, VectorXF &vec) {
        int size;
        std::string buf;
        in >> size;
        vec.resize(size);
        for (int i = 0; i < size; ++i) {
            in >> vec(i);
        }
        in >> buf;
    }

    void load_vector(std::istream &in, VectorXI &vec) {
        int size;
        std::string buf;
        in >> size;
        vec.resize(size);
        for (int i = 0; i < size; ++i) {
            in >> vec(i);
        }
        in >> buf;
    }

    void save_matrix(std::ostream &out, const MatrixXF &mat) const {
        out << mat.rows() << " " << mat.cols() << " ";
        for (int i = 0; i < mat.rows(); ++i) {
            for (int j = 0; j < mat.cols(); ++j) {
                out << std::setprecision(17) << mat(i, j) << " ";
            }
        }
        out << " | ";
    }

    void save_matrix(std::ostream &out, const MatrixXI &mat) const {
        out << mat.rows() << " " << mat.cols() << " ";
        for (int i = 0; i < mat.rows(); ++i) {
            for (int j = 0; j < mat.cols(); ++j) {
                out << std::setprecision(17) << mat(i, j) << " ";
            }
        }
        out << " | ";
    }

    void load_matrix(std::istream &in, MatrixXF &mat) {
        int rows, cols;
        std::string buf;
        in >> rows >> cols;
        mat.resize(rows, cols);
        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < cols; ++j) {
                in >> mat(i, j);
            }
        }
        in >> buf;
    }
    
    void load_matrix(std::istream &in, MatrixXI &mat) {
        int rows, cols;
        std::string buf;
        in >> rows >> cols;
        mat.resize(rows, cols);
        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < cols; ++j) {
                in >> mat(i, j);
            }
        }
        in >> buf;
    }

    void save(std::ostream &out) const {
        out << std::setprecision(17);
        out << test_name << " | ";
        out << m_iterations << " " << m_dt << " " << m_gravity << " " << mass_per_area << " " << m_damping << " " << n << " " << width << " | ";
        save_vector(out, m_mass);
        
        save_matrix(out, x);
        save_matrix(out, x_prev);
        save_matrix(out, v);
        save_matrix(out, tri);
        save_matrix(out, edge_indices);
        save_vector(out, edge_rest_lengths);
        save_matrix(out, hinge_indices);
        save_vector(out, hinge_rest_angles);
        save_vector(out, pin_indices);
        save_matrix(out, x_next);
        out << "\n";
    }

    bool load(const std::string &line) {
        std::istringstream in(line);
        std::string buf;
        in >> test_name;
        in >> buf;
        in >> m_iterations >> m_dt >> m_gravity >> mass_per_area >> m_damping >> n >> width;
        in >> buf;
        load_vector(in, m_mass);
        load_matrix(in, x);
        load_matrix(in, x_prev);
        load_matrix(in, v);
        load_matrix(in, tri);
        load_matrix(in, edge_indices);
        load_vector(in, edge_rest_lengths);
        load_matrix(in, hinge_indices);
        load_vector(in, hinge_rest_angles);
        load_vector(in, pin_indices);
        load_matrix(in, x_next);
        return in.good();
    }

    void init_app(PBDApp &app) const {
        app.m_iterations = m_iterations;
        app.m_dt = m_dt;
        app.m_gravity = m_gravity;
        app.mass_per_area = mass_per_area;
        app.m_mass = m_mass;
        app.m_damping = m_damping;

        app.x = x;
        app.x_prev = x_prev;
        app.v = v;
        app.tri = tri;

        app.edge_indices = edge_indices;
        app.edge_rest_lengths = edge_rest_lengths;
        app.hinge_indices = hinge_indices;
        app.hinge_rest_angles = hinge_rest_angles;
        app.pin_indices = pin_indices;

        app.n = n;
        app.width = width;
    }

    void save_current_state(const PBDApp &app) {
        m_iterations = app.m_iterations;
        m_dt = app.m_dt;
        m_gravity = app.m_gravity;
        mass_per_area = app.mass_per_area;
        m_mass = app.m_mass;
        m_damping = app.m_damping;
        n = app.n;
        width = app.width;
        edge_indices = app.edge_indices;
        edge_rest_lengths = app.edge_rest_lengths;
        hinge_indices = app.hinge_indices;
        hinge_rest_angles = app.hinge_rest_angles;
        pin_indices = app.pin_indices;
        tri = app.tri;
        x = app.x;
        x_prev = app.x_prev;
        v = app.v;
    }

    void save_next_state(const PBDApp &app) {
        x_next = app.x;
    }

    PBDApp create_app_for_test_creation() {
        PBDApp app;
        app.m_iterations = 5;
        app.n = 12;
        app.resetSimulation();
        for (int step = 0; step < 25; ++step) {
            app.step();
        }

        return app;
    }
};


std::string testProjectConstraints(std::vector<TestCase>& test_cases) {
    for (const auto& test_case : test_cases) {
        PBDApp app;
        test_case.init_app(app);
        app.projectConstraints();

        // compare app.x to test_case.x_next
        if (app.x.rows() != test_case.x_next.rows() || app.x.cols() != test_case.x_next.cols()) {
            std::string output = "projectConstraints: FAILED\n";
            output += "Dimension mismatch: expected (" + std::to_string(test_case.x_next.rows()) + ", " + std::to_string(test_case.x_next.cols()) + "), got ("
                      + std::to_string(app.x.rows()) + ", " + std::to_string(app.x.cols()) + ")\n";
            return output;
        }
        for (int i = 0; i < app.x.rows(); ++i) {
            for (int j = 0; j < app.x.cols(); ++j) {
                double diff = std::abs(app.x(i, j) - test_case.x_next(i, j));
                if (diff > 1e-6) {
                    std::string output = "projectConstraints: FAILED\n";
                    output += "Value mismatch at (" + std::to_string(i) + ", " + std::to_string(j) + "): expected "
                              + std::to_string(test_case.x_next(i, j)) + ", got " + std::to_string(app.x(i, j)) + "\n";
                    return output;
                }
            }
        }
    }
    return "Full constraints: PASSED\n";
}


std::string testStretchingConstraints(std::vector<TestCase>& test_cases) {
    for (const auto& test_case : test_cases) {
        PBDApp app;
        test_case.init_app(app);
        app.projectConstraints();

        // compare app.x to test_case.x_next
        if (app.x.rows() != test_case.x_next.rows() || app.x.cols() != test_case.x_next.cols()) {
            std::string output = "Stretching Constraints: FAILED\n";
            output += "Dimension mismatch: expected (" + std::to_string(test_case.x_next.rows()) + ", " + std::to_string(test_case.x_next.cols()) + "), got ("
                      + std::to_string(app.x.rows()) + ", " + std::to_string(app.x.cols()) + ")\n";
            return output;
        }
        for (int i = 0; i < app.x.rows(); ++i) {
            for (int j = 0; j < app.x.cols(); ++j) {
                double diff = std::abs(app.x(i, j) - test_case.x_next(i, j));
                if (diff > 1e-6) {
                    std::string output = "Stretching Constraints: FAILED\n";
                    output += "Value mismatch at (" + std::to_string(i) + ", " + std::to_string(j) + "): expected "
                              + std::to_string(test_case.x_next(i, j)) + ", got " + std::to_string(app.x(i, j)) + "\n";
                    return output;
                }
            }
        }
    }
    return "Stretching constraints: PASSED\n";
}


std::string testBendingConstraints(std::vector<TestCase>& test_cases) {
    for (const auto& test_case : test_cases) {
        PBDApp app;
        test_case.init_app(app);
        app.projectConstraints();

        // compare app.x to test_case.x_next
        if (app.x.rows() != test_case.x_next.rows() || app.x.cols() != test_case.x_next.cols()) {
            std::string output = "Bending Constraints: FAILED\n";
            output += "Dimension mismatch: expected (" + std::to_string(test_case.x_next.rows()) + ", " + std::to_string(test_case.x_next.cols()) + "), got ("
                      + std::to_string(app.x.rows()) + ", " + std::to_string(app.x.cols()) + ")\n";
            return output;
        }
        for (int i = 0; i < app.x.rows(); ++i) {
            for (int j = 0; j < app.x.cols(); ++j) {
                double diff = std::abs(app.x(i, j) - test_case.x_next(i, j));
                if (diff > 1e-6) {
                    std::string output = "Bending Constraints: FAILED\n";
                    output += "Value mismatch at (" + std::to_string(i) + ", " + std::to_string(j) + "): expected "
                              + std::to_string(test_case.x_next(i, j)) + ", got " + std::to_string(app.x(i, j)) + "\n";
                    return output;
                }
            }
        }
    }
    return "Bending constraints: PASSED\n";
}


std::map<std::string, std::function<std::string(std::vector<TestCase>&)>> tests = {
    {"testProjectConstraints", testProjectConstraints},
    {"testStretchingConstraints", testStretchingConstraints},
    {"testBendingConstraints", testBendingConstraints}
};


void generatePBDTests() {
    std::vector<TestCase> test_cases;

    TestCase test_case;
    test_case.test_name = "testProjectConstraints";
    PBDApp app = test_case.create_app_for_test_creation();
    app.x_prev = app.x;
    app.applyGravity();
    app.dampVelocities();
    app.advancePositions();
    test_case.save_current_state(app);
    app.projectConstraints();
    test_case.save_next_state(app);
    test_cases.push_back(test_case);

    TestCase test_case_stretching;
    test_case_stretching.test_name = "testStretchingConstraints";
    PBDApp app_stretching = test_case_stretching.create_app_for_test_creation();
    app_stretching.x_prev = app_stretching.x;
    app_stretching.applyGravity();
    app_stretching.dampVelocities();
    app_stretching.advancePositions();
    app_stretching.hinge_indices.resize(0, 0); // disable bending constraints
    test_case_stretching.save_current_state(app_stretching);
    app_stretching.projectConstraints();
    test_case_stretching.save_next_state(app_stretching);
    test_cases.push_back(test_case_stretching);

    TestCase test_case_bending;
    test_case_bending.test_name = "testBendingConstraints";
    PBDApp app_bending = test_case_bending.create_app_for_test_creation();
    app_bending.x_prev = app_bending.x;
    app_bending.applyGravity();
    app_bending.dampVelocities();
    app_bending.advancePositions();
    app_bending.edge_indices.resize(0, 0); // disable stretching constraints
    test_case_bending.save_current_state(app_bending);
    app_bending.projectConstraints();
    test_case_bending.save_next_state(app_bending);
    test_cases.push_back(test_case_bending);

    std::ofstream fout("PBDTestCases.dat");
    if (!fout) {
        throw std::runtime_error("Could not open file!");
    }
    for (auto& test_case : test_cases) {
        test_case.save(fout);
    }

    fout.close();

    std::cout << "Test cases generated and saved to 'PBDTestCases.dat'" << std::endl;
}


std::string PBDApp::m_check() {
    std::string check_info;

    // generatePBDTests();
    
    std::map<std::string, std::vector<TestCase>> test_cases;
    auto file_path_opt = find_file_in_subpaths();
    if (!file_path_opt.has_value()) {
        return "ERROR: Could not open test file '4_pbd/TestCases.dat'!";
    }
    std::ifstream fin(file_path_opt.value());
    std::string line;
    std::vector<std::string> lines;
    while (std::getline(fin, line)) {
        lines.push_back(line);
        TestCase test_case;
        if (test_case.load(line)) {
            std::string test_name = test_case.test_name;
            test_cases[test_name].push_back(test_case);
        } else {
            check_info += "Failed to load test line: " + line + "\n";
        }
    }
    fin.close();

    std::cout << "Loaded " << lines.size() << " test cases from 'TestCases.dat'" << std::endl;

    for (auto &test : tests) {
        const std::string &test_name = test.first;
        auto it = test_cases.find(test_name);
        if (it != test_cases.end()) {
            check_info += test.second(it->second);
        }
    }

    return check_info;
}