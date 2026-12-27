// Shapes, colours and cameras. World axes for drawing: x east, y up, z north, in metres.
#pragma once

#include <cstdint>
#include <vector>

#include "flight.h"

struct Float3 {
    float x, y, z;
};
Float3 operator+(Float3 a, Float3 b);
Float3 operator-(Float3 a, Float3 b);
Float3 operator*(Float3 a, float s);
float dot(Float3 a, Float3 b);
Float3 cross(Float3 a, Float3 b);
Float3 normalize(Float3 a);

// Row vectors, as in HLSL's mul(vector, matrix) with row_major storage.
struct Matrix {
    float m[4][4];
};

struct Vertex {
    Float3 position;
    Float3 normal;
    std::uint32_t color;  // 0xAABBGGRR
};
using Mesh = std::vector<Vertex>;

struct Camera {
    Float3 eye, right, up, forward;
    float half_height;  // tangent of half the vertical field of view
};

// Parts of the glider in body axes, mapped to x right, y up, z forward.
struct GliderMeshes {
    Mesh body, elevator, rudder, propeller;
    Float3 elevator_hinge, rudder_hinge, propeller_hub;
    float rudder_rake = 0;  // rad, how far the rudder hinge leans back
};

Float3 to_world(Vec3 north_east_down);

Mesh make_ground();
Mesh make_scenery(bool clearing);  // a clearing leaves out the trees in and near the flight area
Mesh make_obstacles(const std::vector<Obstacle> &obstacles);
Mesh make_windsock();
Mesh make_mission(const Mission &mission);  // border, waypoints and the circle at home
GliderMeshes make_easystar(const Aircraft &aircraft);
GliderMeshes make_ranger();  // its own shape: the flight model still flies a stand-in

Matrix rotation_x(float angle);
Matrix rotation_y(float angle);
Matrix rotation_z(float angle);
Matrix translation(Float3 offset);
Matrix multiply(const Matrix &a, const Matrix &b);
Matrix body_to_world(const AircraftState &state);
Matrix view_projection(const Camera &camera, float aspect);

enum class View { Pilot, Chase };

// Follows the glider smoothly from the pilot's position or from behind.
class CameraRig {
public:
    Camera update(const Flight &flight, View view, double seconds);
    void jump() { fresh_ = true; }

private:
    Float3 look_{0, 0, 1};
    Float3 chase_{0, 0, 1};
    bool fresh_ = true;
};
