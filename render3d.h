// =============================================================================
// render3d.h  -  3D view of the building (perspective / orthographic cameras,
//                lighting, materials, hierarchical people, blended smoke).
// LAYER: RENDERING. Reads simulation state through const references only.
// =============================================================================
#pragma once

#include "agents.h"
#include "grid.h"
#include "render2d.h"   // EditorState, SimDisplay, View2D (window size)

// 3D world units: 1 cell = 1 unit. Grid x -> world X, grid y (row) -> world Z,
// world Y points up. The floor is the plane Y = 0.

enum class CameraMode { Top, Orbit, FirstPerson };
const char* cameraName(CameraMode m);

// Camera parameters (owned by main.cpp, changed by input).
struct Camera3D {
    CameraMode mode = CameraMode::Orbit;
    float yaw   = 30.0f;     // orbit: degrees around the vertical axis
    float pitch = 55.0f;     // orbit: degrees above the floor (10..89)
    float dist  = 42.0f;     // orbit: distance from the building centre
    int   followId = -1;     // first-person: id of the person being followed
    void  resetOrbit() { yaw = 30.0f; pitch = 55.0f; dist = 42.0f; }
};

// Draws one complete 3D frame into the whole window (does not swap buffers).
// `timeSec` is wall-clock time, used only for animation (flames, flicker).
void drawScene3D(const Grid& g, const AgentSystem& agents, const View2D& window,
                 const Camera3D& cam, const EditorState& ed, const SimDisplay& sim,
                 float timeSec);
