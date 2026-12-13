// Base-side feed-forward: the joint angles that give the payload a target tilt when the base has
// tilt (baseRoll, basePitch). Exact for the rev B layout R_payload = R_base * Rx(jRoll) * Ry(jPitch).
// Base yaw cannot be corrected and does not change the result. Port of the digital twin's
// src/kinematics/gimbal.ts. Pure C++ (host-testable). Angles in degrees.
#pragma once

namespace sf {

void levelingIK(float baseRoll, float basePitch, float targetRoll, float targetPitch, float& jointRoll,
                float& jointPitch);

}  // namespace sf
