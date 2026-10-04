/*! @file Go2.h
 *  @brief Utility function to build a Unitree Go2 Quadruped object (go2 branch).
 *
 * Parameters are derived from the thesis simulator's MJCF (Sim/Models/go2/go2.xml), whose mass
 * properties come from Unitree's current official URDF (unitree_ros go2_description, commit
 * 5994d4f): 16.085 kg including the 12 motor rotors (0.089 kg each) and the feet (0.04 kg). Link inertias are the full 3x3 tensors expressed in MIT's joint frames:
 * the hip (thigh) and knee (calf) frames of this model are rotated by pi about z with respect to
 * the URDF frames, so  q_mit = (q_abad, -q_thigh, -q_calf)  in Unitree joint convention.
 * All leg parameters are given for the LEFT legs (the model mirrors them for the right side).
 */

#ifndef PROJECT_GO2_H
#define PROJECT_GO2_H

#include "FloatingBaseModel.h"
#include "Quadruped.h"

template <typename T>
Quadruped<T> buildGo2() {
  Quadruped<T> go2;
  go2._robotType = RobotType::GO2;

  go2._bodyMass = 6.921;               // trunk only (URDF base link)
  go2._bodyLength = 0.1934 * 2;        // hip-to-hip distance, x
  go2._bodyWidth = 0.0465 * 2;         // hip-to-hip distance, y
  go2._bodyHeight = 0.057 * 2;         // collision box
  // GO-M8010-6 motors (N = 6.33); the calf adds a linkage of 45.43 / 23.7 = 1.917
  go2._abadGearRatio = 6.33;
  go2._hipGearRatio = 6.33;
  go2._kneeGearRatio = 12.13;
  go2._abadLinkLength = 0.0955;        // hip -> thigh joint, lateral
  go2._hipLinkLength = 0.213;          // thigh length
  go2._kneeLinkLength = 0.213;         // calf length (to the foot sphere centre)
  go2._kneeLinkY_offset = 0.0;
  go2._maxLegLength = 0.426;

  go2._motorTauMax = 23.7 / 6.33;      // rotor-side torque limit [Nm]
  go2._batteryV = 28.8;
  go2._motorKT = .05;                  // not identified (only used by the MIT simulator)
  go2._motorR = 0.173;                 // not identified (only used by the MIT simulator)
  go2._jointDamping = 0.1;             // as in go2.xml
  go2._jointDryFriction = 0.2;         // as in go2.xml

  // Rotors (URDF): 0.089 kg, transverse inertia 5.9647e-5 kg m^2. The spin-axis inertia is chosen
  // so that I_axis * N^2 = 0.01 kg m^2, the plant's joint armature (go2.xml), keeping controller
  // model and plant consistent (URDF spin inertia 1.11842e-4 would give 0.0045 / 0.0165).
  const T abadRotorAxis = 0.01 / (6.33 * 6.33), kneeRotorAxis = 0.01 / (12.13 * 12.13);
  const T rotorTrans = 5.9647e-5;
  Mat3<T> abadRotorI = Vec3<T>(abadRotorAxis, rotorTrans, rotorTrans).asDiagonal();
  Mat3<T> hipRotorI = Vec3<T>(rotorTrans, abadRotorAxis, rotorTrans).asDiagonal();
  Mat3<T> kneeRotorI = Vec3<T>(rotorTrans, kneeRotorAxis, rotorTrans).asDiagonal();
  const T rotorMass = 0.089;
  const Vec3<T> zero3(0, 0, 0);
  go2._abadRotorInertia = SpatialInertia<T>(rotorMass, zero3, abadRotorI);
  go2._hipRotorInertia = SpatialInertia<T>(rotorMass, zero3, hipRotorI);
  go2._kneeRotorInertia = SpatialInertia<T>(rotorMass, zero3, kneeRotorI);

  // Link inertias (left legs, MIT frames), from the MJCF (units 1e-6 kg m^2)
  Mat3<T> abadI;
  abadI << 480.00, -3.01, 1.11, -3.01, 884.00, -1.42, 1.11, -1.42, 596.00;
  go2._abadInertia = SpatialInertia<T>(0.678, Vec3<T>(-0.0054, 0.00194, -0.000105), abadI * 1e-6);

  Mat3<T> hipI;
  hipI << 5840.0, 87.2, 289.0, 87.2, 5800.0, -808.0, 289.0, -808.0, 1030.0;
  go2._hipInertia = SpatialInertia<T>(1.152, Vec3<T>(0.00374, 0.0223, -0.0327), hipI * 1e-6);

  Mat3<T> kneeI;  // URDF calf + foot (fixed), merged
  kneeI << 1394.582, 0.51, -0.148, 0.51, 1415.505, -11.314, -0.148, -11.314, 43.484;
  go2._kneeInertia = SpatialInertia<T>(0.194, Vec3<T>(-0.00435, 0.000774, -0.135206), kneeI * 1e-6);

  Mat3<T> bodyI;
  bodyI << 24480.01, 121.66, 1484.81, 121.66, 98076.99, -31.2, 1484.81, -31.2, 107000.2;
  go2._bodyInertia = SpatialInertia<T>(go2._bodyMass, Vec3<T>(0.021112, 0, -0.005366), bodyI * 1e-6);

  // locations
  go2._abadLocation = Vec3<T>(go2._bodyLength, go2._bodyWidth, 0) * 0.5;
  go2._abadRotorLocation = Vec3<T>(0.11215, 0.04675, 0);  // URDF *_hip_rotor_joint (in base)
  go2._hipLocation = Vec3<T>(0, go2._abadLinkLength, 0);
  go2._hipRotorLocation = Vec3<T>(0, -0.00015, 0);         // URDF *_thigh_rotor_joint (in hip)
  go2._kneeLocation = Vec3<T>(0, 0, -go2._hipLinkLength);
  go2._kneeRotorLocation = Vec3<T>(0, 0.03235, 0);         // URDF *_calf_rotor_joint, MIT hip frame

  // Controller constants (see Quadruped.h). Whole-robot composite inertia at the stand pose,
  // computed from the MJCF: m = 16.085 kg, I = diag(0.180, 0.513, 0.559) kg m^2.
  go2._mpcMass = 16.085;
  go2._mpcInertia = Vec3<T>(0.180, 0.513, 0.559);
  go2._mpcMaxForce = 200;              // ~ calf torque limit / lever arm, with margin
  go2._nominalBodyHeight = 0.30;
  go2._standUpHeight = 0.30;
  go2._footLateralOffset = 0.0955;     // = abad link length
  go2._maxFootForce = 500;
  go2._jposInitTime = 0.01;            // simulator starts in the folded pose already
  go2._foldJointPos = Vec3<T>(0.0, -1.25, 2.7);   // Unitree (0, 1.25, -2.7)
  go2._standJointPos = Vec3<T>(0.0, -0.8, 1.5);   // Unitree (0, 0.8, -1.5)
  go2._maxAbadRolling = 1.0;           // abad limit is +-1.047 rad
  go2._maxFootLateral = 0.0955 + 0.12; // Mini Cheetah margin (0.18 - 0.062) on the Go2 hip offset
  go2._footRadius = 0.022;             // foot sphere (MJCF), used by the linear KF
  // Go2 knee range in MIT convention is [0.838, 2.722] (URDF calf [-2.7227, -0.83776]); the
  // Mini Cheetah barrier at 0.3 rad lay outside it. Keep 0.05 rad from the mechanical stop.
  go2._kneeLowerLimit = 0.83776 + 0.05;
  // Whole-body COM at the stand pose, body frame (MJCF, 16.085 kg); +-3 mm with leg posture.
  go2._comOffset = Vec3<T>(-0.0014, 0.0, -0.0201);
  go2._balanceUsesTotalMass = true;    // BalanceStand Fr_des = m_total g / 4 (was trunk mass)
  return go2;
}

#endif  // PROJECT_GO2_H
